// MSRP / MVRP for a listener-only end station. See srp.h.
//
// Runs entirely on the AVB control task: srp_rx() and srp_poll() are never
// called concurrently, so there is no locking here.

#include "srp.h"
#include "eth_ts.h"
#include "avb_util.h"
#include "esp_log.h"
#include <string.h>

static const char *TAG = "srp";

#define MSRP_ATTR_TALKER_ADV    1
#define MSRP_ATTR_TALKER_FAIL   2
#define MSRP_ATTR_LISTENER      3
#define MSRP_ATTR_DOMAIN        4

#define MRP_EVT_NEW             0
#define MRP_EVT_JOININ          1
#define MRP_EVT_LV              5
#define MRP_3PACK(a, b, c)      ((((a) * 6 + (b)) * 6) + (c))
#define MRP_4PACK(a, b, c, d)   (((a) * 64) + ((b) * 16) + ((c) * 4) + (d))

#define SR_CLASS_A              6
#define SR_CLASS_A_PRIO         3
#define SR_CLASS_A_VID          2

#define JOIN_PERIOD_MS          1000
#define LEAVEALL_PERIOD_MS      10000
#define LEAVEALL_ANSWER_MS      100     // re-declare this soon after a LeaveAll
#define TALKER_AGE_MS           (3 * LEAVEALL_PERIOD_MS)
#define LEAVE_REPEAT            3       // Lv events sent after a withdrawal

typedef struct {
    bool    active;
    uint8_t stream_id[8];
    uint8_t new_count;              // NEW for the first 2, then JoinIn
    bool    talker_seen;
    uint8_t leaving;                // >0: still sending Lv for `leave_id`
    uint8_t leave_id[8];
} listener_t;

static uint8_t      s_mac[6];
static listener_t   s_lst[SRP_MAX_LISTENERS];
static srp_talker_t s_talkers[SRP_MAX_REMOTE_TALKERS];
static srp_stats_t  s_st;
static srp_talker_cb_t s_on_talker;
static uint8_t      s_domain_new, s_mvrp_new;
static uint32_t     s_last_join_ms, s_last_leaveall_ms;
static bool         s_answer_leaveall;
static uint32_t     s_leaveall_rx_ms;

// ---------------------------------------------------------------------------
// TX
// ---------------------------------------------------------------------------

// A one-value attribute: AttrType, AttrLen, AttrListLen, VectorHeader,
// FirstValue, 3-pack [, 4-pack], EndMark. AttrListLen INCLUDES the EndMark.
static uint8_t *emit(uint8_t *p, uint8_t type, const uint8_t *value, uint8_t vlen,
                     bool leaveall, uint8_t event, int four_pack)
{
    *p++ = type;
    *p++ = vlen;
    uint8_t *list_len = p; p += 2;
    uint8_t *start = p;
    wr16(p, (uint16_t)(1 | (leaveall ? (1 << 13) : 0))); p += 2;
    memcpy(p, value, vlen); p += vlen;
    *p++ = MRP_3PACK(event, 0, 0);
    if (four_pack >= 0) *p++ = MRP_4PACK(four_pack, 0, 0, 0);
    wr16(p, 0); p += 2;                                   // EndMark, counted
    wr16(list_len, (uint16_t)(p - start));
    return p;
}

static void send_msrp(bool leaveall)
{
    uint8_t f[256];
    memcpy(f, MAC_NEAREST_BRIDGE, 6);
    memcpy(f + 6, s_mac, 6);
    wr16(f + 12, ETHERTYPE_MSRP);
    f[14] = 0;                                            // ProtocolVersion
    uint8_t *p = f + 15;

    // Domain: follow the bridge's once heard (0x13 otherwise).
    uint8_t dom[4] = {
        s_st.domain_received ? s_st.sr_class : SR_CLASS_A,
        s_st.domain_received ? s_st.sr_prio  : SR_CLASS_A_PRIO,
    };
    wr16(dom + 2, s_st.domain_received ? s_st.sr_vid : SR_CLASS_A_VID);
    p = emit(p, MSRP_ATTR_DOMAIN, dom, 4, leaveall,
             s_domain_new < 2 ? MRP_EVT_NEW : MRP_EVT_JOININ, -1);
    if (s_domain_new < 2) s_domain_new++;

    for (int i = 0; i < SRP_MAX_LISTENERS; i++) {
        listener_t *l = &s_lst[i];
        if (l->active) {
            // READY from the start: see srp.h.
            p = emit(p, MSRP_ATTR_LISTENER, l->stream_id, 8, leaveall,
                     l->new_count < 2 ? MRP_EVT_NEW : MRP_EVT_JOININ,
                     MSRP_LISTENER_READY);
            if (l->new_count < 2) l->new_count++;
        }
        if (l->leaving) {
            p = emit(p, MSRP_ATTR_LISTENER, l->leave_id, 8, leaveall, MRP_EVT_LV,
                     MSRP_LISTENER_READY);
            l->leaving--;
        }
    }

    wr16(p, 0); p += 2;                                   // PDU EndMark
    uint32_t len = (uint32_t)(p - f);
    if (len < 60) { memset(p, 0, 60 - len); len = 60; }
    if (eth_ts_send_raw(f, len, NULL) == ESP_OK) s_st.tx_pdus++;
}

// MVRP: register our port in the SR class VLAN. Without it many bridges
// accept the Listener declaration but never forward the VLAN-2 stream to us.
// NB no AttributeListLength in MVRP -- verified on the wire by the FPGA.
static void send_mvrp(uint16_t vid, uint8_t event, bool leaveall)
{
    uint8_t f[64] = {0};
    memcpy(f, MAC_MVRP, 6);
    memcpy(f + 6, s_mac, 6);
    wr16(f + 12, ETHERTYPE_MVRP);
    uint8_t *p = f + 14;
    *p++ = 0;                                             // ProtocolVersion
    *p++ = 1;                                             // AttributeType VID
    *p++ = 2;                                             // AttributeLength
    wr16(p, (uint16_t)(1 | (leaveall ? (1 << 13) : 0))); p += 2;
    wr16(p, vid); p += 2;
    *p++ = MRP_3PACK(event, 0, 0);
    wr16(p, 0); p += 2;                                   // EndMark (vector list)
    wr16(p, 0); p += 2;                                   // EndMark (PDU)
    eth_ts_send_raw(f, 60, NULL);
}

static void declare(bool leaveall)
{
    send_msrp(leaveall);
    uint16_t vid = s_st.domain_received ? s_st.sr_vid : SR_CLASS_A_VID;
    send_mvrp(vid, s_mvrp_new < 2 ? MRP_EVT_NEW : MRP_EVT_JOININ, leaveall);
    if (s_mvrp_new < 2) s_mvrp_new++;
}

// ---------------------------------------------------------------------------
// RX
// ---------------------------------------------------------------------------

static srp_talker_t *talker_slot(const uint8_t *sid)
{
    int free_i = -1, oldest = 0;
    uint32_t oldest_t = UINT32_MAX;
    for (int i = 0; i < SRP_MAX_REMOTE_TALKERS; i++) {
        srp_talker_t *t = &s_talkers[i];
        if (t->valid) {
            if (memcmp(t->stream_id, sid, 8) == 0) return t;
            if (t->last_seen_ms < oldest_t) { oldest_t = t->last_seen_ms; oldest = i; }
        } else if (free_i < 0) {
            free_i = i;
        }
    }
    return &s_talkers[free_i >= 0 ? free_i : oldest];
}

static void on_talker_attr(const uint8_t *v, bool failed)
{
    srp_talker_t *t = talker_slot(v);
    bool is_new = !t->valid || memcmp(t->stream_id, v, 8) != 0;
    t->valid = true;
    memcpy(t->stream_id, v, 8);
    memcpy(t->dest_mac, v + 8, 6);
    t->vlan_id                = rd16(v + 14);
    t->max_frame_size         = rd16(v + 16);
    t->max_interval_frames    = rd16(v + 18);
    t->priority_and_rank      = v[20];
    t->accumulated_latency_ns = rd32(v + 21);
    t->last_seen_ms           = avb_ms();
    if (failed) {
        if (!t->failed || t->failure_code != v[33])
            ESP_LOGW(TAG, "TalkerFailed %02x%02x%02x%02x%02x%02x:%02x%02x code 0x%02x",
                     v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[33]);
        t->failed = true;
        memcpy(t->failure_bridge, v + 25, 8);
        t->failure_code = v[33];
    } else {
        t->failed = false;
        t->failure_code = 0;
    }
    if (is_new)
        ESP_LOGI(TAG, "talker %02x%02x%02x%02x%02x%02x:%02x%02x -> %02x:%02x:%02x:%02x:%02x:%02x"
                      " vlan %u latency %u ns%s",
                 v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7],
                 v[8], v[9], v[10], v[11], v[12], v[13], (unsigned)t->vlan_id,
                 (unsigned)t->accumulated_latency_ns, failed ? " (FAILED)" : "");

    for (int i = 0; i < SRP_MAX_LISTENERS; i++) {
        listener_t *l = &s_lst[i];
        if (l->active && memcmp(l->stream_id, v, 8) == 0) {
            if (!l->talker_seen) ESP_LOGI(TAG, "listener %d: talker registered", i);
            l->talker_seen = true;
        }
    }
    if (s_on_talker && !failed) s_on_talker(v, v + 8);
}

static void rx_mvrp(const uint8_t *m, uint32_t n)
{
    // ProtocolVersion, AttrType, AttrLen, then the first VectorHeader. Only
    // the LeaveAll bit matters to us.
    if (n >= 5 && (rd16(m + 3) & (1 << 13))) {
        s_st.rx_leaveall++;
        s_answer_leaveall = true;
        s_leaveall_rx_ms = avb_ms();
    }
}

void srp_rx(const uint8_t *frame, uint32_t len)
{
    if (len < 16) return;
    uint16_t et = rd16(frame + 12);
    const uint8_t *m = frame + 14, *end = frame + len;
    if (et == ETHERTYPE_MVRP) { rx_mvrp(m, len - 14); return; }
    if (et != ETHERTYPE_MSRP || m[0] != 0) return;
    s_st.rx_pdus++;

    const uint8_t *p = m + 1;
    while (p + 4 <= end) {
        uint8_t type = p[0], alen = p[1];
        if (type == 0 && alen == 0) break;                // PDU EndMark
        const uint8_t *aend = p + 4 + rd16(p + 2);
        if (aend > end) break;
        const uint8_t *vp = p + 4;

        while (vp + 2 <= aend) {
            uint16_t vh = rd16(vp); vp += 2;
            if (vh == 0) break;                           // EndMark
            if (vh & (1 << 13)) {
                s_st.rx_leaveall++;
                s_answer_leaveall = true;
                s_leaveall_rx_ms = avb_ms();
            }
            uint16_t nvals = vh & 0x1FFF;
            if (vp + alen > aend) break;

            if (nvals) {
                if (type == MSRP_ATTR_DOMAIN && alen >= 4) {
                    s_st.rx_domain++;
                    if (!s_st.domain_received || s_st.sr_prio != vp[1] ||
                        s_st.sr_vid != rd16(vp + 2))
                        ESP_LOGI(TAG, "bridge domain: class %u prio %u vid %u",
                                 vp[0], vp[1], rd16(vp + 2));
                    s_st.domain_received = true;
                    s_st.sr_class = vp[0];
                    s_st.sr_prio  = vp[1];
                    s_st.sr_vid   = rd16(vp + 2);
                } else if (type == MSRP_ATTR_TALKER_ADV && alen >= 25) {
                    s_st.rx_talker_adv++;
                    // Only the first value of a vector is decoded: bridges
                    // send one talker per vector in practice, and a run of
                    // consecutive stream IDs would need FirstValue arithmetic.
                    // An Lv/Mt event for the talker is not a registration.
                    uint8_t ev = vp[alen] / 36;
                    if (ev != MRP_EVT_LV && ev != 4) on_talker_attr(vp, false);
                } else if (type == MSRP_ATTR_TALKER_FAIL && alen >= 34) {
                    s_st.rx_talker_failed++;
                    uint8_t ev = vp[alen] / 36;
                    if (ev != MRP_EVT_LV && ev != 4) on_talker_attr(vp, true);
                } else if (type == MSRP_ATTR_LISTENER) {
                    s_st.rx_listener++;
                }
            }

            vp += alen + (nvals + 2) / 3;
            if (type == MSRP_ATTR_LISTENER) vp += (nvals + 3) / 4;
        }
        p = aend;
    }
}

// ---------------------------------------------------------------------------

void srp_init(const uint8_t mac[6], srp_talker_cb_t on_talker)
{
    memcpy(s_mac, mac, 6);
    memset(s_lst, 0, sizeof(s_lst));
    memset(s_talkers, 0, sizeof(s_talkers));
    memset(&s_st, 0, sizeof(s_st));
    s_on_talker = on_talker;
    s_last_join_ms = avb_ms() - JOIN_PERIOD_MS;
    s_last_leaveall_ms = avb_ms();
}

void srp_listener_set(int slot, const uint8_t *stream_id)
{
    if (slot < 0 || slot >= SRP_MAX_LISTENERS) return;
    listener_t *l = &s_lst[slot];
    if (stream_id) {
        if (l->active && memcmp(l->stream_id, stream_id, 8) == 0) return;
        if (l->active) { memcpy(l->leave_id, l->stream_id, 8); l->leaving = LEAVE_REPEAT; }
        memcpy(l->stream_id, stream_id, 8);
        l->active = true;
        l->new_count = 0;
        l->talker_seen = false;
        srp_talker_t t;
        if (srp_find_talker(stream_id, &t) && !t.failed) l->talker_seen = true;
        ESP_LOGI(TAG, "listener %d READY for %02x%02x%02x%02x%02x%02x:%02x%02x", slot,
                 stream_id[0], stream_id[1], stream_id[2], stream_id[3],
                 stream_id[4], stream_id[5], stream_id[6], stream_id[7]);
    } else if (l->active) {
        memcpy(l->leave_id, l->stream_id, 8);
        l->leaving = LEAVE_REPEAT;
        l->active = false;
        l->talker_seen = false;
        ESP_LOGI(TAG, "listener %d withdrawn", slot);
    }
    s_last_join_ms = avb_ms() - JOIN_PERIOD_MS;         // declare now
}

void srp_poll(void)
{
    if (!eth_ts_link_up()) return;
    uint32_t now = avb_ms();

    bool leaveall = false;
    if (now - s_last_leaveall_ms >= LEAVEALL_PERIOD_MS) {
        leaveall = true;
        s_last_leaveall_ms = now;
    }

    bool due = now - s_last_join_ms >= JOIN_PERIOD_MS;
    if (s_answer_leaveall && now - s_leaveall_rx_ms >= LEAVEALL_ANSWER_MS) {
        s_answer_leaveall = false;
        due = true;
    }
    if (due || leaveall) {
        declare(leaveall);
        s_last_join_ms = now;
    }

    for (int i = 0; i < SRP_MAX_REMOTE_TALKERS; i++) {
        srp_talker_t *t = &s_talkers[i];
        if (t->valid && now - t->last_seen_ms > TALKER_AGE_MS) {
            t->valid = false;
            for (int k = 0; k < SRP_MAX_LISTENERS; k++)
                if (s_lst[k].active && memcmp(s_lst[k].stream_id, t->stream_id, 8) == 0)
                    s_lst[k].talker_seen = false;   // diagnostic only; stays READY
        }
    }
}

bool srp_find_talker(const uint8_t *stream_id, srp_talker_t *out)
{
    for (int i = 0; i < SRP_MAX_REMOTE_TALKERS; i++) {
        if (s_talkers[i].valid && memcmp(s_talkers[i].stream_id, stream_id, 8) == 0) {
            if (out) *out = s_talkers[i];
            return true;
        }
    }
    return false;
}

bool srp_listener_talker_seen(int slot)
{
    return slot >= 0 && slot < SRP_MAX_LISTENERS && s_lst[slot].active && s_lst[slot].talker_seen;
}

void srp_get_stats(srp_stats_t *out) { *out = s_st; }
