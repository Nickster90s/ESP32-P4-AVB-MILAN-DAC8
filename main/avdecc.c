// AVDECC entity for a Milan listener. See avdecc.h for the model and the
// binding scheme.
//
// Ported from the FPGA endpoint (firmware/avdecc.c), keeping the interop
// fixes it paid for -- each noted where it lands -- and correcting two of its
// wire bugs found while porting:
//   - GET_NAME is command 0x0011; the FPGA answered 0x0019 (GET_CONTROL).
//   - STREAM_INPUT's avb_interface_index / buffer_length live at 126 / 128;
//     the FPGA wrote them at 104 / 106, inside the backup-talker fields.
//
// Everything here runs on the AVB control task (core 1). No locking.

#include "avdecc.h"
#include "app_config.h"
#include "avb_util.h"
#include "eth_ts.h"
#include "gptp.h"
#include "srp.h"
#include "avtp_rx.h"
#include "jitterbuf.h"
#include "media_clock.h"
#include "rate.h"
#include "nvs.h"
#include "esp_log.h"
#include <string.h>
#include <stdio.h>

static const char *TAG = "avdecc";

// ---------------------------------------------------------------------------
// Wire constants
// ---------------------------------------------------------------------------

#define ADP_MSG_AVAILABLE       0
#define ADP_MSG_DEPARTING       1
#define ADP_MSG_DISCOVER        2
#define ADP_VALID_TIME          10          // x 2 s
#define ADP_PERIOD_MS           5000
#define ADPDU_LEN               68          // incl. 4 trailing reserved bytes (Hive needs them)
#define ADP_CDL                 56

#define ADP_CAP_AEM_SUPPORTED               0x00000008u
#define ADP_CAP_VENDOR_UNIQUE_SUPPORTED     0x00000080u
#define ADP_CAP_CLASS_A_SUPPORTED           0x00000100u
#define ADP_CAP_GPTP_SUPPORTED              0x00000400u
#define ADP_CAP_AEM_INTERFACE_INDEX_VALID   0x00008000u
#define ENTITY_CAPS (ADP_CAP_AEM_SUPPORTED | ADP_CAP_VENDOR_UNIQUE_SUPPORTED | \
                     ADP_CAP_CLASS_A_SUPPORTED | ADP_CAP_GPTP_SUPPORTED | \
                     ADP_CAP_AEM_INTERFACE_INDEX_VALID)
#define LISTENER_CAP_IMPLEMENTED            (1u << 0)
// MEDIA_CLOCK_SINK is what makes talkers deliver CRF to us at all
// (la_avdecc ListenerCapability::MediaClockSink).
#define LISTENER_CAP_MEDIA_CLOCK_SINK       (1u << 11)
#define LISTENER_CAP_AUDIO_SINK             (1u << 14)
#define LISTENER_CAPS (LISTENER_CAP_IMPLEMENTED | LISTENER_CAP_MEDIA_CLOCK_SINK | \
                       LISTENER_CAP_AUDIO_SINK)

#define ACMP_CONNECT_TX_CMD     0
#define ACMP_CONNECT_TX_RSP     1
#define ACMP_DISCONNECT_TX_CMD  2
#define ACMP_GET_TX_STATE_CMD   4
#define ACMP_CONNECT_RX_CMD     6
#define ACMP_CONNECT_RX_RSP     7
#define ACMP_DISCONNECT_RX_CMD  8
#define ACMP_DISCONNECT_RX_RSP  9
#define ACMP_GET_RX_STATE_CMD   10
#define ACMP_GET_RX_STATE_RSP   11
#define ACMP_GET_TX_CONNECTION_CMD 12

#define ACMP_ST_SUCCESS                 0
#define ACMP_ST_LISTENER_UNKNOWN_ID     1
#define ACMP_ST_TALKER_UNKNOWN_ID       2
#define ACMP_ST_TALKER_NO_STREAM_INDEX  4
#define ACMP_ST_NOT_SUPPORTED           31

#define ACMP_FLAG_FAST_CONNECT  (1u << 1)
#define ACMP_FLAG_SAVED_STATE   (1u << 2)

#define ACMPDU_LEN              56
#define ACMP_CDL                44
#define ACMP_OFF_STREAM_ID      4
#define ACMP_OFF_CONTROLLER_ID  12
#define ACMP_OFF_TALKER_ID      20
#define ACMP_OFF_LISTENER_ID    28
#define ACMP_OFF_TALKER_UID     36
#define ACMP_OFF_LISTENER_UID   38
#define ACMP_OFF_DEST_MAC       40
#define ACMP_OFF_CONN_COUNT     46
#define ACMP_OFF_SEQ            48
#define ACMP_OFF_FLAGS          50
#define ACMP_OFF_VLAN           52

// Milan probing timers (Milan 5.5.3)
#define PROBE_RESP_MS           200         // ACMP CONNECT_TX timeout
#define PROBE_RETRY_MS          4000        // TMR_RETRY
#define PROBE_PASSIVE_MS        10000       // no ADP from the talker: try anyway

#define AECP_AEM_CMD            0
#define AECP_AEM_RSP            1
#define AECP_VU_CMD             6
#define AECP_VU_RSP             7

#define AECP_ST_SUCCESS             0
#define AECP_ST_NOT_IMPLEMENTED     1
#define AECP_ST_NO_SUCH_DESCRIPTOR  2
#define AECP_ST_BAD_ARGUMENTS       7

#define AEM_ACQUIRE_ENTITY          0x0000
#define AEM_LOCK_ENTITY             0x0001
#define AEM_ENTITY_AVAILABLE        0x0002
#define AEM_CONTROLLER_AVAILABLE    0x0003
#define AEM_READ_DESCRIPTOR         0x0004
#define AEM_SET_CONFIGURATION       0x0006
#define AEM_GET_CONFIGURATION       0x0007
#define AEM_SET_STREAM_FORMAT       0x0008
#define AEM_GET_STREAM_FORMAT       0x0009
#define AEM_GET_STREAM_INFO         0x000F
#define AEM_SET_NAME                0x0010
#define AEM_GET_NAME                0x0011
#define AEM_SET_SAMPLING_RATE       0x0014
#define AEM_GET_SAMPLING_RATE       0x0015
#define AEM_SET_CLOCK_SOURCE        0x0016
#define AEM_GET_CLOCK_SOURCE        0x0017
#define AEM_START_STREAMING         0x0022
#define AEM_STOP_STREAMING          0x0023
#define AEM_REGISTER_UNSOL          0x0024
#define AEM_DEREGISTER_UNSOL        0x0025
#define AEM_GET_AVB_INFO            0x0027
#define AEM_GET_AS_PATH             0x0028
#define AEM_GET_COUNTERS            0x0029
#define AEM_GET_AUDIO_MAP           0x002B
#define AEM_GET_MAX_TRANSIT_TIME    0x004D

#define DESC_ENTITY             0x0000
#define DESC_CONFIGURATION      0x0001
#define DESC_AUDIO_UNIT         0x0002
#define DESC_STREAM_INPUT       0x0005
#define DESC_AVB_INTERFACE      0x0009
#define DESC_CLOCK_SOURCE       0x000A
#define DESC_LOCALE             0x000C
#define DESC_STRINGS            0x000D
#define DESC_STREAM_PORT_INPUT  0x000E
#define DESC_CLOCK_DOMAIN       0x0024

#define N_CLOCK_SOURCES         3

// Milan vendor unique: Avnu OUI-36 00:1B:C5:0A:C + protocol 0x100.
static const uint8_t MVU_PROTOCOL_ID[6] = { 0x00, 0x1B, 0xC5, 0x0A, 0xC1, 0x00 };
#define MVU_GET_MILAN_INFO          0x0000
#define MVU_GET_STREAM_INPUT_INFO_EX 0x0007

// STREAM_INFO flags (la_avdecc StreamInfoFlags)
#define SI_STREAM_FORMAT_VALID      0x80000000u
#define SI_STREAM_ID_VALID          0x40000000u
#define SI_MSRP_ACC_LAT_VALID       0x20000000u
#define SI_STREAM_DEST_MAC_VALID    0x10000000u
#define SI_MSRP_FAILURE_VALID       0x08000000u
#define SI_CONNECTED                0x04000000u
#define SI_STREAM_VLAN_ID_VALID     0x02000000u
#define SI_SAVED_STATE              0x00000004u
#define SI_FAST_CONNECT             0x00000002u

#define STREAM_FLAG_CLOCK_SYNC_SOURCE 0x0001
#define STREAM_FLAG_CLASS_A           0x0002

static const uint8_t ENTITY_MODEL_ID[8] = AP_ENTITY_MODEL_ID;

// CRF audio-sample 48 kHz, byte-exact from the FPGA's working model
// (session_mgr.aemt stream_input[0]).
static const uint8_t FMT_CRF_48K[8] = { 0x04, 0x10, 0x60, 0x01, 0x00, 0x00, 0xBB, 0x80 };

// AAF PCM 48 kHz INT_32BIT, 6 samples/frame (class A), `ch` channels, bit
// depth `depth`: ch occupies the top 10 bits of octets 4-5.
static void fmt_aaf(uint8_t f[8], uint16_t ch, uint8_t depth)
{
    f[0] = 0x02; f[1] = 0x05; f[2] = 0x02; f[3] = depth;
    f[4] = (uint8_t)(ch >> 2);
    f[5] = (uint8_t)((ch & 0x3) << 6);
    f[6] = 0x60;                                // samples per frame = 6
    f[7] = 0x00;
}

static const uint16_t AAF_CHANNELS[] = { 8, 6, 4, 2, 1 };
#define N_AAF_FORMATS   (2 * (int)(sizeof(AAF_CHANNELS) / sizeof(AAF_CHANNELS[0])))

static void aaf_format_n(int n, uint8_t f[8])
{
    fmt_aaf(f, AAF_CHANNELS[n / 2], (n & 1) ? 24 : 32);
}

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

typedef struct {
    avdecc_input_info_t pub;
    uint8_t  format[8];
    uint8_t  controller_id[8];
    uint16_t probe_seq;
    bool     probe_pending;
    uint32_t probe_sent_ms;
    uint32_t next_probe_ms;
    uint32_t talker_seen_ms;
    uint32_t talker_valid_ms;
    uint32_t talker_avail_index;
    bool     last_active;
} input_t;

#define MAX_UNSOL 8
typedef struct {
    bool     active;
    uint8_t  controller_id[8];
    uint8_t  mac[6];
    uint16_t seq;
} unsol_t;

static uint8_t  s_mac[6];
static uint8_t  s_entity_id[8];
static char     s_name[64];
static char     s_group[64];
static uint32_t s_available_index;
static uint32_t s_last_adp_ms;
static uint16_t s_clock_source = AVDECC_CLK_AAF;
static bool     s_clock_locked;
static bool     s_clock_baselined;
static uint32_t s_clock_locked_n, s_clock_unlocked_n;
static uint32_t s_link_ups, s_link_downs, s_last_link_changes;
static bool     s_last_link;
static uint8_t  s_last_gm[8];
static bool     s_last_gm_valid, s_last_as_capable;
static uint16_t s_acmp_seq;
static input_t  s_in[AVDECC_N_INPUTS];
static unsol_t  s_unsol[MAX_UNSOL];
static avdecc_stats_t s_st;
static avdecc_stream_cb_t s_on_bind, s_on_unbind;

static uint8_t  s_tx[600];

// Requests from other tasks (the console), applied on the AVB task so that
// nothing else ever touches s_tx or the state above.
static char          s_req_name[64];
static volatile bool s_req_name_pending;
static volatile bool s_req_unbind_all;

// ---------------------------------------------------------------------------
// Persistence
// ---------------------------------------------------------------------------

typedef struct {
    uint8_t  talker_id[8];
    uint16_t talker_uid;
} saved_binding_t;

static void nvs_save_binding(int i)
{
    nvs_handle_t h;
    if (nvs_open("avdecc", NVS_READWRITE, &h) != ESP_OK) return;
    char key[4] = { 'b', (char)('0' + i), 0 };
    if (s_in[i].pub.bound) {
        saved_binding_t b;
        memcpy(b.talker_id, s_in[i].pub.talker_id, 8);
        b.talker_uid = s_in[i].pub.talker_uid;
        nvs_set_blob(h, key, &b, sizeof(b));
    } else {
        nvs_erase_key(h, key);
    }
    nvs_commit(h);
    nvs_close(h);
}

static void nvs_save_str(const char *key, const char *v)
{
    nvs_handle_t h;
    if (nvs_open("avdecc", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_str(h, key, v);
    nvs_commit(h);
    nvs_close(h);
}

static void nvs_load(void)
{
    nvs_handle_t h;
    if (nvs_open("avdecc", NVS_READONLY, &h) != ESP_OK) return;
    size_t n = sizeof(s_name);
    nvs_get_str(h, "name", s_name, &n);
    n = sizeof(s_group);
    nvs_get_str(h, "group", s_group, &n);
    for (int i = 0; i < AVDECC_N_INPUTS; i++) {
        char key[4] = { 'b', (char)('0' + i), 0 };
        saved_binding_t b;
        size_t len = sizeof(b);
        if (nvs_get_blob(h, key, &b, &len) == ESP_OK && len == sizeof(b) &&
            !id_is_zero(b.talker_id, 8)) {
            s_in[i].pub.bound = true;
            memcpy(s_in[i].pub.talker_id, b.talker_id, 8);
            s_in[i].pub.talker_uid = b.talker_uid;
            s_in[i].pub.probing = PROBING_PASSIVE;
            s_in[i].next_probe_ms = avb_ms() + 2000;     // let the link and gPTP settle
            ESP_LOGI(TAG, "input %d: saved binding to %02x%02x%02x%02x%02x%02x%02x%02x[%u]",
                     i, b.talker_id[0], b.talker_id[1], b.talker_id[2], b.talker_id[3],
                     b.talker_id[4], b.talker_id[5], b.talker_id[6], b.talker_id[7],
                     (unsigned)b.talker_uid);
        }
    }
    nvs_close(h);
}

// ---------------------------------------------------------------------------
// TX helpers
// ---------------------------------------------------------------------------

static void send_frame(uint32_t len)
{
    if (len < 60) { memset(s_tx + len, 0, 60 - len); len = 60; }
    eth_ts_send_raw(s_tx, len, NULL);
}

static uint8_t *eth_hdr(const uint8_t *dst)
{
    memcpy(s_tx, dst, 6);
    memcpy(s_tx + 6, s_mac, 6);
    wr16(s_tx + 12, ETHERTYPE_AVTP);
    return s_tx + 14;
}

static void write_name64(uint8_t *p, const char *s)
{
    memset(p, 0, 64);
    for (int i = 0; i < 64 && s[i]; i++) p[i] = (uint8_t)s[i];
}

// ---------------------------------------------------------------------------
// ADP
// ---------------------------------------------------------------------------

static void adp_send(uint8_t msg, const uint8_t *target)
{
    uint8_t *p = eth_hdr(MAC_AVDECC);
    memset(p, 0, ADPDU_LEN);
    p[0] = AVTP_SUBTYPE_ADP;
    p[1] = msg & 0x0F;
    if (msg == ADP_MSG_DISCOVER) {
        wr16(p + 2, ADP_CDL);
        if (target) memcpy(p + 4, target, 8);
    } else {
        wr16(p + 2, (uint16_t)((ADP_VALID_TIME << 11) | ADP_CDL));
        memcpy(p + 4, s_entity_id, 8);
        memcpy(p + 12, ENTITY_MODEL_ID, 8);
        wr32(p + 20, ENTITY_CAPS);
        wr16(p + 24, 0);                          // talker_stream_sources
        wr16(p + 26, 0);                          // talker_capabilities
        wr16(p + 28, AVDECC_N_INPUTS);
        wr16(p + 30, LISTENER_CAPS);
        wr32(p + 36, s_available_index);
        if (g_gptp.gm_valid) memcpy(p + 40, g_gptp.gm_id, 8);
        p[48] = 0;                                // gptp_domain_number
        // identify_control_index 0xFFFF: no CONTROL descriptors; any other
        // value dangles and Hive flags it.
        wr16(p + 52, 0xFFFF);
        wr16(p + 54, 0);                          // interface_index
    }
    send_frame(14 + ADPDU_LEN);
    if (msg == ADP_MSG_AVAILABLE) s_available_index++;
    s_st.adp_tx++;
}

static void adp_rx(const uint8_t *p, uint32_t n)
{
    if (n < ADPDU_LEN - 4) return;
    s_st.adp_rx++;
    uint8_t msg = p[1] & 0x0F;
    const uint8_t *eid = p + 4;

    if (msg == ADP_MSG_DISCOVER) {
        if (id_is_zero(eid, 8) || memcmp(eid, s_entity_id, 8) == 0) {
            adp_send(ADP_MSG_AVAILABLE, NULL);
            s_last_adp_ms = avb_ms();
        }
        return;
    }

    // Presence of the talkers we are bound to.
    for (int i = 0; i < AVDECC_N_INPUTS; i++) {
        input_t *in = &s_in[i];
        if (!in->pub.bound || memcmp(in->pub.talker_id, eid, 8) != 0) continue;
        if (msg == ADP_MSG_AVAILABLE) {
            uint32_t idx = rd32(p + 36);
            uint32_t valid = (p[2] >> 3) * 2000u;
            bool rebooted = in->pub.talker_present && idx < in->talker_avail_index;
            if (!in->pub.talker_present || rebooted) {
                ESP_LOGI(TAG, "input %d: talker %s", i, rebooted ? "restarted" : "present");
                if (rebooted && in->pub.connected) {
                    // Its stream ID may have changed; probe again.
                    in->pub.connected = false;
                    if (s_on_unbind) s_on_unbind(i, in->pub.stream_id, in->pub.dest_mac);
                }
                in->pub.talker_present = true;
                if (!in->pub.connected) {
                    in->pub.probing = PROBING_ACTIVE;
                    in->next_probe_ms = avb_ms();
                }
            }
            in->talker_avail_index = idx;
            in->talker_seen_ms = avb_ms();
            in->talker_valid_ms = valid ? valid : 20000;
        } else if (msg == ADP_MSG_DEPARTING) {
            in->pub.talker_present = false;
            if (in->pub.connected) {
                ESP_LOGI(TAG, "input %d: talker departed", i);
                in->pub.connected = false;
                if (s_on_unbind) s_on_unbind(i, in->pub.stream_id, in->pub.dest_mac);
            }
            in->pub.probing = PROBING_PASSIVE;
        }
    }
}

// ---------------------------------------------------------------------------
// Unsolicited notifications (1722.1 7.4.37, Milan 5.4.2.21)
// ---------------------------------------------------------------------------

typedef uint32_t (*payload_fn)(uint16_t dt, uint16_t di, uint8_t *out, uint8_t *status);

static void push_unsol(uint16_t cmd, uint16_t dt, uint16_t di, payload_fn fn)
{
    for (int i = 0; i < MAX_UNSOL; i++) {
        unsol_t *u = &s_unsol[i];
        if (!u->active) continue;
        uint8_t *p = eth_hdr(u->mac);
        p[0] = AVTP_SUBTYPE_AECP;
        p[1] = AECP_AEM_RSP;
        memcpy(p + 4, s_entity_id, 8);
        memcpy(p + 12, u->controller_id, 8);
        // Per-controller contiguous sequence: one shared counter makes Hive
        // log "unsolicited notification lost" (FPGA lesson).
        wr16(p + 20, u->seq++);
        wr16(p + 22, (uint16_t)(0x8000 | cmd));
        uint8_t st = AECP_ST_SUCCESS;
        uint32_t n = fn(dt, di, p + 24, &st);
        wr16(p + 2, (uint16_t)((st << 11) | (12 + n)));
        send_frame(14 + 24 + n);
        s_st.unsol_tx++;
    }
}

// ---------------------------------------------------------------------------
// Payload builders shared by solicited and unsolicited responses. Each
// writes the AEM payload (from the byte after command_type) and returns its
// length.
// ---------------------------------------------------------------------------

static uint32_t pl_stream_format(uint16_t dt, uint16_t di, uint8_t *o, uint8_t *st)
{
    wr16(o, dt); wr16(o + 2, di);
    if (dt == DESC_STREAM_INPUT && di < AVDECC_N_INPUTS) memcpy(o + 4, s_in[di].format, 8);
    else { memset(o + 4, 0, 8); *st = AECP_ST_NO_SUCH_DESCRIPTOR; }
    return 12;
}

// Milan 1.2 GET_STREAM_INFO: the 48-byte 1722.1 layout plus 8 bytes of
// extension (flags_ex, probing_status|acmp_status). Without the extension
// Hive reports "Milan mandatory extended GET_STREAM_INFO not found".
static uint32_t pl_stream_info(uint16_t dt, uint16_t di, uint8_t *o, uint8_t *st)
{
    memset(o, 0, 56);
    wr16(o, dt); wr16(o + 2, di);
    if (dt != DESC_STREAM_INPUT || di >= AVDECC_N_INPUTS) {
        *st = AECP_ST_NO_SUCH_DESCRIPTOR;
        return 56;
    }
    const input_t *in = &s_in[di];
    uint32_t flags = SI_STREAM_FORMAT_VALID;
    uint32_t latency = 0;
    uint16_t vlan = 0;
    memcpy(o + 8, in->format, 8);
    if (in->pub.bound) flags |= SI_SAVED_STATE;
    if (in->pub.connected) {
        flags |= SI_STREAM_ID_VALID | SI_STREAM_DEST_MAC_VALID | SI_CONNECTED |
                 SI_FAST_CONNECT;
        memcpy(o + 16, in->pub.stream_id, 8);
        memcpy(o + 28, in->pub.dest_mac, 6);
        vlan = in->pub.vlan_id ? in->pub.vlan_id : 2;
        flags |= SI_STREAM_VLAN_ID_VALID;
        srp_talker_t t;
        if (srp_find_talker(in->pub.stream_id, &t)) {
            latency = t.accumulated_latency_ns;
            flags |= SI_MSRP_ACC_LAT_VALID;
            if (t.failed) {
                flags |= SI_MSRP_FAILURE_VALID;
                o[34] = t.failure_code;
                memcpy(o + 36, t.failure_bridge, 8);
            }
        }
    }
    wr32(o + 4, flags);
    wr32(o + 24, latency);
    wr16(o + 44, vlan);
    o[52] = (uint8_t)(((in->pub.bound ? in->pub.probing : PROBING_DISABLED) & 0x07) << 5 |
                      (in->pub.acmp_status & 0x1F));
    return 56;
}

static uint32_t pl_name(uint16_t dt, uint16_t di, uint8_t *o, uint8_t *st)
{
    // Called with the name_index in the high half of `di` for solicited use;
    // unsolicited pushes only ever send the entity name.
    uint16_t ni = di >> 8; di &= 0xFF;
    const char *name = NULL;
    switch (dt) {
    case DESC_ENTITY:        if (di == 0) name = ni == 0 ? s_name : ni == 1 ? s_group : NULL; break;
    case DESC_CONFIGURATION: if (di == 0 && ni == 0) name = "Default"; break;
    case DESC_AUDIO_UNIT:    if (di == 0 && ni == 0) name = "Audio Unit"; break;
    case DESC_STREAM_INPUT:  if (di < AVDECC_N_INPUTS && ni == 0)
                                 name = di == AVDECC_INPUT_AAF ? "Audio Input" : "Media Clock Input";
                             break;
    case DESC_AVB_INTERFACE: if (di == 0 && ni == 0) name = "Ethernet"; break;
    case DESC_CLOCK_SOURCE:  if (di < N_CLOCK_SOURCES && ni == 0)
                                 name = di == 0 ? "Internal" : di == 1 ? "Audio Input" : "Media Clock Input";
                             break;
    case DESC_CLOCK_DOMAIN:  if (di == 0 && ni == 0) name = "Clock Domain"; break;
    default: break;
    }
    wr16(o, dt); wr16(o + 2, di); wr16(o + 4, ni); wr16(o + 6, 0);
    if (!name) { *st = AECP_ST_NO_SUCH_DESCRIPTOR; name = ""; }
    write_name64(o + 8, name);
    return 72;
}

static uint32_t pl_sampling_rate(uint16_t dt, uint16_t di, uint8_t *o, uint8_t *st)
{
    wr16(o, dt); wr16(o + 2, di);
    if (dt != DESC_AUDIO_UNIT || di != 0) *st = AECP_ST_NO_SUCH_DESCRIPTOR;
    wr32(o + 4, rate_hz());
    return 8;
}

static uint32_t pl_clock_source(uint16_t dt, uint16_t di, uint8_t *o, uint8_t *st)
{
    wr16(o, dt); wr16(o + 2, di);
    if (dt != DESC_CLOCK_DOMAIN || di != 0) *st = AECP_ST_NO_SUCH_DESCRIPTOR;
    wr16(o + 4, s_clock_source);
    wr16(o + 6, 0);
    return 8;
}

static uint32_t pl_avb_info(uint16_t dt, uint16_t di, uint8_t *o, uint8_t *st)
{
    memset(o, 0, 24);
    wr16(o, dt); wr16(o + 2, di);
    if (dt != DESC_AVB_INTERFACE || di != 0) *st = AECP_ST_NO_SUCH_DESCRIPTOR;
    if (g_gptp.gm_valid) memcpy(o + 4, g_gptp.gm_id, 8);
    int64_t pd = g_gptp.mean_path_delay_ns;
    wr32(o + 12, pd < 0 ? 0 : (uint32_t)pd);
    o[16] = 0;                                   // gptp_domain_number
    o[17] = (g_gptp.as_capable ? 0x01 : 0) | 0x02 | 0x04;   // AS_CAPABLE, GPTP_ENABLED, SRP_ENABLED
    // One msrp_mapping, matching what we declare on MSRP: a mismatch is
    // failure 0x13, SR class priority mismatch.
    srp_stats_t ss;
    srp_get_stats(&ss);
    wr16(o + 18, 1);
    o[20] = ss.domain_received ? ss.sr_class : 6;
    o[21] = ss.domain_received ? ss.sr_prio  : 3;
    wr16(o + 22, ss.domain_received ? ss.sr_vid : 2);
    return 24;
}

static void input_counters(int di, uint32_t c[32])
{
    avtp_rx_stats_t a;
    avtp_rx_get_stats(&a);
    jb_stats_t jb;
    jb_get_stats(&jb);
    const input_t *in = &s_in[di];
    c[0] = in->pub.media_locked;
    c[1] = in->pub.media_unlocked;
    c[2] = in->pub.interrupted;
    if (di == AVDECC_INPUT_AAF) {
        c[3]  = a.aaf_seq_errors;
        c[4]  = a.aaf_resyncs;
        c[5]  = a.aaf_tu;
        c[6]  = a.aaf_packets - a.aaf_tv_clear;
        c[7]  = a.aaf_tv_clear;
        c[8]  = a.aaf_bad_format;
        c[9]  = jb.pkt_late;
        c[10] = jb.pkt_future;
        c[11] = a.aaf_packets;
    } else {
        c[3]  = a.crf_seq_errors;
        c[11] = a.crf_packets;
    }
}

static uint32_t pl_counters(uint16_t dt, uint16_t di, uint8_t *o, uint8_t *st)
{
    uint32_t valid = 0, c[32] = {0};
    switch (dt) {
    case DESC_AVB_INTERFACE:
        if (di == 0) {
            valid = 0x00000023;                  // LINK_UP, LINK_DOWN, GPTP_GM_CHANGED
            c[0] = s_link_ups;
            c[1] = s_link_downs;
            c[5] = g_gptp.gm_changes;
        }
        break;
    case DESC_CLOCK_DOMAIN:
        if (di == 0) { valid = 0x3; c[0] = s_clock_locked_n; c[1] = s_clock_unlocked_n; }
        break;
    case DESC_STREAM_INPUT:
        if (di < AVDECC_N_INPUTS) { valid = 0x00000FFF; input_counters(di, c); }
        break;
    default:
        break;
    }
    if (!valid) *st = AECP_ST_NO_SUCH_DESCRIPTOR;
    wr16(o, dt); wr16(o + 2, di);
    wr32(o + 4, valid);
    for (int i = 0; i < 32; i++) wr32(o + 8 + 4 * i, c[i]);
    return 136;
}

// ---------------------------------------------------------------------------
// Descriptors
// ---------------------------------------------------------------------------

static uint32_t d_entity(uint8_t *d)
{
    memset(d, 0, 312);
    wr16(d, DESC_ENTITY);
    memcpy(d + 4, s_entity_id, 8);
    memcpy(d + 12, ENTITY_MODEL_ID, 8);
    wr32(d + 20, ENTITY_CAPS);
    wr16(d + 28, AVDECC_N_INPUTS);
    wr16(d + 30, LISTENER_CAPS);
    wr32(d + 36, s_available_index);
    write_name64(d + 48, s_name);
    wr16(d + 112, 0x0000);                       // vendor_name_string  -> STRINGS[0]
    wr16(d + 114, 0x0001);                       // model_name_string   -> STRINGS[1]
    write_name64(d + 116, AP_FIRMWARE_VERSION);
    write_name64(d + 180, s_group);
    char sn[16];
    snprintf(sn, sizeof(sn), "P4-%02X%02X%02X", s_mac[3], s_mac[4], s_mac[5]);
    write_name64(d + 244, sn);
    wr16(d + 308, 1);                            // configurations_count
    wr16(d + 310, 0);                            // current_configuration
    return 312;
}

static uint32_t d_configuration(uint8_t *d)
{
    // descriptor_counts lists TOP-LEVEL descriptors only; STREAM_PORT and
    // STRINGS are children and must not appear (Hive rejects the model).
    static const uint16_t counts[][2] = {
        { DESC_AUDIO_UNIT, 1 }, { DESC_STREAM_INPUT, AVDECC_N_INPUTS },
        { DESC_AVB_INTERFACE, 1 }, { DESC_CLOCK_SOURCE, N_CLOCK_SOURCES },
        { DESC_LOCALE, 1 }, { DESC_CLOCK_DOMAIN, 1 },
    };
    const int n = sizeof(counts) / sizeof(counts[0]);
    memset(d, 0, 74 + 4 * n);
    wr16(d, DESC_CONFIGURATION);
    write_name64(d + 4, "Default");
    wr16(d + 68, 0xFFFF);
    wr16(d + 70, n);
    wr16(d + 72, 74);
    for (int i = 0; i < n; i++) { wr16(d + 74 + 4 * i, counts[i][0]); wr16(d + 76 + 4 * i, counts[i][1]); }
    return 74 + 4 * n;
}

static uint32_t d_audio_unit(uint8_t *d)
{
    memset(d, 0, 148);
    wr16(d, DESC_AUDIO_UNIT);
    write_name64(d + 4, "Audio Unit");
    wr16(d + 68, 0xFFFF);
    wr16(d + 70, 0);                             // clock_domain_index
    wr16(d + 72, 1);                             // number_of_stream_input_ports
    wr16(d + 74, 0);                             // base_stream_input_port
    wr32(d + 136, rate_hz());                    // current_sampling_rate
    wr16(d + 140, 144);                          // sampling_rates_offset
    wr16(d + 142, 1);
    wr32(d + 144, 48000);
    return 148;
}

static uint32_t d_stream_input(uint8_t *d, uint16_t idx)
{
    int nf = idx == AVDECC_INPUT_AAF ? N_AAF_FORMATS : 1;
    uint32_t len = 132 + 8 * nf;
    memset(d, 0, len);
    wr16(d, DESC_STREAM_INPUT);
    wr16(d + 2, idx);
    write_name64(d + 4, idx == AVDECC_INPUT_AAF ? "Audio Input" : "Media Clock Input");
    wr16(d + 68, 0xFFFF);
    wr16(d + 70, 0);                             // clock_domain_index
    // Both inputs can be the domain's clock source.
    wr16(d + 72, STREAM_FLAG_CLOCK_SYNC_SOURCE | STREAM_FLAG_CLASS_A);
    memcpy(d + 74, s_in[idx].format, 8);
    wr16(d + 82, 132);                           // formats_offset
    wr16(d + 84, (uint16_t)nf);
    // 86..125: backup talker fields, zero.
    wr16(d + 126, 0);                            // avb_interface_index
    // buffer_length, ns: how far ahead of presentation a sample may arrive
    // and still be kept -- the ring's future guard.
    wr32(d + 128, (uint32_t)((uint64_t)AP_FUTURE_GUARD_FRAMES * 1000000000ULL / 48000));
    for (int i = 0; i < nf; i++) {
        if (idx == AVDECC_INPUT_AAF) aaf_format_n(i, d + 132 + 8 * i);
        else memcpy(d + 132, FMT_CRF_48K, 8);
    }
    return len;
}

static uint32_t d_avb_interface(uint8_t *d)
{
    memset(d, 0, 98);
    wr16(d, DESC_AVB_INTERFACE);
    write_name64(d + 4, "Ethernet");
    wr16(d + 68, 0xFFFF);
    memcpy(d + 70, s_mac, 6);
    wr16(d + 76, 0x0002 | 0x0004);               // GPTP_SUPPORTED | SRP_SUPPORTED
    memcpy(d + 78, g_gptp.clock_id, 8);
    // OUR grandmaster capability (1722.1 7.2.8): slave-only, so 255s. The
    // grandmaster's identity is in GET_AVB_INFO.
    d[86] = 255;                                 // priority1
    d[87] = 255;                                 // clock_class
    wr16(d + 88, 0xFFFF);                        // offset_scaled_log_variance
    d[90] = 0xFE;                                // clock_accuracy unknown
    d[91] = 255;                                 // priority2
    d[92] = 0;                                   // domain_number
    d[93] = (uint8_t)g_gptp.log_sync_interval;
    d[94] = 0;                                   // log_announce_interval
    d[95] = 0;                                   // log_pdelay_interval
    wr16(d + 96, 1);                             // port_number
    return 98;
}

static uint32_t d_clock_source(uint8_t *d, uint16_t idx)
{
    memset(d, 0, 86);
    wr16(d, DESC_CLOCK_SOURCE);
    wr16(d + 2, idx);
    static const char *const names[N_CLOCK_SOURCES] = { "Internal", "Audio Input", "Media Clock Input" };
    write_name64(d + 4, names[idx]);
    wr16(d + 68, 0xFFFF);
    wr16(d + 70, 0);                             // flags
    memcpy(d + 74, s_entity_id, 8);              // identifier
    if (idx == AVDECC_CLK_INTERNAL) {
        wr16(d + 72, 0x0000);                    // INTERNAL
        wr16(d + 82, DESC_AUDIO_UNIT);
        wr16(d + 84, 0);
    } else {
        wr16(d + 72, 0x0002);                    // INPUT_STREAM
        wr16(d + 82, DESC_STREAM_INPUT);
        wr16(d + 84, idx == AVDECC_CLK_AAF ? AVDECC_INPUT_AAF : AVDECC_INPUT_CRF);
    }
    return 86;
}

static uint32_t d_clock_domain(uint8_t *d)
{
    uint32_t len = 76 + 2 * N_CLOCK_SOURCES;
    memset(d, 0, len);
    wr16(d, DESC_CLOCK_DOMAIN);
    write_name64(d + 4, "Clock Domain");
    wr16(d + 68, 0xFFFF);
    // Clamped: an out-of-range source makes Hive treat the whole entity as
    // malformed ("Reference for Domain 0: AEM Error").
    wr16(d + 70, s_clock_source < N_CLOCK_SOURCES ? s_clock_source : 0);
    wr16(d + 72, 76);
    wr16(d + 74, N_CLOCK_SOURCES);
    for (int i = 0; i < N_CLOCK_SOURCES; i++) wr16(d + 76 + 2 * i, (uint16_t)i);
    return len;
}

static uint32_t d_locale(uint8_t *d)
{
    memset(d, 0, 72);
    wr16(d, DESC_LOCALE);
    memcpy(d + 4, "en-US", 5);
    wr16(d + 68, 1);                             // number_of_strings
    wr16(d + 70, 0);                             // base_strings
    return 72;
}

static uint32_t d_strings(uint8_t *d)
{
    static const char *const strs[7] = {
        AP_VENDOR_NAME, AP_MODEL_NAME, "Audio Unit", "Audio Input",
        "Media Clock Input", "Clock Domain", "",
    };
    memset(d, 0, 452);
    wr16(d, DESC_STRINGS);
    for (int i = 0; i < 7; i++) write_name64(d + 4 + 64 * i, strs[i]);
    return 452;
}

static uint32_t d_stream_port_input(uint8_t *d)
{
    memset(d, 0, 20);
    wr16(d, DESC_STREAM_PORT_INPUT);
    wr16(d + 4, 0);                              // clock_domain_index
    wr16(d + 6, 0x0001);                         // CLOCK_SYNC_SOURCE
    return 20;
}

static uint32_t read_descriptor(uint16_t type, uint16_t idx, uint8_t *d)
{
    switch (type) {
    case DESC_ENTITY:            return idx == 0 ? d_entity(d) : 0;
    case DESC_CONFIGURATION:     return idx == 0 ? d_configuration(d) : 0;
    case DESC_AUDIO_UNIT:        return idx == 0 ? d_audio_unit(d) : 0;
    case DESC_STREAM_INPUT:      return idx < AVDECC_N_INPUTS ? d_stream_input(d, idx) : 0;
    case DESC_AVB_INTERFACE:     return idx == 0 ? d_avb_interface(d) : 0;
    case DESC_CLOCK_SOURCE:      return idx < N_CLOCK_SOURCES ? d_clock_source(d, idx) : 0;
    case DESC_CLOCK_DOMAIN:      return idx == 0 ? d_clock_domain(d) : 0;
    case DESC_LOCALE:            return idx == 0 ? d_locale(d) : 0;
    case DESC_STRINGS:           return idx == 0 ? d_strings(d) : 0;
    case DESC_STREAM_PORT_INPUT: return idx == 0 ? d_stream_port_input(d) : 0;
    default:                     return 0;
    }
}

// ---------------------------------------------------------------------------
// AECP
// ---------------------------------------------------------------------------

// Start a unicast response to the sender: header copied, msg_type flipped.
static uint8_t *aecp_begin(const uint8_t *frame, const uint8_t *pdu, uint8_t msg)
{
    uint8_t *p = eth_hdr(frame + 6);
    memcpy(p, pdu, 24);
    p[0] = AVTP_SUBTYPE_AECP;
    p[1] = msg;
    return p;
}

static void aecp_finish(uint8_t *p, uint8_t status, uint32_t payload_len)
{
    wr16(p + 2, (uint16_t)((status << 11) | ((12 + payload_len) & 0x7FF)));
    send_frame(14 + 24 + payload_len);
    s_st.aecp_tx++;
}

// Answer with a GET-style payload builder.
static void aecp_answer(const uint8_t *frame, const uint8_t *pdu, payload_fn fn,
                        uint16_t dt, uint16_t di)
{
    uint8_t *p = aecp_begin(frame, pdu, AECP_AEM_RSP);
    uint8_t st = AECP_ST_SUCCESS;
    uint32_t n = fn(dt, di, p + 24, &st);
    aecp_finish(p, st, n);
}

// Echo the command payload back with a status.
static void aecp_echo(const uint8_t *frame, const uint8_t *pdu, uint32_t pdu_len,
                      uint8_t msg, uint8_t status)
{
    uint32_t cdl = rd16(pdu + 2) & 0x7FF;
    uint32_t payload = cdl > 12 ? cdl - 12 : 0;
    if (24 + payload > pdu_len) payload = pdu_len > 24 ? pdu_len - 24 : 0;
    if (payload > sizeof(s_tx) - 14 - 24) payload = sizeof(s_tx) - 14 - 24;
    uint8_t *p = aecp_begin(frame, pdu, msg);
    memcpy(p + 24, pdu + 24, payload);
    aecp_finish(p, status, payload);
}

static void mvu_handle(const uint8_t *frame, const uint8_t *pdu, uint32_t n)
{
    if (n < 30 || memcmp(pdu + 22, MVU_PROTOCOL_ID, 6) != 0) return;
    s_st.aecp_rx++;
    uint16_t cmd = rd16(pdu + 28) & 0x7FFF;
    uint8_t *p = aecp_begin(frame, pdu, AECP_VU_RSP);
    memcpy(p + 22, pdu + 22, 8);                 // protocol_id + command_type
    wr16(p + 28, cmd);

    if (cmd == MVU_GET_MILAN_INFO) {
        // Hive treats the entity as Milan only after this answers.
        wr16(p + 30, 0);
        wr32(p + 32, 1);                         // protocol_version
        wr32(p + 36, 0);                         // features_flags
        wr32(p + 40, 0x01020000);                // Milan 1.2
        wr16(p + 2, (uint16_t)((AECP_ST_SUCCESS << 11) | 32));
        send_frame(14 + 44);
    } else if (cmd == MVU_GET_STREAM_INPUT_INFO_EX && n >= 34) {
        uint16_t dt = rd16(pdu + 30), di = rd16(pdu + 32);
        memset(p + 30, 0, 18);
        wr16(p + 32, dt); wr16(p + 34, di);
        uint8_t st = AECP_ST_SUCCESS;
        if (dt == DESC_STREAM_INPUT && di < AVDECC_N_INPUTS) {
            const input_t *in = &s_in[di];
            if (in->pub.bound) {
                memcpy(p + 36, in->pub.talker_id, 8);
                wr16(p + 44, in->pub.talker_uid);
            }
            p[46] = (uint8_t)(((in->pub.bound ? in->pub.probing : 0) & 7) << 5 |
                              (in->pub.acmp_status & 0x1F));
        } else {
            st = AECP_ST_NO_SUCH_DESCRIPTOR;
        }
        wr16(p + 2, (uint16_t)((st << 11) | 36));
        send_frame(14 + 48);
    } else {
        aecp_echo(frame, pdu, n, AECP_VU_RSP, AECP_ST_NOT_IMPLEMENTED);
        return;
    }
    s_st.aecp_tx++;
}

static void set_clock_source(uint16_t src)
{
    if (src == s_clock_source) return;
    s_clock_source = src;
    s_clock_baselined = false;       // new source: adopt its state without a phantom count
    ESP_LOGI(TAG, "clock source -> %u", (unsigned)src);
}

static void aem_handle(const uint8_t *frame, const uint8_t *pdu, uint32_t n)
{
    if (memcmp(pdu + 4, s_entity_id, 8) != 0) return;
    s_st.aecp_rx++;
    uint16_t cmd = rd16(pdu + 22) & 0x7FFF;
    uint16_t dt = n >= 26 ? rd16(pdu + 24) : 0;
    uint16_t di = n >= 28 ? rd16(pdu + 26) : 0;

    switch (cmd) {
    case AEM_READ_DESCRIPTOR: {
        if (n < 32) return;
        uint16_t type = rd16(pdu + 28), idx = rd16(pdu + 30);
        uint8_t *p = aecp_begin(frame, pdu, AECP_AEM_RSP);
        wr16(p + 24, rd16(pdu + 24));            // configuration_index
        wr16(p + 26, 0);
        uint32_t len = read_descriptor(type, idx, p + 28);
        if (!len) {
            wr16(p + 28, type); wr16(p + 30, idx);
            aecp_finish(p, AECP_ST_NO_SUCH_DESCRIPTOR, 8);
        } else {
            aecp_finish(p, AECP_ST_SUCCESS, 4 + len);
        }
        break;
    }

    case AEM_ACQUIRE_ENTITY:
    case AEM_LOCK_ENTITY: {
        // The release bit differs: ACQUIRE's is bit 31, LOCK's (unlock) bit 0.
        // On release/unlock the owner field MUST be zero (Hive checks).
        if (n < 40) return;
        uint32_t flags = rd32(pdu + 24);
        bool release = cmd == AEM_ACQUIRE_ENTITY ? (flags & 0x80000000u) : (flags & 1u);
        uint8_t *p = aecp_begin(frame, pdu, AECP_AEM_RSP);
        memcpy(p + 24, pdu + 24, 16);
        if (release) memset(p + 28, 0, 8);
        else memcpy(p + 28, pdu + 12, 8);
        aecp_finish(p, AECP_ST_SUCCESS, 16);
        break;
    }

    case AEM_ENTITY_AVAILABLE:
    case AEM_CONTROLLER_AVAILABLE:
        aecp_echo(frame, pdu, n, AECP_AEM_RSP, AECP_ST_SUCCESS);
        break;

    case AEM_GET_CONFIGURATION: {
        uint8_t *p = aecp_begin(frame, pdu, AECP_AEM_RSP);
        wr16(p + 24, 0); wr16(p + 26, 0);
        aecp_finish(p, AECP_ST_SUCCESS, 4);
        break;
    }
    case AEM_SET_CONFIGURATION:
        aecp_echo(frame, pdu, n, AECP_AEM_RSP,
                  n >= 28 && rd16(pdu + 26) == 0 ? AECP_ST_SUCCESS : AECP_ST_BAD_ARGUMENTS);
        break;

    case AEM_GET_STREAM_FORMAT:
        aecp_answer(frame, pdu, pl_stream_format, dt, di);
        break;

    case AEM_SET_STREAM_FORMAT: {
        // PERMISSIVE on inputs (FPGA lesson): Milan talkers send
        // SET_STREAM_FORMAT before streaming and refuse to stream on a
        // strict mismatch. We accept any AAF on the audio input and any CRF
        // on the clock input; the data path adapts to the packets.
        if (n < 36) return;
        uint8_t st = AECP_ST_SUCCESS;
        const uint8_t *f = pdu + 28;
        if (dt != DESC_STREAM_INPUT || di >= AVDECC_N_INPUTS) st = AECP_ST_NO_SUCH_DESCRIPTOR;
        else if ((di == AVDECC_INPUT_AAF && f[0] != 0x02) ||
                 (di == AVDECC_INPUT_CRF && f[0] != 0x04)) st = AECP_ST_BAD_ARGUMENTS;
        else if (memcmp(s_in[di].format, f, 8) != 0) {
            memcpy(s_in[di].format, f, 8);
            ESP_LOGI(TAG, "input %u format -> %02x%02x%02x%02x%02x%02x%02x%02x", di,
                     f[0], f[1], f[2], f[3], f[4], f[5], f[6], f[7]);
        }
        uint8_t *p = aecp_begin(frame, pdu, AECP_AEM_RSP);
        uint8_t dummy;
        pl_stream_format(dt, di, p + 24, &dummy);
        aecp_finish(p, st, 12);
        if (st == AECP_ST_SUCCESS) push_unsol(AEM_GET_STREAM_FORMAT, dt, di, pl_stream_format);
        break;
    }

    case AEM_GET_STREAM_INFO:
        aecp_answer(frame, pdu, pl_stream_info, dt, di);
        break;

    case AEM_GET_NAME:
        if (n < 32) return;
        aecp_answer(frame, pdu, pl_name, dt, (uint16_t)((rd16(pdu + 28) << 8) | (di & 0xFF)));
        break;

    case AEM_SET_NAME: {
        if (n < 32 + 64) return;
        uint16_t ni = rd16(pdu + 28);
        uint8_t st = AECP_ST_SUCCESS;
        char name[65];
        memcpy(name, pdu + 32, 64);
        name[64] = 0;
        if (dt == DESC_ENTITY && di == 0 && ni == 0) {
            strlcpy(s_name, name, sizeof(s_name));
            nvs_save_str("name", s_name);
        } else if (dt == DESC_ENTITY && di == 0 && ni == 1) {
            strlcpy(s_group, name, sizeof(s_group));
            nvs_save_str("group", s_group);
        } else {
            st = AECP_ST_NOT_IMPLEMENTED;        // fixed names elsewhere
        }
        aecp_echo(frame, pdu, n, AECP_AEM_RSP, st);
        if (st == AECP_ST_SUCCESS) {
            ESP_LOGI(TAG, "%s -> \"%s\"", ni ? "group" : "name", name);
            push_unsol(AEM_GET_NAME, DESC_ENTITY, (uint16_t)(ni << 8), pl_name);
        }
        break;
    }

    case AEM_GET_SAMPLING_RATE:
        aecp_answer(frame, pdu, pl_sampling_rate, dt, di);
        break;
    case AEM_SET_SAMPLING_RATE: {
        uint8_t st = (dt == DESC_AUDIO_UNIT && di == 0)
                   ? (n >= 32 && rd32(pdu + 28) == rate_hz() ? AECP_ST_SUCCESS : AECP_ST_BAD_ARGUMENTS)
                   : AECP_ST_NO_SUCH_DESCRIPTOR;
        uint8_t *p = aecp_begin(frame, pdu, AECP_AEM_RSP);
        uint8_t dummy;
        pl_sampling_rate(dt, di, p + 24, &dummy);
        aecp_finish(p, st, 8);
        break;
    }

    case AEM_GET_CLOCK_SOURCE:
        aecp_answer(frame, pdu, pl_clock_source, dt, di);
        break;
    case AEM_SET_CLOCK_SOURCE: {
        if (n < 32) return;
        uint16_t src = rd16(pdu + 28);
        uint8_t st = AECP_ST_SUCCESS;
        if (dt != DESC_CLOCK_DOMAIN || di != 0) st = AECP_ST_NO_SUCH_DESCRIPTOR;
        else if (src >= N_CLOCK_SOURCES) st = AECP_ST_BAD_ARGUMENTS;
        else set_clock_source(src);
        uint8_t *p = aecp_begin(frame, pdu, AECP_AEM_RSP);
        uint8_t dummy;
        pl_clock_source(dt, di, p + 24, &dummy);
        aecp_finish(p, st, 8);
        if (st == AECP_ST_SUCCESS) push_unsol(AEM_GET_CLOCK_SOURCE, dt, di, pl_clock_source);
        break;
    }

    case AEM_START_STREAMING:
    case AEM_STOP_STREAMING:
        aecp_echo(frame, pdu, n, AECP_AEM_RSP,
                  dt == DESC_STREAM_INPUT && di < AVDECC_N_INPUTS
                  ? AECP_ST_SUCCESS : AECP_ST_NO_SUCH_DESCRIPTOR);
        break;

    case AEM_REGISTER_UNSOL:
    case AEM_DEREGISTER_UNSOL: {
        const uint8_t *cid = pdu + 12;
        int slot = -1, free_slot = -1;
        for (int i = 0; i < MAX_UNSOL; i++) {
            if (s_unsol[i].active && memcmp(s_unsol[i].controller_id, cid, 8) == 0) slot = i;
            else if (!s_unsol[i].active && free_slot < 0) free_slot = i;
        }
        if (cmd == AEM_REGISTER_UNSOL) {
            int use = slot >= 0 ? slot : free_slot;
            if (use >= 0) {
                if (use != slot) s_unsol[use].seq = 0;   // new controller: fresh sequence
                s_unsol[use].active = true;
                memcpy(s_unsol[use].controller_id, cid, 8);
                memcpy(s_unsol[use].mac, frame + 6, 6);
            }
        } else if (slot >= 0) {
            s_unsol[slot].active = false;
        }
        uint8_t *p = aecp_begin(frame, pdu, AECP_AEM_RSP);
        aecp_finish(p, AECP_ST_SUCCESS, 0);
        break;
    }

    case AEM_GET_AVB_INFO:
        aecp_answer(frame, pdu, pl_avb_info, dt, di);
        break;

    case AEM_GET_AS_PATH: {
        uint8_t *p = aecp_begin(frame, pdu, AECP_AEM_RSP);
        wr16(p + 24, dt);                        // here: descriptor_index
        uint8_t np = g_gptp.path_n;
        if (np) {
            wr16(p + 26, np);
            for (int i = 0; i < np; i++) memcpy(p + 28 + 8 * i, g_gptp.path[i], 8);
        } else {
            wr16(p + 26, 1);
            if (g_gptp.gm_valid) memcpy(p + 28, g_gptp.gm_id, 8);
            else memset(p + 28, 0, 8);
            np = 1;
        }
        aecp_finish(p, AECP_ST_SUCCESS, 4 + 8 * np);
        break;
    }

    case AEM_GET_COUNTERS:
        aecp_answer(frame, pdu, pl_counters, dt, di);
        break;

    case AEM_GET_AUDIO_MAP: {
        // No clusters, so no mappings: the canonical empty answer.
        if (n < 30) return;
        uint8_t *p = aecp_begin(frame, pdu, AECP_AEM_RSP);
        wr16(p + 24, dt); wr16(p + 26, di); wr16(p + 28, rd16(pdu + 28));
        wr16(p + 30, 0); wr16(p + 32, 0); wr16(p + 34, 0);
        aecp_finish(p, AECP_ST_SUCCESS, 12);
        break;
    }

    case AEM_GET_MAX_TRANSIT_TIME: {
        uint8_t *p = aecp_begin(frame, pdu, AECP_AEM_RSP);
        wr16(p + 24, dt); wr16(p + 26, di);
        wr64(p + 28, 2000000);                   // class A, 2 ms
        aecp_finish(p, dt == DESC_STREAM_INPUT && di < AVDECC_N_INPUTS
                       ? AECP_ST_SUCCESS : AECP_ST_NO_SUCH_DESCRIPTOR, 12);
        break;
    }

    default:
        aecp_echo(frame, pdu, n, AECP_AEM_RSP, AECP_ST_NOT_IMPLEMENTED);
        break;
    }
}

// ---------------------------------------------------------------------------
// ACMP
// ---------------------------------------------------------------------------

static void acmp_fill_rx_state(uint8_t *p, int uid)
{
    const input_t *in = &s_in[uid];
    wr16(p + ACMP_OFF_CONN_COUNT, in->pub.bound ? 1 : 0);
    if (!in->pub.bound) return;
    memcpy(p + ACMP_OFF_TALKER_ID, in->pub.talker_id, 8);
    wr16(p + ACMP_OFF_TALKER_UID, in->pub.talker_uid);
    if (in->pub.connected) {
        memcpy(p + ACMP_OFF_STREAM_ID, in->pub.stream_id, 8);
        memcpy(p + ACMP_OFF_DEST_MAC, in->pub.dest_mac, 6);
        wr16(p + ACMP_OFF_VLAN, in->pub.vlan_id ? in->pub.vlan_id : 2);
    }
    // FAST_CONNECT | SAVED_STATE: a controller that restarts re-reads the
    // binding as persistent (FPGA: without them Hive showed a reloaded
    // connection as merely "running").
    wr16(p + ACMP_OFF_FLAGS, ACMP_FLAG_FAST_CONNECT | ACMP_FLAG_SAVED_STATE);
}

static void acmp_respond(const uint8_t *cmd, uint8_t msg, uint8_t status, int uid)
{
    uint8_t *p = eth_hdr(MAC_AVDECC);
    memcpy(p, cmd, ACMPDU_LEN);
    p[0] = AVTP_SUBTYPE_ACMP;
    p[1] = msg;
    wr16(p + 2, (uint16_t)((status << 11) | ACMP_CDL));
    if (uid >= 0 && uid < AVDECC_N_INPUTS) acmp_fill_rx_state(p, uid);
    send_frame(14 + ACMPDU_LEN);
    s_st.acmp_tx++;
}

static void send_probe(int uid)
{
    input_t *in = &s_in[uid];
    uint8_t *p = eth_hdr(MAC_AVDECC);
    memset(p, 0, ACMPDU_LEN);
    p[0] = AVTP_SUBTYPE_ACMP;
    p[1] = ACMP_CONNECT_TX_CMD;                  // PROBE_TX in Milan terms
    wr16(p + 2, ACMP_CDL);
    memcpy(p + ACMP_OFF_CONTROLLER_ID, s_entity_id, 8);
    memcpy(p + ACMP_OFF_TALKER_ID, in->pub.talker_id, 8);
    memcpy(p + ACMP_OFF_LISTENER_ID, s_entity_id, 8);
    wr16(p + ACMP_OFF_TALKER_UID, in->pub.talker_uid);
    wr16(p + ACMP_OFF_LISTENER_UID, (uint16_t)uid);
    in->probe_seq = s_acmp_seq++;
    wr16(p + ACMP_OFF_SEQ, in->probe_seq);
    send_frame(14 + ACMPDU_LEN);
    s_st.acmp_tx++;
    in->probe_pending = true;
    in->probe_sent_ms = avb_ms();
    in->pub.probes_sent++;
    if (in->pub.probing != PROBING_COMPLETED) in->pub.probing = PROBING_ACTIVE;
}

static void input_disconnect(int uid)
{
    input_t *in = &s_in[uid];
    if (in->pub.connected && s_on_unbind) s_on_unbind(uid, in->pub.stream_id, in->pub.dest_mac);
    in->pub.connected = false;
}

static void input_connect(int uid, const uint8_t *sid, const uint8_t *dmac, uint16_t vlan)
{
    input_t *in = &s_in[uid];
    if (in->pub.connected && memcmp(in->pub.stream_id, sid, 8) == 0 &&
        memcmp(in->pub.dest_mac, dmac, 6) == 0) {
        in->pub.probing = PROBING_COMPLETED;
        return;
    }
    input_disconnect(uid);
    memcpy(in->pub.stream_id, sid, 8);
    memcpy(in->pub.dest_mac, dmac, 6);
    in->pub.vlan_id = vlan;
    in->pub.connected = true;
    in->pub.probing = PROBING_COMPLETED;
    ESP_LOGI(TAG, "input %d: stream %02x%02x%02x%02x%02x%02x:%02x%02x -> %02x:%02x:%02x:%02x:%02x:%02x",
             uid, sid[0], sid[1], sid[2], sid[3], sid[4], sid[5], sid[6], sid[7],
             dmac[0], dmac[1], dmac[2], dmac[3], dmac[4], dmac[5]);
    if (s_on_bind) s_on_bind(uid, sid, dmac);
    push_unsol(AEM_GET_STREAM_INFO, DESC_STREAM_INPUT, (uint16_t)uid, pl_stream_info);
}

static void input_unbind(int uid)
{
    input_t *in = &s_in[uid];
    input_disconnect(uid);
    bool was = in->pub.bound;
    in->pub.bound = false;
    in->pub.talker_present = false;
    in->pub.probing = PROBING_DISABLED;
    in->pub.acmp_status = 0;
    in->probe_pending = false;
    memset(in->pub.talker_id, 0, 8);
    in->pub.talker_uid = 0;
    if (was) nvs_save_binding(uid);
    push_unsol(AEM_GET_STREAM_INFO, DESC_STREAM_INPUT, (uint16_t)uid, pl_stream_info);
}

static void acmp_bind_rx(const uint8_t *pdu)
{
    uint16_t uid = rd16(pdu + ACMP_OFF_LISTENER_UID);
    if (uid >= AVDECC_N_INPUTS) {
        acmp_respond(pdu, ACMP_CONNECT_RX_RSP, ACMP_ST_LISTENER_UNKNOWN_ID, -1);
        return;
    }
    const uint8_t *tid = pdu + ACMP_OFF_TALKER_ID;
    if (id_is_zero(tid, 8)) {
        // Hive: "connected but no Talker Identification" otherwise.
        acmp_respond(pdu, ACMP_CONNECT_RX_RSP, ACMP_ST_TALKER_UNKNOWN_ID, -1);
        return;
    }
    input_t *in = &s_in[uid];
    uint16_t tuid = rd16(pdu + ACMP_OFF_TALKER_UID);
    bool same = in->pub.bound && memcmp(in->pub.talker_id, tid, 8) == 0 &&
                in->pub.talker_uid == tuid;
    if (!same) {
        input_disconnect(uid);
        in->pub.bound = true;
        memcpy(in->pub.talker_id, tid, 8);
        in->pub.talker_uid = tuid;
        in->pub.talker_present = false;
        in->pub.acmp_status = 0;
        in->pub.probing = PROBING_ACTIVE;
        in->next_probe_ms = avb_ms();            // probe now
        nvs_save_binding(uid);
        ESP_LOGI(TAG, "input %u: BIND_RX to %02x%02x%02x%02x%02x%02x%02x%02x[%u]", uid,
                 tid[0], tid[1], tid[2], tid[3], tid[4], tid[5], tid[6], tid[7], (unsigned)tuid);
        adp_send(ADP_MSG_DISCOVER, tid);         // learn its presence quickly
    }
    memcpy(in->controller_id, pdu + ACMP_OFF_CONTROLLER_ID, 8);

    // A legacy (non-Milan) controller may hand us the stream directly.
    const uint8_t *sid = pdu + ACMP_OFF_STREAM_ID, *dmac = pdu + ACMP_OFF_DEST_MAC;
    if (!id_is_zero(sid, 8) && !id_is_zero(dmac, 6))
        input_connect(uid, sid, dmac, rd16(pdu + ACMP_OFF_VLAN));

    acmp_respond(pdu, ACMP_CONNECT_RX_RSP, ACMP_ST_SUCCESS, uid);
    push_unsol(AEM_GET_STREAM_INFO, DESC_STREAM_INPUT, uid, pl_stream_info);
}

static void acmp_probe_response(const uint8_t *pdu)
{
    if (memcmp(pdu + ACMP_OFF_LISTENER_ID, s_entity_id, 8) != 0) return;
    uint16_t uid = rd16(pdu + ACMP_OFF_LISTENER_UID);
    if (uid >= AVDECC_N_INPUTS) return;
    input_t *in = &s_in[uid];
    if (!in->probe_pending || rd16(pdu + ACMP_OFF_SEQ) != in->probe_seq) return;
    in->probe_pending = false;
    uint8_t status = pdu[2] >> 3;
    in->pub.acmp_status = status;
    in->pub.talker_present = true;               // it answered
    if (status != ACMP_ST_SUCCESS) {
        ESP_LOGW(TAG, "input %u: probe refused, status %u", uid, status);
        in->next_probe_ms = avb_ms() + PROBE_RETRY_MS;
        push_unsol(AEM_GET_STREAM_INFO, DESC_STREAM_INPUT, uid, pl_stream_info);
        return;
    }
    input_connect(uid, pdu + ACMP_OFF_STREAM_ID, pdu + ACMP_OFF_DEST_MAC,
                  rd16(pdu + ACMP_OFF_VLAN));
}

static void acmp_rx(const uint8_t *pdu, uint32_t n)
{
    if (n < ACMPDU_LEN) return;
    s_st.acmp_rx++;
    uint8_t msg = pdu[1] & 0x0F;
    bool to_listener = memcmp(pdu + ACMP_OFF_LISTENER_ID, s_entity_id, 8) == 0;
    bool to_talker = memcmp(pdu + ACMP_OFF_TALKER_ID, s_entity_id, 8) == 0;

    switch (msg) {
    case ACMP_CONNECT_RX_CMD:
        if (to_listener) acmp_bind_rx(pdu);
        break;
    case ACMP_DISCONNECT_RX_CMD:
        if (to_listener) {
            uint16_t uid = rd16(pdu + ACMP_OFF_LISTENER_UID);
            if (uid >= AVDECC_N_INPUTS) {
                acmp_respond(pdu, ACMP_DISCONNECT_RX_RSP, ACMP_ST_LISTENER_UNKNOWN_ID, -1);
                break;
            }
            ESP_LOGI(TAG, "input %u: UNBIND_RX", uid);
            input_unbind(uid);
            acmp_respond(pdu, ACMP_DISCONNECT_RX_RSP, ACMP_ST_SUCCESS, uid);
        }
        break;
    case ACMP_GET_RX_STATE_CMD:
        if (to_listener) {
            uint16_t uid = rd16(pdu + ACMP_OFF_LISTENER_UID);
            acmp_respond(pdu, ACMP_GET_RX_STATE_RSP,
                         uid < AVDECC_N_INPUTS ? ACMP_ST_SUCCESS : ACMP_ST_LISTENER_UNKNOWN_ID,
                         uid < AVDECC_N_INPUTS ? uid : -1);
        }
        break;
    case ACMP_CONNECT_TX_RSP:
        acmp_probe_response(pdu);
        break;
    case ACMP_CONNECT_TX_CMD:
    case ACMP_DISCONNECT_TX_CMD:
    case ACMP_GET_TX_STATE_CMD:
    case ACMP_GET_TX_CONNECTION_CMD:
        // We have no stream outputs.
        if (to_talker) acmp_respond(pdu, (uint8_t)(msg + 1), ACMP_ST_TALKER_NO_STREAM_INDEX, -1);
        break;
    default:
        break;
    }
}

// ---------------------------------------------------------------------------
// Entry points
// ---------------------------------------------------------------------------

void avdecc_rx(const uint8_t *frame, uint32_t len)
{
    // The dispatcher has already stripped any VLAN tag into a contiguous
    // frame: AVDECC is untagged anyway.
    if (len < 14 + 12) return;
    const uint8_t *pdu = frame + 14;
    uint32_t n = len - 14;
    switch (pdu[0]) {
    case AVTP_SUBTYPE_ADP:  adp_rx(pdu, n); break;
    case AVTP_SUBTYPE_ACMP: acmp_rx(pdu, n); break;
    case AVTP_SUBTYPE_AECP: {
        uint8_t msg = pdu[1] & 0x0F;
        if (msg == AECP_AEM_CMD && n >= 24) aem_handle(frame, pdu, n);
        else if (msg == AECP_VU_CMD && memcmp(pdu + 4, s_entity_id, 8) == 0) mvu_handle(frame, pdu, n);
        break;
    }
    default: break;
    }
}

void avdecc_talker_advertised(const uint8_t *stream_id, const uint8_t *dest_mac)
{
    (void)dest_mac;
    // The first MSRP sighting of a connected stream fills in latency / VLAN.
    for (int i = 0; i < AVDECC_N_INPUTS; i++) {
        input_t *in = &s_in[i];
        if (in->pub.connected && memcmp(in->pub.stream_id, stream_id, 8) == 0 &&
            !srp_listener_talker_seen(i))
            push_unsol(AEM_GET_STREAM_INFO, DESC_STREAM_INPUT, (uint16_t)i, pl_stream_info);
    }
}

static bool clock_source_locked(void)
{
    switch (s_clock_source) {
    case AVDECC_CLK_AAF: return avtp_rx_aaf_active() && g_mclk.locked;
    case AVDECC_CLK_CRF: return avtp_rx_crf_active();
    default:             return g_gptp.locked;
    }
}

void avdecc_poll(void)
{
    uint32_t now = avb_ms();

    if (s_req_name_pending) {
        s_req_name_pending = false;
        strlcpy(s_name, s_req_name, sizeof(s_name));
        nvs_save_str("name", s_name);
        push_unsol(AEM_GET_NAME, DESC_ENTITY, 0, pl_name);
        ESP_LOGI(TAG, "name -> \"%s\"", s_name);
    }
    if (s_req_unbind_all) {
        s_req_unbind_all = false;
        for (int i = 0; i < AVDECC_N_INPUTS; i++) input_unbind(i);
        ESP_LOGI(TAG, "all bindings cleared");
    }
    bool link = eth_ts_link_up();

    // Link counters for AVB_INTERFACE.
    uint32_t lc = eth_ts_link_changes();
    if (lc != s_last_link_changes) {
        s_last_link_changes = lc;
        if (link && !s_last_link) s_link_ups++;
        if (!link && s_last_link) s_link_downs++;
        s_last_link = link;
        if (link) s_last_adp_ms = now - ADP_PERIOD_MS;    // announce at once
    }
    if (!link) return;

    // ADP: periodic, and at once when the grandmaster changes (the ADPDU
    // carries its identity).
    bool gm_changed = g_gptp.gm_valid != s_last_gm_valid ||
                      (g_gptp.gm_valid && memcmp(g_gptp.gm_id, s_last_gm, 8) != 0);
    if (gm_changed) {
        s_last_gm_valid = g_gptp.gm_valid;
        memcpy(s_last_gm, g_gptp.gm_id, 8);
    }
    if (gm_changed || g_gptp.as_capable != s_last_as_capable) {
        s_last_as_capable = g_gptp.as_capable;
        push_unsol(AEM_GET_AVB_INFO, DESC_AVB_INTERFACE, 0, pl_avb_info);
        push_unsol(AEM_GET_COUNTERS, DESC_AVB_INTERFACE, 0, pl_counters);
    }
    if (gm_changed || now - s_last_adp_ms >= ADP_PERIOD_MS) {
        adp_send(ADP_MSG_AVAILABLE, NULL);
        s_last_adp_ms = now;
    }

    // Clock domain lock transitions.
    bool locked = clock_source_locked();
    if (!s_clock_baselined) {
        s_clock_baselined = true;
        s_clock_locked = locked;
    } else if (locked != s_clock_locked) {
        s_clock_locked = locked;
        if (locked) s_clock_locked_n++; else s_clock_unlocked_n++;
        push_unsol(AEM_GET_COUNTERS, DESC_CLOCK_DOMAIN, 0, pl_counters);
    }

    for (int i = 0; i < AVDECC_N_INPUTS; i++) {
        input_t *in = &s_in[i];

        // Media lock per input, kept within |LOCKED - UNLOCKED| <= 1.
        bool active = i == AVDECC_INPUT_AAF ? avtp_rx_aaf_active() : avtp_rx_crf_active();
        if (active != in->last_active) {
            in->last_active = active;
            if (active) in->pub.media_locked++;
            else { in->pub.media_unlocked++; if (in->pub.connected) in->pub.interrupted++; }
            push_unsol(AEM_GET_COUNTERS, DESC_STREAM_INPUT, (uint16_t)i, pl_counters);
        }

        if (!in->pub.bound) continue;

        // Talker presence ages out on its ADP valid_time.
        if (in->pub.talker_present && in->talker_seen_ms &&
            now - in->talker_seen_ms > in->talker_valid_ms) {
            ESP_LOGW(TAG, "input %d: talker advertisement expired", i);
            in->pub.talker_present = false;
            in->talker_seen_ms = 0;
            if (in->pub.connected) input_disconnect(i);
            in->pub.probing = PROBING_PASSIVE;
            push_unsol(AEM_GET_STREAM_INFO, DESC_STREAM_INPUT, (uint16_t)i, pl_stream_info);
        }

        // Probing.
        if (in->probe_pending && now - in->probe_sent_ms > PROBE_RESP_MS) {
            in->probe_pending = false;
            in->pub.probe_timeouts++;
            in->next_probe_ms = now + (in->pub.talker_present ? PROBE_RETRY_MS : PROBE_PASSIVE_MS);
            if (!in->pub.talker_present) in->pub.probing = PROBING_PASSIVE;
        }
        if (!in->pub.connected && !in->probe_pending && (int32_t)(now - in->next_probe_ms) >= 0) {
            if (!in->pub.talker_present) adp_send(ADP_MSG_DISCOVER, in->pub.talker_id);
            send_probe(i);
        }
    }
}

// ---------------------------------------------------------------------------

esp_err_t avdecc_init(const uint8_t mac[6], avdecc_stream_cb_t on_bind, avdecc_stream_cb_t on_unbind)
{
    memcpy(s_mac, mac, 6);
    eui64_from_mac(s_entity_id, mac);
    s_on_bind = on_bind;
    s_on_unbind = on_unbind;
    strlcpy(s_name, AP_DEFAULT_NAME, sizeof(s_name));
    s_group[0] = 0;
    memset(s_in, 0, sizeof(s_in));
    aaf_format_n(0, s_in[AVDECC_INPUT_AAF].format);           // 8 ch, 32-bit
    memcpy(s_in[AVDECC_INPUT_CRF].format, FMT_CRF_48K, 8);
    s_last_adp_ms = avb_ms() - ADP_PERIOD_MS;
    nvs_load();
    ESP_LOGI(TAG, "entity %02x%02x%02x%02x%02x%02x%02x%02x \"%s\"",
             s_entity_id[0], s_entity_id[1], s_entity_id[2], s_entity_id[3],
             s_entity_id[4], s_entity_id[5], s_entity_id[6], s_entity_id[7], s_name);
    return ESP_OK;
}

void avdecc_get_input(int i, avdecc_input_info_t *out)
{
    if (i >= 0 && i < AVDECC_N_INPUTS) *out = s_in[i].pub;
}

void avdecc_get_stats(avdecc_stats_t *out)
{
    *out = s_st;
    out->clock_source = s_clock_source;
    out->clock_locked = s_clock_locked;
    out->unsol_controllers = 0;
    for (int i = 0; i < MAX_UNSOL; i++) out->unsol_controllers += s_unsol[i].active;
}

const uint8_t *avdecc_entity_id(void) { return s_entity_id; }
const char *avdecc_entity_name(void) { return s_name; }

void avdecc_set_entity_name(const char *name)
{
    strlcpy(s_req_name, name, sizeof(s_req_name));
    s_req_name_pending = true;
}

void avdecc_unbind_all(void) { s_req_unbind_all = true; }
