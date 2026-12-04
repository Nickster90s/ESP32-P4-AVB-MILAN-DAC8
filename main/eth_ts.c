#include "eth_ts.h"
#include "app_config.h"
#include "avb_util.h"
#include "esp_eth.h"
#include "esp_eth_driver.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "soc/soc_caps.h"
#if SOC_EMAC_IEEE1588V2_SUPPORTED
#include "soc/emac_ptp_struct.h"
#endif
#include <string.h>
#include <stdlib.h>

static const char *TAG = "eth_ts";

static esp_eth_handle_t  s_eth;
static esp_eth_mac_t    *s_mac;
static esp_eth_phy_t    *s_phy;
static esp_netif_t      *s_netif;
static uint8_t           s_our_mac[6];
static volatile bool     s_link_up;
static volatile uint32_t s_link_changes;
static eth_ts_l2_cb_t    s_l2_cb;
static int32_t           s_rate_ppb;
static int32_t           s_rx_lat_ns = AP_TS_RX_LATENCY_NS;
static int32_t           s_tx_lat_ns = AP_TS_TX_LATENCY_NS;

static void ts_shift(eth_ts_time_t *t, int32_t delta_ns)
{
    int64_t ns = eth_ts_to_ns(t) + delta_ns;
    if (ns < 0) ns = 0;
    t->seconds     = (uint32_t)(ns / 1000000000LL);
    t->nanoseconds = (uint32_t)(ns % 1000000000LL);
}

// ---------------------------------------------------------------------------
// RX path: every frame goes to the L2 callback first, WITH its stamp
// ---------------------------------------------------------------------------

// IDF 5.5 (esp_eth_mac_esp.c, emac_esp32_rx_task): `info` is an
// eth_mac_time_t*. When the descriptor carries no stamp the driver writes
// 0 s / 0 ns rather than signalling it, so an all-zero stamp is "none".
// The PTP clock is initialised to 0 and a real stamp can be 0/0 only in the
// first nanosecond after enable, which is not worth distinguishing.
//
// OWNERSHIP: the driver mallocs `buffer` for every frame and hands it over.
// A frame we consume must be freed here; one we pass on is freed by lwIP.
static esp_err_t stack_input_info(esp_eth_handle_t eth, uint8_t *buffer,
                                  uint32_t length, void *priv, void *info)
{
    (void)eth;
    if (s_l2_cb) {
        eth_ts_time_t ts, *pts = NULL;
        const eth_mac_time_t *t = (const eth_mac_time_t *)info;
        if (t && (t->seconds || t->nanoseconds)) {
            ts.seconds     = t->seconds;
            ts.nanoseconds = t->nanoseconds;
            ts_shift(&ts, -s_rx_lat_ns);
            pts = &ts;
        }
        if (s_l2_cb(buffer, length, pts)) {
            free(buffer);
            return ESP_OK;
        }
    }
    return esp_netif_receive((esp_netif_t *)priv, buffer, length, NULL);
}

// ---------------------------------------------------------------------------
// Events
// ---------------------------------------------------------------------------

void eth_ts_log_eee(void);

static void eth_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg; (void)base; (void)data;
    switch (id) {
    case ETHERNET_EVENT_CONNECTED: {
        s_link_up = true;
        s_link_changes++;
        eth_speed_t speed = ETH_SPEED_10M;
        esp_eth_ioctl(s_eth, ETH_CMD_G_SPEED, &speed);
        ESP_LOGI(TAG, "link up, %s", speed == ETH_SPEED_100M ? "100 Mbit/s" : "10 Mbit/s");
        if (speed != ETH_SPEED_100M)
            ESP_LOGE(TAG, "AVB needs 100 Mbit/s or faster; 10 Mbit/s will not stream");
        eth_ts_log_eee();
        break;
    }
    case ETHERNET_EVENT_DISCONNECTED:
        s_link_up = false;
        s_link_changes++;
        ESP_LOGW(TAG, "link down");
        break;
    default: break;
    }
}

// ---------------------------------------------------------------------------
// Init
// ---------------------------------------------------------------------------

esp_err_t eth_ts_init(void)
{
    eth_mac_config_t mac_cfg = ETH_MAC_DEFAULT_CONFIG();
    // The receive task carries AAF at 8000 frames/s straight into the jitter
    // buffer, and gPTP event frames with their stamps. Pinned to the audio
    // core (the core that installs the driver -- app_main runs on core 0) and
    // above the default 15, so control-plane work on core 1 cannot delay it.
    mac_cfg.rx_task_prio       = AP_PRIO_EMAC_RX;
    mac_cfg.rx_task_stack_size = 6144;
    mac_cfg.flags             |= ETH_MAC_FLAG_PIN_TO_CORE;

    eth_phy_config_t phy_cfg = ETH_PHY_DEFAULT_CONFIG();
    phy_cfg.phy_addr    = AP_ETH_PHY_ADDR;
    phy_cfg.reset_gpio_num = AP_PIN_ETH_PHY_RST;

    eth_esp32_emac_config_t esp32_cfg = ETH_ESP32_EMAC_DEFAULT_CONFIG();
    esp32_cfg.smi_gpio.mdc_num  = AP_PIN_ETH_MDC;
    esp32_cfg.smi_gpio.mdio_num = AP_PIN_ETH_MDIO;
    // EXTERNAL 50 MHz into GPIO50. If this were EMAC_CLK_OUT the RMII clock
    // would be generated from the internal APLL, the APLL would be unavailable
    // as the media clock, and mclk_hw.c would have nothing to trim.
    esp32_cfg.clock_config.rmii.clock_mode = EMAC_CLK_EXT_IN;
    // On the P4 this is set here, not in Kconfig: CONFIG_ETH_RMII_CLK_* is
    // ESP32-only in IDF 5.5 and silently absent on this target.
    esp32_cfg.clock_config.rmii.clock_gpio = (emac_rmii_clock_gpio_t)AP_PIN_ETH_REF_CLK;

    s_mac = esp_eth_mac_new_esp32(&esp32_cfg, &mac_cfg);
    if (!s_mac) return ESP_FAIL;
    s_phy = esp_eth_phy_new_ip101(&phy_cfg);
    if (!s_phy) return ESP_FAIL;

    esp_eth_config_t cfg = ETH_DEFAULT_CONFIG(s_mac, s_phy);
    ESP_ERROR_CHECK(esp_eth_driver_install(&cfg, &s_eth));

    ESP_ERROR_CHECK(esp_read_mac(s_our_mac, ESP_MAC_ETH));
    ESP_ERROR_CHECK(esp_eth_ioctl(s_eth, ETH_CMD_S_MAC_ADDR, s_our_mac));

    // --- IEEE 1588 ---------------------------------------------------------
    //
    // IDF's emac_hal_ptp_start() stamps PTPv2 over Ethernet, which covers
    // gPTP. TSENALL is set as well because CRF media-clock recovery pairs
    // AVTP (0x22F0) frames with their receive time, and those are not PTP.
#if SOC_EMAC_IEEE1588V2_SUPPORTED
    {
        bool on = true;
        esp_err_t err = esp_eth_ioctl(s_eth, ETH_MAC_ESP_CMD_PTP_ENABLE, &on);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "PTP timestamping unavailable (%s). gPTP needs hardware "
                          "timestamps.", esp_err_to_name(err));
            return err;
        }
        EMAC_PTP.timestamp_ctrl.en_ts4all = 1;
        ESP_LOGI(TAG, "IEEE 1588 timestamping enabled, all frames");
    }
#else
#error "This target's EMAC has no IEEE 1588 unit -- gPTP cannot work without hardware timestamps."
#endif

    // 802.3x flow control OFF. 802.1BA wants PAUSE disabled on AVB ports: a
    // PAUSE toward the bridge stalls gPTP and every stream queued behind it.
    // (The AoIP receiver turned it on to survive a flooded segment; on AVB
    // the bridge forwards only streams we registered for, and the receive
    // path does no allocation-heavy work per audio frame.)
    bool fc = false;
    esp_eth_ioctl(s_eth, ETH_CMD_S_FLOW_CTRL, &fc);

    esp_netif_config_t netif_cfg = ESP_NETIF_DEFAULT_ETH();
    s_netif = esp_netif_new(&netif_cfg);
    ESP_ERROR_CHECK(esp_netif_attach(s_netif, esp_eth_new_netif_glue(s_eth)));

    // Take over the input path so L2 frames are seen with their timestamps.
    ESP_ERROR_CHECK(esp_eth_update_input_path_info(s_eth, stack_input_info, s_netif));

    ESP_ERROR_CHECK(esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID,
                                               eth_event_handler, NULL));
    return ESP_OK;
}

// ---------------------------------------------------------------------------
// ENERGY-EFFICIENT ETHERNET OFF.
//
// With EEE (802.3az) the link drops into low-power idle between frames and the
// next frame pays a ~30 us wake-up, so path delay depends on load. 802.1AS
// assumes it does not. MMD 7 register 60 is our EEE advertisement; 61 is the
// partner's. Clause-22 indirect access through registers 13 and 14.
// ---------------------------------------------------------------------------

static esp_err_t phy_rd(uint32_t reg, uint32_t *v)
{
    esp_eth_phy_reg_rw_data_t d = { .reg_addr = reg, .reg_value_p = v };
    return esp_eth_ioctl(s_eth, ETH_CMD_READ_PHY_REG, &d);
}
static esp_err_t phy_wr(uint32_t reg, uint32_t v)
{
    esp_eth_phy_reg_rw_data_t d = { .reg_addr = reg, .reg_value_p = &v };
    return esp_eth_ioctl(s_eth, ETH_CMD_WRITE_PHY_REG, &d);
}
static esp_err_t mmd_rd(uint16_t dev, uint16_t reg, uint32_t *v)
{
    phy_wr(13, dev); phy_wr(14, reg); phy_wr(13, 0x4000 | dev);
    return phy_rd(14, v);
}
static esp_err_t mmd_wr(uint16_t dev, uint16_t reg, uint16_t v)
{
    phy_wr(13, dev); phy_wr(14, reg); phy_wr(13, 0x4000 | dev);
    return phy_wr(14, v);
}

static void eee_disable(void)
{
    uint32_t adv = 0xFFFF, lp = 0xFFFF;
    mmd_rd(7, 60, &adv);
    mmd_rd(7, 61, &lp);
    mmd_wr(7, 60, 0);
    uint32_t now = 0xFFFF;
    mmd_rd(7, 60, &now);
    ESP_LOGI(TAG, "EEE advert 0x%04x -> 0x%04x (partner last 0x%04x)",
             (unsigned)adv, (unsigned)now, (unsigned)lp);
}

esp_err_t eth_ts_start(void)
{
    eee_disable();                   // before autonegotiation starts
    return esp_eth_start(s_eth);
}

// Log the partner's EEE ability once the link is up (diagnostic).
void eth_ts_log_eee(void)
{
    uint32_t adv = 0xFFFF, lp = 0xFFFF;
    mmd_rd(7, 60, &adv);
    mmd_rd(7, 61, &lp);
    ESP_LOGI(TAG, "EEE after link: ours 0x%04x, partner 0x%04x -> %s", (unsigned)adv,
             (unsigned)lp, (adv & lp & 0x0006) ? "EEE ACTIVE" : "EEE off");
}

bool eth_ts_link_up(void)        { return s_link_up; }
uint32_t eth_ts_link_changes(void) { return s_link_changes; }
const uint8_t *eth_ts_mac(void)  { return s_our_mac; }
esp_netif_t *eth_ts_netif(void)  { return s_netif; }
void eth_ts_register_l2_cb(eth_ts_l2_cb_t cb) { s_l2_cb = cb; }

void eth_ts_set_latency_ns(int32_t rx_ns, int32_t tx_ns) { s_rx_lat_ns = rx_ns; s_tx_lat_ns = tx_ns; }
void eth_ts_get_latency_ns(int32_t *rx_ns, int32_t *tx_ns) { *rx_ns = s_rx_lat_ns; *tx_ns = s_tx_lat_ns; }

// ---------------------------------------------------------------------------
// PTP clock
// ---------------------------------------------------------------------------

esp_err_t eth_ts_get_time(eth_ts_time_t *t)
{
    eth_mac_time_t mt;
    esp_err_t err = esp_eth_ioctl(s_eth, ETH_MAC_ESP_CMD_G_PTP_TIME, &mt);
    if (err != ESP_OK) return err;
    t->seconds     = mt.seconds;
    t->nanoseconds = mt.nanoseconds;
    return ESP_OK;
}

int64_t eth_ts_now_ns(void)
{
    eth_ts_time_t t;
    if (eth_ts_get_time(&t) != ESP_OK) return 0;
    return eth_ts_to_ns(&t);
}

esp_err_t eth_ts_set_time(const eth_ts_time_t *t)
{
    eth_mac_time_t mt = { .seconds = t->seconds, .nanoseconds = t->nanoseconds };
    return esp_eth_ioctl(s_eth, ETH_MAC_ESP_CMD_S_PTP_TIME, &mt);
}

esp_err_t eth_ts_step_time(int64_t delta_ns)
{
    eth_ts_time_t t;
    esp_err_t err = eth_ts_get_time(&t);
    if (err != ESP_OK) return err;

    int64_t now = eth_ts_to_ns(&t) + delta_ns;
    if (now < 0) now = 0;
    t.seconds     = (uint32_t)(now / 1000000000LL);
    t.nanoseconds = (uint32_t)(now % 1000000000LL);
    return eth_ts_set_time(&t);
}

// Fine rate control: the MAC's addend register. This disciplines the PTP TIME
// BASE, not the audio clock. Two separate actuators, two separate loops, and
// they must not be crossed: pointing the media clock at the PTP phase term
// broke audio twice on the FPGA.
esp_err_t eth_ts_set_rate_ppb(int32_t ppb)
{
    s_rate_ppb = ppb;
    // ETH_MAC_ESP_CMD_ADJ_PTP_TIME, not ..._ADJ_PTP_FREQ: in IDF 5.5 the former
    // (emac_hal_ptp_adj_inc) sets the addend to base * 1e9 / (1e9 - ppb) --
    // ABSOLUTE ppb against the addend captured at first call, which is what
    // the servo emits. ADJ_PTP_FREQ multiplies the CURRENT addend by a double,
    // so calling it every update would compound.
    return esp_eth_ioctl(s_eth, ETH_MAC_ESP_CMD_ADJ_PTP_TIME, &ppb);
}

int32_t eth_ts_get_rate_ppb(void) { return s_rate_ppb; }

// ---------------------------------------------------------------------------
// Raw transmit
// ---------------------------------------------------------------------------

esp_err_t eth_ts_send_raw(const uint8_t *frame, uint32_t len, eth_ts_time_t *tx_ts)
{
    if (!s_link_up) return ESP_ERR_INVALID_STATE;
    if (!tx_ts) return esp_eth_transmit(s_eth, (void *)frame, len);

    // IDF 5.5: `ctrl` is an eth_mac_time_t* the driver fills after polling the
    // descriptor; on timeout it writes 0/0 and still returns ESP_OK, so a zero
    // stamp is a failed send as far as PTP is concerned.
    //
    // CONFIG_ETH_TRANSMIT_MUTEX=y is REQUIRED (sdkconfig.defaults): gPTP sends
    // from core 0 while lwIP and AVDECC send from core 1.
    eth_mac_time_t ts = {0};
    esp_err_t err = esp_eth_transmit_ctrl_vargs(s_eth, &ts, 2, (void *)frame, len);
    if (err == ESP_OK && ts.seconds == 0 && ts.nanoseconds == 0) err = ESP_ERR_TIMEOUT;
    if (err == ESP_OK) {
        tx_ts->seconds     = ts.seconds;
        tx_ts->nanoseconds = ts.nanoseconds;
        ts_shift(tx_ts, s_tx_lat_ns);
    }
    return err;
}

// ---------------------------------------------------------------------------

esp_err_t eth_ts_mac_filter_add(const uint8_t mac[6])
{
    uint8_t m[6];
    memcpy(m, mac, 6);
    esp_err_t err = esp_eth_ioctl(s_eth, ETH_CMD_ADD_MAC_FILTER, m);
    ESP_LOGI(TAG, "mac filter += %02x:%02x:%02x:%02x:%02x:%02x%s",
             m[0], m[1], m[2], m[3], m[4], m[5], err == ESP_OK ? "" : "  FAILED (table full?)");
    return err;
}

esp_err_t eth_ts_mac_filter_del(const uint8_t mac[6])
{
    uint8_t m[6];
    memcpy(m, mac, 6);
    esp_err_t err = esp_eth_ioctl(s_eth, ETH_CMD_DEL_MAC_FILTER, m);
    ESP_LOGI(TAG, "mac filter -= %02x:%02x:%02x:%02x:%02x:%02x",
             m[0], m[1], m[2], m[3], m[4], m[5]);
    return err;
}

esp_err_t eth_ts_mcast_allow(uint32_t group_ip)
{
    uint8_t mac[6] = { 0x01, 0x00, 0x5e,
                       (uint8_t)((group_ip >> 16) & 0x7F),
                       (uint8_t)((group_ip >> 8) & 0xFF),
                       (uint8_t)(group_ip & 0xFF) };
    return eth_ts_mac_filter_add(mac);
}
