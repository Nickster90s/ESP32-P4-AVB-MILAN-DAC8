// AVB/Milan listener -> 8-channel PCM1690 DAC ("AVB DAC8") on a Waveshare
// ESP32-P4-ETH.
//
// Two trees met here (2026-12-04):
//   the DAC half -- I2S TDM8, SCKI = BCK, PCM1690, APLL trim, the DMA playing
//   the ring, web page and signed update -- is the AoIP DAC8's
//   (../esp32p4-aoip-rx, v1.1.1);
//   the AVB half -- gPTP, MSRP/MVRP, AVDECC (Milan 1.2), AAF/AM824 receive
//   straight from the EMAC DMA, CRF, the media timeline that can follow a
//   talker -- is AVB16's (../esp32p4-avb-usb16), listener side only.
//
// Bring-up order:
//   1. Ethernet: everything else needs a MAC address and a link.
//   2. I2S / APLL, then the DAC: the APLL must run before mclk_hw reads back
//      the coefficients it trims, and before the PCM1690 takes a control write.
//   3. gPTP, then the timeline publisher: the media clock has no timeline
//      without them. The DMA plays silence until the ring is anchored.
//   4. The AVB control plane (AVDECC, SRP).
//   5. Console and the web page. AVB is layer 2: nothing waits for an IP
//      address; the link-local address is only for the web page.

#include "app_config.h"
#include "rate.h"
#include "eth_ts.h"
#include "gptp.h"
#include "media_clock.h"
#include "audio_out.h"
#include "pcm1690.h"
#include "jitterbuf.h"
#include "avb.h"
#include "console.h"
#include "web.h"
#include "sync_led.h"

#include "nvs_flash.h"
#include "mdns.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>

static const char *TAG = "main";

// mDNS, only so that the web page can be found without knowing the address:
// http://n-series-dac8-XXXXXX.local/ (XXXXXX = the end of the MAC).
static void mdns_up(void)
{
    if (mdns_init() != ESP_OK) { ESP_LOGW(TAG, "mDNS did not start"); return; }
    const uint8_t *m = eth_ts_mac();
    char host[40];
    snprintf(host, sizeof(host), "n-series-dac8-%02x%02x%02x", m[3], m[4], m[5]);
    // Same host name as the AoIP firmware on this board (n-series-<board>-xxxxxx):
    // a page address survives a switch between them.
    mdns_hostname_set(host);
    mdns_instance_name_set(AP_DEFAULT_NAME);
    mdns_service_add(NULL, "_http", "_tcp", 80, NULL, 0);
    ESP_LOGI(TAG, "web page: http://%s.local/", host);
}

void app_main(void)
{
    // FIRST: which rate are we? Everything downstream derives from it. NVS
    // first because a rate set from the controller is kept there.
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(rate_select());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    // 1. Ethernet. The AVB group addresses go into the MAC filter in
    //    avb_start(); these two are for IP (IGMP, mDNS).
    ESP_ERROR_CHECK(eth_ts_init());
    ESP_ERROR_CHECK(eth_ts_start());
    eth_ts_mcast_allow(0xE0000001);   // 224.0.0.1   all-hosts / IGMP
    eth_ts_mcast_allow(0xE00000FB);   // 224.0.0.251 mDNS

    // 2. Audio clock and DAC; the ring is the I2S DMA's buffers.
    ESP_ERROR_CHECK(pcm1690_init());
    ESP_ERROR_CHECK(audio_out_init());
    jb_init();
    ESP_ERROR_CHECK(mclk_init(audio_out_dma_depth_frames()));

    // 3. gPTP, the timeline, then the DAC runs (silence until anchored).
    ESP_ERROR_CHECK(gptp_start());
    ESP_ERROR_CHECK(mclk_start());
    ESP_ERROR_CHECK(audio_out_start());
    mclk_arm(true);

    // 4. AVB control plane.
    ESP_ERROR_CHECK(avb_start());

    // 5. Console, web page, LED.
    ESP_ERROR_CHECK(console_start());
    mdns_up();
    if (web_start() != ESP_OK) ESP_LOGW(TAG, "web page did not start");
    if (sync_led_start() != ESP_OK) ESP_LOGW(TAG, "sync LED did not start");

    ESP_LOGI(TAG, "up: %d outputs, %s, AAF %u frames per packet",
             AP_NCH, rate_get()->label, (unsigned)rate_get()->fpp);
}
