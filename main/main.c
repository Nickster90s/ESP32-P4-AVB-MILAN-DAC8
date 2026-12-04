// AVB / Milan listener -> 8-channel PCM1690 DAC on a Waveshare ESP32-P4-ETH.
//
// Bring-up order matters:
//
//   1. Ethernet, because everything needs a MAC address and a link. AVB is
//      layer 2 and needs no IP; lwIP stays up only for telemetry.
//   2. I2S, because the APLL must be running at the media rate before
//      mclk_hw can read back the coefficients it trims, and before the
//      PCM1690 accepts a control write.
//   3. gPTP, because the media clock has no timeline without it.
//   4. The jitter buffer and audio task, which idle on silence -- locked to
//      gPTP -- until a stream is bound.
//   5. AVB control (AVDECC, SRP) last: a binding restored from flash starts
//      probing its talker as soon as this is up.

#include "app_config.h"
#include "rate.h"
#include "eth_ts.h"
#include "gptp.h"
#include "media_clock.h"
#include "audio_out.h"
#include "pcm1690.h"
#include "jitterbuf.h"
#include "avb.h"
#include "telem.h"
#include "console.h"

#include "nvs_flash.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"

static const char *TAG = "main";

void app_main(void)
{
    ESP_ERROR_CHECK(rate_select());

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    // 1. Ethernet
    ESP_ERROR_CHECK(eth_ts_init());
    ESP_ERROR_CHECK(eth_ts_start());
    // IGMP all-hosts, so lwIP's telemetry socket works on a managed switch.
    eth_ts_mcast_allow(0xE0000001);

    // 2. Audio clock and DAC
    ESP_ERROR_CHECK(pcm1690_init());
    ESP_ERROR_CHECK(audio_out_init());

    // 3. Media clock (reads back the APLL the I2S driver just programmed), gPTP
    jb_init();
    ESP_ERROR_CHECK(mclk_init(audio_out_dma_depth_frames()));
    ESP_ERROR_CHECK(telem_start());
    ESP_ERROR_CHECK(gptp_start());

    // 4. Audio out: silence until anchored.
    ESP_ERROR_CHECK(audio_out_start());

    // 5. AVB control plane
    ESP_ERROR_CHECK(avb_start());
    ESP_ERROR_CHECK(console_start());

    ESP_LOGI(TAG, "up: %d channels, %s, AVB listener", AP_NCH, rate_get()->label);
}
