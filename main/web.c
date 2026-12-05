// Web page: status, output volume, firmware update. See web.h.
// (The AoIP DAC8's, with an AVB status.)
//
//   GET  /                 the page (web_page.html)
//   GET  /api/status       JSON for the page
//   POST /api/volume?db=N  output gain, -60..+4 dB (kept); &mute=0|1 (not kept)
//   POST /api/update       a signed .fw file (tools/fwsign.py) as the body
//   POST /api/previous     boot the other app slot again
//
// The server runs on the control core at control priority, below everything
// that moves audio. Writing flash stops both cores' caches for each sector,
// so the output is muted for the whole update; it ends in a restart anyway.

#include "web.h"
#include "app_config.h"
#include "jitterbuf.h"
#include "media_clock.h"
#include "rate.h"
#include "gptp.h"
#include "avdecc.h"
#include "avtp_rx.h"
#include "eth_ts.h"

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "esp_http_server.h"
#include "esp_ota_ops.h"
#include "esp_app_desc.h"
#include "esp_image_format.h"
#include "hal/efuse_hal.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "mbedtls/pk.h"
#include "mbedtls/sha256.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "web";

#ifndef AP_UPDATE_URL
#define AP_UPDATE_URL ""
#endif
// v1.x and v3.x ESP32-P4 chips need different images (sdkconfig.defaults), so
// the server keeps them apart as two products.
#if CONFIG_ESP_REV_MIN_FULL >= 300
#define FW_PRODUCT  "avbdac8v3"
#define FW_PRODUCTS "{\"aoip\":\"dac8v3\",\"avb\":\"avbdac8v3\"}"
#else
#define FW_PRODUCT  "avbdac8"
#define FW_PRODUCTS "{\"aoip\":\"dac8\",\"avb\":\"avbdac8\"}"
#endif
// The page offers the latest of either firmware family; the board runs both.
#define FW_FAMILY   "avb"

// .fw = app image + this trailer (tools/fwsign.py)
#define FW_TRAILER  128
#define FW_MAGIC    "NSFWSIG1"

extern const char page_start[] asm("_binary_web_page_html_start");
extern const char page_end[]   asm("_binary_web_page_html_end");
extern const char pub_start[]  asm("_binary_fw_sign_pub_pem_start");
extern const char pub_end[]    asm("_binary_fw_sign_pub_pem_end");

static volatile bool s_updating;
static volatile uint32_t s_status_hits;    // /api/status answered (the trial confirms on it)

// ---------------------------------------------------------------------------

static esp_err_t page_get(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    // EMBED_TXTFILES adds a NUL; don't send it
    return httpd_resp_send(req, page_start, page_end - page_start - 1);
}

// JSON string body (no quotes): the names come from controllers on the network.
static void jstr(char *out, size_t n, const char *s)
{
    size_t o = 0;
    for (; s && *s && o + 7 < n; s++) {
        unsigned char c = (unsigned char)*s;
        if (c == '"' || c == '\\') { out[o++] = '\\'; out[o++] = c; }
        else if (c < 0x20) o += snprintf(out + o, n - o, "\\u%04x", c);
        else out[o++] = c;
    }
    out[o] = 0;
}

// The other slot's version, read once: a flash read pauses the cache of both
// cores, and the page asks for the status every 2 s.
static char s_other_version[32];

static void read_other_version(void)
{
    esp_app_desc_t d;
    const esp_partition_t *p = esp_ota_get_next_update_partition(NULL);
    if (p && esp_ota_get_partition_description(p, &d) == ESP_OK)
        strlcpy(s_other_version, d.version, sizeof(s_other_version));
    else
        s_other_version[0] = 0;
}

static esp_err_t status_get(httpd_req_t *req)
{
    const esp_app_desc_t *app = esp_app_get_description();
    const esp_partition_t *run = esp_ota_get_running_partition();
    esp_netif_ip_info_t ip = { 0 };
    esp_netif_get_ip_info(eth_ts_netif(), &ip);
    const uint8_t *m = eth_ts_mac();
    s_status_hits++;
    jb_stats_t jb; jb_get_stats(&jb);
    avdecc_input_info_t in; avdecc_get_input(0, &in);
    avdecc_input_info_t ck; avdecc_get_input(AVDECC_INPUT_CRF, &ck);
    avdecc_stats_t as; avdecc_get_stats(&as);
    avtp_rx_stats_t rx; avtp_rx_get_stats(&rx);
    const avtp_rx_in_stats_t *a = &rx.in[0];

    char *buf = malloc(3072);
    if (!buf) return httpd_resp_send_500(req);
    char name[80], sha[9];
    esp_app_get_elf_sha256(sha, sizeof(sha));     // the build, when the date is not
    jstr(name, sizeof(name), avdecc_entity_name());
    const uint8_t *t = in.talker_id;
    const char *state = in.connected ? "connected" : in.bound ? (in.talker_present ? "probing" : "talker not seen") : "not bound";
    int o = snprintf(buf, 3072,
        "{\"name\":\"%s\",\"mac\":\"%02x:%02x:%02x:%02x:%02x:%02x\",\"ip\":\"" IPSTR "\","
        "\"product\":\"" FW_PRODUCT "\",\"family\":\"" FW_FAMILY "\",\"products\":" FW_PRODUCTS ",\"version\":\"%s\",\"build\":\"%s %.5s · %s\",\"idf\":\"%s\","
        "\"slot\":\"%s\",\"previous\":\"%s\",\"update_url\":\"%s\",\"updating\":%d,"
        "\"uptime_s\":%llu,\"rate\":%u,\"latency_us\":%u,\"latency_set_us\":%u,"
        "\"gain_db\":%d,\"gain_min\":%d,\"gain_max\":%d,\"mute\":%d,"
        "\"ptp_locked\":%d,\"ptp_offset_ns\":%lld,\"ptp_lock_losses\":%u,\"ptp_path_ns\":%lld,\"ptp_as_capable\":%d,"
        "\"flows\":%u,\"late\":%u,\"underrun_frames\":%u,"
        "\"avb\":{\"state\":\"%s\",\"talker\":\"%02x%02x%02x%02x%02x%02x%02x%02x\",\"talker_uid\":%u,"
        "\"packets\":%u,\"channels\":%u,\"fpp\":%u,\"seq_errors\":%u,\"resyncs\":%u,\"late\":%u,\"early\":%u,"
        "\"bad_format\":%u,\"format\":%u,\"transit_min_us\":%d,\"transit_us\":%d,\"talker_ppb\":%d,"
        "\"crf\":\"%s\",\"crf_packets\":%u,\"crf_ppb\":%d,"
        "\"clock_source\":%u,\"clock_locked\":%d,\"timeline_ppb\":%d,\"ref_err_q8\":%d,"
        "\"dac_err_frames\":%d,\"dac_ppb_ff\":%d,\"dac_ppb_phase\":%d,\"dac_steps\":%u,\"anchors\":%u,"
        "\"part_late_frames\":%u,\"future\":%u,\"heap\":%u,\"identify\":%d}}",
        name, m[0], m[1], m[2], m[3], m[4], m[5], IP2STR(&ip.ip),
        app->version, app->date, app->time, sha, app->idf_ver,
        run ? run->label : "?", s_other_version, AP_UPDATE_URL, (int)s_updating,
        (unsigned long long)(esp_timer_get_time() / 1000000), (unsigned)rate_hz(),
        (unsigned)mclk_get_latency_us(), (unsigned)mclk_get_config_latency_us(),
        jb_get_gain_db(), JB_GAIN_MIN_DB, JB_GAIN_MAX_DB, (int)jb_get_mute(),
        (int)g_gptp.locked, (long long)g_gptp.offset_ns, (unsigned)g_gptp.sync_timeouts,
        (long long)g_gptp.mean_path_delay_ns, (int)g_gptp.as_capable,
        (unsigned)(avtp_rx_active(0) ? 1 : 0), (unsigned)jb.pkt_late, (unsigned)jb.frames_underrun,
        state, t[0], t[1], t[2], t[3], t[4], t[5], t[6], t[7], (unsigned)in.talker_uid,
        (unsigned)a->packets, (unsigned)a->channels, (unsigned)a->frames_per_pkt,
        (unsigned)a->seq_errors, (unsigned)a->resyncs, (unsigned)a->late, (unsigned)a->early,
        (unsigned)a->bad_format, (unsigned)a->format,
        (int)(a->transit_min_us == INT32_MAX ? 0 : a->transit_min_us), (int)a->transit_us, (int)a->talker_ppb,
        ck.connected ? "connected" : ck.bound ? "bound" : "not bound",
        (unsigned)rx.in[AVDECC_INPUT_CRF].packets, (int)rx.crf_ppb,
        (unsigned)as.clock_source, (int)as.clock_locked, (int)mclk_timeline_ppb(), (int)mclk_ref_error_q8(),
        (int)g_mclk.error_frames, (int)g_mclk.ppb_ff, (int)g_mclk.ppb_applied,
        (unsigned)g_mclk.reset_steps, (unsigned)g_mclk.anchors,
        (unsigned)jb.frames_part_late, (unsigned)jb.pkt_future,
        (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (int)as.identify);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t r = httpd_resp_send(req, buf, o);
    free(buf);
    return r;
}

// GET /api/transit[?reset=1]: the arrival histogram (avtp_rx.h) and the ring's
// late counters, for the bench. Not used by the page.
static esp_err_t transit_get(httpd_req_t *req)
{
    char *buf = malloc(4096);
    if (!buf) return httpd_resp_send_500(req);
    jb_stats_t jb; jb_get_stats(&jb);
    int o = snprintf(buf, 4096, "{\"bin_us\":25,\"part_late_frames\":%u,\"late\":%u,\"dma_ahead_frames\":%u,\"fifo_frames\":%u,\"rate\":%u,"
                     "\"dma_depth_measured\":%d,\"first_eof_us\":%u,\"enable_us\":%u,\"dma_frames\":%u,\"hist\":[",
                     (unsigned)jb.frames_part_late, (unsigned)jb.pkt_late, AP_DMA_AHEAD_FRAMES, AP_I2S_FIFO_FRAMES, (unsigned)rate_hz(),
                     (int)jb_dma_depth_frames(), (unsigned)jb_first_eof_us(), (unsigned)jb_enable_us(), (unsigned)rate_get()->dma_frames);
    for (int h = 0; h < 2; h++) {
        o += snprintf(buf + o, 4096 - o, "%s[", h ? "," : "");
        for (int b = 0; b < AVTP_RX_HIST_BINS; b++)
            o += snprintf(buf + o, 4096 - o, "%s%u", b ? "," : "", (unsigned)g_avtp_rx_hist[h][b]);
        o += snprintf(buf + o, 4096 - o, "]");
    }
    o += snprintf(buf + o, 4096 - o, "],\"isr_late_max_us\":%u,\"filt\":%d,\"isr_late_hist_5us\":[",
                  (unsigned)g_isr_late_max_us, (int)g_jb_filt);
    for (int b = 0; b < JB_ISR_LATE_BINS; b++)
        o += snprintf(buf + o, 4096 - o, "%s%u", b ? "," : "", (unsigned)g_isr_late_hist[b]);
    o += snprintf(buf + o, 4096 - o, "]}");
    char q[32];
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
        if (strstr(q, "reset=1")) {
            memset(g_avtp_rx_hist, 0, sizeof(g_avtp_rx_hist));
            memset(g_isr_late_hist, 0, sizeof(g_isr_late_hist));
            g_isr_late_max_us = 0;
        }
        if (strstr(q, "filt=0")) g_jb_filt = false;
        if (strstr(q, "filt=1")) g_jb_filt = true;
    }
    httpd_resp_set_type(req, "application/json");
    esp_err_t r = httpd_resp_send(req, buf, o);
    free(buf);
    return r;
}

static esp_err_t volume_post(httpd_req_t *req)
{
    char q[64], v[16];
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
        if (httpd_query_key_value(q, "db", v, sizeof(v)) == ESP_OK)
            jb_set_gain_db(atoi(v));
        if (httpd_query_key_value(q, "mute", v, sizeof(v)) == ESP_OK)
            jb_set_mute(v[0] == '1');
        ESP_LOGI(TAG, "volume %d dB%s", jb_get_gain_db(), jb_get_mute() ? ", muted" : "");
    }
    return status_get(req);
}

// ---------------------------------------------------------------------------
// Firmware update

static void restart_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(500));      // let the answer leave
    eth_ts_reboot();
}

static esp_err_t fail(httpd_req_t *req, const char *status, const char *msg)
{
    ESP_LOGW(TAG, "update refused: %s", msg);
    httpd_resp_set_status(req, status);
    httpd_resp_set_type(req, "text/plain");
    return httpd_resp_sendstr(req, msg);
}

static bool signature_ok(const uint8_t hash[32], const uint8_t *trailer)
{
    if (memcmp(trailer, FW_MAGIC, 8) != 0) return false;
    size_t n = trailer[8] | (trailer[9] << 8);
    if (n == 0 || n > FW_TRAILER - 10) return false;
    mbedtls_pk_context pk;
    mbedtls_pk_init(&pk);
    bool ok = mbedtls_pk_parse_public_key(&pk, (const unsigned char *)pub_start,
                                          pub_end - pub_start) == 0 &&
              mbedtls_pk_verify(&pk, MBEDTLS_MD_SHA256, hash, 32, trailer + 10, n) == 0;
    mbedtls_pk_free(&pk);
    return ok;
}

static esp_err_t update_post(httpd_req_t *req)
{
    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    size_t total = req->content_len;
    if (s_updating) return fail(req, "409 Conflict", "an update is already running");
    if (!part) return fail(req, "500 Internal Server Error", "no spare app slot");
    if (total < 4096 + FW_TRAILER || total - FW_TRAILER > part->size)
        return fail(req, "400 Bad Request", "not a DAC8 firmware file (size)");
    const size_t img_len = total - FW_TRAILER;
    const size_t desc_end = sizeof(esp_image_header_t) + sizeof(esp_image_segment_header_t)
                          + sizeof(esp_app_desc_t);

    uint8_t *buf = malloc(4096);
    uint8_t *head = malloc(desc_end);
    mbedtls_sha256_context sha;
    uint8_t trailer[FW_TRAILER], hash[32];
    esp_ota_handle_t ota = 0;
    const char *err = NULL, *status = "400 Bad Request";
    if (!buf || !head) { free(buf); free(head); return fail(req, "500 Internal Server Error", "no memory"); }

    // Still on trial (first minute after an update): it booted and took this
    // upload, so it is good enough to come back to -- and esp_ota_begin()
    // refuses to start while the running image is unconfirmed.
    esp_ota_img_states_t st;
    if (esp_ota_get_state_partition(esp_ota_get_running_partition(), &st) == ESP_OK &&
        st == ESP_OTA_IMG_PENDING_VERIFY)
        esp_ota_mark_app_valid_cancel_rollback();

    s_updating = true;
    jb_set_mute(true);
    vTaskDelay(pdMS_TO_TICKS(30));       // the DMA ring plays out to silence
    ESP_LOGW(TAG, "update: %u bytes to %s", (unsigned)total, part->label);
    mbedtls_sha256_init(&sha);
    mbedtls_sha256_starts(&sha, 0);
    if (esp_ota_begin(part, OTA_WITH_SEQUENTIAL_WRITES, &ota) != ESP_OK) {
        err = "could not open the spare app slot"; status = "500 Internal Server Error";
    }

    int timeouts = 0;
    for (size_t got = 0; !err && got < total; ) {
        int n = httpd_req_recv(req, (char *)buf, total - got < 4096 ? total - got : 4096);
        if (n == HTTPD_SOCK_ERR_TIMEOUT && ++timeouts < 3) continue;
        if (n <= 0) { err = "upload interrupted"; break; }
        timeouts = 0;
        if (got == 0 && (uint8_t)buf[0] != ESP_IMAGE_HEADER_MAGIC) { err = "not a DAC8 firmware file"; break; }
        size_t img_n = got < img_len ? (img_len - got < (size_t)n ? img_len - got : (size_t)n) : 0;
        if (got < desc_end)
            memcpy(head + got, buf, desc_end - got < (size_t)n ? desc_end - got : (size_t)n);
        if (img_n) {
            mbedtls_sha256_update(&sha, buf, img_n);
            if (esp_ota_write(ota, buf, img_n) != ESP_OK) {
                err = "flash write failed"; status = "500 Internal Server Error"; break;
            }
        }
        if ((size_t)n > img_n) memcpy(trailer + (got + img_n - img_len), buf + img_n, n - img_n);
        got += n;
        if (got >= desc_end && got - n < desc_end) {
            // Same key signs only DAC8 builds today; check the project anyway.
            const esp_app_desc_t *d = (const esp_app_desc_t *)
                (head + sizeof(esp_image_header_t) + sizeof(esp_image_segment_header_t));
            const esp_image_header_t *h = (const esp_image_header_t *)head;
            unsigned rev = efuse_hal_chip_revision();
            // Either DAC8 firmware: this AVB/Milan one (avb-rx-8ch) or the
            // AoIP one (aoip-rx-8ch, ../esp32p4-aoip-rx). Same board, same partition
            // table, same signing key: a DAC8 switches network by web upload,
            // and "Go back" returns to the other one.
            if (head[0] != ESP_IMAGE_HEADER_MAGIC || d->magic_word != ESP_APP_DESC_MAGIC_WORD ||
                (strncmp(d->project_name, "aoip-rx-8ch", sizeof(d->project_name)) != 0 &&
                 strncmp(d->project_name, "avb-rx-8ch", sizeof(d->project_name)) != 0))
                err = "not a DAC8 firmware file";
            else if (rev < h->min_chip_rev_full || rev > h->max_chip_rev_full)
                err = "firmware is for another chip revision";
            else
                ESP_LOGW(TAG, "update: version %.32s", d->version);
        }
    }
    mbedtls_sha256_finish(&sha, hash);
    mbedtls_sha256_free(&sha);

    if (!err && !signature_ok(hash, trailer)) { err = "signature does not match"; status = "403 Forbidden"; }
    if (!err && esp_ota_end(ota) != ESP_OK) { err = "image check failed"; ota = 0; }
    else if (!err) ota = 0;
    if (!err && esp_ota_set_boot_partition(part) != ESP_OK) {
        err = "could not select the new image"; status = "500 Internal Server Error";
    }
    if (ota) esp_ota_abort(ota);
    // A refused image must not stay bootable: "Go back" boots whatever is in
    // the spare slot, and that has to be firmware that was verified.
    if (err && esp_partition_erase_range(part, 0, part->erase_size) != ESP_OK)
        ESP_LOGE(TAG, "could not wipe %s", part->label);
    if (err) read_other_version();
    free(buf);
    free(head);

    if (err) {
        jb_set_mute(false);
        s_updating = false;
        return fail(req, status, err);
    }
    ESP_LOGW(TAG, "update: written and verified -- restarting");
    httpd_resp_sendstr(req, "ok, restarting");
    xTaskCreatePinnedToCore(restart_task, "restart", 2048, NULL, AP_PRIO_CONTROL, NULL, AP_CORE_CONTROL);
    return ESP_OK;
}

static esp_err_t previous_post(httpd_req_t *req)
{
    const esp_partition_t *p = esp_ota_get_next_update_partition(NULL);
    esp_app_desc_t d;
    if (s_updating) return fail(req, "409 Conflict", "an update is running");
    if (!p || esp_ota_get_partition_description(p, &d) != ESP_OK)
        return fail(req, "404 Not Found", "no previous firmware");
    if (esp_ota_set_boot_partition(p) != ESP_OK)
        return fail(req, "500 Internal Server Error", "the previous firmware is not valid");
    ESP_LOGW(TAG, "booting the previous firmware %s from %s", d.version, p->label);
    s_updating = true;
    jb_set_mute(true);
    httpd_resp_sendstr(req, "ok, restarting");
    xTaskCreatePinnedToCore(restart_task, "restart", 2048, NULL, AP_PRIO_CONTROL, NULL, AP_CORE_CONTROL);
    return ESP_OK;
}

// A new image runs on trial (rollback): it keeps the slot once it has run
// for a minute AND this page has been reached since then -- the page is the
// only way back to the AoIP firmware without USB. Until then a reset or power
// cycle boots the previous firmware again.
static void confirm_task(void *arg)
{
    esp_ota_img_states_t st;
    const esp_partition_t *run = esp_ota_get_running_partition();
    if (esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY) {
        ESP_LOGW(TAG, "new firmware on trial: confirmed once the web page is reached after 60 s");
        vTaskDelay(pdMS_TO_TICKS(60000));
        const uint32_t hits = s_status_hits;
        while (s_status_hits == hits) vTaskDelay(pdMS_TO_TICKS(1000));
        esp_ota_mark_app_valid_cancel_rollback();
        ESP_LOGW(TAG, "new firmware confirmed");
    }
    vTaskDelete(NULL);
}

esp_err_t web_start(void)
{
    httpd_handle_t h = NULL;
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.core_id = AP_CORE_CONTROL;
    cfg.task_priority = AP_PRIO_CONTROL;
    cfg.stack_size = 8192;
    cfg.max_open_sockets = 5;
    cfg.lru_purge_enable = true;
    cfg.recv_wait_timeout = 10;
    cfg.send_wait_timeout = 10;
    read_other_version();
    esp_err_t e = httpd_start(&h, &cfg);
    if (e != ESP_OK) return e;
    static const httpd_uri_t uris[] = {
        { .uri = "/",             .method = HTTP_GET,  .handler = page_get },
        { .uri = "/api/status",   .method = HTTP_GET,  .handler = status_get },
        { .uri = "/api/volume",   .method = HTTP_POST, .handler = volume_post },
        { .uri = "/api/update",   .method = HTTP_POST, .handler = update_post },
        { .uri = "/api/previous", .method = HTTP_POST, .handler = previous_post },
        { .uri = "/api/transit",  .method = HTTP_GET,  .handler = transit_get },
    };
    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++)
        httpd_register_uri_handler(h, &uris[i]);
    xTaskCreatePinnedToCore(confirm_task, "fw_confirm", 3072, NULL, 1, NULL, AP_CORE_CONTROL);
    ESP_LOGI(TAG, "web page on port 80, firmware %s", esp_app_get_description()->version);
    return ESP_OK;
}
