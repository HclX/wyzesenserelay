#include "ows_fetch.h"

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cjtag_task.h"
#include "esp_crt_bundle.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "mbedtls/sha256.h"
#include "miniz.h"
#include "sbl.h"

#define OWS_REPO_URL      "https://github.com/HclX/openwyzesense/releases"
#define RELAY_REPO_URL    "https://github.com/HclX/wyzesenserelay/releases"
#define MAX_MANIFEST_SIZE 16384u
#define MAX_BOOT_SIZE     SBL_SLOT_A                 // 4096 B
#define MAX_SLOT_SIZE     (SBL_SLOT_B - SBL_SLOT_A)  // 57344 B (56 KB)
#define MAX_ZIP_COMP_SIZE 61440u

static const char *TAG = "ows_fetch";

static uint16_t le16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

#define REDIR_LOC_CAP 2048u

typedef struct {
    char *location;
    size_t cap;
} redir_ctx_t;

static esp_err_t http_ev_handler(esp_http_client_event_t *evt)
{
    if (evt->event_id == HTTP_EVENT_ON_HEADER && evt->user_data && evt->header_key && evt->header_value) {
        if (strcasecmp(evt->header_key, "Location") == 0) {
            redir_ctx_t *rc = (redir_ctx_t *)evt->user_data;
            if (rc->location && rc->cap) {
                snprintf(rc->location, rc->cap, "%s", evt->header_value);
            }
        }
    }
    return ESP_OK;
}

// Open an HTTPS GET stream, following up to 5 HTTP redirects (GitHub -> release-assets.githubusercontent.com).
static esp_http_client_handle_t https_open_stream(const char *url, redir_ctx_t *rc, int *status_out, char *err,
                                                  size_t err_cap)
{
    rc->location = malloc(REDIR_LOC_CAP);
    rc->cap = rc->location ? REDIR_LOC_CAP : 0;
    if (!rc->location) {
        snprintf(err, err_cap, "out of memory for redirect buffer");
        return NULL;
    }
    rc->location[0] = '\0';
    esp_http_client_config_t cfg = {
        .url = url,
        .timeout_ms = 20000,
        .buffer_size = 4096,
        .buffer_size_tx = 3072,
        .crt_bundle_attach = esp_crt_bundle_attach,
        .event_handler = http_ev_handler,
        .user_data = rc,
        .disable_auto_redirect = true,
        .user_agent = "OpenWyzeSense-Station",
    };
    esp_http_client_handle_t c = esp_http_client_init(&cfg);
    if (!c) {
        free(rc->location);
        rc->location = NULL;
        snprintf(err, err_cap, "http client init failed");
        return NULL;
    }
    for (int hop = 0; hop < 6; hop++) {
        rc->location[0] = '\0';
        esp_err_t e = esp_http_client_open(c, 0);
        if (e != ESP_OK) {
            snprintf(err, err_cap, "HTTPS connect failed (%s)", esp_err_to_name(e));
            esp_http_client_cleanup(c);
            free(rc->location);
            rc->location = NULL;
            return NULL;
        }
        (void)esp_http_client_fetch_headers(c);
        int status = esp_http_client_get_status_code(c);
        if (status_out) {
            *status_out = status;
        }
        if ((status == 301 || status == 302 || status == 303 || status == 307 || status == 308) && rc->location[0]) {
            esp_http_client_close(c);
            esp_http_client_set_url(c, rc->location);
            continue;
        }
        if (status != 200) {
            snprintf(err, err_cap, "HTTP %d fetching %.80s", status, url);
            esp_http_client_close(c);
            esp_http_client_cleanup(c);
            free(rc->location);
            rc->location = NULL;
            return NULL;
        }
        return c;
    }
    snprintf(err, err_cap, "too many redirects");
    esp_http_client_close(c);
    esp_http_client_cleanup(c);
    free(rc->location);
    rc->location = NULL;
    return NULL;
}

static void https_close_stream(esp_http_client_handle_t c, redir_ctx_t *rc)
{
    if (c) {
        esp_http_client_close(c);
        esp_http_client_cleanup(c);
    }
    free(rc->location);
    rc->location = NULL;
}

static bool http_read_exact(esp_http_client_handle_t c, uint8_t *buf, size_t n)
{
    size_t got = 0;
    while (got < n) {
        int r = esp_http_client_read(c, (char *)buf + got, (int)(n - got));
        if (r <= 0) {
            return false;
        }
        got += (size_t)r;
    }
    return true;
}

static bool http_skip_exact(esp_http_client_handle_t c, size_t n)
{
    uint8_t tmp[512];
    size_t left = n;
    while (left > 0) {
        size_t chunk = left < sizeof tmp ? left : sizeof tmp;
        int r = esp_http_client_read(c, (char *)tmp, (int)chunk);
        if (r <= 0) {
            return false;
        }
        left -= (size_t)r;
    }
    return true;
}

static bool https_download_buf(const char *url, uint8_t *buf, size_t cap, size_t *len_out, char *err, size_t err_cap)
{
    redir_ctx_t rc;
    esp_http_client_handle_t c = https_open_stream(url, &rc, NULL, err, err_cap);
    if (!c) {
        return false;
    }
    size_t total = 0;
    for (;;) {
        if (total >= cap) {
            snprintf(err, err_cap, "response exceeds %u bytes", (unsigned)cap);
            https_close_stream(c, &rc);
            return false;
        }
        int r = esp_http_client_read(c, (char *)buf + total, (int)(cap - total));
        if (r < 0) {
            snprintf(err, err_cap, "HTTPS read error");
            https_close_stream(c, &rc);
            return false;
        }
        if (r == 0) {
            break;
        }
        total += (size_t)r;
    }
    https_close_stream(c, &rc);
    *len_out = total;
    return true;
}

// Extract the string value of `"version": "..."` from manifest.json.
static bool parse_manifest_version(const char *json, char *ver_out, size_t cap)
{
    const char *p = strstr(json, "\"version\"");
    if (!p) {
        return false;
    }
    p = strchr(p + 9, ':');
    if (!p) {
        return false;
    }
    p = strchr(p + 1, '"');
    if (!p) {
        return false;
    }
    p++;
    const char *end = strchr(p, '"');
    if (!end || (size_t)(end - p) >= cap || end == p) {
        return false;
    }
    memcpy(ver_out, p, (size_t)(end - p));
    ver_out[end - p] = '\0';
    return true;
}

// Stream-extract ONLY the tiny (~580 B) boot selector binary from ows-flash-bundle-<v>.zip over HTTPS using ROM miniz.
// (Slot A is fetched uncompressed directly from the standalone ows-ota-sensor-*-slot-a-*.img asset to avoid any 56 KB
// RAM buffer on classic ESP32.)
static bool extract_boot_from_zip(const char *zip_url, const char *want_boot, uint8_t *boot_out, size_t *boot_len,
                                  char *err, size_t err_cap)
{
    redir_ctx_t rc;
    esp_http_client_handle_t c = https_open_stream(zip_url, &rc, NULL, err, err_cap);
    if (!c) {
        return false;
    }
    bool got_boot = false;
    uint8_t lfh[30];
    char name[160];

    while (!got_boot) {
        if (!http_read_exact(c, lfh, sizeof lfh)) {
            break;
        }
        uint32_t sig = le32(lfh);
        if (sig != 0x04034B50u) {
            break;
        }
        uint16_t flags = le16(lfh + 6);
        uint16_t method = le16(lfh + 8);
        uint32_t comp_sz = le32(lfh + 18);
        uint32_t uncomp_sz = le32(lfh + 22);
        uint16_t name_len = le16(lfh + 26);
        uint16_t extra_len = le16(lfh + 28);

        if ((flags & 0x0008u) != 0) {
            snprintf(err, err_cap, "ZIP entry uses streaming data descriptor (unsupported)");
            break;
        }
        size_t read_name = name_len < sizeof name - 1 ? name_len : sizeof name - 1;
        if ((read_name > 0 && !http_read_exact(c, (uint8_t *)name, read_name)) ||
            (name_len > read_name && !http_skip_exact(c, name_len - read_name)) ||
            (extra_len > 0 && !http_skip_exact(c, extra_len))) {
            snprintf(err, err_cap, "truncated ZIP header");
            break;
        }
        name[read_name] = '\0';

        if (strcmp(name, want_boot) != 0) {
            if (!http_skip_exact(c, comp_sz)) {
                snprintf(err, err_cap, "truncated ZIP entry %s", name);
                break;
            }
            continue;
        }

        if (uncomp_sz == 0 || uncomp_sz > MAX_BOOT_SIZE || comp_sz > MAX_BOOT_SIZE) {
            snprintf(err, err_cap, "ZIP boot entry size out of range (%" PRIu32 " B)", uncomp_sz);
            break;
        }
        if (method == 0) {  // STORED
            if (comp_sz != uncomp_sz || !http_read_exact(c, boot_out, uncomp_sz)) {
                snprintf(err, err_cap, "failed reading stored ZIP entry %s", name);
                break;
            }
        } else if (method == 8) {  // DEFLATE (heap-allocated tinfl_decompressor to keep httpd stack small)
            uint8_t *comp = malloc(comp_sz);
            tinfl_decompressor *decomp = malloc(sizeof *decomp);
            if (!comp || !decomp) {
                free(comp);
                free(decomp);
                snprintf(err, err_cap, "out of memory for ZIP boot entry (%u B)", (unsigned)comp_sz);
                break;
            }
            bool ok = http_read_exact(c, comp, comp_sz);
            tinfl_status st = TINFL_STATUS_FAILED;
            size_t in_sz = comp_sz, out_sz = uncomp_sz;
            if (ok) {
                tinfl_init(decomp);
                st = tinfl_decompress(decomp, comp, &in_sz, boot_out, boot_out, &out_sz,
                                      TINFL_FLAG_USING_NON_WRAPPING_OUTPUT_BUF);
            }
            free(decomp);
            free(comp);
            if (!ok || st != TINFL_STATUS_DONE || out_sz != uncomp_sz) {
                snprintf(err, err_cap, "deflate decompression failed for %s (st=%d)", name, (int)st);
                break;
            }
        } else {
            snprintf(err, err_cap, "unsupported ZIP compression method %u for %s", method, name);
            break;
        }

        *boot_len = uncomp_sz;
        got_boot = true;
        ESP_LOGI(TAG, "Extracted %s (%u B)", name, (unsigned)uncomp_sz);
    }

    https_close_stream(c, &rc);
    if (!got_boot) {
        if (!err[0]) {
            snprintf(err, err_cap, "missing %s in release ZIP", want_boot);
        }
        return false;
    }
    return true;
}

// Stream slot A directly from HTTPS into cjtag_task_stage_feed() in 4 KB chunks (zero 56 KB RAM buffer!),
// verifying the OWSI header + running IEEE CRC-32 on the fly and padding to 56 KB + 4 KB blank Slot B page.
static bool stream_slot_a_to_stage(const char *slot_url, char *err, size_t err_cap)
{
    redir_ctx_t rc;
    esp_http_client_handle_t c = https_open_stream(slot_url, &rc, NULL, err, err_cap);
    if (!c) {
        return false;
    }
    uint8_t *buf = malloc(SBL_PAGE);
    if (!buf) {
        https_close_stream(c, &rc);
        snprintf(err, err_cap, "out of memory for 4 KB stream buffer");
        return false;
    }

    bool ok = true;
    size_t total = 0;
    uint32_t img_sz = 0, want_crc = 0, hdr_slot = 0;
    uint32_t run_crc = 0xFFFFFFFFu;

    while (total < MAX_SLOT_SIZE) {
        size_t fill = 0;
        bool eof = false;
        while (fill < SBL_PAGE) {
            int r = esp_http_client_read(c, (char *)buf + fill, (int)(SBL_PAGE - fill));
            if (r < 0) {
                snprintf(err, err_cap, "HTTPS read error at %u B", (unsigned)(total + fill));
                ok = false;
                break;
            }
            if (r == 0) {
                eof = true;
                break;
            }
            fill += (size_t)r;
        }
        if (!ok) {
            break;
        }
        if (total == 0) {
            if (fill < 0x108 || memcmp(buf, "OWSI", 4) != 0) {
                snprintf(err, err_cap, "downloaded slot A invalid (missing OWSI header)");
                ok = false;
                break;
            }
            img_sz = le32(buf + 12);
            want_crc = le32(buf + 16);
            hdr_slot = le32(buf + 20);
            if (hdr_slot != 0 && hdr_slot != 0xFFFFFFFFu) {
                snprintf(err, err_cap, "slot A header stamped for wrong slot (%" PRIu32 ")", hdr_slot);
                ok = false;
                break;
            }
            run_crc = sbl_crc32_update(run_crc, buf + 0x100, fill - 0x100);
        } else if (fill > 0) {
            run_crc = sbl_crc32_update(run_crc, buf, fill);
        }

        if (fill > 0) {
            if (fill < SBL_PAGE) {
                memset(buf + fill, 0xFF, SBL_PAGE - fill);
            }
            if (!cjtag_task_stage_feed(buf, SBL_PAGE)) {
                snprintf(err, err_cap, "flash stage write failed at page %u", (unsigned)(1 + total / SBL_PAGE));
                ok = false;
                break;
            }
            total += fill;
        }
        if (eof) {
            break;
        }
    }
    https_close_stream(c, &rc);

    if (ok) {
        uint32_t got_crc = ~run_crc;
        if (total < 0x108 || img_sz != total - 0x100 || got_crc != want_crc) {
            snprintf(err, err_cap, "slot A CRC32/size mismatch (got %08" PRIX32 ", want %08" PRIX32 ")", got_crc,
                     want_crc);
            ok = false;
        }
    }

    // Pad remaining Slot A pages (up to 56 KB) + Page 15 (blank 0xFF Slot B header page)
    if (ok) {
        size_t pages_written = (total + SBL_PAGE - 1u) / SBL_PAGE;
        size_t slot_pages = MAX_SLOT_SIZE / SBL_PAGE;  // 14 pages
        memset(buf, 0xFF, SBL_PAGE);
        for (size_t p = pages_written; ok && p <= slot_pages; p++) {  // <= includes Page 15 (Slot B header)
            ok = cjtag_task_stage_feed(buf, SBL_PAGE);
        }
    }

    free(buf);
    return ok;
}

static bool valid_sensor_model(const char *s)
{
    return s && (!strcmp(s, "contact-v1") || !strcmp(s, "motion-v1") || !strcmp(s, "leak-v2") ||
                 !strcmp(s, "climate-v2") || !strcmp(s, "motion-v2") || !strcmp(s, "contact-v2"));
}

bool ows_fetch_stage_release(const char *sensor, const char *version, bool wipe_nv, char *msg, size_t msg_cap)
{
    msg[0] = '\0';
    if (!valid_sensor_model(sensor)) {
        snprintf(msg, msg_cap,
                 "unknown sensor model (expected contact-v1, motion-v1, leak-v2, climate-v2, motion-v2, contact-v2)");
        return false;
    }

    // 1. Download manifest.json from latest or specified tag
    char url[256];
    if (!version || !version[0] || strcasecmp(version, "latest") == 0) {
        snprintf(url, sizeof url, "%s/latest/download/manifest.json", OWS_REPO_URL);
    } else {
        char tag[32];
        if (version[0] == 'v' || version[0] == 'V') {
            snprintf(tag, sizeof tag, "%s", version);
        } else {
            snprintf(tag, sizeof tag, "v%s", version);
        }
        snprintf(url, sizeof url, "%s/download/%s/manifest.json", OWS_REPO_URL, tag);
    }

    char *manifest = malloc(MAX_MANIFEST_SIZE + 1);
    if (!manifest) {
        snprintf(msg, msg_cap, "out of memory allocating manifest buffer");
        return false;
    }
    size_t mlen = 0;
    bool ok = https_download_buf(url, (uint8_t *)manifest, MAX_MANIFEST_SIZE, &mlen, msg, msg_cap);
    if (!ok) {
        free(manifest);
        return false;
    }
    manifest[mlen] = '\0';

    char ver[32] = "";
    if (!parse_manifest_version(manifest, ver, sizeof ver)) {
        free(manifest);
        snprintf(msg, msg_cap, "could not parse version from manifest.json");
        return false;
    }
    char zip_name[64];
    snprintf(zip_name, sizeof zip_name, "ows-flash-bundle-%s.zip", ver);
    bool is_zip_release = (strstr(manifest, zip_name) != NULL);
    free(manifest);

    // 2. Fetch ONLY the tiny (~580 B) boot selector into a 4 KB buffer
    uint8_t *boot = malloc(MAX_BOOT_SIZE);
    if (!boot) {
        snprintf(msg, msg_cap, "out of memory allocating boot buffer");
        return false;
    }
    memset(boot, 0xFF, MAX_BOOT_SIZE);
    size_t boot_len = 0;

    if (is_zip_release) {
        char zip_url[256], want_boot[96];
        snprintf(zip_url, sizeof zip_url, "%s/download/%s/%s", OWS_REPO_URL, ver, zip_name);
        snprintf(want_boot, sizeof want_boot, "firmware/ows-flash-sensor-%s-boot-%s.bin", sensor, ver);
        ESP_LOGI(TAG, "Fetching %s (%s) boot from ZIP bundle %s", sensor, ver, zip_name);
        ok = extract_boot_from_zip(zip_url, want_boot, boot, &boot_len, msg, msg_cap);
    } else {
        char boot_url[256];
        snprintf(boot_url, sizeof boot_url, "%s/download/%s/ows-sensor-%s-boot-%s.bin", OWS_REPO_URL, ver, sensor, ver);
        ESP_LOGI(TAG, "Fetching %s (%s) loose boot asset", sensor, ver);
        ok = https_download_buf(boot_url, boot, MAX_BOOT_SIZE, &boot_len, msg, msg_cap);
    }
    if (ok && boot_len < 8) {
        snprintf(msg, msg_cap, "downloaded boot selector too short (%u B)", (unsigned)boot_len);
        ok = false;
    }
    if (!ok) {
        free(boot);
        return false;
    }

    // 3. Erase STAGE_OFF, write Page 0 (boot selector), and free boot buffer BEFORE opening Slot A HTTPS stream
    ok = cjtag_task_stage_begin(wipe_nv, false, false, msg, msg_cap);
    if (!ok) {
        free(boot);
        return false;
    }
    char label[64];
    snprintf(label, sizeof label, "%s %s", sensor, ver);
    cjtag_task_stage_set_name(label);

    ok = cjtag_task_stage_feed(boot, SBL_PAGE);
    free(boot);

    // 4. Stream standalone Slot A directly into flash (pages 1..14 + blank Page 15) — zero 56 KB RAM buffer!
    if (ok) {
        char slot_url[256];
        if (is_zip_release) {
            snprintf(slot_url, sizeof slot_url, "%s/download/%s/ows-ota-sensor-%s-slot-a-%s.img", OWS_REPO_URL, ver,
                     sensor, ver);
        } else {
            snprintf(slot_url, sizeof slot_url, "%s/download/%s/ows-sensor-%s-slot-a-%s.img", OWS_REPO_URL, ver, sensor,
                     ver);
        }
        ESP_LOGI(TAG, "Streaming %s (%s) slot A directly to flash", sensor, ver);
        ok = stream_slot_a_to_stage(slot_url, msg, msg_cap);
    }
    if (!ok) {
        char dummy[128];
        (void)cjtag_task_stage_end(false, CJTAG_TRANSPORT_CJTAG, false, dummy, sizeof dummy);
        return false;
    }
    return cjtag_task_stage_end(true, CJTAG_TRANSPORT_CJTAG, false, msg, msg_cap);
}

// --- Self-OTA from HclX/wyzesenserelay GitHub Releases ---

static bool parse_json_str_after(const char *from, const char *key, char *out, size_t cap)
{
    char pat[32];
    snprintf(pat, sizeof pat, "\"%s\"", key);
    const char *p = strstr(from, pat);
    if (!p) {
        return false;
    }
    p = strchr(p + strlen(pat), ':');
    if (!p) {
        return false;
    }
    p = strchr(p + 1, '"');
    if (!p) {
        return false;
    }
    p++;
    const char *end = strchr(p, '"');
    if (!end || end == p || (size_t)(end - p) >= cap) {
        return false;
    }
    memcpy(out, p, (size_t)(end - p));
    out[end - p] = '\0';
    return true;
}

static size_t parse_json_size_after(const char *from, const char *key)
{
    char pat[32];
    snprintf(pat, sizeof pat, "\"%s\"", key);
    const char *p = strstr(from, pat);
    if (!p) {
        return 0;
    }
    p = strchr(p + strlen(pat), ':');
    return p ? (size_t)strtoul(p + 1, NULL, 10) : 0;
}

bool ows_fetch_check_relay_release(const char *version, relay_release_info_t *out, char *err, size_t err_cap)
{
    memset(out, 0, sizeof *out);
    err[0] = '\0';
    char url[256];
    if (!version || !version[0] || strcasecmp(version, "latest") == 0) {
        snprintf(url, sizeof url, "%s/latest/download/manifest.json", RELAY_REPO_URL);
    } else {
        char tag[32];
        if (version[0] == 'v' || version[0] == 'V') {
            snprintf(tag, sizeof tag, "%s", version);
        } else {
            snprintf(tag, sizeof tag, "v%s", version);
        }
        snprintf(url, sizeof url, "%s/download/%s/manifest.json", RELAY_REPO_URL, tag);
    }
    char *manifest = malloc(MAX_MANIFEST_SIZE + 1);
    if (!manifest) {
        snprintf(err, err_cap, "out of memory");
        return false;
    }
    size_t mlen = 0;
    if (!https_download_buf(url, (uint8_t *)manifest, MAX_MANIFEST_SIZE, &mlen, err, err_cap)) {
        free(manifest);
        return false;
    }
    manifest[mlen] = '\0';
    if (!parse_manifest_version(manifest, out->version, sizeof out->version)) {
        free(manifest);
        snprintf(err, err_cap, "could not parse version from relay manifest.json");
        return false;
    }
#if CONFIG_IDF_TARGET_ESP32S3
    snprintf(out->file, sizeof out->file, "ows-relay-esp32s3-ota-%s.bin", out->version);
#else
    snprintf(out->file, sizeof out->file, "ows-relay-esp32-ota-%s.bin", out->version);
#endif
    const char *entry = strstr(manifest, out->file);
    if (!entry) {
        free(manifest);
        snprintf(err, err_cap, "release %s has no %s", out->version, out->file);
        return false;
    }
    if (!parse_json_str_after(entry, "sha256", out->sha256, sizeof out->sha256) || strlen(out->sha256) != 64) {
        free(manifest);
        snprintf(err, err_cap, "missing sha256 for %s in manifest.json", out->file);
        return false;
    }
    out->size = parse_json_size_after(entry, "size");
    free(manifest);
    return true;
}

bool ows_fetch_ota_relay_release(const char *version, char *msg, size_t msg_cap)
{
    relay_release_info_t info;
    if (!ows_fetch_check_relay_release(version, &info, msg, msg_cap)) {
        return false;
    }
    const esp_partition_t *next = esp_ota_get_next_update_partition(NULL);
    esp_ota_handle_t ota_h = 0;
    if (!next || esp_ota_begin(next, OTA_SIZE_UNKNOWN, &ota_h) != ESP_OK) {
        snprintf(msg, msg_cap, "no OTA partition available");
        return false;
    }

    char url[256];
    snprintf(url, sizeof url, "%s/download/%s/%s", RELAY_REPO_URL, info.version, info.file);
    ESP_LOGI(TAG, "Starting online OTA: %s (%u B)", info.file, (unsigned)info.size);

    redir_ctx_t rc;
    esp_http_client_handle_t c = https_open_stream(url, &rc, NULL, msg, msg_cap);
    if (!c) {
        esp_ota_abort(ota_h);
        return false;
    }

    uint8_t *buf = malloc(4096);
    if (!buf) {
        https_close_stream(c, &rc);
        esp_ota_abort(ota_h);
        snprintf(msg, msg_cap, "out of memory");
        return false;
    }

    mbedtls_sha256_context sha;
    mbedtls_sha256_init(&sha);
    mbedtls_sha256_starts(&sha, 0);

    size_t total = 0;
    bool ok = true;
    for (;;) {
        int r = esp_http_client_read(c, (char *)buf, 4096);
        if (r < 0) {
            snprintf(msg, msg_cap, "HTTPS download error after %u bytes", (unsigned)total);
            ok = false;
            break;
        }
        if (r == 0) {
            break;
        }
        mbedtls_sha256_update(&sha, buf, (size_t)r);
        if (esp_ota_write(ota_h, buf, (size_t)r) != ESP_OK) {
            snprintf(msg, msg_cap, "esp_ota_write failed at %u bytes", (unsigned)total);
            ok = false;
            break;
        }
        total += (size_t)r;
    }
    free(buf);
    https_close_stream(c, &rc);

    uint8_t digest[32];
    mbedtls_sha256_finish(&sha, digest);
    mbedtls_sha256_free(&sha);

    char hex[65];
    for (int i = 0; i < 32; i++) {
        snprintf(hex + i * 2, 3, "%02x", digest[i]);
    }
    if (ok && (total == 0 || (info.size > 0 && total != info.size))) {
        snprintf(msg, msg_cap, "download size mismatch (%u != %u)", (unsigned)total, (unsigned)info.size);
        ok = false;
    }
    if (ok && strcasecmp(hex, info.sha256) != 0) {
        snprintf(msg, msg_cap, "SHA-256 mismatch (got %.16s..., want %.16s...)", hex, info.sha256);
        ok = false;
    }
    if (!ok) {
        esp_ota_abort(ota_h);
        return false;
    }
    if (esp_ota_end(ota_h) != ESP_OK || esp_ota_set_boot_partition(next) != ESP_OK) {
        snprintf(msg, msg_cap, "not a valid ESP32 OTA image");
        return false;
    }
    snprintf(msg, msg_cap, "updated to %s (%u B, SHA-256 verified); restarting (rolls back unless Wi-Fi joins)",
             info.version, (unsigned)total);
    return true;
}
