#include "cjtag_task.h"

#include <ctype.h>
#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_private/gpio.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "mbedtls/sha256.h"
#include "nvs.h"
#include "pins.h"
#include "sbl.h"
#include "sblprobe.h"
#include "settings.h"

#define SBL_UART UART_NUM_2

// Inactive OTA partition (1.5 MB = 0x180000 = 384 x 4 KB sectors) layout:
//   0x00000..0x1FFFF  (32 sectors = 128 KB): Staging region for target firmware (pages 0-29)
//   0x20000..0x5FFFF  (64 sectors = 256 KB): 64 sensor dump manifests (1 sector each: header + 1 KB FCFG1 + exported flag)
//   0x60000..0x17FFFF (288 sectors = 1152 KB): Content-addressed 4 KB page pool (SHA-256 deduped; all-FF pages use 0 sectors)
#define STAGE_OFF            0x00000u
#define STAGE_SIZE           0x20000u
#define STAGE_HDR_OFF        0x1E000u     // 4 KB sector inside STAGE_SIZE (pages 0-29 end at 0x1E000)
#define STAGE_HDR_MAGIC      0x47415453u  // "STAG"
#define STAGE_HDR_VER        1u
#define MANIFEST_BASE_OFF    0x20000u
#define MANIFEST_SLOT_SIZE   0x1000u
#define MANIFEST_FCFG1_OFF   0x400u
#define MANIFEST_EXP_OFF     0x800u
#define POOL_BASE_OFF        0x60000u
#define POOL_SLOT_SIZE       0x1000u
#define POOL_SLOT_BLANK      0xFFFFu      // sentinel for an all-0xFF 4 KB page (zero pool sectors used)
#define DUMP_MANIFEST_MAGIC  0x54534143u  // "CAST"
#define DUMP_MANIFEST_VER    2u
#define DUMP_EXPORTED_MAGIC  0x50584501u  // "EXP\x01"
#define BL_CONFIG_ENABLE_SBL 0xC5FE01C5u

static const char *TAG = "station";

typedef enum {
    STATE_IDLE = 0,
    STATE_ARMED,
    STATE_RUNNING,
    STATE_SLIPPED,
    STATE_DONE,
    STATE_ERROR,
} task_state_t;

typedef enum {
    PHASE_NONE = 0,
    PHASE_DUMP,
    PHASE_REPAIR,
    PHASE_FLASH,
} run_phase_t;

typedef struct {
    int tck_pin;
    int tms_pin;
} esp_pin_ctx_t;

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t bytes;
    uint32_t pages;
    uint8_t wipe_nv;
    uint8_t reserved[3];
    char name[64];
    char model[16];
} stage_hdr_t;

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t seq;
    uint64_t ieee_mac;
    uint32_t user_id;
    uint32_t bl_config;
    char mac[9];
    uint8_t flags;
    uint8_t reserved[6];
    uint16_t page_slot[CJTAG_TOTAL_PAGES];
} dump_manifest_t;

typedef struct {
    uint64_t ieee_mac;  // 0 if imported by 8-char ASCII MAC only
    char mac[8];        // 8-char uppercase hex MAC (not NUL-terminated)
} backup_entry_t;

typedef struct {
    bool valid;
    bool has_ccfg_mac;
    bool has_p29_mac;
    bool ccfg_mac_blank;
    uint8_t sbl_state;  // 0=unknown, 1=ok, 2=enable_no_erase (1->0), 3=needs_erase
    bool in_history;
    int cached_slot;
} sensor_health_t;

static SemaphoreHandle_t lock;
static const esp_partition_t *page_part;
static bool stage_erased;
static uint8_t scratch_page[CJTAG_PAGE];
static uint8_t fcfg1_buf[CJTAG_FCFG1_SIZE];

// Persistent dump cache metadata (scanned from inactive OTA partition at boot)
static station_dump_info_t dump_slots[STATION_DUMP_SLOTS];
static uint32_t dump_seq_next = 1;
static int active_dump_slot = -1;
static bool active_dump_erased;
static uint16_t active_dump_pages[CJTAG_TOTAL_PAGES];
static bool pool_valid[STATION_POOL_SLOTS];
static uint8_t pool_hash[STATION_POOL_SLOTS][16];  // 128-bit SHA-256 prefix (verified byte-for-byte on hit)
static uint8_t pool_cmp_buf[CJTAG_PAGE];

// Persistent NVS backup history ("ows_st" / "history")
static backup_entry_t history_entries[STATION_HISTORY_MAX];
static size_t history_count;

static volatile task_state_t state = STATE_IDLE;
static volatile cjtag_mode_t mode = CJTAG_MODE_NONE;
static volatile run_phase_t run_phase = PHASE_NONE;
static volatile cjtag_transport_t cfg_transport = CJTAG_TRANSPORT_CJTAG;
static volatile uint8_t active_transport;  // 0 = none, 1 = cjtag, 2 = sbl
static volatile bool task_busy;

// Bench power mode: keep VCC (+) continuously high when idle/done
static volatile bool bench_power;

static const int cfg_pin_a = OWS_PIN_STATION_A;  // fixed: pins.h (the relay's harness)
static const int cfg_pin_b = OWS_PIN_STATION_B;
static int active_tck = -1;
static int active_tms = -1;

static const int cfg_sbl_pins[SBLPROBE_PADS] = {
    OWS_PIN_STATION_SBL_0,
    OWS_PIN_STATION_SBL_1,
    OWS_PIN_STATION_SBL_2,
    OWS_PIN_STATION_SBL_3,
};
static const int cfg_power_pin = OWS_PIN_STATION_POWER;
static volatile bool power_detected;
static bool sbl_uart_installed;
static bool sbl_uart_is_open;
static int sbl_active_rx_pad = -1;
static int sbl_active_tx_pad = -1;
static bool sbl_powered;
static bool sbl_pad_released[SBLPROBE_PADS] = {true, true, true, true};

// Identification remembered for legacy 2-step Dump/Flash/Enable SBL
static bool identified;
static uint8_t id_transport;  // 1 = cjtag, 2 = sbl
static int id_tck = -1, id_tms = -1;
static char id_mac[9];
static bool have_sbl_map;
static int id_pads = 4;
static sblprobe_result_t saved_sbl_map;

// Two hand-held probes touch-gate
#define TOUCH_POLL_MS 50
#define TOUCH_STEADY  4  // polls: 200 ms
static int touch_streak;
static bool need_lift;

// Continuous One-Shot Provision detach guard (wait for previous sensor removal before re-arming)
#define DETACH_TOUCH_STEADY 12  // SBL2 polls (50 ms each): 600 ms untouched
#define CJTAG_DETACH_STEADY 3   // cJTAG polls: 3 consecutive misses (~900 ms+)
static bool awaiting_detach;
static int detach_streak;
static uint64_t last_done_ieee_mac;
static char last_done_mac[9];

// Staged firmware image (lives in STAGE_OFF..STAGE_OFF+STAGE_SIZE, persisted via STAGE_HDR_OFF)
static size_t staged_bytes;
static uint32_t staged_pages;
static bool staged_wipe_nv;
static bool staged_fix_ccfg_mac;
static char staged_name[64];
static char staged_model[16];

// Provision / Repair options
static bool prov_auto_fix = true;
static bool prov_force_dump;
static bool prov_flash_staged;
static bool prov_force_board;
static char repair_target_mac[12];  // "", "FCFG1", or 8 hex chars
static bool repair_enable_sbl = true;
static bool repair_flash_after;

static uint32_t pages_done_mask;
static uint32_t pages_done_count;
static uint32_t total_pages_target;
static uint32_t current_page;
static uint32_t slip_count;
static uint32_t done_seq;

static char active_mac[9];
static char active_model[16];
static char active_fw_info[40];
static char active_p0_hash[17];
static uint32_t active_user_id;
static uint32_t active_bl_config;
static uint64_t active_ieee_mac;
static sensor_health_t active_health;
static char status_msg[256] = "Ready — select One-Shot Provision, or toggle Bench Power.";

static void json_str(char *out, size_t cap, const char *s)
{
    size_t n = 0;
    out[n++] = '"';
    for (; *s && n + 8 < cap; s++) {
        if (*s == '"' || *s == '\\') {
            out[n++] = '\\';
            out[n++] = *s;
        } else if ((unsigned char)*s < 0x20) {
            n += (size_t)snprintf(out + n, cap - n, "\\u%04x", (unsigned char)*s);
        } else {
            out[n++] = *s;
        }
    }
    out[n++] = '"';
    out[n] = 0;
}

static bool is_ascii_hex_mac(const uint8_t *p)
{
    for (int i = 0; i < 8; i++) {
        if (!((p[i] >= '0' && p[i] <= '9') || (p[i] >= 'A' && p[i] <= 'F'))) {
            return false;
        }
    }
    return memcmp(p, "00000000", 8) != 0;
}

static uint32_t le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint32_t popcount32(uint32_t x)
{
    uint32_t c = 0;
    while (x) {
        c += x & 1u;
        x >>= 1;
    }
    return c;
}

static uint8_t classify_sbl_state(uint32_t bl_config)
{
    if (bl_config == BL_CONFIG_ENABLE_SBL) {
        return 1;  // ok
    }
    if ((bl_config & BL_CONFIG_ENABLE_SBL) == BL_CONFIG_ENABLE_SBL) {
        return 2;  // 1->0 program-only possible (no erase)
    }
    return 3;  // needs page 31 erase-and-rewrite
}

// --- Persistent NVS backup history ("ows_st") ---

static void history_load(void)
{
    history_count = 0;
    nvs_handle_t h;
    if (nvs_open("ows_st", NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    size_t len = sizeof history_entries;
    if (nvs_get_blob(h, "history", history_entries, &len) == ESP_OK && len % sizeof(backup_entry_t) == 0) {
        history_count = len / sizeof(backup_entry_t);
        if (history_count > STATION_HISTORY_MAX) {
            history_count = STATION_HISTORY_MAX;
        }
    }
    nvs_close(h);
}

static bool history_save(void)
{
    nvs_handle_t h;
    if (nvs_open("ows_st", NVS_READWRITE, &h) != ESP_OK) {
        return false;
    }
    esp_err_t err = (history_count == 0)
                        ? nvs_erase_key(h, "history")
                        : nvs_set_blob(h, "history", history_entries, history_count * sizeof(backup_entry_t));
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        err = ESP_OK;
    }
    bool ok = (err == ESP_OK) && (nvs_commit(h) == ESP_OK);
    nvs_close(h);
    return ok;
}

static bool history_contains(uint64_t ieee_mac, const char *mac)
{
    bool has_mac = mac && strlen(mac) == 8 && is_ascii_hex_mac((const uint8_t *)mac);
    for (size_t i = 0; i < history_count; i++) {
        if (ieee_mac != 0 && history_entries[i].ieee_mac == ieee_mac) {
            return true;
        }
        if (has_mac && history_entries[i].mac[0] != 0 && memcmp(history_entries[i].mac, mac, 8) == 0) {
            return true;
        }
    }
    return false;
}

static void history_record(uint64_t ieee_mac, const char *mac)
{
    bool has_mac = mac && strlen(mac) == 8 && is_ascii_hex_mac((const uint8_t *)mac);
    if (ieee_mac == 0 && !has_mac) {
        return;
    }
    for (size_t i = 0; i < history_count; i++) {
        bool match_ieee = ieee_mac != 0 && history_entries[i].ieee_mac == ieee_mac;
        bool match_mac = has_mac && history_entries[i].mac[0] != 0 && memcmp(history_entries[i].mac, mac, 8) == 0;
        if (match_ieee || match_mac) {
            bool changed = false;
            if (ieee_mac != 0 && history_entries[i].ieee_mac != ieee_mac) {
                history_entries[i].ieee_mac = ieee_mac;
                changed = true;
            }
            if (has_mac && memcmp(history_entries[i].mac, mac, 8) != 0) {
                memcpy(history_entries[i].mac, mac, 8);
                changed = true;
            }
            if (changed) {
                history_save();
            }
            return;
        }
    }
    if (history_count >= STATION_HISTORY_MAX) {
        memmove(&history_entries[0], &history_entries[1], (STATION_HISTORY_MAX - 1) * sizeof(backup_entry_t));
        history_count = STATION_HISTORY_MAX - 1;
    }
    backup_entry_t *e = &history_entries[history_count++];
    memset(e, 0, sizeof *e);
    e->ieee_mac = ieee_mac;
    if (has_mac) {
        memcpy(e->mac, mac, 8);
    }
    history_save();
}

// --- Inactive OTA partition helpers (staging + 64-manifest / 288-page SHA-256 deduplicated CAS pool) ---

static bool ensure_part(void)
{
    if (!page_part) {
        page_part = esp_ota_get_next_update_partition(NULL);
    }
    return page_part && page_part->size >= POOL_BASE_OFF + STATION_POOL_SLOTS * POOL_SLOT_SIZE;
}

static uint32_t manifest_off(int slot)
{
    return MANIFEST_BASE_OFF + (uint32_t)slot * MANIFEST_SLOT_SIZE;
}

static uint32_t pool_off(uint16_t pslot)
{
    return POOL_BASE_OFF + (uint32_t)pslot * POOL_SLOT_SIZE;
}

static bool is_all_ff_page(const uint8_t *p)
{
    for (size_t i = 0; i < CJTAG_PAGE; i++) {
        if (p[i] != 0xFFu) {
            return false;
        }
    }
    return true;
}

static void sha256_16(const uint8_t *data, size_t len, uint8_t out16[16])
{
    uint8_t full[32];
    (void)mbedtls_sha256(data, len, full, 0);
    memcpy(out16, full, 16);
}

// --- Sensor board / firmware identification (OWSI / OWSB + Stock Page 0 SHA-256) ---

// Known stock Wyze Page 0 (0x00000..0x00FFF) SHA-256 fingerprints (hashes only, zero proprietary bytes).
typedef struct {
    const char *sha256_prefix;  // lowercase hex prefix (at least 16 chars)
    const char *model;          // "contact-v1", "motion-v1", "leak-v2", "climate-v2", "dongle"
    const char *label;
} stock_p0_fp_t;

static const stock_p0_fp_t k_stock_p0_table[] = {
    {"226aae02a50ddd92", "contact-v1", "Stock contact-v1"}, {"6b47d2050d7c91f9", "contact-v1", "Stock contact-v1"},
    {"6e81019f4d534556", "contact-v1", "Stock contact-v1"}, {"b8c69c31d431cd06", "motion-v1", "Stock motion-v1"},
    {"f877e009d291f9f3", "motion-v1", "Stock motion-v1"},   {"dbfc7050f196bc8b", "leak-v2", "Stock leak-v2"},
    {"571a5bbc1508e38c", "climate-v2", "Stock climate-v2"}, {"05055a2615306a04", "dongle", "Stock gateway v1.8"},
    {"f3ab8d9aed683b58", "dongle", "Stock gateway v1.4"},   {NULL, NULL, NULL},
};

static const char *model_from_board_id(uint32_t board_id)
{
    switch (board_id) {
        case 0x84892881u:
            return "contact-v1";  // crc32("Wyze Sense v1 contact")
        case 0xC96198DAu:
            return "motion-v1";  // crc32("Wyze Sense v1 motion")
        case 0xEA5F8330u:
            return "leak-v2";  // crc32("Wyze Sense v2 leak")
        case 0xCB92068Bu:
            return "climate-v2";  // crc32("Wyze Sense v2 climate")
        case 0xAA026E9Cu:
            return "dongle";  // crc32("Wyze Sense dongle")
        default:
            return NULL;
    }
}

static const char *model_from_board_name(const char *board)
{
    if (!board || !board[0]) {
        return NULL;
    }
    if (strstr(board, "contact")) {
        return "contact-v1";
    }
    if (strstr(board, "motion")) {
        return "motion-v1";
    }
    if (strstr(board, "leak")) {
        return "leak-v2";
    }
    if (strstr(board, "climate")) {
        return "climate-v2";
    }
    if (strstr(board, "dongle")) {
        return "dongle";
    }
    return NULL;
}

// Scan a 4 KB page for an OWSB v1 build-info block (magic "OWSB", version 1).
static bool scan_owsb_in_page(const uint8_t *page, char *board_out, size_t bcap, char *app_out, size_t acap,
                              char *ver_out, size_t vcap)
{
    for (size_t i = 0; i + 128 <= CJTAG_PAGE; i += 4) {
        if (page[i] == 'O' && page[i + 1] == 'W' && page[i + 2] == 'S' && page[i + 3] == 'B' && page[i + 4] == 1) {
            snprintf(board_out, bcap, "%.24s", (const char *)(page + i + 16));
            snprintf(app_out, acap, "%.12s", (const char *)(page + i + 64));
            snprintf(ver_out, vcap, "%.39s", (const char *)(page + i + 76));
            return true;
        }
    }
    return false;
}

typedef bool (*detect_read_page_fn)(void *ctx, uint32_t page_idx, uint8_t *out_4k);

static void detect_firmware_info(detect_read_page_fn read_pg, void *ctx, char *model_out, size_t mcap, char *fw_out,
                                 size_t fwcap, char *p0_hex_out, size_t hcap)
{
    model_out[0] = '\0';
    fw_out[0] = '\0';
    if (p0_hex_out && hcap) {
        p0_hex_out[0] = '\0';
    }
    uint8_t *buf = malloc(CJTAG_PAGE);
    if (!buf) {
        return;
    }

    // 1. Check Slot A (page 1 = 0x01000) and Slot B (page 15 = 0x0F000) for OWSI dual-slot sensor image
    static const uint32_t slot_pages[2] = {1u, 15u};
    for (int s = 0; s < 2; s++) {
        if (read_pg(ctx, slot_pages[s], buf) && memcmp(buf, "OWSI", 4) == 0) {
            uint32_t board_id = le32(buf + 4);
            const char *m = model_from_board_id(board_id);
            if (m) {
                snprintf(model_out, mcap, "%s", m);
            }
            char bname[28] = "", app[16] = "", ver[44] = "";
            if (scan_owsb_in_page(buf, bname, sizeof bname, app, sizeof app, ver, sizeof ver) && ver[0]) {
                snprintf(fw_out, fwcap, "OWS %.24s", ver);
            } else {
                uint32_t v = le32(buf + 8);
                snprintf(fw_out, fwcap, "OWS slot %c (v%" PRIu32 ".%" PRIu32 ".%" PRIu32 ")", s == 0 ? 'A' : 'B',
                         (v >> 16) & 0xFFu, (v >> 8) & 0xFFu, v & 0xFFu);
            }
            if (p0_hex_out && hcap && read_pg(ctx, 0, buf)) {
                uint8_t h16[16];
                sha256_16(buf, CJTAG_PAGE, h16);
                snprintf(p0_hex_out, hcap, "%02x%02x%02x%02x%02x%02x%02x%02x", h16[0], h16[1], h16[2], h16[3], h16[4],
                         h16[5], h16[6], h16[7]);
            }
            free(buf);
            return;
        }
    }

    // 2. Read page 0: check single-image OWSB (e.g., gateway-contact-v1) or Stock Page 0 SHA-256 fingerprint
    if (read_pg(ctx, 0, buf)) {
        uint8_t h16[16];
        sha256_16(buf, CJTAG_PAGE, h16);
        char hex16[17];
        snprintf(hex16, sizeof hex16, "%02x%02x%02x%02x%02x%02x%02x%02x", h16[0], h16[1], h16[2], h16[3], h16[4],
                 h16[5], h16[6], h16[7]);
        if (p0_hex_out && hcap) {
            snprintf(p0_hex_out, hcap, "%s", hex16);
        }

        char bname[28] = "", app[16] = "", ver[44] = "";
        if (scan_owsb_in_page(buf, bname, sizeof bname, app, sizeof app, ver, sizeof ver)) {
            const char *m = model_from_board_name(bname);
            if (m) {
                snprintf(model_out, mcap, "%s", m);
            }
            snprintf(fw_out, fwcap, "OWS %s %.18s", app[0] ? app : "app", ver);
            free(buf);
            return;
        }

        for (size_t i = 0; k_stock_p0_table[i].sha256_prefix != NULL; i++) {
            size_t plen = strlen(k_stock_p0_table[i].sha256_prefix);
            if (plen <= 16 && strncmp(hex16, k_stock_p0_table[i].sha256_prefix, plen) == 0) {
                snprintf(model_out, mcap, "%s", k_stock_p0_table[i].model);
                snprintf(fw_out, fwcap, "%s", k_stock_p0_table[i].label);
                free(buf);
                return;
            }
        }
        snprintf(fw_out, fwcap, "Stock/unknown (p0=%.8s)", hex16);
    }
    free(buf);
}

static bool detect_read_stage_cb(void *ctx, uint32_t page_idx, uint8_t *out_4k)
{
    (void)ctx;
    return page_idx < staged_pages && ensure_part() &&
           esp_partition_read(page_part, STAGE_OFF + page_idx * CJTAG_PAGE, out_4k, CJTAG_PAGE) == ESP_OK;
}

static bool detect_read_dump_slot_cb(void *ctx, uint32_t page_idx, uint8_t *out_4k)
{
    int slot = *(const int *)ctx;
    if (slot < 0 || slot >= (int)STATION_DUMP_SLOTS || !dump_slots[slot].valid || page_idx >= CJTAG_TOTAL_PAGES ||
        !ensure_part()) {
        return false;
    }
    uint16_t ps = dump_slots[slot].page_slot[page_idx];
    if (ps == POOL_SLOT_BLANK) {
        memset(out_4k, 0xFF, CJTAG_PAGE);
        return true;
    }
    return ps < STATION_POOL_SLOTS && esp_partition_read(page_part, pool_off(ps), out_4k, CJTAG_PAGE) == ESP_OK;
}

static bool detect_read_cjtag_cb(void *ctx, uint32_t page_idx, uint8_t *out_4k)
{
    return cjtag_mem_read_block((cjtag_t *)ctx, page_idx * CJTAG_PAGE, out_4k, CJTAG_PAGE);
}

static bool detect_read_sbl_cb(void *ctx, uint32_t page_idx, uint8_t *out_4k)
{
    return sbl_read_memory((sbl_t *)ctx, page_idx * CJTAG_PAGE, out_4k, CJTAG_PAGE);
}

static void pool_gc_locked(void)
{
    bool ref[STATION_POOL_SLOTS] = {0};
    for (int i = 0; i < (int)STATION_DUMP_SLOTS; i++) {
        if (!dump_slots[i].valid) {
            continue;
        }
        for (uint32_t p = 0; p < CJTAG_TOTAL_PAGES; p++) {
            uint16_t ps = dump_slots[i].page_slot[p];
            if (ps < STATION_POOL_SLOTS) {
                ref[ps] = true;
            }
        }
    }
    if (active_dump_slot >= 0) {
        for (uint32_t p = 0; p < CJTAG_TOTAL_PAGES; p++) {
            if ((pages_done_mask & (1u << p)) != 0) {
                uint16_t ps = active_dump_pages[p];
                if (ps < STATION_POOL_SLOTS) {
                    ref[ps] = true;
                }
            }
        }
    }
    for (uint32_t i = 0; i < STATION_POOL_SLOTS; i++) {
        if (!ref[i]) {
            pool_valid[i] = false;
        }
    }
}

static uint32_t pool_used_count_locked(void)
{
    uint32_t n = 0;
    for (uint32_t i = 0; i < STATION_POOL_SLOTS; i++) {
        if (pool_valid[i]) {
            n++;
        }
    }
    return n;
}

static void dump_slots_scan(void)
{
    memset(dump_slots, 0, sizeof dump_slots);
    memset(pool_valid, 0, sizeof pool_valid);
    dump_seq_next = 1;
    if (!ensure_part()) {
        return;
    }
    bool ref[STATION_POOL_SLOTS] = {0};
    for (int i = 0; i < (int)STATION_DUMP_SLOTS; i++) {
        dump_manifest_t hdr = {0};
        uint32_t exp_magic = 0;
        if (esp_partition_read(page_part, manifest_off(i), &hdr, sizeof hdr) != ESP_OK) {
            continue;
        }
        if (hdr.magic != DUMP_MANIFEST_MAGIC || hdr.version != DUMP_MANIFEST_VER) {
            continue;
        }
        bool ok_refs = true;
        for (uint32_t p = 0; p < CJTAG_TOTAL_PAGES; p++) {
            if (hdr.page_slot[p] != POOL_SLOT_BLANK && hdr.page_slot[p] >= STATION_POOL_SLOTS) {
                ok_refs = false;
                break;
            }
        }
        if (!ok_refs) {
            continue;
        }
        (void)esp_partition_read(page_part, manifest_off(i) + MANIFEST_EXP_OFF, &exp_magic, sizeof exp_magic);
        dump_slots[i].valid = true;
        dump_slots[i].exported = (exp_magic == DUMP_EXPORTED_MAGIC);
        dump_slots[i].seq = hdr.seq;
        dump_slots[i].ieee_mac = hdr.ieee_mac;
        dump_slots[i].user_id = hdr.user_id;
        dump_slots[i].bl_config = hdr.bl_config;
        memcpy(dump_slots[i].mac, hdr.mac, 8);
        dump_slots[i].mac[8] = '\0';
        memcpy(dump_slots[i].page_slot, hdr.page_slot, sizeof hdr.page_slot);
        for (uint32_t p = 0; p < CJTAG_TOTAL_PAGES; p++) {
            if (hdr.page_slot[p] < STATION_POOL_SLOTS) {
                ref[hdr.page_slot[p]] = true;
            }
        }
        if (hdr.seq >= dump_seq_next) {
            dump_seq_next = hdr.seq + 1;
        }
    }
    for (uint32_t i = 0; i < STATION_POOL_SLOTS; i++) {
        if (ref[i] && esp_partition_read(page_part, pool_off((uint16_t)i), pool_cmp_buf, CJTAG_PAGE) == ESP_OK) {
            sha256_16(pool_cmp_buf, CJTAG_PAGE, pool_hash[i]);
            pool_valid[i] = true;
        }
    }
    for (int i = 0; i < (int)STATION_DUMP_SLOTS; i++) {
        if (dump_slots[i].valid) {
            detect_firmware_info(detect_read_dump_slot_cb, &i, dump_slots[i].model, sizeof dump_slots[i].model,
                                 dump_slots[i].fw_info, sizeof dump_slots[i].fw_info, NULL, 0);
        }
    }
}

static int find_dump_slot(uint64_t ieee_mac, const char *mac)
{
    int best = -1;
    uint32_t best_seq = 0;
    bool has_mac = mac && strlen(mac) == 8;
    for (int i = 0; i < (int)STATION_DUMP_SLOTS; i++) {
        if (!dump_slots[i].valid) {
            continue;
        }
        bool match =
            (ieee_mac != 0 && dump_slots[i].ieee_mac == ieee_mac) || (has_mac && strcmp(dump_slots[i].mac, mac) == 0);
        if (match && (best < 0 || dump_slots[i].seq > best_seq)) {
            best = i;
            best_seq = dump_slots[i].seq;
        }
    }
    return best;
}

static int latest_dump_slot_locked(void)
{
    int best = -1;
    uint32_t best_seq = 0;
    for (int i = 0; i < (int)STATION_DUMP_SLOTS; i++) {
        if (dump_slots[i].valid && (best < 0 || dump_slots[i].seq > best_seq)) {
            best = i;
            best_seq = dump_slots[i].seq;
        }
    }
    return best;
}

static int alloc_dump_slot_locked(uint64_t ieee_mac)
{
    if (ieee_mac != 0) {
        for (int i = 0; i < (int)STATION_DUMP_SLOTS; i++) {
            if (dump_slots[i].valid && dump_slots[i].ieee_mac == ieee_mac) {
                return i;
            }
        }
    }
    for (int i = 0; i < (int)STATION_DUMP_SLOTS; i++) {
        if (!dump_slots[i].valid) {
            return i;
        }
    }
    int oldest = -1;
    uint32_t oldest_seq = 0xFFFFFFFFu;
    for (int i = 0; i < (int)STATION_DUMP_SLOTS; i++) {
        if (dump_slots[i].valid && dump_slots[i].exported && dump_slots[i].seq < oldest_seq) {
            oldest = i;
            oldest_seq = dump_slots[i].seq;
        }
    }
    return oldest;  // -1 if all 64 manifest slots hold unexported dumps
}

static bool erase_dump_slot(int slot)
{
    if (slot < 0 || slot >= (int)STATION_DUMP_SLOTS || !ensure_part()) {
        return false;
    }
    dump_slots[slot].valid = false;
    dump_slots[slot].exported = false;
    for (uint32_t p = 0; p < CJTAG_TOTAL_PAGES; p++) {
        active_dump_pages[p] = POOL_SLOT_BLANK;
    }
    bool ok = esp_partition_erase_range(page_part, manifest_off(slot), MANIFEST_SLOT_SIZE) == ESP_OK;
    pool_gc_locked();
    return ok;
}

static bool pool_store_page_locked(const uint8_t *in_4k, uint16_t *pslot_out)
{
    if (!ensure_part()) {
        return false;
    }
    if (is_all_ff_page(in_4k)) {
        *pslot_out = POOL_SLOT_BLANK;
        return true;
    }
    uint8_t h16[16];
    sha256_16(in_4k, CJTAG_PAGE, h16);
    for (uint32_t i = 0; i < STATION_POOL_SLOTS; i++) {
        if (pool_valid[i] && memcmp(pool_hash[i], h16, 16) == 0) {
            if (esp_partition_read(page_part, pool_off((uint16_t)i), pool_cmp_buf, CJTAG_PAGE) == ESP_OK &&
                memcmp(pool_cmp_buf, in_4k, CJTAG_PAGE) == 0) {
                *pslot_out = (uint16_t)i;
                return true;  // content-addressed deduplication hit!
            }
        }
    }
    int free_idx = -1;
    for (int pass = 0; pass < 2 && free_idx < 0; pass++) {
        if (pass == 1) {
            pool_gc_locked();
        }
        for (uint32_t i = 0; i < STATION_POOL_SLOTS; i++) {
            if (!pool_valid[i]) {
                free_idx = (int)i;
                break;
            }
        }
    }
    if (free_idx < 0) {
        return false;  // page pool full (all 288 sectors referenced)
    }
    uint32_t off = pool_off((uint16_t)free_idx);
    if (esp_partition_erase_range(page_part, off, POOL_SLOT_SIZE) != ESP_OK ||
        esp_partition_write(page_part, off, in_4k, CJTAG_PAGE) != ESP_OK) {
        return false;
    }
    memcpy(pool_hash[free_idx], h16, 16);
    pool_valid[free_idx] = true;
    *pslot_out = (uint16_t)free_idx;
    return true;
}

static bool dump_slot_write_page(int slot, uint32_t page_idx, const uint8_t *in_4k)
{
    if (slot < 0 || slot >= (int)STATION_DUMP_SLOTS || page_idx >= CJTAG_TOTAL_PAGES) {
        return false;
    }
    xSemaphoreTake(lock, portMAX_DELAY);
    uint16_t ps = POOL_SLOT_BLANK;
    bool ok = pool_store_page_locked(in_4k, &ps);
    if (ok) {
        active_dump_pages[page_idx] = ps;
    }
    xSemaphoreGive(lock);
    return ok;
}

static bool dump_slot_commit(int slot, uint64_t ieee_mac, uint32_t user_id, uint32_t bl_config, const char *mac,
                             const uint8_t *fcfg1_1k, uint8_t flags)
{
    if (slot < 0 || slot >= (int)STATION_DUMP_SLOTS || !ensure_part()) {
        return false;
    }
    uint32_t off = manifest_off(slot);
    if (esp_partition_write(page_part, off + MANIFEST_FCFG1_OFF, fcfg1_1k, CJTAG_FCFG1_SIZE) != ESP_OK) {
        return false;
    }
    dump_manifest_t hdr = {0};
    hdr.magic = DUMP_MANIFEST_MAGIC;
    hdr.version = DUMP_MANIFEST_VER;
    hdr.seq = dump_seq_next++;
    hdr.ieee_mac = ieee_mac;
    hdr.user_id = user_id;
    hdr.bl_config = bl_config;
    memcpy(hdr.mac, mac, 8);
    hdr.mac[8] = '\0';
    hdr.flags = flags;
    memcpy(hdr.page_slot, active_dump_pages, sizeof hdr.page_slot);
    if (esp_partition_write(page_part, off, &hdr, sizeof hdr) != ESP_OK) {
        return false;
    }
    dump_slots[slot].valid = true;
    dump_slots[slot].exported = false;
    dump_slots[slot].seq = hdr.seq;
    dump_slots[slot].ieee_mac = ieee_mac;
    dump_slots[slot].user_id = user_id;
    dump_slots[slot].bl_config = bl_config;
    memcpy(dump_slots[slot].mac, hdr.mac, 9);
    memcpy(dump_slots[slot].page_slot, hdr.page_slot, sizeof hdr.page_slot);
    detect_firmware_info(detect_read_dump_slot_cb, &slot, dump_slots[slot].model, sizeof dump_slots[slot].model,
                         dump_slots[slot].fw_info, sizeof dump_slots[slot].fw_info, NULL, 0);
    return true;
}

static bool stage_read_page(uint32_t page_idx, uint8_t *out_4k)
{
    return page_idx < CJTAG_APP_PAGES && ensure_part() &&
           esp_partition_read(page_part, STAGE_OFF + page_idx * CJTAG_PAGE, out_4k, CJTAG_PAGE) == ESP_OK;
}

static bool ensure_stage_erased(void)
{
    if (!ensure_part()) {
        return false;
    }
    if (!stage_erased) {
        if (esp_partition_erase_range(page_part, STAGE_OFF, STAGE_SIZE) != ESP_OK) {
            return false;
        }
        stage_erased = true;
    }
    return true;
}

static void stage_load(void)
{
    staged_bytes = 0;
    staged_pages = 0;
    staged_name[0] = '\0';
    if (!ensure_part()) {
        return;
    }
    stage_hdr_t hdr = {0};
    if (esp_partition_read(page_part, STAGE_HDR_OFF, &hdr, sizeof hdr) != ESP_OK) {
        return;
    }
    if (hdr.magic != STAGE_HDR_MAGIC || hdr.version != STAGE_HDR_VER || hdr.bytes == 0 || hdr.bytes > CJTAG_APP_END ||
        (hdr.bytes % 4u) != 0 || hdr.pages == 0 || hdr.pages > CJTAG_APP_PAGES) {
        return;
    }
    staged_bytes = hdr.bytes;
    staged_pages = hdr.pages;
    staged_wipe_nv = hdr.wipe_nv != 0;
    memcpy(staged_name, hdr.name, sizeof staged_name - 1);
    staged_name[sizeof staged_name - 1] = '\0';
    memcpy(staged_model, hdr.model, sizeof staged_model - 1);
    staged_model[sizeof staged_model - 1] = '\0';
    if (!staged_model[0]) {
        char dummy_fw[40];
        detect_firmware_info(detect_read_stage_cb, NULL, staged_model, sizeof staged_model, dummy_fw, sizeof dummy_fw,
                             NULL, 0);
    }
    ESP_LOGI(TAG, "Restored staged firmware: %s [%s] (%u B, %" PRIu32 " pages)",
             staged_name[0] ? staged_name : "(unnamed)", staged_model[0] ? staged_model : "unknown",
             (unsigned)staged_bytes, staged_pages);
}

static void stage_save_hdr_locked(void)
{
    if (!ensure_part()) {
        return;
    }
    stage_hdr_t hdr = {0};
    hdr.magic = STAGE_HDR_MAGIC;
    hdr.version = STAGE_HDR_VER;
    hdr.bytes = (uint32_t)staged_bytes;
    hdr.pages = staged_pages;
    hdr.wipe_nv = staged_wipe_nv ? 1u : 0u;
    snprintf(hdr.name, sizeof hdr.name, "%s", staged_name);
    snprintf(hdr.model, sizeof hdr.model, "%s", staged_model);
    (void)esp_partition_write(page_part, STAGE_HDR_OFF, &hdr, sizeof hdr);
}

static void update_health_locked(bool has_ccfg_mac, bool has_p29_mac, bool ccfg_mac_blank, uint32_t bl_config,
                                 uint64_t ieee_mac, const char *mac)
{
    active_health.valid = true;
    active_health.has_ccfg_mac = has_ccfg_mac;
    active_health.has_p29_mac = has_p29_mac;
    active_health.ccfg_mac_blank = ccfg_mac_blank;
    active_health.sbl_state = classify_sbl_state(bl_config);
    active_health.in_history = history_contains(ieee_mac, mac);
    active_health.cached_slot = find_dump_slot(ieee_mac, mac);
}

static bool sensor_is_backed_up_locked(uint64_t ieee_mac, const char *mac)
{
    return history_contains(ieee_mac, mac) || find_dump_slot(ieee_mac, mac) >= 0;
}

// --- cJTAG GPIO callbacks ---

static void release_cjtag_pins(int pin_a, int pin_b)
{
    if (pin_a >= 0) {
        gpio_reset_pin((gpio_num_t)pin_a);
        gpio_set_direction((gpio_num_t)pin_a, GPIO_MODE_INPUT);
        gpio_set_pull_mode((gpio_num_t)pin_a, GPIO_FLOATING);
    }
    if (pin_b >= 0) {
        gpio_reset_pin((gpio_num_t)pin_b);
        gpio_set_direction((gpio_num_t)pin_b, GPIO_MODE_INPUT);
        gpio_set_pull_mode((gpio_num_t)pin_b, GPIO_FLOATING);
    }
}

static void prepare_cjtag_pins(int tck_pin, int tms_pin)
{
    gpio_reset_pin((gpio_num_t)tck_pin);
    gpio_set_direction((gpio_num_t)tck_pin, GPIO_MODE_OUTPUT);
    gpio_set_level((gpio_num_t)tck_pin, 1);

    gpio_reset_pin((gpio_num_t)tms_pin);
    gpio_set_pull_mode((gpio_num_t)tms_pin, GPIO_PULLUP_ONLY);
    gpio_set_direction((gpio_num_t)tms_pin, GPIO_MODE_INPUT_OUTPUT);
    gpio_set_level((gpio_num_t)tms_pin, 1);
}

static void io_set_pins(void *ctx, bool tck, bool tms)
{
    const esp_pin_ctx_t *p = (const esp_pin_ctx_t *)ctx;
    if (!tck) {
        gpio_set_level((gpio_num_t)p->tck_pin, 0);
        gpio_set_level((gpio_num_t)p->tms_pin, tms ? 1 : 0);
    } else {
        gpio_set_level((gpio_num_t)p->tms_pin, tms ? 1 : 0);
        gpio_set_level((gpio_num_t)p->tck_pin, 1);
    }
}

static void io_set_tms_dir(void *ctx, bool output)
{
    const esp_pin_ctx_t *p = (const esp_pin_ctx_t *)ctx;
    gpio_set_direction((gpio_num_t)p->tms_pin, output ? GPIO_MODE_INPUT_OUTPUT : GPIO_MODE_INPUT);
}

static bool io_get_tms(void *ctx)
{
    const esp_pin_ctx_t *p = (const esp_pin_ctx_t *)ctx;
    return gpio_get_level((gpio_num_t)p->tms_pin) != 0;
}

static void io_delay_us(void *ctx, uint32_t us)
{
    (void)ctx;
    if (us > 1) {
        esp_rom_delay_us(us);
    }
}

// --- SBL station hardware callbacks ---

static bool ensure_sbl_uart(void)
{
    if (sbl_uart_installed) {
        return true;
    }
    uart_config_t u = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    if (uart_driver_install(SBL_UART, 2048, 0, 0, NULL, 0) != ESP_OK) {
        return false;
    }
    if (uart_param_config(SBL_UART, &u) != ESP_OK) {
        return false;
    }
    sbl_uart_installed = true;
    return true;
}

static void sbl_pin_low(void *ctx, int pad)
{
    (void)ctx;
    if (pad < 0 || pad >= SBLPROBE_PADS || cfg_sbl_pins[pad] < 0) {
        return;
    }
    sbl_pad_released[pad] = false;
    gpio_num_t pin = (gpio_num_t)cfg_sbl_pins[pad];
    gpio_reset_pin(pin);
    gpio_set_level(pin, 0);
    gpio_set_direction(pin, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_set_pull_mode(pin, sbl_powered ? GPIO_PULLUP_ONLY : GPIO_FLOATING);
}

static void sbl_pin_release(void *ctx, int pad)
{
    (void)ctx;
    if (pad < 0 || pad >= SBLPROBE_PADS || cfg_sbl_pins[pad] < 0) {
        return;
    }
    sbl_pad_released[pad] = true;
    gpio_num_t pin = (gpio_num_t)cfg_sbl_pins[pad];
    gpio_reset_pin(pin);
    gpio_set_direction(pin, GPIO_MODE_INPUT);
    gpio_set_pull_mode(pin, sbl_powered ? GPIO_PULLUP_ONLY : GPIO_FLOATING);
}

static bool sbl_pin_read(void *ctx, int pad)
{
    (void)ctx;
    if (pad < 0 || pad >= SBLPROBE_PADS || cfg_sbl_pins[pad] < 0) {
        return false;
    }
    return gpio_get_level((gpio_num_t)cfg_sbl_pins[pad]) != 0;
}

static bool sbl_pin_touching(void *ctx, int pad)
{
    (void)ctx;
    if (pad < 0 || pad >= SBLPROBE_PADS || cfg_sbl_pins[pad] < 0 || sbl_powered || sbl_uart_is_open) {
        return false;
    }
    gpio_num_t pin = (gpio_num_t)cfg_sbl_pins[pad];
    gpio_set_direction(pin, GPIO_MODE_INPUT);
    gpio_pullup_en(pin);
    esp_rom_delay_us(20);
    bool high = gpio_get_level(pin) != 0;
    gpio_pullup_dis(pin);
    return !high;
}

static void release_sbl_pins(bool power_off);
static void sbl_power(void *ctx, bool on);

static bool probe_power_pin(void)
{
    if (cfg_power_pin < 0 || sbl_powered) {
        return true;
    }
    gpio_num_t pin = (gpio_num_t)cfg_power_pin;
    gpio_set_direction(pin, GPIO_MODE_OUTPUT);
    gpio_set_level(pin, 0);
    esp_rom_delay_us(200);
    gpio_set_direction(pin, GPIO_MODE_INPUT);
    gpio_set_pull_mode(pin, GPIO_PULLUP_ONLY);
    esp_rom_delay_us(50);
    bool high = gpio_get_level(pin) != 0;
    gpio_set_pull_mode(pin, GPIO_FLOATING);
    gpio_set_direction(pin, GPIO_MODE_OUTPUT);
    gpio_set_level(pin, 0);
    return !high;
}

static bool touch_gate(const sblprobe_io_t *io)
{
    if (sbl_powered || sbl_uart_is_open) {
        release_sbl_pins(true);
    } else {
        sbl_power(NULL, false);
    }
    power_detected = probe_power_pin();
    bool on = sblprobe_touched(io, 2);
    if (need_lift) {
        touch_streak = on ? 0 : touch_streak + 1;
        if (touch_streak >= TOUCH_STEADY) {
            need_lift = false;
            touch_streak = 0;
        }
    } else {
        touch_streak = on ? touch_streak + 1 : 0;
        if (touch_streak >= TOUCH_STEADY) {
            touch_streak = 0;
            return true;
        }
    }
    vTaskDelay(pdMS_TO_TICKS(TOUCH_POLL_MS));
    return false;
}

static void sbl_power(void *ctx, bool on)
{
    (void)ctx;
    sbl_powered = on;
    for (int i = 0; i < SBLPROBE_PADS; i++) {
        if (cfg_sbl_pins[i] >= 0 && sbl_pad_released[i]) {
            gpio_set_pull_mode((gpio_num_t)cfg_sbl_pins[i], on ? GPIO_PULLUP_ONLY : GPIO_FLOATING);
        }
    }
    if (cfg_power_pin >= 0) {
        gpio_set_direction((gpio_num_t)cfg_power_pin, GPIO_MODE_OUTPUT);
        gpio_set_drive_capability((gpio_num_t)cfg_power_pin, GPIO_DRIVE_CAP_3);
        gpio_set_level((gpio_num_t)cfg_power_pin, on ? 1 : 0);
    }
}

static void sbl_uart_close(void *ctx)
{
    (void)ctx;
    if (!sbl_uart_is_open) {
        return;
    }
    uart_set_pin(SBL_UART, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    int rx = sbl_active_rx_pad;
    int tx = sbl_active_tx_pad;
    sbl_uart_is_open = false;
    sbl_active_rx_pad = -1;
    sbl_active_tx_pad = -1;
    if (rx >= 0) {
        sbl_pin_release(NULL, rx);
    }
    if (tx >= 0) {
        sbl_pin_release(NULL, tx);
    }
}

static bool sbl_uart_open(void *ctx, int rx_pad, int tx_pad, bool tx_open_drain)
{
    (void)ctx;
    if (state != STATE_ARMED && state != STATE_SLIPPED && state != STATE_RUNNING) {
        return false;
    }
    if (rx_pad < 0 || rx_pad >= SBLPROBE_PADS || tx_pad < 0 || tx_pad >= SBLPROBE_PADS || rx_pad == tx_pad) {
        return false;
    }
    int rx_gpio = cfg_sbl_pins[rx_pad];
    int tx_gpio = cfg_sbl_pins[tx_pad];
    if (rx_gpio < 0 || tx_gpio < 0 || !ensure_sbl_uart()) {
        return false;
    }
    gpio_reset_pin((gpio_num_t)rx_gpio);
    gpio_reset_pin((gpio_num_t)tx_gpio);
    if (uart_set_pin(SBL_UART, tx_gpio, rx_gpio, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
        return false;
    }
    gpio_pullup_en((gpio_num_t)rx_gpio);
    if (tx_open_drain) {
        gpio_pullup_en((gpio_num_t)tx_gpio);
        gpio_od_enable((gpio_num_t)tx_gpio);
    }
    sbl_uart_is_open = true;
    sbl_active_rx_pad = rx_pad;
    sbl_active_tx_pad = tx_pad;
    sbl_pad_released[rx_pad] = false;
    sbl_pad_released[tx_pad] = false;
    return true;
}

static bool sbl_uart_write(void *ctx, const uint8_t *data, size_t len)
{
    (void)ctx;
    if (!sbl_uart_is_open) {
        return false;
    }
    int n = uart_write_bytes(SBL_UART, data, len);
    return n == (int)len && uart_wait_tx_done(SBL_UART, pdMS_TO_TICKS(1000)) == ESP_OK;
}

static size_t sbl_uart_read(void *ctx, uint8_t *buf, size_t cap, uint32_t timeout_ms)
{
    (void)ctx;
    if (!sbl_uart_is_open || !cap || uart_read_bytes(SBL_UART, buf, 1, pdMS_TO_TICKS(timeout_ms)) != 1) {
        return 0;
    }
    size_t n = 1;
    while (n < cap) {
        size_t more = 0;
        uart_get_buffered_data_len(SBL_UART, &more);
        if (more > 0) {
            more = more < cap - n ? more : cap - n;
            int k = uart_read_bytes(SBL_UART, buf + n, more, 0);
            if (k > 0) {
                n += (size_t)k;
                continue;
            }
        }
        if (uart_read_bytes(SBL_UART, buf + n, 1, pdMS_TO_TICKS(15)) == 1) {
            n++;
        } else {
            break;
        }
    }
    return n;
}

static void sbl_uart_flush(void *ctx)
{
    (void)ctx;
    if (sbl_uart_is_open) {
        uart_flush_input(SBL_UART);
    }
}

static void sbl_sleep_ms(void *ctx, uint32_t ms)
{
    (void)ctx;
    vTaskDelay(pdMS_TO_TICKS(ms));
}

static void release_sbl_pins(bool power_off)
{
    sbl_uart_close(NULL);
    for (int i = 0; i < SBLPROBE_PADS; i++) {
        sbl_pin_release(NULL, i);
    }
    if (power_off) {
        sbl_power(NULL, false);
    }
}

static void restore_idle_power(void)
{
    if (bench_power) {
        sbl_power(NULL, true);
    } else {
        sbl_power(NULL, false);
    }
}

__attribute__((format(printf, 1, 2))) static void note(const char *fmt, ...)
{
    char line[sizeof status_msg];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof line, fmt, ap);
    va_end(ap);
    xSemaphoreTake(lock, portMAX_DELAY);
    bool same = !strcmp(status_msg, line);
    if (state == STATE_ARMED || state == STATE_SLIPPED) {
        memcpy(status_msg, line, sizeof status_msg);
    }
    xSemaphoreGive(lock);
    if (!same) {
        ESP_LOGI(TAG, "%s", line);
    }
}

// Probe and confirm cJTAG pins (two consecutive connects 100 ms apart must match MAC/IEEE/UID/CRC)
static bool probe_with_polarity(cjtag_t *cj, esp_pin_ctx_t *pctx, int pin_a, int pin_b, bool both)
{
    if (pin_a < 0 || pin_b < 0) {
        return false;
    }
    int pairs[2][2] = {{pin_a, pin_b}, {pin_b, pin_a}};
    for (int i = 0; i < (both ? 2 : 1); i++) {
        pctx->tck_pin = pairs[i][0];
        pctx->tms_pin = pairs[i][1];
        prepare_cjtag_pins(pctx->tck_pin, pctx->tms_pin);
        cjtag_io_t io = {
            .set_pins = io_set_pins,
            .set_tms_dir = io_set_tms_dir,
            .get_tms = io_get_tms,
            .delay_us = io_delay_us,
            .ctx = pctx,
        };
        cjtag_init(cj, &io);
        if (cjtag_connect(cj, true)) {
            char mac[9];
            memcpy(mac, cj->mac, sizeof mac);
            uint64_t ieee = cj->ieee_mac;
            uint32_t uid = cj->user_id, crc = cj->page31_crc;
            note("Found %s on cJTAG (TCKC GPIO%d, TMSC GPIO%d): confirming", mac, pctx->tck_pin, pctx->tms_pin);
            release_cjtag_pins(pin_a, pin_b);
            vTaskDelay(pdMS_TO_TICKS(100));
            prepare_cjtag_pins(pctx->tck_pin, pctx->tms_pin);
            cjtag_init(cj, &io);
            if (cjtag_connect(cj, true) && !strcmp(cj->mac, mac) && cj->ieee_mac == ieee && cj->user_id == uid &&
                cj->page31_crc == crc) {
                note("Confirmed %s on cJTAG (TCKC GPIO%d, TMSC GPIO%d)", mac, pctx->tck_pin, pctx->tms_pin);
                return true;
            }
            note("Not confirmed (%s answered once, then not the same): hold the probes still", mac);
        }
        release_cjtag_pins(pin_a, pin_b);
    }
    return false;
}

// Helper: dump all 32 pages + FCFG1 over cJTAG into active_dump_slot (resumable on slip)
static bool cjtag_do_dump(cjtag_t *cj, int slot, char *nv_diag, size_t nv_diag_cap)
{
    nv_diag[0] = '\0';
    if (!cjtag_dump_fcfg1(cj, fcfg1_buf)) {
        return false;
    }
    uint8_t flags = cj->has_ccfg_mac ? 1u : 0u;
    for (uint32_t p = 0; p < CJTAG_TOTAL_PAGES; p++) {
        if (state != STATE_RUNNING) {
            return false;
        }
        if ((pages_done_mask & (1u << p)) != 0) {
            continue;
        }
        current_page = p;
        bool ok = cjtag_dump_page(cj, p, scratch_page);
        if (!ok && p == CJTAG_NV_PAGE_IDX && strncmp(cj->error, "page read mismatch", 18) == 0) {
            const char *detail = strchr(cj->error, '(');
            snprintf(nv_diag, nv_diag_cap, " [NV p30 unstable %s]", detail ? detail : "mismatch");
            ESP_LOGW(TAG, "Page 30 NV mismatch on %s: %s (keeping pass 1)", active_mac, cj->error);
            flags |= 2u;
            ok = true;
        }
        if (!ok || !dump_slot_write_page(slot, p, scratch_page)) {
            return false;
        }
        xSemaphoreTake(lock, portMAX_DELAY);
        pages_done_mask |= (1u << p);
        pages_done_count = popcount32(pages_done_mask);
        snprintf(status_msg, sizeof status_msg, "Dumping %s: page %" PRIu32 " / 32 verified", active_mac,
                 pages_done_count);
        xSemaphoreGive(lock);
        ESP_LOGI(TAG, "%s", status_msg);
        vTaskDelay(1);
    }
    xSemaphoreTake(lock, portMAX_DELAY);
    bool committed = dump_slot_commit(slot, cj->ieee_mac, cj->user_id, cj->bl_config, cj->mac, fcfg1_buf, flags);
    if (committed) {
        active_dump_slot = -1;
        active_dump_erased = false;
        update_health_locked(cj->has_ccfg_mac, cj->has_p29_mac, cj->ccfg_mac_blank, cj->bl_config, cj->ieee_mac,
                             cj->mac);
    }
    xSemaphoreGive(lock);
    return committed;
}

static const char k_page29_skip[] = "page 29 holds this sensor's MAC and key, the image has others: flash skipped";

// Helper: flash staged pages 0..staged_pages-1 (+ optional NV wipe) over cJTAG (resumable on slip)
static bool cjtag_do_flash(cjtag_t *cj, uint32_t target_pages)
{
    for (uint32_t p = 0; p < target_pages; p++) {
        if (state != STATE_RUNNING) {
            return false;
        }
        if ((pages_done_mask & (1u << p)) != 0) {
            continue;
        }
        uint32_t page_idx = (p == staged_pages) ? CJTAG_NV_PAGE_IDX : p;
        current_page = page_idx;
        bool allow_nv = (page_idx == CJTAG_NV_PAGE_IDX);
        if (allow_nv) {
            memset(scratch_page, 0xFF, CJTAG_PAGE);
        } else if (!stage_read_page(page_idx, scratch_page)) {
            snprintf(cj->error, sizeof cj->error, "failed to read staged page %" PRIu32, page_idx);
            return false;
        }
        if (!cjtag_flash_page(cj, page_idx, scratch_page, allow_nv)) {
            return false;
        }
        xSemaphoreTake(lock, portMAX_DELAY);
        pages_done_mask |= (1u << p);
        pages_done_count = popcount32(pages_done_mask);
        snprintf(status_msg, sizeof status_msg, "Flashing %s: page %" PRIu32 " / %" PRIu32 " verified", active_mac,
                 pages_done_count, target_pages);
        xSemaphoreGive(lock);
        ESP_LOGI(TAG, "%s", status_msg);
        vTaskDelay(1);
    }
    return true;
}

static void clear_await_detach_locked(void)
{
    awaiting_detach = false;
    detach_streak = 0;
    last_done_ieee_mac = 0;
    last_done_mac[0] = '\0';
}

static void begin_await_detach_locked(void)
{
    awaiting_detach = true;
    detach_streak = 0;
    last_done_ieee_mac = active_ieee_mac;
    memcpy(last_done_mac, active_mac, sizeof last_done_mac);
    need_lift = true;
    touch_streak = 0;
}

static bool same_sensor_as_last_done(uint64_t ieee_mac, const char *mac)
{
    if (last_done_ieee_mac != 0) {
        return ieee_mac == last_done_ieee_mac;
    }
    return last_done_mac[0] != '\0' && strcmp(mac, last_done_mac) == 0;
}

static void reset_session_for_next_locked(void)
{
    touch_streak = 0;
    need_lift = false;
    pages_done_mask = 0;
    pages_done_count = 0;
    total_pages_target = CJTAG_TOTAL_PAGES;
    current_page = 0;
    slip_count = 0;
    active_dump_slot = -1;
    active_dump_erased = false;
    run_phase = PHASE_NONE;
    active_mac[0] = '\0';
    active_ieee_mac = 0;
    active_user_id = 0;
    active_bl_config = 0;
    active_transport = 0;
    active_tck = -1;
    active_tms = -1;
    memset(&active_health, 0, sizeof active_health);
    identified = false;
    id_transport = 0;
    id_tck = -1;
    id_tms = -1;
    id_mac[0] = '\0';
    have_sbl_map = false;
}

static void rearm_next_provision_locked(void)
{
    char prev_mac[9];
    memcpy(prev_mac, last_done_mac, sizeof prev_mac);
    reset_session_for_next_locked();
    clear_await_detach_locked();
    state = STATE_ARMED;
    if (prev_mac[0] != '\0') {
        snprintf(status_msg, sizeof status_msg, "Ready for next sensor [%s]%s — touch probes! (last: %s)",
                 cfg_transport == CJTAG_TRANSPORT_SBL2 ? "SBL T/R" : "cJTAG M/C",
                 prov_flash_staged ? " (dump if new + fix + flash)" : " (identify + dump if new + fix)", prev_mac);
    } else {
        snprintf(status_msg, sizeof status_msg, "One-Shot Provision armed [%s]%s — touch probes to sensor!",
                 cfg_transport == CJTAG_TRANSPORT_SBL2 ? "SBL T/R" : "cJTAG M/C",
                 prov_flash_staged ? " (dump if new + fix + flash)" : " (identify + dump if new + fix)");
    }
}

static void run_cjtag_session(cjtag_t *cj, const esp_pin_ctx_t *pctx, int pin_a, int pin_b)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    if (state != STATE_ARMED && state != STATE_SLIPPED) {
        xSemaphoreGive(lock);
        cjtag_release_and_reset(cj);
        release_cjtag_pins(pin_a, pin_b);
        return;
    }

    // Resuming from slip: ensure same physical sensor (check IEEE MAC first, fallback to MAC)
    if (state == STATE_SLIPPED && active_ieee_mac != 0 && active_ieee_mac != cj->ieee_mac) {
        snprintf(status_msg, sizeof status_msg, "Sensor changed (%s != %s) — re-touch %s or Disarm", cj->mac,
                 active_mac, active_mac);
        xSemaphoreGive(lock);
        cjtag_release_and_reset(cj);
        release_cjtag_pins(pin_a, pin_b);
        vTaskDelay(pdMS_TO_TICKS(500));
        return;
    }

    // Record identification & health
    identified = true;
    id_transport = 1;
    id_tck = pctx->tck_pin;
    id_tms = pctx->tms_pin;
    memcpy(id_mac, cj->mac, sizeof id_mac);
    active_transport = 1;
    active_tck = pctx->tck_pin;
    active_tms = pctx->tms_pin;
    memcpy(active_mac, cj->mac, sizeof active_mac);
    active_user_id = cj->user_id;
    active_bl_config = cj->bl_config;
    active_ieee_mac = cj->ieee_mac;
    update_health_locked(cj->has_ccfg_mac, cj->has_p29_mac, cj->ccfg_mac_blank, cj->bl_config, cj->ieee_mac, cj->mac);

    bool backed_up = sensor_is_backed_up_locked(cj->ieee_mac, cj->mac);
    cjtag_mode_t cur_mode = mode;

    // Legacy 2-step Flash / Enable SBL still enforce backup rule
    if ((cur_mode == CJTAG_MODE_FLASH || cur_mode == CJTAG_MODE_ENABLE_SBL) && !backed_up) {
        state = STATE_ERROR;
        snprintf(status_msg, sizeof status_msg,
                 "Refused: dump %s first (or use One-Shot Provision to auto-dump & flash)", cj->mac);
        xSemaphoreGive(lock);
        cjtag_release_and_reset(cj);
        release_cjtag_pins(pin_a, pin_b);
        restore_idle_power();
        return;
    }

    // Determine whether we need to dump in this session
    bool need_dump = (cur_mode == CJTAG_MODE_DUMP) ||
                     (cur_mode == CJTAG_MODE_PROVISION && (!backed_up || prov_force_dump)) ||
                     (cur_mode == CJTAG_MODE_REPAIR && !backed_up);
    if (state == STATE_SLIPPED && run_phase != PHASE_DUMP && run_phase != PHASE_NONE) {
        need_dump = false;  // dump already finished before the slip
    }

    int slot = -1;
    if (need_dump) {
        if (state == STATE_SLIPPED && active_dump_slot >= 0 && active_dump_erased) {
            slot = active_dump_slot;
        } else {
            slot = alloc_dump_slot_locked(cj->ieee_mac);
            if (slot < 0) {
                state = STATE_ERROR;
                snprintf(status_msg, sizeof status_msg,
                         "All %u dump cache slots hold unexported backups — export & clear them first",
                         (unsigned)STATION_DUMP_SLOTS);
                xSemaphoreGive(lock);
                cjtag_release_and_reset(cj);
                release_cjtag_pins(pin_a, pin_b);
                restore_idle_power();
                return;
            }
            if (!erase_dump_slot(slot)) {
                state = STATE_ERROR;
                snprintf(status_msg, sizeof status_msg, "failed to erase dump cache slot %d", slot);
                xSemaphoreGive(lock);
                cjtag_release_and_reset(cj);
                release_cjtag_pins(pin_a, pin_b);
                restore_idle_power();
                return;
            }
            active_dump_slot = slot;
            active_dump_erased = true;
            pages_done_mask = 0;
            pages_done_count = 0;
            total_pages_target = CJTAG_TOTAL_PAGES;
        }
        run_phase = PHASE_DUMP;
    }

    state = STATE_RUNNING;
    task_busy = true;
    snprintf(status_msg, sizeof status_msg, "Locked %s (cJTAG TCKC=GPIO%d, TMSC=GPIO%d) — %s…", active_mac, active_tck,
             active_tms,
             need_dump                           ? "dumping"
             : cur_mode == CJTAG_MODE_ENABLE_SBL ? "enabling SBL"
             : cur_mode == CJTAG_MODE_REPAIR     ? "repairing CCFG"
                                                 : "flashing");
    xSemaphoreGive(lock);
    ESP_LOGI(TAG, "%s", status_msg);

    bool slipped = false;
    char nv_diag[64] = "";
    char summary[200] = "";
    size_t s_len = 0;

    // --- Phase 1: Dump (if needed) ---
    if (need_dump) {
        if (!cjtag_do_dump(cj, slot, nv_diag, sizeof nv_diag)) {
            slipped = true;
        } else {
            s_len +=
                (size_t)snprintf(summary + s_len, sizeof summary - s_len, "dumped to slot #%d%s", slot + 1, nv_diag);
        }
    } else if (cur_mode == CJTAG_MODE_PROVISION || cur_mode == CJTAG_MODE_REPAIR) {
        s_len += (size_t)snprintf(summary + s_len, sizeof summary - s_len, "backup skipped (known)");
    }

    // Identify sensor board & current firmware (OWSI/OWSB or Stock Page 0 SHA-256)
    if (!slipped && state == STATE_RUNNING) {
        char det_model[16] = "", det_fw[40] = "", det_p0[17] = "";
        detect_firmware_info(detect_read_cjtag_cb, cj, det_model, sizeof det_model, det_fw, sizeof det_fw, det_p0,
                             sizeof det_p0);
        xSemaphoreTake(lock, portMAX_DELAY);
        snprintf(active_model, sizeof active_model, "%s", det_model);
        snprintf(active_fw_info, sizeof active_fw_info, "%s", det_fw);
        snprintf(active_p0_hash, sizeof active_p0_hash, "%s", det_p0);
        xSemaphoreGive(lock);
    }

    // --- Phase 2: Repair / Auto-Fix ---
    bool blocked_for_repair = false;
    if (!slipped && state == STATE_RUNNING) {
        if (cur_mode == CJTAG_MODE_ENABLE_SBL) {
            run_phase = PHASE_REPAIR;
            current_page = CJTAG_CCFG_PAGE_IDX;
            int r = cjtag_set_backdoor_any(cj, 1, false, scratch_page);
            if (r < 0) {
                xSemaphoreTake(lock, portMAX_DELAY);
                task_busy = false;
                state = STATE_ERROR;
                snprintf(status_msg, sizeof status_msg, "Enable SBL failed for %s: %s", active_mac, cj->error);
                xSemaphoreGive(lock);
                cjtag_release_and_reset(cj);
                release_cjtag_pins(pin_a, pin_b);
                restore_idle_power();
                return;
            }
            xSemaphoreTake(lock, portMAX_DELAY);
            active_bl_config = cj->bl_config;
            pages_done_count = 1;
            update_health_locked(cj->has_ccfg_mac, cj->has_p29_mac, cj->ccfg_mac_blank, cj->bl_config, cj->ieee_mac,
                                 cj->mac);
            xSemaphoreGive(lock);
            s_len += (size_t)snprintf(summary + s_len, sizeof summary - s_len, "%s",
                                      r == 0 ? "SBL already enabled (0xC5FE01C5)" : "SBL enabled (0xC5FE01C5)");
        } else if (cur_mode == CJTAG_MODE_REPAIR) {
            run_phase = PHASE_REPAIR;
            current_page = CJTAG_CCFG_PAGE_IDX;
            char resolved_mac[9] = "";
            const char *use_mac = NULL;
            if (strcmp(repair_target_mac, "FCFG1") == 0) {
                snprintf(resolved_mac, sizeof resolved_mac, "%08X", (unsigned)(cj->ieee_mac & 0xFFFFFFFFu));
                use_mac = resolved_mac;
            } else if (strlen(repair_target_mac) == 8) {
                use_mac = repair_target_mac;
            } else if (!cj->has_ccfg_mac && cj->has_p29_mac) {
                use_mac = cj->mac;
            }
            int r = cjtag_repair_ccfg(cj, use_mac, repair_enable_sbl, scratch_page);
            if (r < 0) {
                xSemaphoreTake(lock, portMAX_DELAY);
                task_busy = false;
                state = STATE_ERROR;
                snprintf(status_msg, sizeof status_msg, "CCFG repair failed for %s: %s", active_mac, cj->error);
                xSemaphoreGive(lock);
                cjtag_release_and_reset(cj);
                release_cjtag_pins(pin_a, pin_b);
                restore_idle_power();
                return;
            }
            xSemaphoreTake(lock, portMAX_DELAY);
            memcpy(active_mac, cj->mac, sizeof active_mac);
            memcpy(id_mac, cj->mac, sizeof id_mac);
            active_bl_config = cj->bl_config;
            update_health_locked(cj->has_ccfg_mac, cj->has_p29_mac, cj->ccfg_mac_blank, cj->bl_config, cj->ieee_mac,
                                 cj->mac);
            xSemaphoreGive(lock);
            s_len += (size_t)snprintf(summary + s_len, sizeof summary - s_len, "%s%s", s_len ? "; " : "",
                                      r == 0 ? "CCFG already OK" : "CCFG repaired & verified");
        } else if (cur_mode == CJTAG_MODE_PROVISION && prov_auto_fix) {
            // Zero-risk program-only fixes (no sector erase):
            // 1) Fill blank CCFG MAC from page 29
            if (!cj->has_ccfg_mac && cj->has_p29_mac && cj->ccfg_mac_blank) {
                if (cjtag_fill_ccfg_mac(cj, cj->mac, scratch_page) >= 0) {
                    s_len += (size_t)snprintf(summary + s_len, sizeof summary - s_len, "%sCCFG MAC filled from p29",
                                              s_len ? "; " : "");
                }
            }
            // 2) Enable SBL if only 1->0 bit transitions are needed
            if (classify_sbl_state(cj->bl_config) == 2) {
                if (cjtag_set_backdoor_any(cj, 1, false, scratch_page) > 0) {
                    s_len += (size_t)snprintf(summary + s_len, sizeof summary - s_len, "%sSBL enabled (no erase)",
                                              s_len ? "; " : "");
                }
            }
            xSemaphoreTake(lock, portMAX_DELAY);
            active_bl_config = cj->bl_config;
            update_health_locked(cj->has_ccfg_mac, cj->has_p29_mac, cj->ccfg_mac_blank, cj->bl_config, cj->ieee_mac,
                                 cj->mac);
            xSemaphoreGive(lock);
        } else if (cur_mode == CJTAG_MODE_FLASH && !cj->has_ccfg_mac) {
            if (!staged_fix_ccfg_mac || cjtag_fill_ccfg_mac(cj, cj->mac, scratch_page) < 0) {
                xSemaphoreTake(lock, portMAX_DELAY);
                task_busy = false;
                state = STATE_ERROR;
                snprintf(status_msg, sizeof status_msg,
                         staged_fix_ccfg_mac ? "Failed to write page-29 MAC %s to CCFG: %s"
                                             : "Refused: sensor %s has no factory MAC in CCFG — use One-Click Repair",
                         cj->mac, cj->error);
                xSemaphoreGive(lock);
                cjtag_release_and_reset(cj);
                release_cjtag_pins(pin_a, pin_b);
                restore_idle_power();
                return;
            }
        }
    }

    // --- Phase 3: Flash Staged Image (if requested) ---
    bool want_flash = (cur_mode == CJTAG_MODE_FLASH) ||
                      (cur_mode == CJTAG_MODE_PROVISION && prov_flash_staged && staged_pages > 0) ||
                      (cur_mode == CJTAG_MODE_REPAIR && repair_flash_after && staged_pages > 0);
    bool board_mismatch = false;
    if (!slipped && state == STATE_RUNNING && want_flash) {
        if (!cj->has_ccfg_mac) {
            blocked_for_repair = true;
            s_len += (size_t)snprintf(summary + s_len, sizeof summary - s_len,
                                      "%sCCFG MAC missing/corrupt — use One-Click Repair before flashing",
                                      s_len ? "; " : "");
        } else if (active_model[0] && staged_model[0] && strcmp(active_model, staged_model) != 0 && !prov_force_board) {
            board_mismatch = true;
            s_len += (size_t)snprintf(summary + s_len, sizeof summary - s_len,
                                      "%sboard mismatch (sensor is %s, staged is %s) — flash skipped",
                                      s_len ? "; " : "", active_model, staged_model);
        } else if (staged_pages > CJTAG_PAGE29_IDX && stage_read_page(CJTAG_PAGE29_IDX, scratch_page) &&
                   cjtag_page29_differs(cj, scratch_page)) {
            board_mismatch = true;
            s_len +=
                (size_t)snprintf(summary + s_len, sizeof summary - s_len, "%s%s", s_len ? "; " : "", k_page29_skip);
        } else {
            uint32_t target = staged_pages + (staged_wipe_nv ? 1u : 0u);
            xSemaphoreTake(lock, portMAX_DELAY);
            if (run_phase != PHASE_FLASH) {
                run_phase = PHASE_FLASH;
                pages_done_mask = 0;
                pages_done_count = 0;
                total_pages_target = target;
            }
            xSemaphoreGive(lock);
            if (!cjtag_do_flash(cj, target)) {
                slipped = true;
            } else {
                s_len += (size_t)snprintf(summary + s_len, sizeof summary - s_len, "%sflashed %" PRIu32 " pages%s",
                                          s_len ? "; " : "", target, staged_wipe_nv ? " (+NV wipe)" : "");
            }
        }
    }

    cjtag_release_and_reset(cj);
    release_cjtag_pins(pin_a, pin_b);

    xSemaphoreTake(lock, portMAX_DELAY);
    task_busy = false;
    if (state != STATE_RUNNING) {
        xSemaphoreGive(lock);
        restore_idle_power();
        return;
    }

    if (slipped) {
        slip_count++;
        state = STATE_SLIPPED;
        snprintf(status_msg, sizeof status_msg,
                 "Probe slipped at page %" PRIu32 " (%s) — touch M/C again to resume (%" PRIu32 "/%" PRIu32 " done)",
                 current_page, cj->error, pages_done_count, total_pages_target);
        xSemaphoreGive(lock);
        ESP_LOGW(TAG, "%s", status_msg);
        vTaskDelay(pdMS_TO_TICKS(250));
        return;
    }

    run_phase = PHASE_NONE;
    done_seq++;
    state = board_mismatch ? STATE_ERROR : STATE_DONE;
    if (cur_mode == CJTAG_MODE_PROVISION && !board_mismatch) {
        begin_await_detach_locked();
        snprintf(status_msg, sizeof status_msg, "%s: %.190s. Remove sensor for next!%s", active_mac,
                 summary[0] ? summary : "done", blocked_for_repair ? " (Repair needed)" : "");
    } else {
        clear_await_detach_locked();
        snprintf(status_msg, sizeof status_msg, "%s: %s. Lift probes!%s", active_mac, summary[0] ? summary : "done",
                 blocked_for_repair ? " (Repair needed)" : "");
    }
    xSemaphoreGive(lock);
    restore_idle_power();
    ESP_LOGI(TAG, "%s", status_msg);
}

static bool sbl_dump_fcfg1(sbl_t *sbl, uint8_t *out_1k)
{
    uint8_t verify_buf[256];
    if (!sbl_read_memory(sbl, CJTAG_FCFG1_ADDR, out_1k, CJTAG_FCFG1_SIZE)) {
        return false;
    }
    for (size_t off = 0; off < CJTAG_FCFG1_SIZE; off += sizeof verify_buf) {
        if (!sbl_read_memory(sbl, CJTAG_FCFG1_ADDR + (uint32_t)off, verify_buf, sizeof verify_buf) ||
            memcmp(out_1k + off, verify_buf, sizeof verify_buf) != 0) {
            return false;
        }
    }
    return true;
}

static void sbl_slipped(const char *where, const char *why)
{
    slip_count++;
    if (slip_count >= 10) {
        state = STATE_ERROR;
        snprintf(status_msg, sizeof status_msg, "SBL failed %" PRIu32 " times at %s: %s", slip_count, where, why);
        return;
    }
    state = STATE_SLIPPED;
    snprintf(status_msg, sizeof status_msg,
             "Contact lost at %s (%s): put the probes back to resume (%" PRIu32 "/%" PRIu32 " done)", where, why,
             pages_done_count, total_pages_target);
}

static void run_sbl_session(const sblprobe_result_t *map)
{
    sbl_t sbl;
    sbl_io_t sio = {
        .write = sbl_uart_write,
        .read = sbl_uart_read,
        .flush_input = sbl_uart_flush,
        .ctx = NULL,
    };
    sbl_init(&sbl, &sio);
    sbl.chip_id = map->chip_id;

    xSemaphoreTake(lock, portMAX_DELAY);
    if ((state != STATE_ARMED && state != STATE_SLIPPED) || !ensure_part()) {
        if (state == STATE_ARMED || state == STATE_SLIPPED) {
            state = STATE_ERROR;
            snprintf(status_msg, sizeof status_msg, "staging/cache partition unavailable");
        }
        xSemaphoreGive(lock);
        release_sbl_pins(true);
        restore_idle_power();
        return;
    }
    task_busy = true;
    xSemaphoreGive(lock);

    // Read FCFG1 USER_ID + IEEE MAC + Page 31 (double-read)
    uint8_t id_buf[12] = {0};
    uint8_t *p31 = scratch_page;
    if (!sbl_read_memory(&sbl, 0x50001294u, id_buf, 4) || !sbl_read_memory(&sbl, 0x500012F0u, id_buf + 4, 8) ||
        !sbl_dump_page(&sbl, CJTAG_CCFG_PAGE_IDX, p31)) {
        xSemaphoreTake(lock, portMAX_DELAY);
        task_busy = false;
        sbl_slipped("reading FCFG1/CCFG", sbl.error);
        xSemaphoreGive(lock);
        release_sbl_pins(true);
        return;
    }

    uint32_t user_id = le32(id_buf);
    uint32_t mac_lo = le32(id_buf + 4);
    uint32_t mac_hi = le32(id_buf + 8);
    uint64_t ieee_mac = ((uint64_t)mac_hi << 32) | mac_lo;

    const uint8_t *ccfg = p31 + (CJTAG_CCFG_ADDR - (CJTAG_CCFG_PAGE_IDX * CJTAG_PAGE));
    uint32_t bl_config = le32(ccfg + 0x30);
    const uint8_t *ccfg_mac = ccfg + 0x24;
    bool has_ccfg_mac = false;
    bool has_p29_mac = false;
    bool ccfg_mac_blank = true;
    for (int i = 0; i < 8; i++) {
        if (ccfg_mac[i] != 0xFF) {
            ccfg_mac_blank = false;
            break;
        }
    }
    uint8_t p29_mac[8] = {0};
    has_p29_mac = sbl_read_memory(&sbl, 0x0001D000u, p29_mac, sizeof p29_mac) && is_ascii_hex_mac(p29_mac);
    char found_mac[9] = {0};
    if (is_ascii_hex_mac(ccfg_mac)) {
        memcpy(found_mac, ccfg_mac, 8);
        has_ccfg_mac = true;
    } else if (has_p29_mac) {
        memcpy(found_mac, p29_mac, 8);
    } else {
        snprintf(found_mac, sizeof found_mac, "%08X", (unsigned)mac_lo);
    }

    xSemaphoreTake(lock, portMAX_DELAY);
    if (state != STATE_ARMED && state != STATE_SLIPPED) {
        task_busy = false;
        xSemaphoreGive(lock);
        release_sbl_pins(true);
        restore_idle_power();
        return;
    }

    if (state == STATE_SLIPPED && active_ieee_mac != 0 && active_ieee_mac != ieee_mac) {
        task_busy = false;
        snprintf(status_msg, sizeof status_msg, "Another sensor (%s, not %s): put %s back, or Disarm", found_mac,
                 active_mac, active_mac);
        xSemaphoreGive(lock);
        release_sbl_pins(true);
        vTaskDelay(pdMS_TO_TICKS(500));
        return;
    }

    identified = true;
    id_transport = 2;
    id_pads = 2;
    saved_sbl_map = *map;
    have_sbl_map = true;
    memcpy(id_mac, found_mac, sizeof id_mac);
    active_transport = 2;
    memcpy(active_mac, found_mac, sizeof active_mac);
    active_user_id = user_id;
    active_bl_config = bl_config;
    active_ieee_mac = ieee_mac;
    update_health_locked(has_ccfg_mac, has_p29_mac, ccfg_mac_blank, bl_config, ieee_mac, found_mac);

    bool backed_up = sensor_is_backed_up_locked(ieee_mac, found_mac);
    cjtag_mode_t cur_mode = mode;

    if (cur_mode == CJTAG_MODE_FLASH && !backed_up) {
        task_busy = false;
        state = STATE_ERROR;
        snprintf(status_msg, sizeof status_msg,
                 "Refused: dump %s first (or use One-Shot Provision to auto-dump & flash)", found_mac);
        xSemaphoreGive(lock);
        release_sbl_pins(true);
        restore_idle_power();
        return;
    }

    bool need_dump =
        (cur_mode == CJTAG_MODE_DUMP) || (cur_mode == CJTAG_MODE_PROVISION && (!backed_up || prov_force_dump));
    if (state == STATE_SLIPPED && run_phase != PHASE_DUMP && run_phase != PHASE_NONE) {
        need_dump = false;
    }

    int slot = -1;
    if (need_dump) {
        if (state == STATE_SLIPPED && active_dump_slot >= 0 && active_dump_erased) {
            slot = active_dump_slot;
        } else {
            slot = alloc_dump_slot_locked(ieee_mac);
            if (slot < 0) {
                task_busy = false;
                state = STATE_ERROR;
                snprintf(status_msg, sizeof status_msg,
                         "All %u dump cache slots hold unexported backups — export & clear them first",
                         (unsigned)STATION_DUMP_SLOTS);
                xSemaphoreGive(lock);
                release_sbl_pins(true);
                restore_idle_power();
                return;
            }
            if (!erase_dump_slot(slot)) {
                task_busy = false;
                state = STATE_ERROR;
                snprintf(status_msg, sizeof status_msg, "failed to erase dump cache slot %d", slot);
                xSemaphoreGive(lock);
                release_sbl_pins(true);
                restore_idle_power();
                return;
            }
            active_dump_slot = slot;
            active_dump_erased = true;
            pages_done_mask = 0;
            pages_done_count = 0;
            total_pages_target = CJTAG_TOTAL_PAGES;
        }
        run_phase = PHASE_DUMP;
    }

    state = STATE_RUNNING;
    snprintf(status_msg, sizeof status_msg, "Locked %s over SBL (R=GPIO%d, T=GPIO%d) — %s…", active_mac,
             cfg_sbl_pins[map->r_pad], cfg_sbl_pins[map->t_pad], need_dump ? "dumping" : "flashing");
    xSemaphoreGive(lock);
    ESP_LOGI(TAG, "%s", status_msg);

    bool ok = true;
    char summary[200] = "";
    size_t s_len = 0;
    bool blocked_for_repair = false;

    // --- Phase 1: Dump ---
    if (need_dump) {
        // Save page 31 (already in scratch_page) + FCFG1
        if ((pages_done_mask & (1u << CJTAG_CCFG_PAGE_IDX)) == 0) {
            if (!dump_slot_write_page(slot, CJTAG_CCFG_PAGE_IDX, scratch_page)) {
                ok = false;
            } else {
                xSemaphoreTake(lock, portMAX_DELAY);
                pages_done_mask |= (1u << CJTAG_CCFG_PAGE_IDX);
                pages_done_count = popcount32(pages_done_mask);
                xSemaphoreGive(lock);
            }
        }
        if (ok && !sbl_dump_fcfg1(&sbl, fcfg1_buf)) {
            ok = false;
        }
        for (uint32_t p = 0; ok && p < CJTAG_TOTAL_PAGES; p++) {
            if (state != STATE_RUNNING) {
                ok = false;
                break;
            }
            if ((pages_done_mask & (1u << p)) != 0) {
                continue;
            }
            current_page = p;
            if (!sbl_dump_page(&sbl, p, scratch_page) || !dump_slot_write_page(slot, p, scratch_page)) {
                ok = false;
                break;
            }
            xSemaphoreTake(lock, portMAX_DELAY);
            pages_done_mask |= (1u << p);
            pages_done_count = popcount32(pages_done_mask);
            snprintf(status_msg, sizeof status_msg, "Dumping %s (SBL): page %" PRIu32 " / 32 verified", active_mac,
                     pages_done_count);
            xSemaphoreGive(lock);
            ESP_LOGI(TAG, "%s", status_msg);
            vTaskDelay(1);
        }
        if (ok) {
            xSemaphoreTake(lock, portMAX_DELAY);
            ok = dump_slot_commit(slot, ieee_mac, user_id, bl_config, found_mac, fcfg1_buf, has_ccfg_mac ? 1u : 0u);
            if (ok) {
                active_dump_slot = -1;
                active_dump_erased = false;
                update_health_locked(has_ccfg_mac, has_p29_mac, ccfg_mac_blank, bl_config, ieee_mac, found_mac);
            }
            xSemaphoreGive(lock);
            if (ok) {
                s_len += (size_t)snprintf(summary + s_len, sizeof summary - s_len, "dumped to slot #%d", slot + 1);
            }
        }
    } else if (cur_mode == CJTAG_MODE_PROVISION) {
        s_len += (size_t)snprintf(summary + s_len, sizeof summary - s_len, "backup skipped (known)");
    }

    // Identify sensor board & current firmware (OWSI/OWSB or Stock Page 0 SHA-256)
    if (ok && state == STATE_RUNNING) {
        char det_model[16] = "", det_fw[40] = "", det_p0[17] = "";
        detect_firmware_info(detect_read_sbl_cb, &sbl, det_model, sizeof det_model, det_fw, sizeof det_fw, det_p0,
                             sizeof det_p0);
        xSemaphoreTake(lock, portMAX_DELAY);
        snprintf(active_model, sizeof active_model, "%s", det_model);
        snprintf(active_fw_info, sizeof active_fw_info, "%s", det_fw);
        snprintf(active_p0_hash, sizeof active_p0_hash, "%s", det_p0);
        xSemaphoreGive(lock);
    }

    // --- Phase 2: Safe Auto-Fix (program-only CCFG MAC fill from page 29) ---
    if (ok && state == STATE_RUNNING && !has_ccfg_mac) {
        bool allow_fix = (cur_mode == CJTAG_MODE_PROVISION && prov_auto_fix) ||
                         (cur_mode == CJTAG_MODE_FLASH && staged_fix_ccfg_mac);
        if (allow_fix && has_p29_mac && ccfg_mac_blank) {
            if (sbl_write_ccfg_mac(&sbl, found_mac)) {
                has_ccfg_mac = true;
                ccfg_mac_blank = false;
                s_len += (size_t)snprintf(summary + s_len, sizeof summary - s_len, "%sCCFG MAC filled from p29",
                                          s_len ? "; " : "");
                xSemaphoreTake(lock, portMAX_DELAY);
                update_health_locked(has_ccfg_mac, has_p29_mac, ccfg_mac_blank, bl_config, ieee_mac, found_mac);
                xSemaphoreGive(lock);
            }
        }
    }

    // --- Phase 3: Flash Staged Image ---
    bool want_flash =
        (cur_mode == CJTAG_MODE_FLASH) || (cur_mode == CJTAG_MODE_PROVISION && prov_flash_staged && staged_pages > 0);
    bool board_mismatch = false;
    if (ok && state == STATE_RUNNING && want_flash) {
        if (!has_ccfg_mac) {
            blocked_for_repair = true;
            s_len +=
                (size_t)snprintf(summary + s_len, sizeof summary - s_len,
                                 "%sCCFG MAC missing/corrupt — switch to cJTAG & One-Click Repair", s_len ? "; " : "");
        } else if (active_model[0] && staged_model[0] && strcmp(active_model, staged_model) != 0 && !prov_force_board) {
            board_mismatch = true;
            s_len += (size_t)snprintf(summary + s_len, sizeof summary - s_len,
                                      "%sboard mismatch (sensor is %s, staged is %s) — flash skipped",
                                      s_len ? "; " : "", active_model, staged_model);
        } else if (staged_pages > CJTAG_PAGE29_IDX && stage_read_page(CJTAG_PAGE29_IDX, scratch_page) &&
                   sbl_page29_differs(&sbl, scratch_page, CJTAG_PAGE)) {
            board_mismatch = true;
            s_len +=
                (size_t)snprintf(summary + s_len, sizeof summary - s_len, "%s%s", s_len ? "; " : "", k_page29_skip);
        } else {
            uint32_t target = staged_pages + (staged_wipe_nv ? 1u : 0u);
            xSemaphoreTake(lock, portMAX_DELAY);
            run_phase = PHASE_FLASH;
            pages_done_mask = 0;
            pages_done_count = 0;
            total_pages_target = target;
            xSemaphoreGive(lock);
            if (!sbl_stream_begin(&sbl)) {
                ok = false;
            }
            for (uint32_t p = 0; ok && p < staged_pages; p++) {
                if (state != STATE_RUNNING) {
                    ok = false;
                    break;
                }
                current_page = p;
                if (!stage_read_page(p, scratch_page) || !sbl_stream_page(&sbl, scratch_page, CJTAG_PAGE) ||
                    !sbl_verify_page(&sbl, p, scratch_page)) {
                    ok = false;
                    break;
                }
                xSemaphoreTake(lock, portMAX_DELAY);
                pages_done_mask |= (1u << p);
                pages_done_count = popcount32(pages_done_mask);
                snprintf(status_msg, sizeof status_msg, "Flashing %s (SBL): page %" PRIu32 " / %" PRIu32 " verified",
                         active_mac, pages_done_count, target);
                xSemaphoreGive(lock);
                ESP_LOGI(TAG, "%s", status_msg);
                vTaskDelay(1);
            }
            if (ok && !sbl_stream_end(&sbl)) {
                ok = false;
            }
            if (ok && staged_wipe_nv) {
                current_page = CJTAG_NV_PAGE_IDX;
                memset(scratch_page, 0xFF, CJTAG_PAGE);
                if (!sbl_write_nv(&sbl, scratch_page) || !sbl_verify_page(&sbl, CJTAG_NV_PAGE_IDX, scratch_page)) {
                    ok = false;
                } else {
                    xSemaphoreTake(lock, portMAX_DELAY);
                    pages_done_mask |= (1u << staged_pages);
                    pages_done_count = popcount32(pages_done_mask);
                    xSemaphoreGive(lock);
                }
            }
            if (ok) {
                s_len += (size_t)snprintf(summary + s_len, sizeof summary - s_len, "%sflashed %" PRIu32 " pages%s",
                                          s_len ? "; " : "", target, staged_wipe_nv ? " (+NV wipe)" : "");
            }
        }
    }

    // Power-cycle cleanly into sensor firmware (and honor bench_power)
    release_sbl_pins(true);
    vTaskDelay(pdMS_TO_TICKS(50));
    restore_idle_power();

    xSemaphoreTake(lock, portMAX_DELAY);
    task_busy = false;
    if (state != STATE_RUNNING) {
        xSemaphoreGive(lock);
        return;
    }
    if (!ok) {
        char where[32];
        snprintf(where, sizeof where, "page %" PRIu32, current_page);
        sbl_slipped(where, sbl.error[0] ? sbl.error : "verification error");
        xSemaphoreGive(lock);
        ESP_LOGW(TAG, "%s", status_msg);
        return;
    }

    run_phase = PHASE_NONE;
    done_seq++;
    state = board_mismatch ? STATE_ERROR : STATE_DONE;
    if (cur_mode == CJTAG_MODE_PROVISION && !board_mismatch) {
        begin_await_detach_locked();
        snprintf(status_msg, sizeof status_msg, "%s (SBL): %.190s. Remove sensor for next!%s", active_mac,
                 summary[0] ? summary : "done", blocked_for_repair ? " (Repair needed)" : "");
    } else {
        clear_await_detach_locked();
        snprintf(status_msg, sizeof status_msg, "%s (SBL): %s. Lift probes!%s", active_mac,
                 summary[0] ? summary : "done", blocked_for_repair ? " (Repair needed)" : "");
    }
    xSemaphoreGive(lock);
    ESP_LOGI(TAG, "%s", status_msg);
}

// --- Experimental W/S check ---

static bool witness_alive(int gpio)
{
    gpio_num_t pin = (gpio_num_t)gpio;
    gpio_set_direction(pin, GPIO_MODE_INPUT);
    gpio_pullup_dis(pin);
    gpio_pulldown_en(pin);
    bool alive = false;
    for (int i = 0; i < 50 && !alive; i++) {
        vTaskDelay(pdMS_TO_TICKS(20));
        alive = gpio_get_level(pin) != 0;
    }
    gpio_pulldown_dis(pin);
    return alive;
}

static bool ws_run(bool hold)
{
    release_sbl_pins(true);
    vTaskDelay(pdMS_TO_TICKS(200));
    if (hold) {
        sbl_pin_low(NULL, 1);
    }
    sbl_power(NULL, true);
    bool alive = witness_alive(cfg_sbl_pins[0]);
    release_sbl_pins(true);
    return alive;
}

static void ws_check(const sblprobe_io_t *io)
{
    if (!touch_gate(io)) {
        if (!need_lift) {
            note("Waiting: probe 1 on T (or R), probe 2 on the pad to test");
        }
        return;
    }
    bool free0 = ws_run(false), held0 = ws_run(true), free1 = ws_run(false), held1 = ws_run(true);
    xSemaphoreTake(lock, portMAX_DELAY);
    if (state == STATE_ARMED) {
        int p1 = cfg_sbl_pins[0], p2 = cfg_sbl_pins[1];
        if (free0 != free1 || held0 != held1) {
            snprintf(status_msg, sizeof status_msg,
                     "W/S: not the same twice (released: %s/%s, held: %s/%s): hold the probes still and try again",
                     free0 ? "alive" : "dead", free1 ? "alive" : "dead", held0 ? "alive" : "dead",
                     held1 ? "alive" : "dead");
        } else if (!free0) {
            snprintf(status_msg, sizeof status_msg,
                     "W/S: can't tell: the running sensor does not drive GPIO%d. Put probe 1 on the other of T/R.", p1);
        } else if (!held0) {
            snprintf(status_msg, sizeof status_msg,
                     "W/S: the pad under GPIO%d is S (held low, it kept the sensor in reset).", p2);
        } else {
            snprintf(status_msg, sizeof status_msg,
                     "W/S: the pad under GPIO%d is W (holding it low changed nothing; not S).", p2);
        }
        done_seq++;
        state = STATE_DONE;
    }
    xSemaphoreGive(lock);
    restore_idle_power();
    ESP_LOGI(TAG, "%s", status_msg);
}

static void identified_done(const char *how)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    if (state == STATE_ARMED) {
        identified = true;
        done_seq++;
        state = STATE_DONE;
        snprintf(status_msg, sizeof status_msg, "Identified %s: %s. Lift probes.", id_mac, how);
    }
    xSemaphoreGive(lock);
    restore_idle_power();
    ESP_LOGI(TAG, "%s", status_msg);
}

static void identify(cjtag_t *cj, esp_pin_ctx_t *pctx, const sblprobe_io_t *sbl_io)
{
    cjtag_transport_t tr = cfg_transport;
    if (tr == CJTAG_TRANSPORT_WS) {
        ws_check(sbl_io);
        return;
    }
    if (tr == CJTAG_TRANSPORT_CJTAG) {
        if (!sbl_powered) {
            sbl_power(NULL, true);
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        if (probe_with_polarity(cj, pctx, cfg_pin_a, cfg_pin_b, true)) {
            xSemaphoreTake(lock, portMAX_DELAY);
            id_transport = 1;
            id_tck = pctx->tck_pin;
            id_tms = pctx->tms_pin;
            memcpy(id_mac, cj->mac, sizeof id_mac);
            memcpy(active_mac, cj->mac, sizeof active_mac);
            active_user_id = cj->user_id;
            active_bl_config = cj->bl_config;
            active_ieee_mac = cj->ieee_mac;
            active_transport = 1;
            active_tck = id_tck;
            active_tms = id_tms;
            update_health_locked(cj->has_ccfg_mac, cj->has_p29_mac, cj->ccfg_mac_blank, cj->bl_config, cj->ieee_mac,
                                 cj->mac);
            xSemaphoreGive(lock);
            cjtag_release_and_reset(cj);
            release_cjtag_pins(cfg_pin_a, cfg_pin_b);
            release_sbl_pins(false);
            char how[64];
            snprintf(how, sizeof how, "cJTAG, TCKC (C) GPIO%d, TMSC (M) GPIO%d", id_tck, id_tms);
            identified_done(how);
            return;
        }
    }
    if (tr == CJTAG_TRANSPORT_SBL2) {
        if (!touch_gate(sbl_io)) {
            if (!need_lift) {
                note("Waiting: hold the two probes on the sensor's TX and RX pads");
            }
            return;
        }
        sblprobe_result_t found = {0};
        if (sblprobe_find_n(sbl_io, 2, &found)) {
            char where[24];
            snprintf(where, sizeof where, "R=GPIO%d T=GPIO%d", cfg_sbl_pins[found.r_pad], cfg_sbl_pins[found.t_pad]);
            note("Found the bootloader on %s, backdoor GPIO%d: confirming", where, cfg_sbl_pins[found.backdoor_pad]);
            uint32_t cid = 0;
            char err[96] = "";
            release_sbl_pins(true);
            if (sblprobe_enter(sbl_io, &found, &cid, err, sizeof err) && cid == found.chip_id) {
                sbl_t sbl;
                sbl_io_t sio = {.write = sbl_uart_write, .read = sbl_uart_read, .flush_input = sbl_uart_flush};
                sbl_init(&sbl, &sio);
                uint8_t mac[8] = {0}, p29[8] = {0}, ieee[8] = {0}, uid[4] = {0}, bl[4] = {0};
                bool read_ccfg = sbl_read_memory(&sbl, CJTAG_CCFG_ADDR + 0x24u, mac, sizeof mac);
                bool has_ccfg = read_ccfg && is_ascii_hex_mac(mac);
                bool blank = read_ccfg;
                for (int i = 0; blank && i < 8; i++) {
                    if (mac[i] != 0xFF) {
                        blank = false;
                    }
                }
                bool has_p29 = sbl_read_memory(&sbl, 0x0001D000u, p29, sizeof p29) && is_ascii_hex_mac(p29);
                sbl_read_memory(&sbl, 0x50001294u, uid, sizeof uid);
                sbl_read_memory(&sbl, 0x500012F0u, ieee, sizeof ieee);
                sbl_read_memory(&sbl, CJTAG_CCFG_ADDR + 0x30u, bl, sizeof bl);
                xSemaphoreTake(lock, portMAX_DELAY);
                if (has_ccfg) {
                    memcpy(id_mac, mac, 8);
                } else if (has_p29) {
                    memcpy(id_mac, p29, 8);
                } else {
                    snprintf(id_mac, sizeof id_mac, "%08" PRIX32, le32(ieee));
                }
                id_mac[8] = 0;
                memcpy(active_mac, id_mac, sizeof active_mac);
                active_user_id = le32(uid);
                active_bl_config = le32(bl);
                active_ieee_mac = ((uint64_t)le32(ieee + 4) << 32) | le32(ieee);
                active_transport = 2;
                saved_sbl_map = found;
                have_sbl_map = true;
                id_transport = 2;
                id_pads = 2;
                update_health_locked(has_ccfg, has_p29, blank, active_bl_config, active_ieee_mac, id_mac);
                xSemaphoreGive(lock);
                release_sbl_pins(true);
                char how[96];
                snprintf(how, sizeof how, "SBL, %s, backdoor GPIO%d, chip 0x%08" PRIX32, where,
                         cfg_sbl_pins[found.backdoor_pad], found.chip_id);
                identified_done(how);
                return;
            }
            note("Not confirmed (the bootloader on %s answered once, then not the same): hold the probes still", where);
        } else {
            note("Nothing answered on these two pads (%s): lift the probes, then try again", found.error);
        }
        release_sbl_pins(true);
        need_lift = true;
        touch_streak = 0;
        return;
    }
    vTaskDelay(pdMS_TO_TICKS(150));
}

static void wait_for_detach(cjtag_t *cj, esp_pin_ctx_t *pctx, const sblprobe_io_t *sbl_io)
{
    cjtag_transport_t tr = cfg_transport;
    if (tr == CJTAG_TRANSPORT_SBL2) {
        if (sbl_powered || sbl_uart_is_open) {
            release_sbl_pins(true);
        } else {
            sbl_power(NULL, false);
        }
        power_detected = probe_power_pin();
        bool on = sblprobe_touched(sbl_io, 2);
        if (on) {
            detach_streak = 0;
        } else {
            detach_streak++;
            if (detach_streak >= DETACH_TOUCH_STEADY) {
                xSemaphoreTake(lock, portMAX_DELAY);
                bool rearmed = (state == STATE_DONE && mode == CJTAG_MODE_PROVISION && awaiting_detach);
                if (rearmed) {
                    rearm_next_provision_locked();
                }
                xSemaphoreGive(lock);
                if (rearmed) {
                    ESP_LOGI(TAG, "%s", status_msg);
                }
                return;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(TOUCH_POLL_MS));
        return;
    }

    if (tr == CJTAG_TRANSPORT_CJTAG) {
        vTaskDelay(pdMS_TO_TICKS(250));
        if (state != STATE_DONE || mode != CJTAG_MODE_PROVISION || !awaiting_detach) {
            return;
        }
        if (!sbl_powered) {
            sbl_power(NULL, true);
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        if (probe_with_polarity(cj, pctx, cfg_pin_a, cfg_pin_b, true)) {
            xSemaphoreTake(lock, portMAX_DELAY);
            if (state != STATE_DONE || mode != CJTAG_MODE_PROVISION || !awaiting_detach) {
                xSemaphoreGive(lock);
                cjtag_release_and_reset(cj);
                release_cjtag_pins(cfg_pin_a, cfg_pin_b);
                restore_idle_power();
                return;
            }
            if (same_sensor_as_last_done(cj->ieee_mac, cj->mac)) {
                xSemaphoreGive(lock);
                cjtag_release_and_reset(cj);
                release_cjtag_pins(cfg_pin_a, cfg_pin_b);
                restore_idle_power();
                detach_streak = 0;
                vTaskDelay(pdMS_TO_TICKS(350));
                return;
            }
            // Different sensor detected directly (fast swap): reset per-session state and start provisioning it!
            reset_session_for_next_locked();
            clear_await_detach_locked();
            state = STATE_ARMED;
            xSemaphoreGive(lock);
            ESP_LOGI(TAG, "New sensor %s detected — starting next One-Shot Provision", cj->mac);
            run_cjtag_session(cj, pctx, cfg_pin_a, cfg_pin_b);
            return;
        }
        release_cjtag_pins(cfg_pin_a, cfg_pin_b);
        restore_idle_power();
        detach_streak++;
        if (detach_streak >= CJTAG_DETACH_STEADY) {
            xSemaphoreTake(lock, portMAX_DELAY);
            bool rearmed = (state == STATE_DONE && mode == CJTAG_MODE_PROVISION && awaiting_detach);
            if (rearmed) {
                rearm_next_provision_locked();
            }
            xSemaphoreGive(lock);
            if (rearmed) {
                ESP_LOGI(TAG, "%s", status_msg);
            }
        }
        return;
    }

    vTaskDelay(pdMS_TO_TICKS(150));
}

static void task(void *arg)
{
    (void)arg;
    static cjtag_t cj;
    esp_pin_ctx_t pctx = {0};
    sblprobe_io_t sbl_io = {
        .pin_low = sbl_pin_low,
        .pin_release = sbl_pin_release,
        .pin_read = sbl_pin_read,
        .power = sbl_power,
        .uart_open = sbl_uart_open,
        .uart_close = sbl_uart_close,
        .uart_write = sbl_uart_write,
        .uart_read = sbl_uart_read,
        .uart_flush = sbl_uart_flush,
        .sleep_ms = sbl_sleep_ms,
        .touching = sbl_pin_touching,
        .ctx = NULL,
    };

    sbl_power(NULL, false);
    for (;;) {
        if (state == STATE_DONE && mode == CJTAG_MODE_PROVISION && awaiting_detach) {
            wait_for_detach(&cj, &pctx, &sbl_io);
            continue;
        }
        if (state != STATE_ARMED && state != STATE_SLIPPED) {
            if (bench_power) {
                if (!sbl_powered) {
                    sbl_power(NULL, true);
                }
                power_detected = true;
            } else if (sbl_powered) {
                sbl_power(NULL, false);
            } else {
                power_detected = probe_power_pin();
            }
            vTaskDelay(pdMS_TO_TICKS(150));
            continue;
        }

        if (mode == CJTAG_MODE_IDENTIFY) {
            identify(&cj, &pctx, &sbl_io);
            continue;
        }

        // One-Shot Provision or One-Click Repair: auto-detect polarity & run full pipeline in one probe touch!
        if (mode == CJTAG_MODE_PROVISION || mode == CJTAG_MODE_REPAIR) {
            cjtag_transport_t tr = (mode == CJTAG_MODE_REPAIR) ? CJTAG_TRANSPORT_CJTAG : cfg_transport;
            if (tr == CJTAG_TRANSPORT_CJTAG) {
                if (!sbl_powered) {
                    sbl_power(NULL, true);
                    vTaskDelay(pdMS_TO_TICKS(50));
                }
                if (probe_with_polarity(&cj, &pctx, cfg_pin_a, cfg_pin_b, true)) {
                    run_cjtag_session(&cj, &pctx, cfg_pin_a, cfg_pin_b);
                    continue;
                }
                vTaskDelay(pdMS_TO_TICKS(150));
                continue;
            }
            if (tr == CJTAG_TRANSPORT_SBL2) {
                if (!touch_gate(&sbl_io)) {
                    if (!need_lift) {
                        note("Waiting: hold the two probes on the sensor's TX and RX pads");
                    }
                    continue;
                }
                sblprobe_result_t found = {0};
                if (sblprobe_find_n(&sbl_io, 2, &found)) {
                    char err[96] = "";
                    uint32_t cid = 0;
                    release_sbl_pins(true);
                    if (sblprobe_enter(&sbl_io, &found, &cid, err, sizeof err) && cid == found.chip_id) {
                        run_sbl_session(&found);
                        continue;
                    }
                    note("Not confirmed (%s): hold the probes still and try again", err);
                } else {
                    note("Nothing answered on these two pads (%s): lift probes, then try again", found.error);
                }
                release_sbl_pins(true);
                need_lift = true;
                touch_streak = 0;
                continue;
            }
            vTaskDelay(pdMS_TO_TICKS(150));
            continue;
        }

        // Legacy 2-step Dump, Flash, or Enable SBL: use identified transport & pins
        if (id_transport == 1) {
            if (!sbl_powered) {
                sbl_power(NULL, true);
                vTaskDelay(pdMS_TO_TICKS(50));
            }
            if (probe_with_polarity(&cj, &pctx, id_tck, id_tms, false)) {
                run_cjtag_session(&cj, &pctx, id_tck, id_tms);
                continue;
            }
        } else if (id_transport == 2) {
            if (id_pads == 2 && !touch_gate(&sbl_io)) {
                if (!need_lift) {
                    note("Waiting: hold the two probes on the identified TX and RX pads");
                }
                continue;
            }
            uint32_t cid = 0;
            char err[96] = "";
            if (sblprobe_enter(&sbl_io, &saved_sbl_map, &cid, err, sizeof err) && cid == saved_sbl_map.chip_id) {
                run_sbl_session(&saved_sbl_map);
                continue;
            }
            release_sbl_pins(true);
            if (id_pads == 2) {
                note("Nothing answered on the identified pads (%s): lift the probes, then try again", err);
                need_lift = true;
                touch_streak = 0;
                continue;
            }
            note("Waiting for the sensor on the identified pads (%s)", err);
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        vTaskDelay(pdMS_TO_TICKS(150));
    }
}

void cjtag_task_start(void)
{
    if (!lock) {
        lock = xSemaphoreCreateMutex();
    }
    history_load();
    dump_slots_scan();
    stage_load();
    xTaskCreate(task, "cjtag", 8192, NULL, 6, NULL);
}

// --- Public control API ---

bool cjtag_task_set_bench_power(bool on, char *msg, size_t msg_cap)
{
    if (!lock) {
        lock = xSemaphoreCreateMutex();
    }
    xSemaphoreTake(lock, portMAX_DELAY);
    bench_power = on;
    if (state != STATE_RUNNING) {
        sbl_power(NULL, on);
        if (on) {
            power_detected = true;
        }
    }
    snprintf(msg, msg_cap,
             on ? "Bench power ON (GPIO%d supplying 3.3V continuously)" : "Bench power OFF (automatic power control)",
             cfg_power_pin);
    xSemaphoreGive(lock);
    ESP_LOGI(TAG, "%s", msg);
    return true;
}

bool cjtag_task_get_bench_power(void)
{
    return bench_power;
}

bool cjtag_task_stage_begin(bool wipe_nv, bool fix_ccfg_mac, bool require_identified, char *err, size_t err_cap)
{
    if (!lock) {
        lock = xSemaphoreCreateMutex();
    }
    xSemaphoreTake(lock, portMAX_DELAY);
    if (state == STATE_RUNNING || task_busy) {
        snprintf(err, err_cap, "station operation in progress");
        xSemaphoreGive(lock);
        return false;
    }
    if (require_identified && !identified) {
        snprintf(err, err_cap, "identify the sensor's pins first (Identify)");
        xSemaphoreGive(lock);
        return false;
    }
    stage_erased = false;
    if (!ensure_stage_erased()) {
        snprintf(err, err_cap, "unable to erase staging flash region");
        xSemaphoreGive(lock);
        return false;
    }
    staged_bytes = 0;
    staged_pages = 0;
    staged_name[0] = '\0';
    staged_wipe_nv = wipe_nv;
    staged_fix_ccfg_mac = fix_ccfg_mac;
    xSemaphoreGive(lock);
    return true;
}

void cjtag_task_stage_set_name(const char *name)
{
    if (!lock || !name) {
        return;
    }
    xSemaphoreTake(lock, portMAX_DELAY);
    snprintf(staged_name, sizeof staged_name, "%s", name);
    xSemaphoreGive(lock);
}

bool cjtag_task_stage_feed(const uint8_t *data, size_t len)
{
    if (staged_bytes + len > CJTAG_APP_END || !page_part || !stage_erased) {
        return false;
    }
    if (len > 0 && esp_partition_write(page_part, STAGE_OFF + staged_bytes, data, len) != ESP_OK) {
        return false;
    }
    staged_bytes += len;
    return true;
}

bool cjtag_task_stage_end(bool rx_ok, cjtag_transport_t transport, bool auto_arm, char *msg, size_t msg_cap)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    if (!rx_ok || staged_bytes == 0 || (staged_bytes % 4u) != 0 || !stage_read_page(0, scratch_page)) {
        staged_bytes = 0;
        staged_pages = 0;
        stage_erased = false;
        snprintf(msg, msg_cap, "invalid CC1310 image (must be 1..122880 bytes, multiple of 4)");
        xSemaphoreGive(lock);
        return false;
    }
    const uint8_t *p0 = scratch_page;
    uint32_t sp = le32(p0);
    uint32_t reset = le32(p0 + 4);
    if (!(sp > 0x20000000u && sp <= 0x20005000u && (reset & 1u) != 0 && reset < CJTAG_APP_END)) {
        staged_bytes = 0;
        staged_pages = 0;
        stage_erased = false;
        snprintf(msg, msg_cap, "refused: not a CC1310 image (invalid vector table in page 0)");
        xSemaphoreGive(lock);
        return false;
    }

    staged_pages = (uint32_t)((staged_bytes + CJTAG_PAGE - 1u) / CJTAG_PAGE);
    {
        char dummy_fw[40] = "";
        detect_firmware_info(detect_read_stage_cb, NULL, staged_model, sizeof staged_model, dummy_fw, sizeof dummy_fw,
                             NULL, 0);
    }
    stage_save_hdr_locked();
    if (auto_arm) {
        total_pages_target = staged_pages + (staged_wipe_nv ? 1u : 0u);
        pages_done_mask = 0;
        pages_done_count = 0;
        current_page = 0;
        slip_count = 0;
        run_phase = PHASE_FLASH;
        active_mac[0] = '\0';
        active_ieee_mac = 0;
        active_transport = 0;
        (void)transport;
        mode = CJTAG_MODE_FLASH;
        state = STATE_ARMED;
        const char *tr_label = id_transport != 2 ? "cJTAG, identified pins"
                               : id_pads == 2    ? "SBL, two hand probes on the identified TX/RX"
                                                 : "SBL, identified pads";
        snprintf(status_msg, sizeof status_msg,
                 "Armed Station Flash [%s] (%u B, %" PRIu32 " pages%s) — connect sensor!", tr_label,
                 (unsigned)staged_bytes, staged_pages, staged_wipe_nv ? " + NV wipe" : "");
        snprintf(msg, msg_cap, "%s", status_msg);
    } else {
        // If already armed in One-Shot Provision, automatically enable flashing the newly staged image
        if (state == STATE_ARMED && mode == CJTAG_MODE_PROVISION) {
            prov_flash_staged = true;
        }
        snprintf(msg, msg_cap, "Staged %s%s%u B (%" PRIu32 " pages%s) — persisted across reboots",
                 staged_name[0] ? staged_name : "", staged_name[0] ? " · " : "", (unsigned)staged_bytes, staged_pages,
                 staged_wipe_nv ? " + NV wipe" : "");
    }
    xSemaphoreGive(lock);
    return true;
}

void cjtag_task_stage_clear(void)
{
    if (!lock) {
        return;
    }
    xSemaphoreTake(lock, portMAX_DELAY);
    if (state != STATE_RUNNING && !task_busy) {
        staged_bytes = 0;
        staged_pages = 0;
        staged_name[0] = '\0';
        staged_model[0] = '\0';
        stage_erased = false;
        if (ensure_part()) {
            (void)esp_partition_erase_range(page_part, STAGE_HDR_OFF, CJTAG_PAGE);
        }
    }
    xSemaphoreGive(lock);
}

bool cjtag_task_arm_provision(cjtag_transport_t transport, bool auto_fix, bool force_dump, bool flash_staged,
                              bool wipe_nv, bool force_board, char *msg, size_t msg_cap)
{
    if (!lock) {
        lock = xSemaphoreCreateMutex();
    }
    xSemaphoreTake(lock, portMAX_DELAY);
    if (state == STATE_RUNNING || task_busy) {
        snprintf(msg, msg_cap, "station operation in progress");
        xSemaphoreGive(lock);
        return false;
    }
    if (transport == CJTAG_TRANSPORT_SBL2 && !bench_power && !sbl_powered && !power_detected && !probe_power_pin()) {
        snprintf(msg, msg_cap, "No sensor detected on GPIO%d: connect sensor VCC (+) to GPIO%d (not 3V3) and GND (-)",
                 cfg_power_pin, cfg_power_pin);
        xSemaphoreGive(lock);
        return false;
    }
    if (flash_staged && staged_pages == 0) {
        flash_staged = false;
    }
    cfg_transport = (transport == CJTAG_TRANSPORT_SBL2) ? CJTAG_TRANSPORT_SBL2 : CJTAG_TRANSPORT_CJTAG;
    prov_auto_fix = auto_fix;
    prov_force_dump = force_dump;
    prov_flash_staged = flash_staged;
    prov_force_board = force_board;
    staged_wipe_nv = wipe_nv;
    touch_streak = 0;
    need_lift = false;
    pages_done_mask = 0;
    pages_done_count = 0;
    total_pages_target = CJTAG_TOTAL_PAGES;
    current_page = 0;
    slip_count = 0;
    active_dump_slot = -1;
    active_dump_erased = false;
    run_phase = PHASE_NONE;
    active_mac[0] = '\0';
    active_ieee_mac = 0;
    active_transport = 0;
    clear_await_detach_locked();
    mode = CJTAG_MODE_PROVISION;
    state = STATE_ARMED;
    snprintf(status_msg, sizeof status_msg, "One-Shot Provision armed [%s]%s — touch probes to sensor!",
             cfg_transport == CJTAG_TRANSPORT_SBL2 ? "SBL T/R" : "cJTAG M/C",
             flash_staged ? " (dump if new + fix + flash)" : " (identify + dump if new + fix)");
    snprintf(msg, msg_cap, "%s", status_msg);
    xSemaphoreGive(lock);
    return true;
}

bool cjtag_task_arm_repair(const char *target_mac, bool enable_sbl, bool flash_after, char *msg, size_t msg_cap)
{
    if (!lock) {
        lock = xSemaphoreCreateMutex();
    }
    char norm_mac[12] = "";
    if (target_mac && target_mac[0] != '\0') {
        if (strcasecmp(target_mac, "fcfg1") == 0) {
            snprintf(norm_mac, sizeof norm_mac, "FCFG1");
        } else {
            if (strlen(target_mac) != 8) {
                snprintf(msg, msg_cap, "MAC must be 8 hex digits or 'fcfg1'");
                return false;
            }
            for (int i = 0; i < 8; i++) {
                norm_mac[i] = (char)toupper((unsigned char)target_mac[i]);
            }
            norm_mac[8] = '\0';
            if (!is_ascii_hex_mac((const uint8_t *)norm_mac)) {
                snprintf(msg, msg_cap, "MAC must be 8 valid hex digits (not 00000000)");
                return false;
            }
        }
    }
    xSemaphoreTake(lock, portMAX_DELAY);
    if (state == STATE_RUNNING || task_busy) {
        snprintf(msg, msg_cap, "station operation in progress");
        xSemaphoreGive(lock);
        return false;
    }
    cfg_transport = CJTAG_TRANSPORT_CJTAG;
    memcpy(repair_target_mac, norm_mac, sizeof repair_target_mac);
    repair_enable_sbl = enable_sbl;
    repair_flash_after = flash_after && (staged_pages > 0);
    touch_streak = 0;
    need_lift = false;
    pages_done_mask = 0;
    pages_done_count = 0;
    total_pages_target = 1;
    current_page = 0;
    slip_count = 0;
    active_dump_slot = -1;
    active_dump_erased = false;
    run_phase = PHASE_NONE;
    active_mac[0] = '\0';
    active_ieee_mac = 0;
    active_transport = 0;
    clear_await_detach_locked();
    mode = CJTAG_MODE_REPAIR;
    state = STATE_ARMED;
    snprintf(status_msg, sizeof status_msg, "One-Click Repair armed [cJTAG M/C]%s%s — hold probes steadily!",
             norm_mac[0] ? " (write MAC)" : "", enable_sbl ? " (+SBL)" : "");
    snprintf(msg, msg_cap, "%s", status_msg);
    xSemaphoreGive(lock);
    return true;
}

bool cjtag_task_arm(cjtag_mode_t new_mode, cjtag_transport_t transport, char *msg, size_t msg_cap)
{
    if (!lock) {
        lock = xSemaphoreCreateMutex();
    }
    xSemaphoreTake(lock, portMAX_DELAY);

    if (new_mode == CJTAG_MODE_NONE) {
        state = STATE_IDLE;
        mode = CJTAG_MODE_NONE;
        run_phase = PHASE_NONE;
        active_transport = 0;
        clear_await_detach_locked();
        xSemaphoreGive(lock);
        while (task_busy) {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        xSemaphoreTake(lock, portMAX_DELAY);
        release_cjtag_pins(cfg_pin_a, cfg_pin_b);
        release_sbl_pins(false);
        restore_idle_power();
        active_dump_slot = -1;
        active_dump_erased = false;
        snprintf(status_msg, sizeof status_msg, "Disarmed.");
        snprintf(msg, msg_cap, "%s", status_msg);
        xSemaphoreGive(lock);
        return true;
    }

    bool needs_pwr = (new_mode == CJTAG_MODE_IDENTIFY)
                         ? (transport == CJTAG_TRANSPORT_SBL2 || transport == CJTAG_TRANSPORT_WS)
                         : (id_transport == 2);
    if (needs_pwr && !bench_power && !sbl_powered && !power_detected && !probe_power_pin()) {
        snprintf(msg, msg_cap, "No sensor detected on GPIO%d: connect sensor VCC (+) to GPIO%d (not 3V3) and GND (-)",
                 cfg_power_pin, cfg_power_pin);
        xSemaphoreGive(lock);
        return false;
    }

    touch_streak = 0;
    need_lift = false;
    clear_await_detach_locked();
    active_dump_slot = -1;
    active_dump_erased = false;
    run_phase = PHASE_NONE;
    if (new_mode == CJTAG_MODE_IDENTIFY && transport != CJTAG_TRANSPORT_WS) {
        identified = false;
        id_transport = 0;
        have_sbl_map = false;
        id_mac[0] = '\0';
        active_mac[0] = '\0';
        active_ieee_mac = 0;
        active_tck = -1;
        active_tms = -1;
        active_transport = 0;
        active_health.valid = false;
    }
    if (new_mode == CJTAG_MODE_IDENTIFY) {
        cfg_transport = transport;
        mode = new_mode;
        const char *label = (transport == CJTAG_TRANSPORT_SBL2) ? "SBL T/R, two probes"
                            : (transport == CJTAG_TRANSPORT_WS) ? "W/S check (experimental), two probes"
                                                                : "cJTAG M/C, two probes";
        snprintf(status_msg, sizeof status_msg, "Identify armed [%s]: connect the sensor", label);
        state = STATE_ARMED;
        snprintf(msg, msg_cap, "%s", status_msg);
        xSemaphoreGive(lock);
        return true;
    }
    if (!identified) {
        snprintf(msg, msg_cap, "identify the sensor's pins first (Identify), or use One-Shot Provision");
        xSemaphoreGive(lock);
        return false;
    }
    if (new_mode == CJTAG_MODE_ENABLE_SBL && id_transport != 1) {
        snprintf(msg, msg_cap, "Enable SBL requires cJTAG (M/C): Identify with cJTAG first");
        xSemaphoreGive(lock);
        return false;
    }
    if (new_mode == CJTAG_MODE_FLASH && staged_pages == 0) {
        snprintf(msg, msg_cap, "upload/stage a CC1310 .bin image first");
        xSemaphoreGive(lock);
        return false;
    }

    pages_done_mask = 0;
    pages_done_count = 0;
    current_page = 0;
    slip_count = 0;
    active_mac[0] = '\0';
    active_ieee_mac = 0;
    active_tck = -1;
    active_tms = -1;
    active_transport = 0;
    (void)transport;
    mode = new_mode;

    const char *tr_label = id_transport != 2 ? "cJTAG, identified pins"
                           : id_pads == 2    ? "SBL, two hand probes on the identified TX/RX"
                                             : "SBL, identified pads";
    if (new_mode == CJTAG_MODE_DUMP) {
        total_pages_target = CJTAG_TOTAL_PAGES;
        snprintf(status_msg, sizeof status_msg, "Armed Station Dump [%s] — connect sensor!", tr_label);
    } else if (new_mode == CJTAG_MODE_ENABLE_SBL) {
        total_pages_target = 1;
        snprintf(status_msg, sizeof status_msg,
                 "Armed Enable SBL (BL_CONFIG -> 0xC5FE01C5, DIO1 low) [%s] — hold M/C probes steadily!", tr_label);
    } else {
        total_pages_target = staged_pages + (staged_wipe_nv ? 1u : 0u);
        snprintf(status_msg, sizeof status_msg, "Armed Station Flash [%s] (%" PRIu32 " pages) — connect sensor!",
                 tr_label, total_pages_target);
    }
    state = STATE_ARMED;
    snprintf(msg, msg_cap, "%s", status_msg);
    xSemaphoreGive(lock);
    return true;
}

// --- Dump cache accessors ---

int cjtag_task_latest_dump_slot(void)
{
    if (!lock) {
        return -1;
    }
    xSemaphoreTake(lock, portMAX_DELAY);
    int s = latest_dump_slot_locked();
    xSemaphoreGive(lock);
    return s;
}

bool cjtag_task_get_dump_slot_info(int slot, station_dump_info_t *out)
{
    if (!lock || !out) {
        return false;
    }
    xSemaphoreTake(lock, portMAX_DELAY);
    if (slot < 0) {
        slot = latest_dump_slot_locked();
    }
    bool ok = slot >= 0 && slot < (int)STATION_DUMP_SLOTS && dump_slots[slot].valid;
    if (ok) {
        *out = dump_slots[slot];
    }
    xSemaphoreGive(lock);
    return ok;
}

bool cjtag_task_get_dump_slot_page(int slot, uint32_t page_idx, uint8_t *out_4k)
{
    if (!lock || page_idx >= CJTAG_TOTAL_PAGES) {
        return false;
    }
    xSemaphoreTake(lock, portMAX_DELAY);
    if (slot < 0) {
        slot = latest_dump_slot_locked();
    }
    bool ok = false;
    if (slot >= 0 && slot < (int)STATION_DUMP_SLOTS && dump_slots[slot].valid && ensure_part()) {
        uint16_t ps = dump_slots[slot].page_slot[page_idx];
        if (ps == POOL_SLOT_BLANK) {
            memset(out_4k, 0xFF, CJTAG_PAGE);
            ok = true;
        } else if (ps < STATION_POOL_SLOTS) {
            ok = esp_partition_read(page_part, pool_off(ps), out_4k, CJTAG_PAGE) == ESP_OK;
        }
    }
    xSemaphoreGive(lock);
    return ok;
}

bool cjtag_task_get_dump_slot_fcfg1(int slot, uint8_t *out_1k)
{
    if (!lock) {
        return false;
    }
    xSemaphoreTake(lock, portMAX_DELAY);
    if (slot < 0) {
        slot = latest_dump_slot_locked();
    }
    bool ok =
        slot >= 0 && slot < (int)STATION_DUMP_SLOTS && dump_slots[slot].valid && ensure_part() &&
        esp_partition_read(page_part, manifest_off(slot) + MANIFEST_FCFG1_OFF, out_1k, CJTAG_FCFG1_SIZE) == ESP_OK;
    xSemaphoreGive(lock);
    return ok;
}

void cjtag_task_note_slot_exported(int slot)
{
    if (!lock) {
        return;
    }
    xSemaphoreTake(lock, portMAX_DELAY);
    if (slot < 0) {
        slot = latest_dump_slot_locked();
    }
    if (slot >= 0 && slot < (int)STATION_DUMP_SLOTS && dump_slots[slot].valid) {
        if (!dump_slots[slot].exported && ensure_part()) {
            uint32_t exp_magic = DUMP_EXPORTED_MAGIC;
            if (esp_partition_write(page_part, manifest_off(slot) + MANIFEST_EXP_OFF, &exp_magic, sizeof exp_magic) ==
                ESP_OK) {
                dump_slots[slot].exported = true;
            }
        }
        history_record(dump_slots[slot].ieee_mac, dump_slots[slot].mac);
        if (active_health.valid && active_ieee_mac == dump_slots[slot].ieee_mac) {
            active_health.in_history = true;
        }
    }
    xSemaphoreGive(lock);
}

bool cjtag_task_clear_dumps(bool only_exported, char *msg, size_t msg_cap)
{
    if (!lock) {
        return false;
    }
    xSemaphoreTake(lock, portMAX_DELAY);
    if (state == STATE_RUNNING || task_busy) {
        snprintf(msg, msg_cap, "station operation in progress");
        xSemaphoreGive(lock);
        return false;
    }
    int cleared = 0;
    for (int i = 0; i < (int)STATION_DUMP_SLOTS; i++) {
        if (dump_slots[i].valid && (!only_exported || dump_slots[i].exported)) {
            if (erase_dump_slot(i)) {
                cleared++;
            }
        }
    }
    if (active_health.valid) {
        active_health.cached_slot = find_dump_slot(active_ieee_mac, active_mac);
    }
    snprintf(msg, msg_cap, "Cleared %d cached dump slot(s).", cleared);
    xSemaphoreGive(lock);
    return true;
}

int cjtag_task_unexported_count(void)
{
    if (!lock) {
        return 0;
    }
    xSemaphoreTake(lock, portMAX_DELAY);
    int n = 0;
    for (int i = 0; i < (int)STATION_DUMP_SLOTS; i++) {
        if (dump_slots[i].valid && !dump_slots[i].exported) {
            n++;
        }
    }
    xSemaphoreGive(lock);
    return n;
}

bool cjtag_task_get_dump_page(uint32_t page_idx, uint8_t *out_4k)
{
    return cjtag_task_get_dump_slot_page(-1, page_idx, out_4k);
}

bool cjtag_task_get_fcfg1(uint8_t *out_1k)
{
    return cjtag_task_get_dump_slot_fcfg1(-1, out_1k);
}

void cjtag_task_note_dump_downloaded(void)
{
    cjtag_task_note_slot_exported(-1);
}

const char *cjtag_task_mac(void)
{
    if (active_mac[0]) {
        return active_mac;
    }
    int s = latest_dump_slot_locked();
    return s >= 0 && dump_slots[s].mac[0] ? dump_slots[s].mac : "UNKNOWN";
}

// --- Persistent NVS history API ---

size_t cjtag_task_history_json(char *out, size_t cap)
{
    if (!lock) {
        lock = xSemaphoreCreateMutex();
    }
    xSemaphoreTake(lock, portMAX_DELAY);
    size_t n = (size_t)snprintf(out, cap, "{\"count\":%u,\"max\":%u,\"entries\":[", (unsigned)history_count,
                                (unsigned)STATION_HISTORY_MAX);
    for (size_t i = 0; i < history_count && n + 64 < cap; i++) {
        char m[9] = "";
        if (history_entries[i].mac[0]) {
            memcpy(m, history_entries[i].mac, 8);
        }
        n += (size_t)snprintf(out + n, cap - n, "%s{\"ieee_mac\":\"%016" PRIX64 "\",\"mac\":\"%s\"}", i ? "," : "",
                              history_entries[i].ieee_mac, m);
    }
    n += (size_t)snprintf(out + n, cap - n, "]}");
    xSemaphoreGive(lock);
    return n < cap ? n : cap - 1;
}

static bool parse_hex64(const char *s, size_t len, uint64_t *out)
{
    if (len != 16) {
        return false;
    }
    uint64_t v = 0;
    for (size_t i = 0; i < 16; i++) {
        char c = s[i];
        uint64_t d;
        if (c >= '0' && c <= '9') {
            d = (uint64_t)(c - '0');
        } else if (c >= 'A' && c <= 'F') {
            d = (uint64_t)(c - 'A' + 10);
        } else if (c >= 'a' && c <= 'f') {
            d = (uint64_t)(c - 'a' + 10);
        } else {
            return false;
        }
        v = (v << 4) | d;
    }
    *out = v;
    return v != 0;
}

static bool json_extract_str_field(const char *obj, size_t obj_len, const char *key, char *out, size_t out_cap)
{
    char pat[32];
    int plen = snprintf(pat, sizeof pat, "\"%s\"", key);
    if (plen <= 0 || (size_t)plen >= sizeof pat) {
        return false;
    }
    const char *end = obj + obj_len;
    const char *p = obj;
    while (p + plen < end) {
        const char *hit = NULL;
        for (const char *q = p; q + plen <= end; q++) {
            if (memcmp(q, pat, (size_t)plen) == 0) {
                hit = q;
                break;
            }
        }
        if (!hit) {
            return false;
        }
        p = hit + plen;
        while (p < end && (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')) {
            p++;
        }
        if (p >= end || *p != ':') {
            continue;
        }
        p++;
        while (p < end && (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')) {
            p++;
        }
        if (p >= end || *p != '"') {
            return false;
        }
        p++;
        size_t n = 0;
        while (p < end && *p != '"' && n + 1 < out_cap) {
            out[n++] = *p++;
        }
        if (p >= end || *p != '"') {
            return false;
        }
        out[n] = '\0';
        return true;
    }
    return false;
}

static int history_import_json_objects(const char *text, size_t len)
{
    int added = 0;
    const char *p = text;
    const char *end = text + len;
    while (p < end) {
        const char *lb = memchr(p, '{', (size_t)(end - p));
        if (!lb) {
            break;
        }
        const char *rb = memchr(lb + 1, '}', (size_t)(end - (lb + 1)));
        if (!rb) {
            break;
        }
        size_t olen = (size_t)(rb - lb + 1);
        char ieee_s[24] = "";
        char mac_s[16] = "";
        uint64_t ieee = 0;
        char mac[9] = "";
        if (json_extract_str_field(lb, olen, "ieee_mac", ieee_s, sizeof ieee_s) && strlen(ieee_s) == 16) {
            parse_hex64(ieee_s, 16, &ieee);
        }
        if (json_extract_str_field(lb, olen, "mac", mac_s, sizeof mac_s) && strlen(mac_s) == 8) {
            for (int k = 0; k < 8; k++) {
                mac[k] = (char)toupper((unsigned char)mac_s[k]);
            }
            if (!is_ascii_hex_mac((const uint8_t *)mac)) {
                mac[0] = '\0';
            }
        }
        if (ieee != 0 || mac[0]) {
            history_record(ieee, mac[0] ? mac : NULL);
            added++;
        }
        p = rb + 1;
    }
    return added;
}

int cjtag_task_history_import(const char *text, size_t len, char *msg, size_t msg_cap)
{
    if (!lock) {
        lock = xSemaphoreCreateMutex();
    }
    xSemaphoreTake(lock, portMAX_DELAY);
    int added = 0;
    size_t i = 0;
    while (i < len && (text[i] == ' ' || text[i] == '\t' || text[i] == '\r' || text[i] == '\n')) {
        i++;
    }
    // Accept JSON export from GET /cjtag/history (or an array of {"ieee_mac","mac"} objects).
    if (i < len && (text[i] == '{' || text[i] == '[')) {
        added = history_import_json_objects(text + i, len - i);
        snprintf(msg, msg_cap, "Imported %d entry(ies); total %u known backed-up sensors.", added,
                 (unsigned)history_count);
        xSemaphoreGive(lock);
        return added;
    }
    while (i < len) {
        while (i < len && (text[i] == ' ' || text[i] == '\t' || text[i] == '\r' || text[i] == '\n' || text[i] == ',' ||
                           text[i] == ';')) {
            i++;
        }
        size_t start = i;
        while (i < len && text[i] != '\r' && text[i] != '\n' && text[i] != ',' && text[i] != ';') {
            i++;
        }
        size_t tlen = i - start;
        // Strip inline '#' comments
        const char *hash = memchr(text + start, '#', tlen);
        if (hash) {
            tlen = (size_t)(hash - (text + start));
        }
        while (tlen > 0 && (text[start + tlen - 1] == ' ' || text[start + tlen - 1] == '\t')) {
            tlen--;
        }
        if (tlen == 0) {
            continue;
        }
        // Accept: 8-char MAC, 16-char IEEE MAC, or "16hex:8hex" / "8hex:16hex"
        const char *tok = text + start;
        const char *sep = memchr(tok, ':', tlen);
        if (!sep) {
            sep = memchr(tok, ' ', tlen);
        }
        uint64_t ieee = 0;
        char mac[9] = "";
        if (sep) {
            size_t l1 = (size_t)(sep - tok);
            size_t l2 = tlen - l1 - 1;
            const char *p2 = sep + 1;
            if (l1 == 16 && l2 == 8 && parse_hex64(tok, 16, &ieee)) {
                for (int k = 0; k < 8; k++) {
                    mac[k] = (char)toupper((unsigned char)p2[k]);
                }
            } else if (l1 == 8 && l2 == 16 && parse_hex64(p2, 16, &ieee)) {
                for (int k = 0; k < 8; k++) {
                    mac[k] = (char)toupper((unsigned char)tok[k]);
                }
            }
        } else if (tlen == 16) {
            parse_hex64(tok, 16, &ieee);
        } else if (tlen == 8) {
            for (int k = 0; k < 8; k++) {
                mac[k] = (char)toupper((unsigned char)tok[k]);
            }
        }
        if (mac[0] && !is_ascii_hex_mac((const uint8_t *)mac)) {
            mac[0] = '\0';
        }
        if (ieee != 0 || mac[0]) {
            history_record(ieee, mac[0] ? mac : NULL);
            added++;
        }
    }
    snprintf(msg, msg_cap, "Imported %d entry(ies); total %u known backed-up sensors.", added, (unsigned)history_count);
    xSemaphoreGive(lock);
    return added;
}

bool cjtag_task_history_clear(char *msg, size_t msg_cap)
{
    if (!lock) {
        lock = xSemaphoreCreateMutex();
    }
    xSemaphoreTake(lock, portMAX_DELAY);
    history_count = 0;
    bool ok = history_save();
    if (active_health.valid) {
        active_health.in_history = false;
    }
    snprintf(msg, msg_cap, ok ? "Backup history cleared." : "Failed to clear NVS history.");
    xSemaphoreGive(lock);
    return ok;
}

// --- JSON Status ---

size_t cjtag_task_json(char *out, size_t cap)
{
    static const char *state_names[] = {"idle", "armed", "running", "slipped", "done", "error"};
    static const char *mode_names[] = {"none", "dump", "flash", "identify", "enable_sbl", "provision", "repair"};
    static const char *tr_names[] = {"cjtag", "sbl", "auto", "sbl2", "ws"};
    static const char *act_tr_names[] = {"none", "cjtag", "sbl"};
    static const char *phase_names[] = {"none", "dump", "repair", "flash"};
    static const char *sbl_st_names[] = {"unknown", "ok", "enable_no_erase", "needs_erase"};

    if (!lock) {
        lock = xSemaphoreCreateMutex();
    }
    xSemaphoreTake(lock, portMAX_DELAY);
    char mac_js[24], msg_js[480], sname_js[96], smodel_js[32], amodel_js[32], afw_js[64], ap0_js[32];
    json_str(mac_js, sizeof mac_js, active_mac);
    json_str(msg_js, sizeof msg_js, status_msg);
    json_str(sname_js, sizeof sname_js, staged_name);
    json_str(smodel_js, sizeof smodel_js, staged_model);
    json_str(amodel_js, sizeof amodel_js, active_model);
    json_str(afw_js, sizeof afw_js, active_fw_info);
    json_str(ap0_js, sizeof ap0_js, active_p0_hash);
    int r_gpio = (have_sbl_map && saved_sbl_map.r_pad >= 0) ? cfg_sbl_pins[saved_sbl_map.r_pad] : -1;
    int t_gpio = (have_sbl_map && saved_sbl_map.t_pad >= 0) ? cfg_sbl_pins[saved_sbl_map.t_pad] : -1;
    int bd_gpio = (have_sbl_map && saved_sbl_map.backdoor_pad >= 0) ? cfg_sbl_pins[saved_sbl_map.backdoor_pad] : -1;
    int latest = latest_dump_slot_locked();
    const char *mac_src = !active_health.valid           ? "unknown"
                          : active_health.has_ccfg_mac   ? "ccfg"
                          : active_health.has_p29_mac    ? "page29"
                          : active_health.ccfg_mac_blank ? "none"
                                                         : "corrupt";
    bool backed_up = active_health.valid && (active_health.in_history || active_health.cached_slot >= 0);

    size_t n = (size_t)snprintf(
        out, cap,
        "{\"state\":\"%s\",\"mode\":\"%s\",\"phase\":\"%s\",\"transport\":\"%s\",\"active_transport\":\"%s\","
        "\"pin_a\":%d,\"pin_b\":%d,\"tck_pin\":%d,\"tms_pin\":%d,"
        "\"sbl_pins\":[%d,%d,%d,%d],\"power_pin\":%d,\"power_detected\":%s,"
        "\"bench_power\":%s,\"power_on\":%s,"
        "\"sbl_map\":{\"found\":%s,\"r_pad\":%d,\"t_pad\":%d,\"backdoor_pad\":%d,"
        "\"r_gpio\":%d,\"t_gpio\":%d,\"backdoor_gpio\":%d,\"chip_id\":\"0x%08" PRIX32 "\"},"
        "\"mac\":%s,\"user_id\":\"0x%08" PRIX32 "\",\"bl_config\":\"0x%08" PRIX32 "\","
        "\"ieee_mac\":\"%016" PRIX64 "\",\"pages_done\":%" PRIu32 ",\"total_pages\":%" PRIu32 ","
        "\"current_page\":%" PRIu32 ",\"slips\":%" PRIu32 ",\"done_seq\":%" PRIu32 ",\"awaiting_detach\":%s,"
        "\"dump_ready\":%s,\"fcfg1_ready\":%s,\"latest_slot\":%d,"
        "\"staged_bytes\":%u,\"staged_pages\":%" PRIu32 ",\"staged_wipe_nv\":%s,\"staged_name\":%s,\"staged_model\":%s,"
        "\"identified\":%s,\"id_transport\":\"%s\",\"id_tck\":%d,\"id_tms\":%d,"
        "\"history_count\":%u,\"slots_max\":%u,\"pool_used\":%" PRIu32 ",\"pool_total\":%u,"
        "\"health\":{\"valid\":%s,\"mac_source\":\"%s\",\"ccfg_mac_blank\":%s,"
        "\"sbl_state\":\"%s\",\"backed_up\":%s,\"in_history\":%s,\"cached_slot\":%d,"
        "\"model\":%s,\"fw_info\":%s,\"p0_hash\":%s},"
        "\"dumps\":[",
        state_names[state], mode_names[mode], phase_names[run_phase], tr_names[cfg_transport],
        act_tr_names[active_transport], cfg_pin_a, cfg_pin_b, active_tck, active_tms, cfg_sbl_pins[0], cfg_sbl_pins[1],
        cfg_sbl_pins[2], cfg_sbl_pins[3], cfg_power_pin, power_detected ? "true" : "false",
        bench_power ? "true" : "false", sbl_powered ? "true" : "false", have_sbl_map ? "true" : "false",
        have_sbl_map ? saved_sbl_map.r_pad : -1, have_sbl_map ? saved_sbl_map.t_pad : -1,
        have_sbl_map ? saved_sbl_map.backdoor_pad : -1, r_gpio, t_gpio, bd_gpio,
        have_sbl_map ? saved_sbl_map.chip_id : 0u, mac_js, active_user_id, active_bl_config, active_ieee_mac,
        pages_done_count, total_pages_target, current_page, slip_count, done_seq, awaiting_detach ? "true" : "false",
        latest >= 0 ? "true" : "false", latest >= 0 ? "true" : "false", latest, (unsigned)staged_bytes, staged_pages,
        staged_wipe_nv ? "true" : "false", sname_js, smodel_js, identified ? "true" : "false",
        act_tr_names[id_transport], id_tck, id_tms, (unsigned)history_count, (unsigned)STATION_DUMP_SLOTS,
        pool_used_count_locked(), (unsigned)STATION_POOL_SLOTS, active_health.valid ? "true" : "false", mac_src,
        active_health.ccfg_mac_blank ? "true" : "false", sbl_st_names[active_health.sbl_state],
        backed_up ? "true" : "false", active_health.in_history ? "true" : "false", active_health.cached_slot, amodel_js,
        afw_js, ap0_js);

    bool first = true;
    for (int i = 0; i < (int)STATION_DUMP_SLOTS && n + 160 < cap; i++) {
        if (!dump_slots[i].valid) {
            continue;
        }
        char dm_js[32], dfw_js[48];
        json_str(dm_js, sizeof dm_js, dump_slots[i].model);
        json_str(dfw_js, sizeof dfw_js, dump_slots[i].fw_info);
        n += (size_t)snprintf(out + n, cap - n,
                              "%s{\"slot\":%d,\"mac\":\"%s\",\"ieee_mac\":\"%016" PRIX64
                              "\",\"model\":%s,\"fw_info\":%s,\"exported\":%s,\"seq\":%" PRIu32 "}",
                              first ? "" : ",", i, dump_slots[i].mac, dump_slots[i].ieee_mac, dm_js, dfw_js,
                              dump_slots[i].exported ? "true" : "false", dump_slots[i].seq);
        first = false;
    }
    n += (size_t)snprintf(out + n, cap - n, "],\"msg\":%s}", msg_js);
    xSemaphoreGive(lock);
    return n < cap ? n : cap - 1;
}
