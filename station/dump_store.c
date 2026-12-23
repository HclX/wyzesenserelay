#include "dump_store.h"

#include <string.h>

#define MANIFEST_SLOT_SIZE  0x1000u
#define MANIFEST_FCFG1_OFF  0x400u
#define MANIFEST_EXP_OFF    0x800u
#define POOL_SLOT_BLANK     0xFFFFu      // sentinel for an all-0xFF 4 KB page (zero pool sectors used)
#define DUMP_MANIFEST_MAGIC 0x54534143u  // "CAST"
#define DUMP_MANIFEST_VER   2u
#define DUMP_EXPORTED_MAGIC 0x50584501u  // "EXP\x01"

// As it is in the flash: do not change its layout.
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

static const dump_store_io_t *flash;
static station_dump_info_t slots[STATION_DUMP_SLOTS];
static uint32_t seq_next = 1;
static int active_slot = -1;
static uint16_t active_pages[CJTAG_TOTAL_PAGES];  // POOL_SLOT_BLANK also while a page is not written yet
static bool pool_valid[STATION_POOL_SLOTS];
static uint8_t pool_hash[STATION_POOL_SLOTS][16];  // 128-bit SHA-256 prefix (verified byte-for-byte on hit)
static uint8_t pool_cmp_buf[CJTAG_PAGE];

static uint32_t manifest_off(int slot)
{
    return DUMP_STORE_OFF + (uint32_t)slot * MANIFEST_SLOT_SIZE;
}

static uint32_t pool_off(uint32_t pslot)
{
    return DUMP_POOL_OFF + pslot * CJTAG_PAGE;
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
    flash->sha256(data, len, full);
    memcpy(out16, full, 16);
}

static void mark_used(bool ref[STATION_POOL_SLOTS], const uint16_t page_slot[CJTAG_TOTAL_PAGES])
{
    for (uint32_t p = 0; p < CJTAG_TOTAL_PAGES; p++) {
        if (page_slot[p] < STATION_POOL_SLOTS) {
            ref[page_slot[p]] = true;
        }
    }
}

// Pool pages that neither a stored dump nor the active one uses are free again.
static void pool_gc(void)
{
    bool ref[STATION_POOL_SLOTS] = {0};
    for (uint32_t i = 0; i < STATION_DUMP_SLOTS; i++) {
        if (slots[i].valid) {
            mark_used(ref, slots[i].page_slot);
        }
    }
    if (active_slot >= 0) {
        mark_used(ref, active_pages);
    }
    for (uint32_t i = 0; i < STATION_POOL_SLOTS; i++) {
        if (!ref[i]) {
            pool_valid[i] = false;
        }
    }
}

uint32_t dump_store_pool_used(void)
{
    uint32_t n = 0;
    for (uint32_t i = 0; i < STATION_POOL_SLOTS; i++) {
        if (pool_valid[i]) {
            n++;
        }
    }
    return n;
}

static bool manifest_ok(const dump_manifest_t *hdr)
{
    if (hdr->magic != DUMP_MANIFEST_MAGIC || hdr->version != DUMP_MANIFEST_VER) {
        return false;
    }
    for (uint32_t p = 0; p < CJTAG_TOTAL_PAGES; p++) {
        if (hdr->page_slot[p] != POOL_SLOT_BLANK && hdr->page_slot[p] >= STATION_POOL_SLOTS) {
            return false;
        }
    }
    return true;
}

static void slot_from_manifest(station_dump_info_t *s, const dump_manifest_t *hdr, bool exported)
{
    memset(s, 0, sizeof *s);
    s->valid = true;
    s->exported = exported;
    s->seq = hdr->seq;
    s->ieee_mac = hdr->ieee_mac;
    s->user_id = hdr->user_id;
    s->bl_config = hdr->bl_config;
    memcpy(s->mac, hdr->mac, 8);
    memcpy(s->page_slot, hdr->page_slot, sizeof hdr->page_slot);
}

void dump_store_open(const dump_store_io_t *io)
{
    flash = io;
    memset(slots, 0, sizeof slots);
    memset(pool_valid, 0, sizeof pool_valid);
    seq_next = 1;
    active_slot = -1;
    bool ref[STATION_POOL_SLOTS] = {0};
    for (int i = 0; i < (int)STATION_DUMP_SLOTS; i++) {
        dump_manifest_t hdr = {0};
        uint32_t exp_magic = 0;
        if (!flash->read(manifest_off(i), &hdr, sizeof hdr) || !manifest_ok(&hdr)) {
            continue;
        }
        (void)flash->read(manifest_off(i) + MANIFEST_EXP_OFF, &exp_magic, sizeof exp_magic);
        slot_from_manifest(&slots[i], &hdr, exp_magic == DUMP_EXPORTED_MAGIC);
        mark_used(ref, hdr.page_slot);
        if (hdr.seq >= seq_next) {
            seq_next = hdr.seq + 1;
        }
    }
    for (uint32_t i = 0; i < STATION_POOL_SLOTS; i++) {
        if (ref[i] && flash->read(pool_off(i), pool_cmp_buf, CJTAG_PAGE)) {
            sha256_16(pool_cmp_buf, CJTAG_PAGE, pool_hash[i]);
            pool_valid[i] = true;
        }
    }
}

station_dump_info_t *dump_store_slot(int slot)
{
    return slot >= 0 && slot < (int)STATION_DUMP_SLOTS && slots[slot].valid ? &slots[slot] : NULL;
}

int dump_store_find(uint64_t ieee_mac, const char *mac)
{
    int best = -1;
    uint32_t best_seq = 0;
    bool has_mac = mac && strlen(mac) == 8;
    for (int i = 0; i < (int)STATION_DUMP_SLOTS; i++) {
        if (!slots[i].valid) {
            continue;
        }
        bool match = (ieee_mac != 0 && slots[i].ieee_mac == ieee_mac) || (has_mac && strcmp(slots[i].mac, mac) == 0);
        if (match && (best < 0 || slots[i].seq > best_seq)) {
            best = i;
            best_seq = slots[i].seq;
        }
    }
    return best;
}

int dump_store_latest(void)
{
    int best = -1;
    uint32_t best_seq = 0;
    for (int i = 0; i < (int)STATION_DUMP_SLOTS; i++) {
        if (slots[i].valid && (best < 0 || slots[i].seq > best_seq)) {
            best = i;
            best_seq = slots[i].seq;
        }
    }
    return best;
}

int dump_store_alloc(uint64_t ieee_mac)
{
    int unused = -1;
    int oldest = -1;
    for (int i = 0; i < (int)STATION_DUMP_SLOTS; i++) {
        if (!slots[i].valid) {
            if (unused < 0) {
                unused = i;
            }
            continue;
        }
        if (!slots[i].exported) {
            continue;  // the only copy of a backup: it goes only when the user clears it
        }
        if (ieee_mac != 0 && slots[i].ieee_mac == ieee_mac) {
            return i;
        }
        if (oldest < 0 || slots[i].seq < slots[oldest].seq) {
            oldest = i;
        }
    }
    return unused >= 0 ? unused : oldest;
}

bool dump_store_erase(int slot)
{
    if (!flash || slot < 0 || slot >= (int)STATION_DUMP_SLOTS || slot == active_slot) {
        return false;
    }
    slots[slot].valid = false;
    slots[slot].exported = false;
    bool ok = flash->erase(manifest_off(slot), MANIFEST_SLOT_SIZE);
    pool_gc();
    return ok;
}

bool dump_store_begin(int slot)
{
    dump_store_abandon();
    if (!dump_store_erase(slot)) {
        return false;
    }
    for (uint32_t p = 0; p < CJTAG_TOTAL_PAGES; p++) {
        active_pages[p] = POOL_SLOT_BLANK;
    }
    active_slot = slot;
    return true;
}

int dump_store_active(void)
{
    return active_slot;
}

void dump_store_abandon(void)
{
    active_slot = -1;
}

static int pool_find_free(void)
{
    for (int i = 0; i < (int)STATION_POOL_SLOTS; i++) {
        if (!pool_valid[i]) {
            return i;
        }
    }
    return -1;
}

static bool pool_store_page(const uint8_t *in_4k, uint16_t *pslot_out)
{
    if (is_all_ff_page(in_4k)) {
        *pslot_out = POOL_SLOT_BLANK;
        return true;
    }
    uint8_t h16[16];
    sha256_16(in_4k, CJTAG_PAGE, h16);
    for (uint32_t i = 0; i < STATION_POOL_SLOTS; i++) {
        if (pool_valid[i] && memcmp(pool_hash[i], h16, 16) == 0 && flash->read(pool_off(i), pool_cmp_buf, CJTAG_PAGE) &&
            memcmp(pool_cmp_buf, in_4k, CJTAG_PAGE) == 0) {
            *pslot_out = (uint16_t)i;
            return true;  // content-addressed deduplication hit!
        }
    }
    int free_idx = pool_find_free();
    if (free_idx < 0) {
        pool_gc();
        free_idx = pool_find_free();
    }
    if (free_idx < 0) {
        return false;  // page pool full (all 288 sectors referenced)
    }
    uint32_t off = pool_off((uint32_t)free_idx);
    if (!flash->erase(off, CJTAG_PAGE) || !flash->write(off, in_4k, CJTAG_PAGE)) {
        return false;
    }
    memcpy(pool_hash[free_idx], h16, 16);
    pool_valid[free_idx] = true;
    *pslot_out = (uint16_t)free_idx;
    return true;
}

bool dump_store_write_page(uint32_t page_idx, const uint8_t *in_4k)
{
    return active_slot >= 0 && page_idx < CJTAG_TOTAL_PAGES && pool_store_page(in_4k, &active_pages[page_idx]);
}

bool dump_store_commit(uint64_t ieee_mac, uint32_t user_id, uint32_t bl_config, const char *mac,
                       const uint8_t *fcfg1_1k, uint8_t flags)
{
    if (active_slot < 0) {
        return false;
    }
    uint32_t off = manifest_off(active_slot);
    if (!flash->write(off + MANIFEST_FCFG1_OFF, fcfg1_1k, CJTAG_FCFG1_SIZE)) {
        return false;
    }
    dump_manifest_t hdr = {0};
    hdr.magic = DUMP_MANIFEST_MAGIC;
    hdr.version = DUMP_MANIFEST_VER;
    hdr.seq = seq_next;
    hdr.ieee_mac = ieee_mac;
    hdr.user_id = user_id;
    hdr.bl_config = bl_config;
    memcpy(hdr.mac, mac, 8);
    hdr.flags = flags;
    memcpy(hdr.page_slot, active_pages, sizeof hdr.page_slot);
    if (!flash->write(off, &hdr, sizeof hdr)) {
        return false;
    }
    seq_next++;
    slot_from_manifest(&slots[active_slot], &hdr, false);
    active_slot = -1;
    return true;
}

bool dump_store_read_page(int slot, uint32_t page_idx, uint8_t *out_4k)
{
    const station_dump_info_t *s = dump_store_slot(slot);
    if (!s || page_idx >= CJTAG_TOTAL_PAGES) {
        return false;
    }
    if (s->page_slot[page_idx] == POOL_SLOT_BLANK) {
        memset(out_4k, 0xFF, CJTAG_PAGE);
        return true;
    }
    return flash->read(pool_off(s->page_slot[page_idx]), out_4k, CJTAG_PAGE);
}

bool dump_store_read_fcfg1(int slot, uint8_t *out_1k)
{
    return dump_store_slot(slot) && flash->read(manifest_off(slot) + MANIFEST_FCFG1_OFF, out_1k, CJTAG_FCFG1_SIZE);
}

bool dump_store_mark_exported(int slot)
{
    station_dump_info_t *s = dump_store_slot(slot);
    if (!s) {
        return false;
    }
    uint32_t exp_magic = DUMP_EXPORTED_MAGIC;
    if (!s->exported && flash->write(manifest_off(slot) + MANIFEST_EXP_OFF, &exp_magic, sizeof exp_magic)) {
        s->exported = true;
    }
    return s->exported;
}
