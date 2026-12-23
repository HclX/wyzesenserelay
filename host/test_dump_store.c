// Native tests of the station's dump store (station/dump_store.c) on a model of the ESP's flash (erase sets bits, a
// write only clears them): a dump comes back byte for byte, also after a reboot; equal pages are stored once and blank
// ones not at all; pages are freed with the last dump that uses them; a paused dump survives whatever the user clears
// meanwhile (#46); a dump that was not exported is never the one that makes room (#46); a full pool, flash errors and
// a damaged manifest.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dump_store.h"
#include "stock_image.h"

static int failures, checks;

#define CHECK(cond)                                                                  \
    do {                                                                             \
        checks++;                                                                    \
        if (!(cond)) {                                                               \
            failures++;                                                              \
            fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
        }                                                                            \
    } while (0)

// --- the flash ---

static uint8_t part[DUMP_STORE_END];
static bool fail_write, fail_erase;
static int pool_writes;

static bool in_store(uint32_t off, size_t len)
{
    return off >= DUMP_STORE_OFF && off + len <= DUMP_STORE_END;  // never the staged firmware before it
}

static bool f_read(uint32_t off, void *data, size_t len)
{
    CHECK(in_store(off, len));
    memcpy(data, part + off, len);
    return true;
}

static bool f_write(uint32_t off, const void *data, size_t len)
{
    CHECK(in_store(off, len) && off % 4 == 0);
    if (fail_write) {
        return false;
    }
    const uint8_t *d = data;
    bool only_clears = true;
    for (size_t i = 0; i < len; i++) {
        only_clears = only_clears && (part[off + i] & d[i]) == d[i];
        part[off + i] &= d[i];
    }
    CHECK(only_clears);
    if (off >= DUMP_POOL_OFF) {
        pool_writes++;
    }
    return true;
}

static bool f_erase(uint32_t off, size_t len)
{
    CHECK(in_store(off, len) && off % 4096 == 0 && len % 4096 == 0);
    if (fail_erase) {
        return false;
    }
    memset(part + off, 0xFF, len);
    return true;
}

static void f_sha256(const uint8_t *data, size_t len, uint8_t out[32])
{
    stock_sha256_t s;
    stock_sha256_init(&s);
    stock_sha256_update(&s, data, len);
    stock_sha256_final(&s, out);
}

static const dump_store_io_t io = {.read = f_read, .write = f_write, .erase = f_erase, .sha256 = f_sha256};

static void fresh(void)
{
    memset(part, 0xFF, sizeof part);
    fail_write = fail_erase = false;
    pool_writes = 0;
    dump_store_open(&io);
}

// --- sensors: page p of firmware fw; page 30 (NV) and 31 (CCFG) are the sensor's own; page 20 is blank ---

static const uint8_t *page_of(uint32_t fw, uint32_t sensor, uint32_t p)
{
    static uint8_t b[CJTAG_PAGE];
    memset(b, 0xFF, sizeof b);
    if (p != 20) {
        uint32_t tag[3] = {p < 30 ? fw : 0xAAAA0000u + sensor, p, 0x12345678u};
        memcpy(b + 256, tag, sizeof tag);
    }
    return b;
}

static const char *mac_of(uint32_t sensor)
{
    static char m[9];
    snprintf(m, sizeof m, "7777%04X", (unsigned)(sensor & 0xFFFFu));
    return m;
}

static uint64_t ieee_of(uint32_t sensor)
{
    return 0x00124B0000000000u + sensor;
}

static bool write_pages(uint32_t fw, uint32_t sensor, uint32_t from, uint32_t to)
{
    for (uint32_t p = from; p < to; p++) {
        if (!dump_store_write_page(p, page_of(fw, sensor, p))) {
            return false;
        }
    }
    return true;
}

static bool commit(uint32_t sensor)
{
    uint8_t fcfg1[CJTAG_FCFG1_SIZE];
    memset(fcfg1, (int)(sensor & 0x7Fu), sizeof fcfg1);
    return dump_store_commit(ieee_of(sensor), sensor, 0xC5FE01C5u, mac_of(sensor), fcfg1, 1);
}

// a whole dump; returns its slot, -1 if it did not work
static int dump(uint32_t fw, uint32_t sensor)
{
    int slot = dump_store_alloc(ieee_of(sensor));
    return dump_store_begin(slot) && write_pages(fw, sensor, 0, CJTAG_TOTAL_PAGES) && commit(sensor) ? slot : -1;
}

static bool holds(int slot, uint32_t fw, uint32_t sensor)
{
    const station_dump_info_t *d = dump_store_slot(slot);
    if (!d || d->ieee_mac != ieee_of(sensor) || strcmp(d->mac, mac_of(sensor)) != 0 || d->user_id != sensor ||
        d->bl_config != 0xC5FE01C5u) {
        return false;
    }
    static uint8_t b[CJTAG_PAGE];
    for (uint32_t p = 0; p < CJTAG_TOTAL_PAGES; p++) {
        if (!dump_store_read_page(slot, p, b) || memcmp(b, page_of(fw, sensor, p), sizeof b) != 0) {
            return false;
        }
    }
    return dump_store_read_fcfg1(slot, b) && b[0] == (sensor & 0x7Fu) && b[CJTAG_FCFG1_SIZE - 1] == b[0];
}

static void test_empty(void)
{
    static uint8_t b[CJTAG_PAGE];
    fresh();
    CHECK(dump_store_latest() == -1 && dump_store_active() == -1 && dump_store_pool_used() == 0);
    CHECK(!dump_store_slot(-1) && !dump_store_slot(0) && !dump_store_slot(64) && dump_store_find(1, "77770001") == -1);
    CHECK(!dump_store_read_page(0, 0, b) && !dump_store_read_fcfg1(0, b) && !dump_store_mark_exported(0));
    CHECK(!dump_store_write_page(0, b) && !commit(1));  // nothing began
    CHECK(!dump_store_begin(-1) && !dump_store_begin(64) && dump_store_active() == -1);
}

static void test_round_trip(void)
{
    fresh();
    CHECK(dump(1, 1) == 0 && dump_store_active() == -1);
    CHECK(holds(0, 1, 1) && dump_store_pool_used() == 31 && pool_writes == 31);  // the blank page takes none
    CHECK(dump(1, 2) == 1 && holds(1, 1, 2) && holds(0, 1, 1));
    CHECK(dump_store_pool_used() == 33 && pool_writes == 33);  // the same firmware: only its own two pages
    CHECK(dump_store_latest() == 1);
    CHECK(dump_store_find(ieee_of(1), NULL) == 0 && dump_store_find(0, "77770002") == 1);
    CHECK(dump_store_find(0, NULL) == -1 && dump_store_find(0, "7777") == -1);
    CHECK(!dump_store_read_page(0, CJTAG_TOTAL_PAGES, (uint8_t[1]){0}));

    // a reboot: the same dumps, the same order, the exported flag, and still no page twice
    CHECK(dump_store_mark_exported(0) && dump_store_mark_exported(0));
    dump_store_open(&io);
    CHECK(holds(0, 1, 1) && holds(1, 1, 2) && dump_store_latest() == 1 && dump_store_pool_used() == 33);
    CHECK(dump_store_slot(0)->exported && !dump_store_slot(1)->exported);
    CHECK(dump(1, 3) == 2 && dump_store_latest() == 2 && dump_store_pool_used() == 35);

    // pages go with the last dump that uses them
    CHECK(dump_store_erase(0) && !dump_store_slot(0) && dump_store_pool_used() == 33);
    CHECK(holds(1, 1, 2) && holds(2, 1, 3));
    CHECK(dump_store_erase(1) && dump_store_erase(2) && dump_store_pool_used() == 0);
    dump_store_open(&io);
    CHECK(dump_store_latest() == -1);
}

// #46: the probe slipped, the user clears dumps, the probe is back
static void test_clear_while_paused(void)
{
    fresh();
    CHECK(dump(1, 1) == 0 && dump(2, 2) == 1);
    int slot = dump_store_alloc(ieee_of(3));
    CHECK(slot == 2 && dump_store_begin(slot) && write_pages(1, 3, 0, 17));
    CHECK(dump_store_active() == 2 && !dump_store_slot(2));  // not a dump yet
    CHECK(dump_store_erase(0) && dump_store_erase(1) && !dump_store_erase(2) && dump_store_active() == 2);
    CHECK(dump_store_pool_used() == 17);  // its pages stay, also the ones only the cleared dump had besides it
    CHECK(write_pages(1, 3, 17, CJTAG_TOTAL_PAGES) && commit(3) && holds(2, 1, 3));
    dump_store_open(&io);
    CHECK(holds(2, 1, 3));

    // given up: its pages are free again, and nothing of it is left
    CHECK(dump_store_begin(0) && write_pages(5, 5, 0, 10));
    dump_store_abandon();
    CHECK(dump_store_active() == -1 && !dump_store_write_page(11, page_of(5, 5, 11)) && !commit(5));
    CHECK(dump(6, 6) == 0 && holds(0, 6, 6) && holds(2, 1, 3));
    CHECK(dump_store_erase(0) && dump_store_pool_used() == 31);

    // a page read twice (its first write was not counted as done) keeps the last one
    CHECK(dump_store_begin(0) && write_pages(7, 7, 0, 5) && write_pages(8, 7, 0, CJTAG_TOTAL_PAGES) && commit(7));
    CHECK(holds(0, 8, 7));
}

// #46: which slot a new dump takes
static void test_alloc(void)
{
    fresh();
    CHECK(dump(1, 1) == 0);
    CHECK(dump(2, 1) == 1 && holds(0, 1, 1) && holds(1, 2, 1));  // its first dump is not exported: both stay
    CHECK(dump_store_find(ieee_of(1), NULL) == 1);               // the newest counts
    CHECK(dump_store_mark_exported(0));
    CHECK(dump_store_alloc(ieee_of(1)) == 0);  // exported: may go
    CHECK(dump_store_alloc(ieee_of(2)) == 2 && dump_store_alloc(0) == 2);

    for (uint32_t s = 2; s < STATION_DUMP_SLOTS; s++) {
        CHECK(dump(1, s) == (int)s);
    }
    CHECK(dump_store_alloc(ieee_of(100)) == 0);  // full: the oldest exported one
    CHECK(dump_store_mark_exported(40) && dump_store_mark_exported(7) && dump(1, 100) == 0);
    CHECK(dump_store_alloc(ieee_of(101)) == 7 && dump_store_alloc(ieee_of(40)) == 40);
    CHECK(dump(1, 101) == 7 && dump(1, 102) == 40);
    CHECK(dump_store_alloc(ieee_of(103)) == -1 && dump(1, 103) == -1 && dump_store_alloc(ieee_of(5)) == -1);
    CHECK(holds(0, 1, 100) && holds(63, 1, 63));
}

static void test_pool_full(void)
{
    fresh();
    for (uint32_t s = 0; s < 9; s++) {
        CHECK(dump(s + 1, s) == (int)s);  // 31 pages each: 279 of 288
    }
    CHECK(dump_store_pool_used() == 279);
    CHECK(dump(50, 50) == -1 && dump_store_active() == 9);  // the tenth page does not fit
    CHECK(holds(0, 1, 0) && holds(8, 9, 8));
    // room made while it waits is enough to go on
    CHECK(dump_store_erase(3) && write_pages(50, 50, 9, CJTAG_TOTAL_PAGES) && commit(50) && holds(9, 50, 50));
    CHECK(holds(8, 9, 8) && dump_store_pool_used() == 279);
    // pages read once more: the replaced ones make room again
    CHECK(dump_store_begin(3) && write_pages(60, 60, 0, 8) && write_pages(61, 60, 0, 8) && holds(8, 9, 8));
    dump_store_abandon();
}

static void test_errors(void)
{
    fresh();
    CHECK(dump(1, 1) == 0);
    fail_erase = true;
    CHECK(!dump_store_begin(1) && dump_store_active() == -1);
    fail_erase = false;
    CHECK(dump_store_begin(1) && write_pages(2, 2, 0, 31));
    fail_write = true;
    CHECK(!dump_store_write_page(31, page_of(2, 2, 31)) && !commit(2) && !dump_store_slot(1));
    CHECK(!dump_store_mark_exported(0) && !dump_store_slot(0)->exported);
    fail_write = false;
    CHECK(dump_store_write_page(31, page_of(2, 2, 31)) && commit(2) && holds(1, 2, 2));  // tried again

    // a manifest that points out of the pool, or of another version, is not a dump
    uint32_t page_slots = DUMP_STORE_OFF + 0x1000u + 112u - 2u * CJTAG_TOTAL_PAGES;
    CHECK(part[page_slots] == (dump_store_slot(1)->page_slot[0] & 0xFFu));
    uint8_t keep = part[page_slots + 1];
    part[page_slots + 1] = 0x7F;
    part[DUMP_STORE_OFF + 4] ^= 1;
    dump_store_open(&io);
    CHECK(!dump_store_slot(0) && !dump_store_slot(1) && dump_store_pool_used() == 0);
    part[page_slots + 1] = keep;
    part[DUMP_STORE_OFF + 4] ^= 1;
    dump_store_open(&io);
    CHECK(holds(0, 1, 1) && holds(1, 2, 2));
}

int main(void)
{
    test_empty();
    test_round_trip();
    test_clear_while_paused();
    test_alloc();
    test_pool_full();
    test_errors();
    printf("dump_store: %d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
