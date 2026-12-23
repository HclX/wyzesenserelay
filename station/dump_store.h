// The station's store of sensor dumps in the ESP's inactive OTA partition: 64 dumps, their pages in a common pool of
// 288 4 KB pages (equal pages are stored once, blank ones not at all). No ESP-IDF here: the flash and SHA-256 come in
// through dump_store_io_t (idf/main/cjtag_task.c), and the caller holds the station's lock around every call.
//
// A dump: dump_store_begin(dump_store_alloc(ieee)), then every page with dump_store_write_page, then dump_store_commit.
// Between begin and commit it is the "active" dump: it may pause for as long as it likes (a probe that slipped), and
// nothing else done with the store changes it.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "cjtag.h"

#define STATION_DUMP_SLOTS 64u
#define STATION_POOL_SLOTS 288u

// The partition (0x180000 bytes, 384 sectors of 4 KB):
//   0x00000..0x1FFFF  staging region for the target firmware (idf/main/cjtag_task.c)
//   0x20000..0x5FFFF  64 dump manifests, one sector each: header, 1 KB FCFG1, exported flag
//   0x60000..0x17FFFF the page pool
#define DUMP_STORE_OFF 0x20000u
#define DUMP_POOL_OFF  0x60000u
#define DUMP_STORE_END (DUMP_POOL_OFF + STATION_POOL_SLOTS * CJTAG_PAGE)

typedef struct {
    bool (*read)(uint32_t off, void *data, size_t len);
    bool (*write)(uint32_t off, const void *data, size_t len);  // only clears bits, as NOR flash does
    bool (*erase)(uint32_t off, size_t len);                    // whole 4 KB sectors
    void (*sha256)(const uint8_t *data, size_t len, uint8_t out[32]);
} dump_store_io_t;

typedef struct {
    bool valid;
    bool exported;
    uint32_t seq;
    uint64_t ieee_mac;
    uint32_t user_id;
    uint32_t bl_config;
    char mac[9];
    char model[16];  // these two are the caller's (dump_store_slot): what firmware the dump holds
    char fw_info[32];
    uint16_t page_slot[CJTAG_TOTAL_PAGES];  // in the pool; 0xFFFF: a blank page
} station_dump_info_t;

// Reads what the partition holds. io stays in use. Without a partition: do not call it, the store stays empty.
void dump_store_open(const dump_store_io_t *io);

// The dump in a slot, or NULL.
station_dump_info_t *dump_store_slot(int slot);
int dump_store_latest(void);                              // -1: none
int dump_store_find(uint64_t ieee_mac, const char *mac);  // the sensor's newest dump by either MAC, -1: none
uint32_t dump_store_pool_used(void);

bool dump_store_read_page(int slot, uint32_t page_idx, uint8_t *out_4k);
bool dump_store_read_fcfg1(int slot, uint8_t *out_1k);

// The slot for a new dump: the sensor's own if it was exported, a free one, or the oldest exported one. -1: every slot
// holds a dump that was not exported.
int dump_store_alloc(uint64_t ieee_mac);
bool dump_store_begin(int slot);  // erases the slot; its pages start blank
int dump_store_active(void);      // the slot of the dump that began and is not committed or abandoned, -1: none
bool dump_store_write_page(uint32_t page_idx, const uint8_t *in_4k);  // false: the pool is full, or a flash error
bool dump_store_commit(uint64_t ieee_mac, uint32_t user_id, uint32_t bl_config, const char *mac,
                       const uint8_t *fcfg1_1k, uint8_t flags);
void dump_store_abandon(void);

bool dump_store_erase(int slot);          // a stored dump; the active one is not touched
bool dump_store_mark_exported(int slot);  // survives a reboot
