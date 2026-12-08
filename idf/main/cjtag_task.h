// Hands-free provisioning station task for dumping, repairing, and flashing CC1310 sensors over 2-pin cJTAG (M/C,
// issue #69) or 2-probe UART ROM bootloader (SBL, issue #81).
// Hard rule (docs/design/ccfg-rule.md): page 31 (CCFG + factory MAC) is never erased or written except through the
// guarded CCFG repair/backdoor helpers after a backup exists.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "cjtag.h"

#define STATION_DUMP_SLOTS  64u
#define STATION_POOL_SLOTS  288u
#define STATION_HISTORY_MAX 128u

typedef enum {
    CJTAG_MODE_NONE = 0,
    CJTAG_MODE_DUMP = 1,
    CJTAG_MODE_FLASH = 2,
    CJTAG_MODE_IDENTIFY = 3,    // find and confirm the pins only; dump and flash then use what it found (#81)
    CJTAG_MODE_ENABLE_SBL = 4,  // cJTAG only: set page 31 BL_CONFIG to 0xC5FE01C5 (SBL on, DIO1 active low)
    CJTAG_MODE_PROVISION = 5,   // One-shot pipeline: identify -> dump (if needed) -> safe auto-fix -> flash (if staged)
    CJTAG_MODE_REPAIR = 6,      // cJTAG only: backup (if needed) -> repair CCFG MAC & SBL -> optional flash
} cjtag_mode_t;

typedef enum {
    CJTAG_TRANSPORT_CJTAG = 0,
    CJTAG_TRANSPORT_SBL = 1,
    CJTAG_TRANSPORT_AUTO = 2,
    CJTAG_TRANSPORT_SBL2 = 3,  // SBL with two hand-held probes on the sensor's TX/RX (R, T wires), + and - clipped
    CJTAG_TRANSPORT_WS = 4,    // after T/R: probe 1 on T (or R), probe 2 on a pad: is that pad S (reset) or W
} cjtag_transport_t;

typedef struct {
    bool valid;
    bool exported;
    uint32_t seq;
    uint64_t ieee_mac;
    uint32_t user_id;
    uint32_t bl_config;
    char mac[9];
    char model[16];
    char fw_info[32];
    uint16_t page_slot[CJTAG_TOTAL_PAGES];
} station_dump_info_t;

void cjtag_task_start(void);

// Stage a CC1310 image (up to 120 KB, pages 0-29) into the dedicated staging region of the inactive OTA partition.
// If auto_arm is true, arms CJTAG_MODE_FLASH (legacy 2-step flow); if false, keeps it staged for One-Shot Provision.
bool cjtag_task_stage_begin(bool wipe_nv, bool fix_ccfg_mac, bool require_identified, char *err, size_t err_cap);
bool cjtag_task_stage_feed(const uint8_t *data, size_t len);
void cjtag_task_stage_set_name(const char *name);
bool cjtag_task_stage_end(bool rx_ok, cjtag_transport_t transport, bool auto_arm, char *msg, size_t msg_cap);
void cjtag_task_stage_clear(void);

// Arm or disarm the station state machine (its pins are fixed: pins.h).
bool cjtag_task_arm(cjtag_mode_t mode, cjtag_transport_t transport, char *msg, size_t msg_cap);

// Arm One-Shot Provision mode (single probe touch: identify -> dump if needed -> safe auto-fix -> flash if staged).
bool cjtag_task_arm_provision(cjtag_transport_t transport, bool auto_fix, bool force_dump, bool flash_staged,
                              bool wipe_nv, bool force_board, char *msg, size_t msg_cap);

// Arm One-Click Repair mode (cJTAG only: backup if needed -> repair CCFG MAC / SBL -> optional flash).
// target_mac: 8-char hex MAC, "FCFG1" (derive from FCFG1 mac_lo), or NULL/"" (keep or use page-29 MAC).
bool cjtag_task_arm_repair(const char *target_mac, bool enable_sbl, bool flash_after, char *msg, size_t msg_cap);

// Bench power toggle: keep sensor VCC (+) continuously powered while idle/done (e.g. for low-battery OTA).
bool cjtag_task_set_bench_power(bool on, char *msg, size_t msg_cap);
bool cjtag_task_get_bench_power(void);

// Dump cache slot access (slot < 0 selects the most recent valid slot).
int cjtag_task_latest_dump_slot(void);
bool cjtag_task_get_dump_slot_info(int slot, station_dump_info_t *out);
bool cjtag_task_get_dump_slot_page(int slot, uint32_t page_idx, uint8_t *out_4k);
bool cjtag_task_get_dump_slot_fcfg1(int slot, uint8_t *out_1k);
void cjtag_task_note_slot_exported(int slot);
bool cjtag_task_clear_dumps(bool only_exported, char *msg, size_t msg_cap);
int cjtag_task_unexported_count(void);

// Legacy single-dump accessors (operate on the latest valid dump slot).
bool cjtag_task_get_dump_page(uint32_t page_idx, uint8_t *out_4k);
bool cjtag_task_get_fcfg1(uint8_t *out_1k);
void cjtag_task_note_dump_downloaded(void);
const char *cjtag_task_mac(void);

// Persistent NVS backup history (keyed by 64-bit FCFG1 IEEE MAC and/or 8-char ASCII MAC).
size_t cjtag_task_history_json(char *out, size_t cap);
int cjtag_task_history_import(const char *text, size_t len, char *msg, size_t msg_cap);
bool cjtag_task_history_clear(char *msg, size_t msg_cap);

// Format current station state, health diagnostics, dump cache, and progress as JSON for GET /api/cjtag.
size_t cjtag_task_json(char *out, size_t cap);
