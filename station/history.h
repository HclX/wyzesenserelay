// The station's list of sensors with a backup (POST/GET /cjtag/history): which sensor (its 64-bit IEEE MAC from FCFG1,
// its 8-character MAC, or both), its JSON and its import. No ESP-IDF here: the caller stores the list (idf/main/
// cjtag_task.c, NVS "ows_st"/"history") and holds the lock.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define STATION_HISTORY_MAX 128u

// One entry, as it is stored in NVS: do not change its layout.
typedef struct {
    uint64_t ieee_mac;  // 0 if imported by 8-char ASCII MAC only
    char mac[8];        // 8-char uppercase hex MAC (not NUL-terminated); mac[0] = 0 if not known
} backup_entry_t;

typedef struct {
    backup_entry_t entries[STATION_HISTORY_MAX];  // the oldest first
    size_t count;
} history_t;

// 8 uppercase hex digits, not all '0'
bool is_ascii_hex_mac(const uint8_t *p);

bool history_contains(const history_t *h, uint64_t ieee_mac, const char *mac);

// Adds a sensor, or completes its entry; a full list drops its oldest entry. mac: NULL or "" if not known. True if the
// list changed (the caller then stores it).
bool history_record(history_t *h, uint64_t ieee_mac, const char *mac);

// {"count":..,"max":..,"entries":[{"ieee_mac":"16 hex","mac":"8 hex or empty"},..]}; returns its length
size_t history_json(const history_t *h, char *out, size_t cap);

// Reads that JSON (or an array of such objects), or a list of MACs separated by new lines, ',' or ';': 8 hex digits,
// 16 hex digits, or both joined with ':' or ' ', with '#' comments. Returns the number of entries it understood;
// *changed as history_record's result.
int history_import(history_t *h, const char *text, size_t len, bool *changed);
