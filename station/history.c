#include "history.h"

#include <ctype.h>
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

bool is_ascii_hex_mac(const uint8_t *p)
{
    for (int i = 0; i < 8; i++) {
        if (!((p[i] >= '0' && p[i] <= '9') || (p[i] >= 'A' && p[i] <= 'F'))) {
            return false;
        }
    }
    return memcmp(p, "00000000", 8) != 0;
}

bool history_contains(const history_t *h, uint64_t ieee_mac, const char *mac)
{
    bool has_mac = mac && strlen(mac) == 8 && is_ascii_hex_mac((const uint8_t *)mac);
    for (size_t i = 0; i < h->count; i++) {
        if (ieee_mac != 0 && h->entries[i].ieee_mac == ieee_mac) {
            return true;
        }
        if (has_mac && h->entries[i].mac[0] != 0 && memcmp(h->entries[i].mac, mac, 8) == 0) {
            return true;
        }
    }
    return false;
}

bool history_record(history_t *h, uint64_t ieee_mac, const char *mac)
{
    bool has_mac = mac && strlen(mac) == 8 && is_ascii_hex_mac((const uint8_t *)mac);
    if (ieee_mac == 0 && !has_mac) {
        return false;
    }
    for (size_t i = 0; i < h->count; i++) {
        bool match_ieee = ieee_mac != 0 && h->entries[i].ieee_mac == ieee_mac;
        bool match_mac = has_mac && h->entries[i].mac[0] != 0 && memcmp(h->entries[i].mac, mac, 8) == 0;
        if (match_ieee || match_mac) {
            bool changed = false;
            if (ieee_mac != 0 && h->entries[i].ieee_mac != ieee_mac) {
                h->entries[i].ieee_mac = ieee_mac;
                changed = true;
            }
            if (has_mac && memcmp(h->entries[i].mac, mac, 8) != 0) {
                memcpy(h->entries[i].mac, mac, 8);
                changed = true;
            }
            return changed;
        }
    }
    if (h->count >= STATION_HISTORY_MAX) {
        memmove(&h->entries[0], &h->entries[1], (STATION_HISTORY_MAX - 1) * sizeof(backup_entry_t));
        h->count = STATION_HISTORY_MAX - 1;
    }
    backup_entry_t *e = &h->entries[h->count++];
    memset(e, 0, sizeof *e);
    e->ieee_mac = ieee_mac;
    if (has_mac) {
        memcpy(e->mac, mac, 8);
    }
    return true;
}

size_t history_json(const history_t *h, char *out, size_t cap)
{
    size_t n = (size_t)snprintf(out, cap, "{\"count\":%u,\"max\":%u,\"entries\":[", (unsigned)h->count,
                                (unsigned)STATION_HISTORY_MAX);
    for (size_t i = 0; i < h->count && n + 64 < cap; i++) {
        char m[9] = "";
        if (h->entries[i].mac[0]) {
            memcpy(m, h->entries[i].mac, 8);
        }
        n += (size_t)snprintf(out + n, cap - n, "%s{\"ieee_mac\":\"%016" PRIX64 "\",\"mac\":\"%s\"}", i ? "," : "",
                              h->entries[i].ieee_mac, m);
    }
    n += (size_t)snprintf(out + n, cap - n, "]}");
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
        unsigned d;
        if (c >= '0' && c <= '9') {
            d = (unsigned)(c - '0');
        } else if (c >= 'A' && c <= 'F') {
            d = (unsigned)(c - 'A') + 10u;
        } else if (c >= 'a' && c <= 'f') {
            d = (unsigned)(c - 'a') + 10u;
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

static int history_import_json_objects(history_t *h, const char *text, size_t len, bool *changed)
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
            *changed |= history_record(h, ieee, mac[0] ? mac : NULL);
            added++;
        }
        p = rb + 1;
    }
    return added;
}

int history_import(history_t *h, const char *text, size_t len, bool *changed)
{
    *changed = false;
    int added = 0;
    size_t i = 0;
    while (i < len && (text[i] == ' ' || text[i] == '\t' || text[i] == '\r' || text[i] == '\n')) {
        i++;
    }
    // Accept JSON export from GET /cjtag/history (or an array of {"ieee_mac","mac"} objects).
    if (i < len && (text[i] == '{' || text[i] == '[')) {
        return history_import_json_objects(h, text + i, len - i, changed);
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
            *changed |= history_record(h, ieee, mac[0] ? mac : NULL);
            added++;
        }
    }
    return added;
}
