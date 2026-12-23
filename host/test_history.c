// Native tests of the station's backup history (station/history.c): a sensor is found by either of its two MACs, an
// entry is completed and not repeated, a full list drops its oldest, "changed" is only said when there is something to
// store, the JSON is what its own import reads back, and every form of the MAC list the web page takes.
#include <stdio.h>
#include <string.h>

#include "history.h"

static int failures, checks;

#define CHECK(cond)                                                                  \
    do {                                                                             \
        checks++;                                                                    \
        if (!(cond)) {                                                               \
            failures++;                                                              \
            fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
        }                                                                            \
    } while (0)

static history_t h;
static bool changed;

static int import(const char *text)
{
    return history_import(&h, text, strlen(text), &changed);
}

static bool entry_is(size_t i, uint64_t ieee, const char *mac)
{
    static const char none[8];
    return i < h.count && h.entries[i].ieee_mac == ieee && memcmp(h.entries[i].mac, mac ? mac : none, 8) == 0;
}

static void test_hex_mac(void)
{
    CHECK(is_ascii_hex_mac((const uint8_t *)"7777ABCF"));
    CHECK(!is_ascii_hex_mac((const uint8_t *)"7777abcf"));
    CHECK(!is_ascii_hex_mac((const uint8_t *)"7777ABCG"));
    CHECK(!is_ascii_hex_mac((const uint8_t *)"00000000"));
    CHECK(!is_ascii_hex_mac((const uint8_t *)"\xFF\xFF\xFF\xFF\xFF\xFF\xFF\xFF"));
}

static void test_record(void)
{
    memset(&h, 0, sizeof h);
    // nothing to know it by
    CHECK(!history_record(&h, 0, NULL) && !history_record(&h, 0, "") && !history_record(&h, 0, "7777abcd"));
    CHECK(h.count == 0);

    // known by its 8-character MAC only, then completed by the first dump, and stored once more only if new
    CHECK(history_record(&h, 0, "77770001") && entry_is(0, 0, "77770001"));
    CHECK(!history_contains(&h, 0, NULL) && !history_contains(&h, 0, ""));  // no MAC is not "the same MAC"
    CHECK(history_record(&h, 0x00124B0011223344u, "77770001") && h.count == 1);
    CHECK(entry_is(0, 0x00124B0011223344u, "77770001"));
    CHECK(!history_record(&h, 0x00124B0011223344u, "77770001") && h.count == 1);
    CHECK(!history_record(&h, 0x00124B0011223344u, NULL) && entry_is(0, 0x00124B0011223344u, "77770001"));

    // the chip decides: the same chip with a new MAC stays one entry
    CHECK(history_record(&h, 0x00124B0011223344u, "77770002") && h.count == 1);
    CHECK(entry_is(0, 0x00124B0011223344u, "77770002"));

    // a chip without a MAC is not "the same" as another one without
    CHECK(history_record(&h, 0x00124B0055667788u, NULL) && h.count == 2);
    CHECK(history_contains(&h, 0x00124B0055667788u, NULL) && history_contains(&h, 0, "77770002"));
    CHECK(history_contains(&h, 0x00124B0011223344u, "") && !history_contains(&h, 1, "77770001"));
    CHECK(!history_contains(&h, 0, "7777000"));
}

static void test_full(void)
{
    memset(&h, 0, sizeof h);
    for (uint64_t i = 1; i <= STATION_HISTORY_MAX; i++) {
        CHECK(history_record(&h, i, NULL));
    }
    CHECK(h.count == STATION_HISTORY_MAX && history_contains(&h, 1, NULL));
    CHECK(!history_record(&h, 1, NULL) && h.count == STATION_HISTORY_MAX);  // a known one pushes nothing out
    CHECK(history_record(&h, 1000, "77770001") && h.count == STATION_HISTORY_MAX);
    CHECK(!history_contains(&h, 1, NULL) && entry_is(0, 2, NULL));
    CHECK(entry_is(STATION_HISTORY_MAX - 1, 1000, "77770001"));
}

static void test_json(void)
{
    static char out[8192];  // as large as the web handler's buffer
    memset(&h, 0, sizeof h);
    size_t n = history_json(&h, out, sizeof out);
    CHECK(n == strlen(out) && strcmp(out, "{\"count\":0,\"max\":128,\"entries\":[]}") == 0);

    history_record(&h, 0x00124B00112233FFu, "777B42DF");
    history_record(&h, 0, "77770001");
    history_record(&h, 5, NULL);
    n = history_json(&h, out, sizeof out);
    CHECK(n == strlen(out));
    CHECK(strcmp(out, "{\"count\":3,\"max\":128,\"entries\":["
                      "{\"ieee_mac\":\"00124B00112233FF\",\"mac\":\"777B42DF\"},"
                      "{\"ieee_mac\":\"0000000000000000\",\"mac\":\"77770001\"},"
                      "{\"ieee_mac\":\"0000000000000005\",\"mac\":\"\"}]}") == 0);

    // a full list fits into the handler's buffer, and its import gives the same list
    memset(&h, 0, sizeof h);
    for (unsigned i = 0; i < STATION_HISTORY_MAX; i++) {
        char mac[9];
        snprintf(mac, sizeof mac, "7777%04X", i);
        history_record(&h, 0xFFFFFFFFFFFF0000u + i, mac);
    }
    n = history_json(&h, out, sizeof out);
    CHECK(n == strlen(out) && n > 2 && strcmp(out + n - 2, "]}") == 0);
    static history_t before;
    before = h;
    memset(&h, 0, sizeof h);
    CHECK(import(out) == (int)STATION_HISTORY_MAX && changed);
    CHECK(h.count == before.count && memcmp(h.entries, before.entries, sizeof h.entries) == 0);
    CHECK(import(out) == (int)STATION_HISTORY_MAX && !changed);  // all known: nothing to store

    // a short buffer: fewer entries, still whole JSON, nothing written past it
    static char guard[200];
    memset(guard, 0x55, sizeof guard);
    n = history_json(&h, guard, 150);
    CHECK(n < 150 && strlen(guard) == n && strcmp(guard + n - 2, "]}") == 0);
    for (size_t i = 150; i < sizeof guard; i++) {
        CHECK(guard[i] == 0x55);
    }
}

static void test_import_json(void)
{
    memset(&h, 0, sizeof h);
    // as JSON.stringify(j, null, 2) writes it, in the other order, in lower case, with other fields
    CHECK(import(" \r\n[\n  {\n    \"mac\" : \"777b42df\",\n    \"ieee_mac\":\t\"00124b00112233ff\"\n  },\n"
                 "  {\"name\": \"mac\", \"mac\": \"77770001\"}, {\"mac\": 5}, {\"mac\": \"00000000\"}, {}, "
                 "{\"mac\": \"7777000\"}, {\"ieee_mac\": \"00124b00112233fg\"}, {\"ieee_mac\": \"1234\"}]") == 2);
    CHECK(changed && h.count == 2);
    CHECK(entry_is(0, 0x00124B00112233FFu, "777B42DF") && entry_is(1, 0, "77770001"));

    // cut short anywhere: no read past the end (the sanitizers watch), no entry from a half object
    static const char one[] = "[{\"ieee_mac\":\"00124B0000000001\",\"mac\":\"77770009\"}]";
    for (size_t len = 0; len < sizeof one - 2; len++) {
        char *cut = memcpy((char[sizeof one]){0}, one, len);
        memset(&h, 0, sizeof h);
        CHECK(history_import(&h, cut, len, &changed) == 0 && h.count == 0 && !changed);
    }
}

static void test_import_list(void)
{
    memset(&h, 0, sizeof h);
    CHECK(import("# exported list\n"
                 "77770001\r\n"
                 "  777b42df  # the front door\n"
                 "00124b0000000003, 00124B0000000004:77770004;77770005:00124B0000000005\n"
                 "00124B0000000006 77770006\n") == 6);
    CHECK(changed && h.count == 6);
    CHECK(entry_is(0, 0, "77770001") && entry_is(1, 0, "777B42DF") && entry_is(2, 0x00124B0000000003u, NULL));
    CHECK(entry_is(3, 0x00124B0000000004u, "77770004") && entry_is(4, 0x00124B0000000005u, "77770005"));
    CHECK(entry_is(5, 0x00124B0000000006u, "77770006"));

    CHECK(import("77770001\n777B42DF") == 2 && !changed && h.count == 6);
    CHECK(import("") == 0 && import(" \n,;\t") == 0 && import("#77770009") == 0);
    CHECK(import("7777000G, 00000000, 0000000000000000, 7777000, hello world, 77770007:77770008") == 0);
    CHECK(!changed && h.count == 6);
}

int main(void)
{
    test_hex_mac();
    test_record();
    test_full();
    test_json();
    test_import_json();
    test_import_list();
    printf("history: %d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
