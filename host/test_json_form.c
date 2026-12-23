// Native tests of the relays' JSON strings (web/json.c, #17) and form fields (web/form.c): whatever goes in, and
// however small the buffer is, what comes out is one whole JSON string; a form's field is found by its exact name,
// decoded, cut to its buffer, and never swallows the next field.
#include <stdio.h>
#include <string.h>

#include "form.h"
#include "json.h"

static int failures, checks;

#define CHECK(cond)                                                                  \
    do {                                                                             \
        checks++;                                                                    \
        if (!(cond)) {                                                               \
            failures++;                                                              \
            fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
        }                                                                            \
    } while (0)

static bool json_is(const char *in, const char *want)
{
    char out[128];
    return json_str(out, sizeof out, in) == strlen(want) && strcmp(out, want) == 0;
}

// one JSON string and nothing after it: no raw control character, every backslash starts a whole escape
static bool whole(const char *s)
{
    if (*s++ != '"') {
        return false;
    }
    for (; *s && *s != '"'; s++) {
        if ((unsigned char)*s < 0x20) {
            return false;
        }
        if (*s == '\\') {
            s++;
            if (*s == 'u') {
                if (strspn(s + 1, "0123456789abcdef") < 4) {
                    return false;
                }
                s += 4;
            } else if (*s != '"' && *s != '\\') {
                return false;
            }
        }
    }
    return s[0] == '"' && s[1] == 0;
}

static void test_json(void)
{
    CHECK(json_is("", "\"\"") && json_is("relay 7", "\"relay 7\""));
    CHECK(json_is("a\"b\\c", "\"a\\\"b\\\\c\""));
    CHECK(json_is("1\n2\t\x01", "\"1\\u000a2\\u0009\\u0001\""));
    CHECK(json_is("K\xC3\xBC"
                  "che",
                  "\"K\xC3\xBC"
                  "che\""));  // UTF-8 as it is

    // every buffer size: a whole string that is never longer than the buffer
    static const char *const hard[] = {"\n\n\n\n\n\n\n\n\n\n", "\"\"\"\"\"\"\"\"\"\"\"\"\"\"\"\"\"\"\"\"",
                                       "\\a\nb\"c\\\\\\d\x1F\x1F\x1F", "just a longer line of plain text"};
    for (size_t i = 0; i < sizeof hard / sizeof hard[0]; i++) {
        for (size_t cap = 10; cap < 80; cap++) {
            char out[96];
            memset(out, 0x55, sizeof out);
            size_t n = json_str(out, cap, hard[i]);
            CHECK(n < cap && n == strlen(out) && whole(out) && out[cap] == 0x55);
        }
    }

    // the longest gateway version, as the status answer has room for it (it once lost its closing quote)
    char out[80];
    CHECK(json_str(out, sizeof out, "gateway-contact-v0.2.24-12-gabcdef0-dir") == 41 && whole(out));
}

static bool form_is(const char *body, const char *key, const char *want)
{
    char out[32];
    return form_value(body, key, out, sizeof out) && strcmp(out, want) == 0;
}

static void test_form(void)
{
    static const char body[] = "ssid=My+Wi%2DFi&pass=a%26b%3Dc%25&url=&token=x%2Bz";
    CHECK(form_is(body, "ssid", "My Wi-Fi") && form_is(body, "pass", "a&b=c%") && form_is(body, "url", ""));
    CHECK(form_is(body, "token", "x+z") && form_is("name=K%C3%BCche", "name",
                                                   "K\xC3\xBC"
                                                   "che"));

    // the exact name only, not the end or the start of another one, and not a value
    char out[32] = "kept";
    CHECK(!form_value("admin_pass=1&passes=2&x=pass=3", "pass", out, sizeof out) && strcmp(out, "kept") == 0);
    CHECK(!form_value("", "pass", out, sizeof out) && !form_value("pass", "pass", out, sizeof out));
    CHECK(form_is("admin_pass=1&pass=2", "pass", "2") && form_is("a=1&a=2", "a", "1"));

    // not an escape: kept as it was typed, and the next field stays its own
    CHECK(form_is("pass=100%&url=h", "pass", "100%") && form_is("pass=100%&url=h", "url", "h"));
    CHECK(form_is("pass=1%2&url=h", "pass", "1%2") && form_is("pass=1%2&url=h", "url", "h"));
    CHECK(form_is("pass=%zz%4", "pass", "%zz%4") && form_is("pass=%", "pass", "%"));

    // cut to its buffer
    char small[5] = "";
    CHECK(form_value("ssid=abcdefgh", "ssid", small, sizeof small) && strcmp(small, "abcd") == 0);
    CHECK(form_value("ssid=%41%42%43%44%45", "ssid", small, sizeof small) && strcmp(small, "ABCD") == 0);
}

int main(void)
{
    test_json();
    test_form();
    printf("json_form: %d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
