#include "form.h"

#include <ctype.h>
#include <stdlib.h>
#include <string.h>

bool form_value(const char *body, const char *key, char *out, size_t cap)
{
    size_t kl = strlen(key);
    for (const char *p = body; p && *p; p = strchr(p, '&') ? strchr(p, '&') + 1 : NULL) {
        if (strncmp(p, key, kl) != 0 || p[kl] != '=') {
            continue;
        }
        size_t n = 0;
        for (p += kl + 1; *p && *p != '&' && n + 1 < cap; p++) {
            if (*p == '+') {
                out[n++] = ' ';
            } else if (*p == '%' && isxdigit((unsigned char)p[1]) && isxdigit((unsigned char)p[2])) {
                char h[3] = {p[1], p[2], 0};
                out[n++] = (char)strtol(h, NULL, 16);
                p += 2;
            } else {
                out[n++] = *p;
            }
        }
        out[n] = 0;
        return true;
    }
    return false;
}
