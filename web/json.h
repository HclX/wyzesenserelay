// A JSON string for the relays' status answers.
#pragma once

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

// s in quotes, with quotes, backslashes and control characters escaped. Always a whole string: what does not fit into
// cap (at least 10) is left out. Returns its length.
size_t json_str(char *out, size_t cap, const char *s);

#ifdef __cplusplus
}
#endif
