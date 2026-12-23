// A field of an HTML form (application/x-www-form-urlencoded), also of a URL's query.
#pragma once

#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

// The field's value, URL-decoded and cut to cap - 1 characters. False (out unchanged) if the body has no such field.
bool form_value(const char *body, const char *key, char *out, size_t cap);

#ifdef __cplusplus
}
#endif
