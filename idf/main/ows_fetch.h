// Fetch and stage an OpenWyzeSense sensor firmware directly from HclX/openwyzesense GitHub Releases.
// Supports both legacy loose assets (<= v0.2.18) and the new ows-flash-bundle-<v>.zip format (>= v0.2.19).
#pragma once

#include <stdbool.h>
#include <stddef.h>

// sensor: "contact-v1", "motion-v1", "leak-v2", "climate-v2", "motion-v2", or "contact-v2"
// version: NULL / "" / "latest" for the latest release, or a tag like "v0.2.17" / "0.2.17"
bool ows_fetch_stage_release(const char *sensor, const char *version, bool wipe_nv, char *msg, size_t msg_cap);

typedef struct {
    char version[32];
    char file[64];
    char sha256[65];
    size_t size;
} relay_release_info_t;

// Check HclX/wyzesenserelay GitHub Releases for the latest (or specified) OTA image for this chip.
bool ows_fetch_check_relay_release(const char *version, relay_release_info_t *out, char *err, size_t err_cap);

// Stream-download, SHA-256 verify against manifest.json, and flash the relay OTA image into the next OTA partition.
// Caller should schedule a restart on success.
bool ows_fetch_ota_relay_release(const char *version, char *msg, size_t msg_cap);
