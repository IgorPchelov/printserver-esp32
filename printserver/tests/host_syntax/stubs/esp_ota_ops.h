// esp_ota_ops.h fake (2.6.14): printserver.ino's tech header calls
// esp_ota_get_app_description() for the build's app_elf_sha256 (the
// 2.6.12 build-identity line). The host syntax check needs the types;
// the returned descriptor is all-zero (identity is a device concern).
#pragma once
#include <cstdint>

typedef struct {
    uint32_t magic_word;
    uint32_t secure_version;
    uint32_t reserv1[20];
    char version[32];
    char project_name[32];
    char time[16];
    char id[16];
    uint8_t app_elf_sha256[32];
} esp_app_desc_t;

inline const esp_app_desc_t* esp_ota_get_app_description() {
    static esp_app_desc_t d = {};
    return &d;
}
