#pragma once

#include "esp_now.h"
#include "mbedtls/md.h"
#include "mbedtls/platform_util.h"
#include <algorithm>
#include <cstring>

namespace radio_keys {
extern const uint8_t fleet_key[] asm("_binary_fleet_key_start");

inline bool derive(const uint8_t *secret, const uint8_t *input, size_t size, uint8_t *key)
{
    uint8_t digest[32];
    const auto *sha256 = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
    if (!sha256 || mbedtls_md_hmac(sha256, secret, 32, input, size, digest)) return false;
    std::memcpy(key, digest, ESP_NOW_KEY_LEN);
    mbedtls_platform_zeroize(digest, sizeof(digest));
    return true;
}

inline esp_err_t install_pmk(const uint8_t *secret)
{
    constexpr uint8_t label[] = {'P', 'M', 'K'};
    uint8_t key[ESP_NOW_KEY_LEN];
    if (!derive(secret, label, sizeof(label), key)) return ESP_FAIL;
    const auto result = esp_now_set_pmk(key);
    mbedtls_platform_zeroize(key, sizeof(key));
    return result;
}

inline bool pair(const uint8_t *secret, const uint8_t *local, const uint8_t *remote, uint8_t *key)
{
    if (std::memcmp(local, remote, 6) > 0) std::swap(local, remote);
    uint8_t input[15] = {'L', 'M', 'K'};
    std::memcpy(input + 3, local, 6);
    std::memcpy(input + 9, remote, 6);
    return derive(secret, input, sizeof(input), key);
}
}  // namespace radio_keys
