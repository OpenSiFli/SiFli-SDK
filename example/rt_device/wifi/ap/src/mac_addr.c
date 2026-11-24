/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * mac_addr.c - MAC address derivation stripped from ESP-IDF (no ESP-IDF dependency).
 *
 * Algorithm source: components/esp_hw_support/mac_addr.c (esp_derive_local_mac /
 * generate_mac) and components/esp_hw_support/port/<target>/Kconfig.mac (interface
 * offsets). Licensed under Apache-2.0, same as ESP-IDF.
 */

#include "mac_addr.h"

#include <string.h>

/* Equivalent to the ESP-IDF ESP32 default configuration:
 * CONFIG_ESP_MAC_UNIVERSAL_MAC_ADDRESSES_FOUR selects UNIVERSE_WIFI_STA /
 * UNIVERSE_WIFI_AP / UNIVERSE_BT / UNIVERSE_ETH with MAC_ADDR_UNIVERSE_BT_OFFSET = 2. */
const mac_addr_cfg_t mac_addr_cfg_default =
{
    .wifi_supported   = true,
    .universe_wifi_ap = true,
    .universe_bt      = true,
    .universe_eth     = true,
    .bt_offset        = 2,
};

/* Last-octet add: matches ESP-IDF generate_mac()'s `mac[5] += N`.
 * uint8_t wraparound is the actual ESP-IDF behaviour (no carry into mac[4]). */
static void mac_add_last_octet(uint8_t mac[MAC_ADDR_LEN], uint32_t offset)
{
    mac[5] = (uint8_t)(mac[5] + offset);
}

/* Add to the low 48 bits (mac[2..5]) with carry; mac[0..1] (upper OUI bits) stay.
 * This is an enhancement over ESP-IDF to avoid wraparound when the last octet overflows. */
static void mac_add_48bit(uint8_t mac[MAC_ADDR_LEN], uint32_t offset)
{
    uint32_t low = ((uint32_t)mac[2] << 24) |
                   ((uint32_t)mac[3] << 16) |
                   ((uint32_t)mac[4] << 8) |
                   (uint32_t)mac[5];
    low += offset;
    mac[2] = (uint8_t)(low >> 24);
    mac[3] = (uint8_t)(low >> 16);
    mac[4] = (uint8_t)(low >> 8);
    mac[5] = (uint8_t)low;
}

static void mac_add_offset(uint8_t mac[MAC_ADDR_LEN], uint32_t offset, bool carry)
{
    if (carry)
    {
        mac_add_48bit(mac, offset);
    }
    else
    {
        mac_add_last_octet(mac, offset);
    }
}

/*
 * Equivalent to ESP-IDF generate_mac().
 *
 * Original signature: static esp_err_t generate_mac(uint8_t *mac, uint8_t *base_mac_addr,
 * esp_mac_type_t type). It modified base_mac_addr in place (ETH local branch
 * `base_mac_addr[5] += 1`). ESP-IDF passes a local copy from esp_read_mac(); here base
 * is const, so a local tmp is modified instead and the caller's buffer is untouched.
 */
static mac_addr_status_t derive_impl(uint8_t out[MAC_ADDR_LEN],
                                     const uint8_t base[MAC_ADDR_LEN],
                                     mac_addr_type_t type,
                                     const mac_addr_cfg_t *cfg,
                                     bool carry)
{
    uint8_t tmp[MAC_ADDR_LEN];
    const mac_addr_cfg_t *c = (cfg != NULL) ? cfg : &mac_addr_cfg_default;

    switch (type)
    {
    case MAC_ADDR_WIFI_STA:
        /* generate_mac(): case ESP_MAC_WIFI_STA: memcpy(mac, base_mac_addr, 6); */
        memcpy(out, base, MAC_ADDR_LEN);
        return MAC_ADDR_OK;

    case MAC_ADDR_WIFI_SOFTAP:
        if (c->universe_wifi_ap)
        {
            /* generate_mac(): CONFIG_ESP_MAC_ADDR_UNIVERSE_WIFI_AP branch
             * -> memcpy + mac[5] += 1
             * Note: ESP-IDF also has an ESP32S2-only +0x1d000 compensation for chips with
             * a mis-burned MAC range; that historical workaround is not reproduced here. */
            memcpy(out, base, MAC_ADDR_LEN);
            mac_add_offset(out, 1, carry);
        }
        else
        {
            /* generate_mac(): else branch -> esp_derive_local_mac(mac, base_mac_addr);
             * Note: no +1 here, SoftAP is the base with the local-admin bit set. */
            (void)mac_addr_derive_local(out, base);
        }
        return MAC_ADDR_OK;

    case MAC_ADDR_BT:
        /* generate_mac(): case ESP_MAC_BT: memcpy + mac[5] += MAC_ADDR_UNIVERSE_BT_OFFSET;
         * the offset is added only when SOC_WIFI_SUPPORTED (BT-only chips use the base). */
        memcpy(out, base, MAC_ADDR_LEN);
        if (c->wifi_supported)
        {
            mac_add_offset(out, c->bt_offset, carry);
        }
        return MAC_ADDR_OK;

    case MAC_ADDR_ETH:
        if (c->universe_eth)
        {
            /* generate_mac(): CONFIG_ESP_MAC_ADDR_UNIVERSE_ETH branch
             * -> memcpy + (SOC_WIFI_SUPPORTED || CONFIG_ESP_MAC_ADDR_UNIVERSE_BT) ? mac[5] += 3 */
            memcpy(out, base, MAC_ADDR_LEN);
            if (c->wifi_supported || c->universe_bt)
            {
                mac_add_offset(out, 3, carry);
            }
        }
        else
        {
            /* generate_mac(): else branch -> base_mac_addr[5] += 1;
             * esp_derive_local_mac(mac, base_mac_addr); */
            memcpy(tmp, base, MAC_ADDR_LEN);
            mac_add_offset(tmp, 1, carry);
            (void)mac_addr_derive_local(out, tmp);
        }
        return MAC_ADDR_OK;

    case MAC_ADDR_BASE:
        /* ESP_MAC_BASE is not derived, it is the base itself. */
        memcpy(out, base, MAC_ADDR_LEN);
        return MAC_ADDR_OK;

    default:
        /* generate_mac(): default: ESP_LOGE("unsupported mac type"); return ESP_ERR_NOT_SUPPORTED; */
        return MAC_ADDR_ERR_NOT_SUPPORTED;
    }
}

mac_addr_status_t mac_addr_derive(uint8_t out[MAC_ADDR_LEN],
                                  const uint8_t base[MAC_ADDR_LEN],
                                  mac_addr_type_t type,
                                  const mac_addr_cfg_t *cfg)
{
    if (out == NULL || base == NULL)
    {
        return MAC_ADDR_ERR_INVALID_ARG;
    }
    return derive_impl(out, base, type, cfg, false);
}

mac_addr_status_t mac_addr_derive_carry(uint8_t out[MAC_ADDR_LEN],
                                        const uint8_t base[MAC_ADDR_LEN],
                                        mac_addr_type_t type,
                                        const mac_addr_cfg_t *cfg)
{
    if (out == NULL || base == NULL)
    {
        return MAC_ADDR_ERR_INVALID_ARG;
    }
    return derive_impl(out, base, type, cfg, true);
}

/*
 * Line-by-line equivalent of ESP-IDF esp_derive_local_mac():
 *
 *   memcpy(local_mac, universal_mac, 6);
 *   const unsigned UL_BIT = 0x2;
 *   local_mac[0] |= UL_BIT;
 *   if (local_mac[0] == universal_mac[0]) {
 *       // universal_mac was already local, so flip this bit instead
 *       local_mac[0] ^= 0x4;
 *   }
 */
mac_addr_status_t mac_addr_derive_local(uint8_t local[MAC_ADDR_LEN],
                                        const uint8_t universal[MAC_ADDR_LEN])
{
    if (local == NULL || universal == NULL)
    {
        return MAC_ADDR_ERR_INVALID_ARG; /* ESP_ERR_INVALID_ARG */
    }

    memcpy(local, universal, MAC_ADDR_LEN);
    local[0] |= MAC_ADDR_UL_BIT;
    if (local[0] == universal[0])
    {
        /* Input was already locally administered: the OR has no effect, so flip 0x04
         * instead (legacy-compatible). 0x04 is another bit than I/G and does not change
         * the "locally administered" property. */
        local[0] ^= 0x04;
    }
    return MAC_ADDR_OK;
}

/* Equivalent to get_efuse_mac_custom()'s empty-MAC test:
 *   if (mac[0] == 0 && memcmp(mac, &mac[1], size - 1) == 0) -> "eFuse MAC_CUSTOM is empty" */
bool mac_addr_is_zero(const uint8_t *mac)
{
    if (mac == NULL)
    {
        return false;
    }
    return (mac[0] == 0) && (memcmp(mac, &mac[1], MAC_ADDR_LEN - 1) == 0);
}

/* Equivalent to esp_iface_mac_addr_set()'s base check: if (mac[0] & 0x01) -> not unicast */
bool mac_addr_is_unicast(const uint8_t *mac)
{
    if (mac == NULL)
    {
        return false;
    }
    return (mac[0] & MAC_ADDR_IG_BIT) == 0;
}

bool mac_addr_is_valid(const uint8_t *mac)
{
    if (mac == NULL)
    {
        return false;
    }
    return !mac_addr_is_zero(mac) && mac_addr_is_unicast(mac);
}

mac_addr_status_t mac_addr_base_check(const uint8_t *base)
{
    if (base == NULL)
    {
        return MAC_ADDR_ERR_INVALID_ARG;
    }
    if (!mac_addr_is_unicast(base))
    {
        return MAC_ADDR_ERR_INVALID_MAC; /* "Base MAC must be a unicast MAC" */
    }
    if (mac_addr_is_zero(base))
    {
        return MAC_ADDR_ERR_INVALID_MAC; /* an empty MAC is invalid */
    }
    return MAC_ADDR_OK;
}
