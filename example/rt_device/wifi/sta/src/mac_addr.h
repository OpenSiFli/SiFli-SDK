/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * mac_addr.h - MAC address derivation helpers.
 *
 * Algorithm stripped from ESP-IDF (components/esp_hw_support/mac_addr.c and
 * port/<target>/Kconfig.mac), Apache-2.0. The base address comes from the
 * caller (eFuse / chip UID); this module only derives interface addresses.
 */

#ifndef __MAC_ADDR_H__
#define __MAC_ADDR_H__

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Length of a MAC address in bytes. */
#define MAC_ADDR_LEN 6

/** @brief U/L bit in the first octet: 1 = locally administered address. */
#define MAC_ADDR_UL_BIT 0x02

/** @brief I/G bit in the first octet: 1 = group (multicast/broadcast) address. */
#define MAC_ADDR_IG_BIT 0x01

/** @brief printf format string for a MAC address. */
#define MACSTR "%02x:%02x:%02x:%02x:%02x:%02x"

/** @brief printf argument list for a MAC address. */
#define MAC2STR(mac) (mac)[0], (mac)[1], (mac)[2], (mac)[3], (mac)[4], (mac)[5]

/** @brief Interface whose MAC address is derived from a base address. */
typedef enum
{
    MAC_ADDR_BASE = 0,    /**< The base address itself. */
    MAC_ADDR_WIFI_STA,    /**< Wi-Fi station. */
    MAC_ADDR_WIFI_SOFTAP, /**< Wi-Fi SoftAP. */
    MAC_ADDR_BT,          /**< Bluetooth. */
    MAC_ADDR_ETH,         /**< Ethernet. */
} mac_addr_type_t;

/** @brief Result of a MAC address operation. */
typedef enum
{
    MAC_ADDR_OK = 0,            /**< Success. */
    MAC_ADDR_ERR_INVALID_ARG,   /**< NULL pointer or invalid argument. */
    MAC_ADDR_ERR_INVALID_MAC,   /**< Address is all zero or not unicast. */
    MAC_ADDR_ERR_NOT_SUPPORTED, /**< Unsupported address type. */
} mac_addr_status_t;

/**
 * @brief Derivation rules, mirroring the ESP-IDF Kconfig.mac options.
 *
 * Every flag tells whether that interface owns a universal address and is
 * therefore derived by an offset from the base address. When the flag is off,
 * the ESP-IDF fallback turns the base into a locally administered address.
 */
typedef struct
{
    bool wifi_supported;   /**< Chip has Wi-Fi (enables the BT offset). */
    bool universe_wifi_ap; /**< SoftAP has its own universal address (+1). */
    bool universe_bt;      /**< BT has its own universal address (+bt_offset). */
    bool universe_eth;     /**< ETH has its own universal address (+3). */
    uint32_t bt_offset;    /**< Offset added to the base for BT. */
} mac_addr_cfg_t;

/** @brief Default rules: four universal addresses, BT offset 2 (ESP32 default). */
extern const mac_addr_cfg_t mac_addr_cfg_default;

/**
 * @brief Derive an interface MAC address, ESP-IDF semantics (last octet wraps).
 *
 * @param[out] out  Derived address, MAC_ADDR_LEN bytes.
 * @param[in]  base Base address, must be valid (see mac_addr_base_check()).
 * @param[in]  type Interface to derive.
 * @param[in]  cfg  Rules, NULL selects mac_addr_cfg_default.
 *
 * @return MAC_ADDR_OK on success, MAC_ADDR_ERR_INVALID_ARG on NULL pointers,
 *         MAC_ADDR_ERR_NOT_SUPPORTED for an unknown type.
 */
mac_addr_status_t mac_addr_derive(uint8_t out[MAC_ADDR_LEN],
                                  const uint8_t base[MAC_ADDR_LEN],
                                  mac_addr_type_t type,
                                  const mac_addr_cfg_t *cfg);

/**
 * @brief Same as mac_addr_derive(), but carries into mac[4] instead of wrapping.
 *
 * Enhancement over ESP-IDF: the low 32 bits (mac[2..5]) are added with carry, so an
 * offset that overflows the last octet does not fold back onto an earlier address.
 *
 * @param[out] out  Derived address, MAC_ADDR_LEN bytes.
 * @param[in]  base Base address, must be valid.
 * @param[in]  type Interface to derive.
 * @param[in]  cfg  Rules, NULL selects mac_addr_cfg_default.
 *
 * @return MAC_ADDR_OK on success, MAC_ADDR_ERR_INVALID_ARG on NULL pointers,
 *         MAC_ADDR_ERR_NOT_SUPPORTED for an unknown type.
 */
mac_addr_status_t mac_addr_derive_carry(uint8_t out[MAC_ADDR_LEN],
                                        const uint8_t base[MAC_ADDR_LEN],
                                        mac_addr_type_t type,
                                        const mac_addr_cfg_t *cfg);

/**
 * @brief Turn a universal address into a locally administered one.
 *
 * Sets the U/L bit; if the input is already local, flips bit 2 instead, as
 * ESP-IDF esp_derive_local_mac() does. Input and output may alias.
 *
 * @param[out] local     Result, MAC_ADDR_LEN bytes.
 * @param[in]  universal Source address, MAC_ADDR_LEN bytes.
 *
 * @return MAC_ADDR_OK on success, MAC_ADDR_ERR_INVALID_ARG on NULL pointers.
 */
mac_addr_status_t mac_addr_derive_local(uint8_t local[MAC_ADDR_LEN],
                                        const uint8_t universal[MAC_ADDR_LEN]);

/**
 * @brief Check whether an address is empty (all bytes equal and first is 0).
 *
 * @param[in] mac Address to test, MAC_ADDR_LEN bytes.
 *
 * @return true when unprogrammed/empty, false otherwise (also false for NULL).
 */
bool mac_addr_is_zero(const uint8_t *mac);

/**
 * @brief Check whether an address is unicast (I/G bit clear).
 *
 * @param[in] mac Address to test, MAC_ADDR_LEN bytes.
 *
 * @return true when the I/G bit is 0, false otherwise (also false for NULL).
 */
bool mac_addr_is_unicast(const uint8_t *mac);

/**
 * @brief Check whether an address is usable as a MAC address.
 *
 * @param[in] mac Address to test, MAC_ADDR_LEN bytes.
 *
 * @return true when it is neither empty nor a group address.
 */
bool mac_addr_is_valid(const uint8_t *mac);

/**
 * @brief Validate a base address before deriving from it.
 *
 * @param[in] base Base address, MAC_ADDR_LEN bytes.
 *
 * @return MAC_ADDR_OK, MAC_ADDR_ERR_INVALID_ARG for NULL, or
 *         MAC_ADDR_ERR_INVALID_MAC when the address is empty or not unicast.
 */
mac_addr_status_t mac_addr_base_check(const uint8_t *base);

#ifdef __cplusplus
}
#endif

#endif /* __MAC_ADDR_H__ */
