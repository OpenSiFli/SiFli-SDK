/*
 * SPDX-FileCopyrightText: 2025 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 ****************************************************************************************
 *
 * @file aic_co_ring.h
 *
 * @brief definition of aic_co_ring_array structure and related macros.
 *
 * Copyright (C) RivieraWaves 2011-2019
 *
 ****************************************************************************************
 */

#ifndef _AIC_CO_RING_H_
#define _AIC_CO_RING_H_

/**
 ****************************************************************************************
 * @defgroup AIC_CO_RINGARRAY AIC_CO_RINGARRAY
 * @ingroup COMMON
 * @brief  Ring buffer management.
 *
 * This module contains the ring buffer structure definition
 * and its member function proto-types.
 * @{
 ****************************************************************************************
 */

/*
 * INCLUDE FILES
 ****************************************************************************************
 */
#include "aic_porting_types.h"
// for NULL
#include <stddef.h>

// for __STATIC_INLINE
#include "compiler.h"

// for assertions
#include "aic_assert.h"

/*
 * STRUCTURE DECLARATIONS
 ****************************************************************************************
 */
/// Structure holds the information related to the ring.
struct aic_co_ring
{
    /// Used index from the heap.
    uint8_t free_idx;
    /// Free index from the heap.
    uint8_t used_idx;
    /// Number of used elements.
    uint8_t used_count;
    /// Total number of elements in ring.
    uint8_t max_count;
};

/*
 * FUNCTION DECLARATIONS
 ****************************************************************************************
 */

/**
 ****************************************************************************************
 * @brief This function initializes the co-ring array structure.
 *
 * @param[in]   ring    Pointer to ring instance holding the ring parameters.
 * @param[in]   max_count   Number of elements in the ring.
 ****************************************************************************************
 */
__STATIC_INLINE void aic_co_ring_init(struct aic_co_ring *ring, uint8_t max_count)
{
    // sanity check
    AIC_ASSERT_ERR(ring != NULL);
    AIC_ASSERT_ERR(max_count != 0);

    // initialize the ring
    ring->free_idx = 0;
    ring->used_idx = 0;
    ring->used_count = 0;
    ring->max_count = max_count;
}

/**
 ****************************************************************************************
 * @brief Write an element onto the ring.
 * @param[in] ring  Pointer to the ring instance.
 ****************************************************************************************
 */
__STATIC_INLINE void aic_co_ring_write(struct aic_co_ring *ring)
{
    // sanity check
    AIC_ASSERT_ERR(ring != NULL);
    AIC_ASSERT_ERR(ring->used_count < ring->max_count);

    // increment the index (roll over if necessary)
    ring->free_idx++;
    if (ring->free_idx == ring->max_count)
    {
        ring->free_idx = 0;
    }

    // increment the number of used elements
    ring->used_count++;
}

/**
 ****************************************************************************************
 * @brief Read an element from the ring.
 * @param[in] ring Pointer to the ring instance.
 ****************************************************************************************
 */
__STATIC_INLINE void aic_co_ring_read(struct aic_co_ring *ring)
{
    // sanity check
    AIC_ASSERT_ERR(ring != NULL);
    AIC_ASSERT_ERR(ring->used_count > 0);
    AIC_ASSERT_ERR(ring->used_count <= ring->max_count);


    // increment the index (roll over if necessary)
    ring->used_idx++;
    if (ring->used_idx == ring->max_count)
    {
        ring->used_idx = 0;
    }

    // decrement the number of used elements
    ring->used_count--;
}

/**
 ****************************************************************************************
 * @brief Check if the ring is empty.
 * @param[in] ring Pointer to the ring instance.
 * @return true is the ring is empty, false otherwise.
 ****************************************************************************************
 */
__STATIC_INLINE bool aic_co_ring_empty(struct aic_co_ring *ring)
{
    // sanity check
    AIC_ASSERT_ERR(ring != NULL);
    AIC_ASSERT_ERR(ring->used_count <= ring->max_count);

    return (ring->used_count == 0);
}

/**
 ****************************************************************************************
 * @brief Check if the ring is full.
 * @param[in] ring Pointer to the ring instance.
 * @return true is the ring is full, false otherwise.
 ****************************************************************************************
 */
__STATIC_INLINE bool aic_co_ring_full(struct aic_co_ring *ring)
{
    // sanity check
    AIC_ASSERT_ERR(ring != NULL);
    AIC_ASSERT_ERR(ring->used_count <= ring->max_count);

    return (ring->used_count == ring->max_count);
}

/// @} end of group COLIST

#endif // _AIC_CO_RING_H_

