/*
 * SPDX-FileCopyrightText: 2025 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 ****************************************************************************************
 *
 * @file aic_co_dlist.h
 *
 * Copyright (C) RivieraWaves 2011-2019
 *
 * @brief Double linked list structures definitions
 *
 ****************************************************************************************
 */

#ifndef _AIC_CO_DLIST_H_
#define _AIC_CO_DLIST_H_

/**
 ****************************************************************************************
 * @defgroup AIC_CO_DLIST AIC_CO_DLIST
 * @ingroup COMMON
 * @brief  Double linked list management.
 *
 * This module contains the double linked list structures and handling functions.
 * @{
 ****************************************************************************************
 */

/*
 * INCLUDE FILES
 ****************************************************************************************
 */
// standard includes
#include "aic_porting_types.h"

// for NULL and size_t
#include <stddef.h>

// for __STATIC_INLINE
#include "compiler.h"

#define NX_DLIST_DEBUG 0

/*
 * STRUCTURE DECLARATIONS
 ****************************************************************************************
 */
/// Double linked list element header.
struct aic_co_dlist_hdr
{
    /// Next element in the double linked list (NULL if last).
    struct aic_co_dlist_hdr *next;
    /// Previous element in the double linked list (NULL if first).
    struct aic_co_dlist_hdr *prev;
};

/// Double link list.
struct aic_co_dlist
{
    /// First element.
    struct aic_co_dlist_hdr *first;
    /// Last element.
    struct aic_co_dlist_hdr *last;
    /// Number of element in the list.
    uint32_t cnt;

#if NX_DLIST_DEBUG
    /// Maximum number of elements in the list.
    uint32_t maxcnt;
    /// Minimum number of elements in the list.
    uint32_t mincnt;
#endif // NX_DLIST_DEBUG
};


/*
 * FUNCTION DECLARATIONS
 ****************************************************************************************
 */
/**
 ****************************************************************************************
 * @brief Initialize the double linked list.
 * @param[in, out] list Pointer to the double linked list.
 ****************************************************************************************
 */
void aic_co_dlist_init(struct aic_co_dlist *list);

/**
 ****************************************************************************************
 * @brief Add an element at the end of the double linked list.
 *
 * @param[in,out] list     Pointer to the double linked list.
 * @param[in,out] list_hdr Pointer to the element to add at the end of the list.
 ****************************************************************************************
 */
void aic_co_dlist_push_back(struct aic_co_dlist *list,
                            struct aic_co_dlist_hdr *list_hdr);

/**
 ****************************************************************************************
 * @brief Add an element at the beginning of the double linked list.
 *
 * @param[in, out] list     Pointer to the double linked list.
 * @param[in, out] list_hdr Pointer to the element to add at the beginning of the list.
 ****************************************************************************************
 */
void aic_co_dlist_push_front(struct aic_co_dlist *list,
                             struct aic_co_dlist_hdr *list_hdr);

/**
 ****************************************************************************************
 * @brief Extract the first element of the double linked list.
 *
 * @param[in, out] list Pointer to the double linked list.
 *
 * @return The pointer to the element extracted, and NULL if the list is empty.
 ****************************************************************************************
 */
struct aic_co_dlist_hdr *aic_co_dlist_pop_front(struct aic_co_dlist *list);

/**
 ****************************************************************************************
 * @brief Search for a specific element in the list, and extract it if found.
 *
 * @param[in, out] list     Pointer to the double linked list.
 * @param[in]      list_hdr Pointer to the searched element.
 ****************************************************************************************
 */
void aic_co_dlist_extract(struct aic_co_dlist *list,
                          struct aic_co_dlist_hdr const *list_hdr);

/**
 ****************************************************************************************
 * @brief Test if the list is empty.
 *
 * @param[in] list Pointer to the double linked list.
 *
 * @return true if the list is empty, false else otherwise.
 ****************************************************************************************
 */
__STATIC_INLINE bool aic_co_dlist_is_empty(struct aic_co_dlist const *list)
{
    bool listempty;
    listempty = (list->first == NULL);
    return (listempty);
}

/**
 ****************************************************************************************
 * @brief Return the number of element of the list.
 *
 * @param[in, out] list Pointer to the double linked list.
 *
 * @return The number of elements in the list.
 ****************************************************************************************
 */
__STATIC_INLINE uint32_t aic_co_dlist_cnt(struct aic_co_dlist const *list)
{
    return (list->cnt);
}

/**
 ****************************************************************************************
 * @brief Pick the first element from the list without removing it.
 *
 * @param[in] list Pointer to the double linked list.
 *
 * @return First element address. Returns NULL pointer if the list is empty.
 ****************************************************************************************
 */
__STATIC_INLINE struct aic_co_dlist_hdr *aic_co_dlist_pick(struct aic_co_dlist const *list)
{
    return (list->first);
}


/**
 ****************************************************************************************
 * @brief Return following element of a list element.
 *
 * @param[in] list_hdr Pointer to the double linked list element.
 *
 * @return The pointer to the next element.
 ****************************************************************************************
 */
__STATIC_INLINE struct aic_co_dlist_hdr *aic_co_dlist_next(struct aic_co_dlist_hdr const *list_hdr)
{
    return (list_hdr->next);
}

/// @} end of group CODLIST


#endif // _AIC_CO_DLIST_H_
