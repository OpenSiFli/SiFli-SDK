/*
 * SPDX-FileCopyrightText: 2025 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 ****************************************************************************************
 *
 * @file aic_co_list.h
 *
 * Copyright (C) RivieraWaves 2011-2019
 *
 * @brief Common list structures definitions
 *
 ****************************************************************************************
 */

#ifndef _AIC_CO_LIST_H_
#define _AIC_CO_LIST_H_

/**
 ****************************************************************************************
 * @defgroup AIC_CO_LIST AIC_CO_LIST
 * @ingroup COMMON
 * @brief  List management.
 *
 * This module contains the list structures and handling functions.
 * @{
 ****************************************************************************************
 */

/*
 * INCLUDE FILES
 ****************************************************************************************
 */
#include "aic_porting_types.h"
// for NULL and size_t
#include <stddef.h>

// for __STATIC_INLINE
#include "compiler.h"


/*
 * STRUCTURE DECLARATIONS
 ****************************************************************************************
 */
/// structure of a list element header
struct aic_co_list_hdr
{
    /// Pointer to the next element in the list
    struct aic_co_list_hdr *next;
};

/// structure of a list
struct aic_co_list
{
    /// pointer to first element of the list
    struct aic_co_list_hdr *first;
    /// pointer to the last element
    struct aic_co_list_hdr *last;
};

///co Doubly-linked list node

#ifndef AIC_CO_LIST_NODE_T_DEFINED
#define AIC_CO_LIST_NODE_T_DEFINED
typedef struct list_node_t
{
    struct list_node_t *prev;
    struct list_node_t *next;
    void *data;
} list_node_t;
#endif

/*
 * FUNCTION DECLARATIONS
 ****************************************************************************************
 */
/**
 ****************************************************************************************
 * @brief Initialize a list to defaults values.
 * @param[in] list           Pointer to the list structure.
 ****************************************************************************************
 */
void aic_co_list_init(struct aic_co_list *list);

/**
 ****************************************************************************************
 * @brief Initialize a pool to default values, and initialize the relative free list.
 *
 * @param[in] list           Pointer to the list structure
 * @param[in] pool           Pointer to the pool to be initialized
 * @param[in] elmt_size      Size of one element of the pool
 * @param[in] elmt_cnt       Nb of elements available in the pool
 * @param[in] default_value  Pointer to the default value of each element (may be NULL)
 ****************************************************************************************
 */
void aic_co_list_pool_init(struct aic_co_list *list,
                           void *pool,
                           size_t elmt_size,
                           uint32_t elmt_cnt,
                           void *default_value);

/**
 ****************************************************************************************
 * @brief Add an element as last on the list.
 *
 * @param[in] list           Pointer to the list structure
 * @param[in] list_hdr       Pointer to the header to add at the end of the list
 ****************************************************************************************
 */
void aic_co_list_push_back(struct aic_co_list *list,
                           struct aic_co_list_hdr *list_hdr);

/**
 ****************************************************************************************
 * @brief Add an element as first on the list.
 *
 * @param[in] list           Pointer to the list structure
 * @param[in] list_hdr       Pointer to the header to add at the beginning of the list
 ****************************************************************************************
 */
void aic_co_list_push_front(struct aic_co_list *list,
                            struct aic_co_list_hdr *list_hdr);
/**
 ****************************************************************************************
 * @brief Extract the first element of the list.
 *
 * @param[in] list           Pointer to the list structure
 *
 * @return The pointer to the element extracted, and NULL if the list is empty.
 ****************************************************************************************
 */
struct aic_co_list_hdr *aic_co_list_pop_front(struct aic_co_list *list);

/**
 ****************************************************************************************
 * @brief Search for a given element in the list, and extract it if found.
 *
 * @param[in] list           Pointer to the list structure
 * @param[in] list_hdr       Pointer to the searched element
 *
 * @return AIC_CO_EMPTY if the list is empty, AIC_CO_FAIL if the element not found in the list,
 * AIC_CO_OK else.
 ****************************************************************************************
 */
void aic_co_list_extract(struct aic_co_list *list,
                         struct aic_co_list_hdr *list_hdr);

/**
 ****************************************************************************************
 * @brief Same as aic_co_list_extract, but reports whether the element was found.
 *
 * The walk is bounded so that a corrupted (looped) list reports an error instead of
 * spinning forever.
 *
 * @param[in] list           Pointer to the list structure
 * @param[in] list_hdr       Pointer to the searched element
 *
 * @return 0 if the element was found and extracted, -1 otherwise (empty list, element
 * not in the list or list looped).
 ****************************************************************************************
 */
int aic_co_list_extract_ret(struct aic_co_list *list,
                            struct aic_co_list_hdr *list_hdr);

/**
 ****************************************************************************************
 * @brief Searched a given element in the list.
 *
 * @param[in] list           Pointer to the list structure
 * @param[in] list_hdr       Pointer to the searched element
 *
 * @return true if the element is found in the list, false otherwise
 ****************************************************************************************
 */
bool aic_co_list_find(struct aic_co_list *list,
                      struct aic_co_list_hdr *list_hdr);

/**
 ****************************************************************************************
 * @brief Insert an element in a sorted list.
 *
 * This primitive use a comparison function from the parameter list to select where the
 * element must be inserted.
 *
 * @param[in]  list     Pointer to the list.
 * @param[in]  element  Pointer to the element to insert.
 * @param[in]  cmp      Comparison function (return true if first element has to be inserted
 *                      before the second one).
 *
 * @return              Pointer to the element found and removed (NULL otherwise).
 ****************************************************************************************
 */
void aic_co_list_insert(struct aic_co_list *const list,
                        struct aic_co_list_hdr *const element,
                        bool (*cmp)(struct aic_co_list_hdr const *elementA,
                                    struct aic_co_list_hdr const *elementB));

/**
 ****************************************************************************************
 * @brief Insert an element in a sorted list after the provided element.
 *
 * This primitive use a comparison function from the parameter list to select where the
 * element must be inserted.
 *
 * @param[in]  list           Pointer to the list.
 * @param[in]  prev_element   Pointer to the element to find in the list
 * @param[in]  element        Pointer to the element to insert.
 *
 * If prev_element is not found, the provided element is not inserted
 ****************************************************************************************
 */
void aic_co_list_insert_after(struct aic_co_list *const list,
                              struct aic_co_list_hdr *const prev_element,
                              struct aic_co_list_hdr *const element);

/**
 ****************************************************************************************
 * @brief Insert an element in a sorted list before the provided element.
 *
 * This primitive use a comparison function from the parameter list to select where the
 * element must be inserted.
 *
 * @param[in]  list           Pointer to the list.
 * @param[in]  next_element   Pointer to the element to find in the list
 * @param[in]  element        Pointer to the element to insert.
 *
 * If next_element is not found, the provided element is not inserted
 ****************************************************************************************
 */
void aic_co_list_insert_before(struct aic_co_list *const list,
                               struct aic_co_list_hdr *const next_element,
                               struct aic_co_list_hdr *const element);

/**
 ****************************************************************************************
 * @brief Concatenate two lists.
 * The resulting list is the list passed as the first parameter. The second list is
 * emptied.
 *
 * @param[in]  list1          First list (will get the result of the concatenation)
 * @param[in]  list2          Second list (will be emptied after the concatenation)
 ****************************************************************************************
 */
void aic_co_list_concat(struct aic_co_list *list1, struct aic_co_list *list2);

/**
 ****************************************************************************************
 * @brief Remove the element in the list after the provided element.
 *
 * This primitive removes an element in the list. It is assume that element is part of
 * the list.
 *
 * @param[in] list          Pointer to the list.
 * @param[in] prev_element  Pointer to the previous element.
 *                          NULL if @p element is the first element in the list
 * @param[in] element       Pointer to the element to remove.
 *
 ****************************************************************************************
 */
void aic_co_list_remove(struct aic_co_list *list,
                        struct aic_co_list_hdr *prev_element,
                        struct aic_co_list_hdr *element);

/**
 ****************************************************************************************
 * @brief Count number of elements present in the list
 *
 * @param list           Pointer to the list structure
 *
 * @return Number of elements present in the list
 ****************************************************************************************
 */
uint16_t aic_co_list_size(struct aic_co_list *list);

/**
 ****************************************************************************************
 * @brief Test if the list is empty.
 *
 * @param[in] list           Pointer to the list structure.
 *
 * @return true if the list is empty, false else otherwise.
 ****************************************************************************************
 */
__STATIC_INLINE bool aic_co_list_is_empty(const struct aic_co_list *const list)
{
    bool listempty;
    listempty = (list->first == NULL);
    return (listempty);
}

/**
 ****************************************************************************************
 * @brief Return the number of element of the list.
 *
 * @param[in] list           Pointer to the list structure.
 *
 * @return The number of elements in the list.
 ****************************************************************************************
 */
uint32_t aic_co_list_cnt(const struct aic_co_list *const list);

/**
 ****************************************************************************************
 * @brief Pick the first element from the list without removing it.
 *
 * @param[in] list           Pointer to the list structure.
 *
 * @return First element address. Returns NULL pointer if the list is empty.
 ****************************************************************************************
 */
__STATIC_INLINE struct aic_co_list_hdr *aic_co_list_pick(const struct aic_co_list *const list)
{
    return (list->first);
}

/**
 ****************************************************************************************
 * @brief Pick the last element from the list without removing it.
 *
 * @param[in] list           Pointer to the list structure.
 *
 * @return Last element address. Returns invalid value if the list is empty.
 ****************************************************************************************
 */
__STATIC_INLINE struct aic_co_list_hdr *aic_co_list_pick_last(const struct aic_co_list *const list)
{
    return (list->last);
}

/**
 ****************************************************************************************
 * @brief Return following element of a list element.
 *
 * @param[in] list_hdr     Pointer to the list element.
 *
 * @return The pointer to the next element.
 ****************************************************************************************
 */
__STATIC_INLINE struct aic_co_list_hdr *aic_co_list_next(const struct aic_co_list_hdr *const list_hdr)
{
    return (list_hdr->next);
}


/// @} end of group COLIST

/**
 ****************************************************************************************
 * @brief * Doubly-linked list initialize .
 *
 * @param Doubly-linked list Entry.
 *
 ****************************************************************************************
 */
void aic_co_dl_list_init(list_node_t *list);
/**
 ****************************************************************************************
 * @brief * Doubly-linked list insert node in Tail .
 *
 * @param  tail: Doubly-linked list.   entry: node which want to be inserted in tail of Doubly-linked list
 *
 ****************************************************************************************
 */
void aic_co_dl_list_insert_tail(list_node_t *list, list_node_t *node);
/**
 ****************************************************************************************
 * @brief * Doubly-linked list insert node in Head .
 *
 * @param  head: Doubly-linked list.   entry: node which want to be inserted in head of Doubly-linked list
 *
 ****************************************************************************************
 */
void aic_co_dl_list_insert_head(list_node_t *list, list_node_t *node);
/**
 ****************************************************************************************
 * @brief * remove current Node form a Doubly-linked list .
 *
 * @param   Node.
 *
 ****************************************************************************************
 */
void aic_co_dl_list_remove_node(list_node_t *node);
/**
 ****************************************************************************************
 * @brief * remove current Node form a Doubly-linked list ,and return next Node's ptr .
 *
 * @param
 *
 * @return  Node which is next after removed Node.
 ****************************************************************************************
 */
list_node_t *aic_co_dl_list_remove_node_and_get_next(list_node_t *node);
/**
 ****************************************************************************************
 * @brief * Get and remove Node form the Head of a Doubly-linked list .
 *
 * @param Doubly-linked list.
 *
 * @return Head of a Doubly-linked list
 ****************************************************************************************
 */
list_node_t *aic_co_dl_list_remove_list_head(list_node_t *list);
/**
 ****************************************************************************************
 * @brief * Doubly-linked list is Empty .
 *
 * @param Doubly-linked list.
 *
 * @return true: empty  false: not empty
 ****************************************************************************************
 */
bool aic_co_dl_list_is_empty(list_node_t *list);

#endif // _AIC_CO_LIST_H_
