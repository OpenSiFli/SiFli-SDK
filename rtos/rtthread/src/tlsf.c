/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Two-Level Segregated Fit memory allocator (TLSF) integration for RT-Thread.
 *
 * Core TLSF algorithm derived from Matthew Conte's TLSF 3.1 implementation
 * (http://tlsf.baisoku.org), released under the BSD 3-Clause / Public Domain
 * license.
 */

#include <rthw.h>
#include <rtthread.h>
#include <rttlsf.h>

#if defined(RT_USING_TLSF) || defined(RT_USING_TLSF_HEAP)

#ifdef _MSC_VER
#include <intrin.h>
#define TLSF_RET_ADDR ((rt_ubase_t)_ReturnAddress())
#else
#define TLSF_RET_ADDR ((rt_ubase_t)__builtin_return_address(0))
#endif

#if defined(__alpha__) || defined(__ia64__) || defined(__x86_64__) \
    || defined(_WIN64) || defined(__LP64__) || defined(__LLP64__) || defined(__aarch64__)
#define TLSF_64BIT
#endif

#ifndef RT_TLSF_SL_INDEX_COUNT_LOG2
#define RT_TLSF_SL_INDEX_COUNT_LOG2 5
#endif

#ifndef RT_TLSF_FL_INDEX_MAX
#ifdef TLSF_64BIT
#define RT_TLSF_FL_INDEX_MAX 32
#else
#define RT_TLSF_FL_INDEX_MAX 26
#endif
#endif

#ifdef TLSF_64BIT
#define TLSF_ALIGN_SIZE_LOG2 3
#else
#define TLSF_ALIGN_SIZE_LOG2 2
#endif

#define TLSF_ALIGN_SIZE         (1U << TLSF_ALIGN_SIZE_LOG2)
#define TLSF_SL_INDEX_COUNT     (1U << RT_TLSF_SL_INDEX_COUNT_LOG2)
#define TLSF_FL_INDEX_MAX       RT_TLSF_FL_INDEX_MAX
#define TLSF_FL_INDEX_SHIFT     (RT_TLSF_SL_INDEX_COUNT_LOG2 + TLSF_ALIGN_SIZE_LOG2)
#define TLSF_FL_INDEX_COUNT     (TLSF_FL_INDEX_MAX - TLSF_FL_INDEX_SHIFT + 1)
#define TLSF_SMALL_BLOCK_SIZE   (1U << TLSF_FL_INDEX_SHIFT)

#define TLSF_BLOCK_FREE_BIT         ((rt_size_t)1U << 0)
#define TLSF_BLOCK_PREV_FREE_BIT    ((rt_size_t)1U << 1)
#define TLSF_BLOCK_STATE_MASK       (TLSF_BLOCK_FREE_BIT | TLSF_BLOCK_PREV_FREE_BIT)

#define TLSF_POOL_MAGIC             0x54504F4CU /* 'TPOL' */
#define TLSF_BACKUP_MAGIC           0x54424B50U /* 'TBKP' */

typedef rt_base_t tlsfptr_t;

/* Compile-time layout assertions */
typedef char tlsf_static_assert_int_bits[(sizeof(int) * 8 == 32) ? 1 : -1];
typedef char tlsf_static_assert_sl_bits[(sizeof(rt_uint32_t) * 8 >= TLSF_SL_INDEX_COUNT) ? 1 : -1];
typedef char tlsf_static_assert_small_align[(TLSF_ALIGN_SIZE == TLSF_SMALL_BLOCK_SIZE / TLSF_SL_INDEX_COUNT) ? 1 : -1];
typedef char tlsf_static_assert_fl_range[(TLSF_FL_INDEX_COUNT > 0 && TLSF_FL_INDEX_COUNT <= 32) ? 1 : -1];

/**
 * @brief Physical and free-list header for a TLSF block.
 *
 * Note:
 * - prev_phys_block is stored inside the end of the previous physical block and
 *   is valid only when TLSF_BLOCK_PREV_FREE_BIT is set on the current block.
 * - next_free and prev_free reside inside the free payload and are valid only
 *   when TLSF_BLOCK_FREE_BIT is set.
 * - An allocated block exposes only the `size` field (4 bytes on 32-bit targets).
 */
typedef struct tlsf_block_header
{
    struct tlsf_block_header *prev_phys_block;
    rt_size_t                 size;
    struct tlsf_block_header *next_free;
    struct tlsf_block_header *prev_free;
} tlsf_block_header_t;

#define TLSF_BLOCK_HEADER_OVERHEAD  (sizeof(rt_size_t))
#define TLSF_BLOCK_START_OFFSET     (sizeof(tlsf_block_header_t *) + sizeof(rt_size_t))
#define TLSF_BLOCK_SIZE_MIN         (sizeof(tlsf_block_header_t) - sizeof(tlsf_block_header_t *))
#define TLSF_BLOCK_SIZE_MAX         ((rt_size_t)1U << TLSF_FL_INDEX_MAX)

/**
 * @brief TLSF two-level bitmap and segregated free-list control table.
 */
typedef struct tlsf_control
{
    tlsf_block_header_t  block_null;
    rt_uint32_t          fl_bitmap;
    rt_uint32_t          sl_bitmap[TLSF_FL_INDEX_COUNT];
    tlsf_block_header_t *blocks[TLSF_FL_INDEX_COUNT][TLSF_SL_INDEX_COUNT];
} tlsf_control_t;

/**
 * @brief Per-pool tracking descriptor stored at the aligned start of each pool.
 */
typedef struct tlsf_pool_node
{
    rt_uint32_t magic;
    rt_list_t   list;
    void       *raw_start;
    rt_size_t   raw_size;
    void       *pool_mem;
    rt_size_t   pool_bytes;
    rt_size_t   pool_capacity;
    rt_bool_t   is_primary;
} tlsf_pool_node_t;

#define TLSF_POOL_NODE_SIZE RT_ALIGN(sizeof(tlsf_pool_node_t), TLSF_ALIGN_SIZE)
#define TLSF_CONTROL_SIZE   RT_ALIGN(sizeof(tlsf_control_t), TLSF_ALIGN_SIZE)

#ifdef RT_USING_MEMTRACE
#define TLSF_TRACE_MAGIC 0x54545243U /* 'TTRC' */

typedef struct tlsf_trace_hdr
{
    rt_uint32_t magic;
    rt_size_t   req_size;
#ifdef RT_MEM_RECORD_THREAD_NAME
    rt_uint8_t  thread[4];
#endif
    rt_tick_t   tick;
    rt_ubase_t  ret_addr;
} tlsf_trace_hdr_t;

#define TLSF_TRACE_HDR_SIZE RT_ALIGN(sizeof(tlsf_trace_hdr_t), TLSF_ALIGN_SIZE)
#else
#define TLSF_TRACE_HDR_SIZE 0U
#endif /* RT_USING_MEMTRACE */

#define TLSF_BKP_POOL_PRIMARY  (1U << 0)
#define TLSF_BKP_POOL_RETAINED (1U << 1)

typedef struct tlsf_backup_hdr
{
    rt_uint32_t magic;
    rt_uint32_t pool_count;
    rt_uint32_t linked_to_sys_mem;
    char        name[RT_NAME_MAX];
    rt_size_t   pool_size;
    rt_size_t   total_usable_size;
    rt_size_t   used_size;
    rt_size_t   max_used_size;
    rt_size_t   actual_used_size;
    rt_size_t   max_actual_used_size;
} tlsf_backup_hdr_t;

typedef struct tlsf_backup_pool_hdr
{
    rt_ubase_t  raw_start;
    rt_size_t   raw_size;
    rt_size_t   pool_capacity;
    rt_uint32_t flags;
    rt_uint32_t block_count;
} tlsf_backup_pool_hdr_t;

typedef struct tlsf_pending_region
{
    rt_list_t                  list;
    const struct rt_tlsf_heap *heap;
    rt_ubase_t                 start;
    rt_ubase_t                 end;
} tlsf_pending_region_t;

static rt_list_t s_tlsf_heap_list = RT_LIST_OBJECT_INIT(s_tlsf_heap_list);
static rt_list_t s_tlsf_pending_list = RT_LIST_OBJECT_INIT(s_tlsf_pending_list);

#ifdef RT_USING_TLSF
static struct rt_tlsf_heap s_sys_tlsf_heap;
static void *s_sys_heap_end;

#ifdef RT_USING_HOOK
static void (*s_rt_malloc_hook)(void *ptr, rt_size_t size);
static void (*s_rt_free_hook)(void *ptr);

/**
 * @brief Set allocation hook invoked when memory is allocated from system heap.
 *
 * @param hook callback function
 */
__ROM_USED void rt_malloc_sethook(void (*hook)(void *ptr, rt_size_t size))
{
    s_rt_malloc_hook = hook;
}

/**
 * @brief Set free hook invoked when memory is released to system heap.
 *
 * @param hook callback function
 */
__ROM_USED void rt_free_sethook(void (*hook)(void *ptr))
{
    s_rt_free_hook = hook;
}
#endif /* RT_USING_HOOK */
#endif /* RT_USING_TLSF */

/* ========================================================================== */
/* Bit manipulation helpers                                                   */
/* ========================================================================== */

#if defined(__GNUC__) || defined(__clang__)

rt_inline int _tlsf_ffs(rt_uint32_t word)
{
    return __builtin_ffs((int)word) - 1;
}

rt_inline int _tlsf_fls(rt_uint32_t word)
{
    const int bit = word ? (32 - __builtin_clz(word)) : 0;
    return bit - 1;
}

#elif defined(_MSC_VER) && (defined(_M_IX86) || defined(_M_X64) || defined(_M_ARM) || defined(_M_ARM64))

rt_inline int _tlsf_ffs(rt_uint32_t word)
{
    unsigned long index;
    return _BitScanForward(&index, word) ? (int)index : -1;
}

rt_inline int _tlsf_fls(rt_uint32_t word)
{
    unsigned long index;
    return _BitScanReverse(&index, word) ? (int)index : -1;
}

#else

rt_inline int _tlsf_fls_generic(rt_uint32_t word)
{
    int bit = 32;

    if (!word)
    {
        return 0;
    }
    if (!(word & 0xffff0000U))
    {
        word <<= 16;
        bit -= 16;
    }
    if (!(word & 0xff000000U))
    {
        word <<= 8;
        bit -= 8;
    }
    if (!(word & 0xf0000000U))
    {
        word <<= 4;
        bit -= 4;
    }
    if (!(word & 0xc0000000U))
    {
        word <<= 2;
        bit -= 2;
    }
    if (!(word & 0x80000000U))
    {
        bit -= 1;
    }

    return bit;
}

rt_inline int _tlsf_ffs(rt_uint32_t word)
{
    const rt_uint32_t reverse = word & (~word + 1U);
    return _tlsf_fls_generic(reverse) - 1;
}

rt_inline int _tlsf_fls(rt_uint32_t word)
{
    return _tlsf_fls_generic(word) - 1;
}

#endif

rt_inline int _tlsf_fls_sizet(rt_size_t size)
{
#ifdef TLSF_64BIT
    rt_uint32_t high = (rt_uint32_t)(size >> 32);
    if (high)
    {
        return 32 + _tlsf_fls(high);
    }
#endif
    return _tlsf_fls((rt_uint32_t)(size & 0xffffffffUL));
}

/* ========================================================================== */
/* Block header operations                                                    */
/* ========================================================================== */

rt_inline rt_size_t _tlsf_block_size(const tlsf_block_header_t *block)
{
    return block->size & ~TLSF_BLOCK_STATE_MASK;
}

rt_inline void _tlsf_block_set_size(tlsf_block_header_t *block, rt_size_t size)
{
    const rt_size_t oldsize = block->size;
    block->size = size | (oldsize & TLSF_BLOCK_STATE_MASK);
}

rt_inline int _tlsf_block_is_last(const tlsf_block_header_t *block)
{
    return _tlsf_block_size(block) == 0U;
}

rt_inline int _tlsf_block_is_free(const tlsf_block_header_t *block)
{
    return (block->size & TLSF_BLOCK_FREE_BIT) != 0U;
}

rt_inline void _tlsf_block_set_free(tlsf_block_header_t *block)
{
    block->size |= TLSF_BLOCK_FREE_BIT;
}

rt_inline void _tlsf_block_set_used(tlsf_block_header_t *block)
{
    block->size &= ~TLSF_BLOCK_FREE_BIT;
}

rt_inline int _tlsf_block_is_prev_free(const tlsf_block_header_t *block)
{
    return (block->size & TLSF_BLOCK_PREV_FREE_BIT) != 0U;
}

rt_inline void _tlsf_block_set_prev_free(tlsf_block_header_t *block)
{
    block->size |= TLSF_BLOCK_PREV_FREE_BIT;
}

rt_inline void _tlsf_block_set_prev_used(tlsf_block_header_t *block)
{
    block->size &= ~TLSF_BLOCK_PREV_FREE_BIT;
}

rt_inline tlsf_block_header_t *_tlsf_block_from_ptr(const void *ptr)
{
    return (tlsf_block_header_t *)((const rt_uint8_t *)ptr - TLSF_BLOCK_START_OFFSET);
}

rt_inline void *_tlsf_block_to_ptr(const tlsf_block_header_t *block)
{
    return (void *)((const rt_uint8_t *)block + TLSF_BLOCK_START_OFFSET);
}

rt_inline tlsf_block_header_t *_tlsf_offset_to_block(const void *ptr, tlsfptr_t size)
{
    return (tlsf_block_header_t *)((rt_ubase_t)ptr + (rt_ubase_t)size);
}

rt_inline tlsf_block_header_t *_tlsf_block_prev(const tlsf_block_header_t *block)
{
    RT_ASSERT(_tlsf_block_is_prev_free(block));
    return block->prev_phys_block;
}

rt_inline tlsf_block_header_t *_tlsf_block_next(const tlsf_block_header_t *block)
{
    tlsf_block_header_t *next;

    RT_ASSERT(!_tlsf_block_is_last(block));
    next = _tlsf_offset_to_block(_tlsf_block_to_ptr(block),
                                 (tlsfptr_t)_tlsf_block_size(block) - (tlsfptr_t)TLSF_BLOCK_HEADER_OVERHEAD);
    return next;
}

rt_inline tlsf_block_header_t *_tlsf_block_link_next(tlsf_block_header_t *block)
{
    tlsf_block_header_t *next = _tlsf_block_next(block);
    next->prev_phys_block = block;
    return next;
}

rt_inline void _tlsf_block_mark_as_free(tlsf_block_header_t *block)
{
    tlsf_block_header_t *next = _tlsf_block_link_next(block);
    _tlsf_block_set_prev_free(next);
    _tlsf_block_set_free(block);
}

rt_inline void _tlsf_block_mark_as_used(tlsf_block_header_t *block)
{
    tlsf_block_header_t *next = _tlsf_block_next(block);
    _tlsf_block_set_prev_used(next);
    _tlsf_block_set_used(block);
}

rt_inline rt_size_t _tlsf_align_up(rt_size_t x, rt_size_t align)
{
    RT_ASSERT((align & (align - 1U)) == 0U);
    return (x + (align - 1U)) & ~(align - 1U);
}

rt_inline rt_size_t _tlsf_align_down(rt_size_t x, rt_size_t align)
{
    RT_ASSERT((align & (align - 1U)) == 0U);
    return x - (x & (align - 1U));
}

rt_inline rt_size_t _tlsf_adjust_request_size(rt_size_t size, rt_size_t align)
{
    rt_size_t adjust = 0U;

    if (size > 0U)
    {
        if (align == 0U || align >= TLSF_BLOCK_SIZE_MAX || size > TLSF_BLOCK_SIZE_MAX - align)
        {
            return 0U;
        }
        adjust = _tlsf_align_up(size, align);
        if (adjust < TLSF_BLOCK_SIZE_MIN)
        {
            adjust = TLSF_BLOCK_SIZE_MIN;
        }
        if (adjust >= TLSF_BLOCK_SIZE_MAX)
        {
            return 0U;
        }
    }

    return adjust;
}

/* ========================================================================== */
/* Two-level mapping & free-list management                                   */
/* ========================================================================== */

rt_inline void _tlsf_mapping_insert(rt_size_t size, int *fli, int *sli)
{
    int fl;
    int sl;

    if (size < TLSF_SMALL_BLOCK_SIZE)
    {
        fl = 0;
        sl = (int)size / (int)(TLSF_SMALL_BLOCK_SIZE / TLSF_SL_INDEX_COUNT);
    }
    else
    {
        fl = _tlsf_fls_sizet(size);
        sl = (int)((size >> (fl - RT_TLSF_SL_INDEX_COUNT_LOG2)) ^ ((rt_size_t)1U << RT_TLSF_SL_INDEX_COUNT_LOG2));
        fl -= (TLSF_FL_INDEX_SHIFT - 1);
    }

    *fli = fl;
    *sli = sl;
}

rt_inline rt_bool_t _tlsf_mapping_search(rt_size_t size, int *fli, int *sli)
{
    if (size >= TLSF_SMALL_BLOCK_SIZE)
    {
        const rt_size_t round = ((rt_size_t)1U << (_tlsf_fls_sizet(size) - RT_TLSF_SL_INDEX_COUNT_LOG2)) - 1U;
        if (size > TLSF_BLOCK_SIZE_MAX - round)
        {
            return RT_FALSE;
        }
        size += round;
        if (size >= TLSF_BLOCK_SIZE_MAX)
        {
            return RT_FALSE;
        }
    }

    _tlsf_mapping_insert(size, fli, sli);
    return (*fli < (int)TLSF_FL_INDEX_COUNT) ? RT_TRUE : RT_FALSE;
}

static tlsf_block_header_t *_tlsf_search_suitable_block(tlsf_control_t *ctrl, int *fli, int *sli)
{
    int fl = *fli;
    int sl = *sli;
    rt_uint32_t sl_map;
    rt_uint32_t fl_map;

    sl_map = ctrl->sl_bitmap[fl] & (~0U << sl);
    if (!sl_map)
    {
        if ((fl + 1) >= (int)TLSF_FL_INDEX_COUNT)
        {
            return RT_NULL;
        }
        fl_map = ctrl->fl_bitmap & (~0U << (fl + 1));
        if (!fl_map)
        {
            return RT_NULL;
        }

        fl = _tlsf_ffs(fl_map);
        *fli = fl;
        sl_map = ctrl->sl_bitmap[fl];
    }

    RT_ASSERT(sl_map != 0U);
    sl = _tlsf_ffs(sl_map);
    *sli = sl;

    return ctrl->blocks[fl][sl];
}

static void _tlsf_remove_free_block(tlsf_control_t *ctrl, tlsf_block_header_t *block, int fl, int sl)
{
    tlsf_block_header_t *prev = block->prev_free;
    tlsf_block_header_t *next = block->next_free;

    RT_ASSERT(prev != RT_NULL);
    RT_ASSERT(next != RT_NULL);
    next->prev_free = prev;
    prev->next_free = next;

    if (ctrl->blocks[fl][sl] == block)
    {
        ctrl->blocks[fl][sl] = next;
        if (next == &ctrl->block_null)
        {
            ctrl->sl_bitmap[fl] &= ~(1U << sl);
            if (!ctrl->sl_bitmap[fl])
            {
                ctrl->fl_bitmap &= ~(1U << fl);
            }
        }
    }
}

static void _tlsf_insert_free_block(tlsf_control_t *ctrl, tlsf_block_header_t *block, int fl, int sl)
{
    tlsf_block_header_t *current = ctrl->blocks[fl][sl];

    RT_ASSERT(current != RT_NULL);
    RT_ASSERT(block != RT_NULL);

    block->next_free = current;
    block->prev_free = &ctrl->block_null;
    current->prev_free = block;

    ctrl->blocks[fl][sl] = block;
    ctrl->fl_bitmap |= (1U << fl);
    ctrl->sl_bitmap[fl] |= (1U << sl);
}

static void _tlsf_block_remove(tlsf_control_t *ctrl, tlsf_block_header_t *block)
{
    int fl;
    int sl;

    _tlsf_mapping_insert(_tlsf_block_size(block), &fl, &sl);
    _tlsf_remove_free_block(ctrl, block, fl, sl);
}

static void _tlsf_block_insert(tlsf_control_t *ctrl, tlsf_block_header_t *block)
{
    int fl;
    int sl;

    _tlsf_mapping_insert(_tlsf_block_size(block), &fl, &sl);
    _tlsf_insert_free_block(ctrl, block, fl, sl);
}

rt_inline int _tlsf_block_can_split(tlsf_block_header_t *block, rt_size_t size)
{
    return _tlsf_block_size(block) >= sizeof(tlsf_block_header_t) + size;
}

static tlsf_block_header_t *_tlsf_block_split(tlsf_block_header_t *block, rt_size_t size)
{
    tlsf_block_header_t *remaining;
    const rt_size_t remain_size = _tlsf_block_size(block) - (size + TLSF_BLOCK_HEADER_OVERHEAD);

    remaining = _tlsf_offset_to_block(_tlsf_block_to_ptr(block),
                                      (tlsfptr_t)size - (tlsfptr_t)TLSF_BLOCK_HEADER_OVERHEAD);

    RT_ASSERT(remain_size >= TLSF_BLOCK_SIZE_MIN);
    remaining->size = 0U;
    _tlsf_block_set_size(remaining, remain_size);
    _tlsf_block_set_size(block, size);
    _tlsf_block_mark_as_free(remaining);

    return remaining;
}

static tlsf_block_header_t *_tlsf_block_absorb(tlsf_block_header_t *prev, tlsf_block_header_t *block)
{
    RT_ASSERT(!_tlsf_block_is_last(prev));
    prev->size += _tlsf_block_size(block) + TLSF_BLOCK_HEADER_OVERHEAD;
    _tlsf_block_link_next(prev);
    return prev;
}

static tlsf_block_header_t *_tlsf_block_merge_prev(tlsf_control_t *ctrl, tlsf_block_header_t *block)
{
    if (_tlsf_block_is_prev_free(block))
    {
        tlsf_block_header_t *prev = _tlsf_block_prev(block);
        RT_ASSERT(prev != RT_NULL);
        RT_ASSERT(_tlsf_block_is_free(prev));
        _tlsf_block_remove(ctrl, prev);
        block = _tlsf_block_absorb(prev, block);
    }

    return block;
}

static tlsf_block_header_t *_tlsf_block_merge_next(tlsf_control_t *ctrl, tlsf_block_header_t *block)
{
    tlsf_block_header_t *next = _tlsf_block_next(block);

    RT_ASSERT(next != RT_NULL);
    if (_tlsf_block_is_free(next))
    {
        RT_ASSERT(!_tlsf_block_is_last(block));
        _tlsf_block_remove(ctrl, next);
        block = _tlsf_block_absorb(block, next);
    }

    return block;
}

static void _tlsf_block_trim_free(tlsf_control_t *ctrl, tlsf_block_header_t *block, rt_size_t size)
{
    RT_ASSERT(_tlsf_block_is_free(block));
    if (_tlsf_block_can_split(block, size))
    {
        tlsf_block_header_t *remaining_block = _tlsf_block_split(block, size);
        _tlsf_block_link_next(block);
        _tlsf_block_set_prev_free(remaining_block);
        _tlsf_block_insert(ctrl, remaining_block);
    }
}

static void _tlsf_block_trim_used(tlsf_control_t *ctrl, tlsf_block_header_t *block, rt_size_t size)
{
    RT_ASSERT(!_tlsf_block_is_free(block));
    if (_tlsf_block_can_split(block, size))
    {
        tlsf_block_header_t *remaining_block = _tlsf_block_split(block, size);
        _tlsf_block_set_prev_used(remaining_block);
        remaining_block = _tlsf_block_merge_next(ctrl, remaining_block);
        _tlsf_block_insert(ctrl, remaining_block);
    }
}

static tlsf_block_header_t *_tlsf_block_trim_free_leading(tlsf_control_t *ctrl,
        tlsf_block_header_t *block,
        rt_size_t gap)
{
    tlsf_block_header_t *remaining_block = block;

    if (gap >= sizeof(tlsf_block_header_t))
    {
        remaining_block = _tlsf_block_split(block, gap - TLSF_BLOCK_HEADER_OVERHEAD);
        _tlsf_block_set_prev_free(remaining_block);
        _tlsf_block_link_next(block);
        _tlsf_block_insert(ctrl, block);
    }

    return remaining_block;
}

static tlsf_block_header_t *_tlsf_block_locate_free(tlsf_control_t *ctrl, rt_size_t size)
{
    int fl = 0;
    int sl = 0;
    tlsf_block_header_t *block = RT_NULL;

    if (size > 0U && _tlsf_mapping_search(size, &fl, &sl))
    {
        block = _tlsf_search_suitable_block(ctrl, &fl, &sl);
        if (block != RT_NULL)
        {
            RT_ASSERT(_tlsf_block_size(block) >= size);
            _tlsf_remove_free_block(ctrl, block, fl, sl);
        }
    }

    return block;
}

static void *_tlsf_block_prepare_used(tlsf_control_t *ctrl, tlsf_block_header_t *block, rt_size_t size)
{
    void *p = RT_NULL;

    if (block != RT_NULL)
    {
        RT_ASSERT(size > 0U);
        _tlsf_block_trim_free(ctrl, block, size);
        _tlsf_block_mark_as_used(block);
        p = _tlsf_block_to_ptr(block);
    }

    return p;
}

static void _tlsf_control_construct(tlsf_control_t *ctrl)
{
    int i;
    int j;

    ctrl->block_null.next_free = &ctrl->block_null;
    ctrl->block_null.prev_free = &ctrl->block_null;
    ctrl->fl_bitmap = 0U;

    for (i = 0; i < (int)TLSF_FL_INDEX_COUNT; ++i)
    {
        ctrl->sl_bitmap[i] = 0U;
        for (j = 0; j < (int)TLSF_SL_INDEX_COUNT; ++j)
        {
            ctrl->blocks[i][j] = &ctrl->block_null;
        }
    }
}

static rt_size_t _tlsf_raw_add_pool(tlsf_control_t *ctrl, void *mem, rt_size_t bytes)
{
    tlsf_block_header_t *block;
    tlsf_block_header_t *next;
    const rt_size_t pool_overhead = 2U * TLSF_BLOCK_HEADER_OVERHEAD;
    rt_size_t pool_bytes;

    if (((rt_ubase_t)mem % TLSF_ALIGN_SIZE) != 0U)
    {
        return 0U;
    }

    if (bytes < pool_overhead + TLSF_BLOCK_SIZE_MIN)
    {
        return 0U;
    }

    pool_bytes = _tlsf_align_down(bytes - pool_overhead, TLSF_ALIGN_SIZE);
    if (pool_bytes < TLSF_BLOCK_SIZE_MIN || pool_bytes >= TLSF_BLOCK_SIZE_MAX)
    {
        return 0U;
    }

    /*
     * Create the main free block. Offset back by TLSF_BLOCK_HEADER_OVERHEAD so
     * that block->prev_phys_block falls before `mem` (never accessed because
     * prev_used is set) and block->size starts right at `mem`.
     */
    block = _tlsf_offset_to_block(mem, -(tlsfptr_t)TLSF_BLOCK_HEADER_OVERHEAD);
    block->size = 0U;
    _tlsf_block_set_size(block, pool_bytes);
    _tlsf_block_set_free(block);
    _tlsf_block_set_prev_used(block);
    _tlsf_block_insert(ctrl, block);

    /* Split a zero-sized busy sentinel block at the end of the pool */
    next = _tlsf_block_link_next(block);
    next->size = 0U;
    _tlsf_block_set_size(next, 0U);
    _tlsf_block_set_used(next);
    _tlsf_block_set_prev_free(next);

    return pool_bytes + TLSF_BLOCK_HEADER_OVERHEAD;
}

static void *_tlsf_raw_malloc(tlsf_control_t *ctrl, rt_size_t size)
{
    const rt_size_t adjust = _tlsf_adjust_request_size(size, TLSF_ALIGN_SIZE);
    tlsf_block_header_t *block = _tlsf_block_locate_free(ctrl, adjust);
    return _tlsf_block_prepare_used(ctrl, block, adjust);
}

static void *_tlsf_raw_memalign_offset(tlsf_control_t *ctrl,
                                       rt_size_t align,
                                       rt_size_t size,
                                       rt_size_t payload_offset)
{
    const rt_size_t adjust = _tlsf_adjust_request_size(size, TLSF_ALIGN_SIZE);
    const rt_size_t gap_minimum = sizeof(tlsf_block_header_t);
    rt_size_t size_with_gap;
    rt_size_t aligned_size;
    tlsf_block_header_t *block;

    if (adjust == 0U || align == 0U || (align & (align - 1U)) != 0U)
    {
        return RT_NULL;
    }

    if (align <= TLSF_ALIGN_SIZE)
    {
        return _tlsf_raw_malloc(ctrl, size);
    }

    if (align >= TLSF_BLOCK_SIZE_MAX ||
        gap_minimum >= TLSF_BLOCK_SIZE_MAX - align ||
        adjust > TLSF_BLOCK_SIZE_MAX - align - gap_minimum)
    {
        return RT_NULL;
    }

    size_with_gap = _tlsf_adjust_request_size(adjust + align + gap_minimum, TLSF_ALIGN_SIZE);
    aligned_size = (size_with_gap > 0U) ? size_with_gap : 0U;
    if (aligned_size == 0U)
    {
        return RT_NULL;
    }

    block = _tlsf_block_locate_free(ctrl, aligned_size);
    if (block != RT_NULL)
    {
        const rt_ubase_t ptr = (rt_ubase_t)_tlsf_block_to_ptr(block);
        const rt_ubase_t user_cand = ptr + payload_offset;
        rt_ubase_t gap = 0U;

        if ((user_cand & (align - 1U)) != 0U)
        {
            const rt_ubase_t aligned_user = _tlsf_align_up(user_cand + gap_minimum, align);
            const rt_ubase_t aligned_raw = aligned_user - payload_offset;
            gap = aligned_raw - ptr;
        }

        if (gap > 0U)
        {
            RT_ASSERT(gap >= gap_minimum);
            block = _tlsf_block_trim_free_leading(ctrl, block, gap);
        }
    }

    return _tlsf_block_prepare_used(ctrl, block, adjust);
}

static void _tlsf_raw_free(tlsf_control_t *ctrl, void *ptr)
{
    if (ptr != RT_NULL)
    {
        tlsf_block_header_t *block = _tlsf_block_from_ptr(ptr);
        RT_ASSERT(!_tlsf_block_is_free(block));
        _tlsf_block_mark_as_free(block);
        block = _tlsf_block_merge_prev(ctrl, block);
        block = _tlsf_block_merge_next(ctrl, block);
        _tlsf_block_insert(ctrl, block);
    }
}

static void *_tlsf_raw_realloc(tlsf_control_t *ctrl,
                               void *ptr,
                               rt_size_t size,
                               rt_size_t align,
                               rt_size_t payload_offset)
{
    void *p = RT_NULL;

    if (ptr != RT_NULL && size == 0U)
    {
        _tlsf_raw_free(ctrl, ptr);
    }
    else if (ptr == RT_NULL)
    {
        if (align > TLSF_ALIGN_SIZE)
        {
            p = _tlsf_raw_memalign_offset(ctrl, align, size, payload_offset);
        }
        else
        {
            p = _tlsf_raw_malloc(ctrl, size);
        }
    }
    else
    {
        tlsf_block_header_t *block = _tlsf_block_from_ptr(ptr);
        tlsf_block_header_t *next = _tlsf_block_next(block);
        const rt_size_t cursize = _tlsf_block_size(block);
        const rt_size_t combined = cursize + _tlsf_block_size(next) + TLSF_BLOCK_HEADER_OVERHEAD;
        const rt_size_t adjust = _tlsf_adjust_request_size(size, TLSF_ALIGN_SIZE);

        RT_ASSERT(!_tlsf_block_is_free(block));
        if (adjust == 0U)
        {
            return RT_NULL;
        }

        if (adjust > cursize && (!_tlsf_block_is_free(next) || adjust > combined))
        {
            if (align > TLSF_ALIGN_SIZE)
            {
                p = _tlsf_raw_memalign_offset(ctrl, align, size, payload_offset);
            }
            else
            {
                p = _tlsf_raw_malloc(ctrl, size);
            }
            if (p != RT_NULL)
            {
                const rt_size_t minsize = (cursize < size) ? cursize : size;
                rt_memcpy(p, ptr, minsize);
                _tlsf_raw_free(ctrl, ptr);
            }
        }
        else
        {
            if (adjust > cursize)
            {
                _tlsf_block_merge_next(ctrl, block);
                _tlsf_block_mark_as_used(block);
            }

            _tlsf_block_trim_used(ctrl, block, adjust);
            p = ptr;
        }
    }

    return p;
}

static rt_err_t _tlsf_check_pool(void *pool_mem, rt_size_t pool_bytes, rt_size_t *free_count_out)
{
    const rt_ubase_t pool_start = (rt_ubase_t)pool_mem;
    rt_ubase_t pool_end;
    rt_ubase_t payload_limit;
    tlsf_block_header_t *block;
    const tlsf_block_header_t *prev_block = RT_NULL;
    int prev_free = 0;
    rt_size_t free_count = 0U;
    rt_size_t steps = 0U;
    rt_size_t max_steps;

    if (pool_mem == RT_NULL ||
        pool_bytes < (2U * TLSF_BLOCK_HEADER_OVERHEAD + TLSF_BLOCK_SIZE_MIN) ||
        pool_start > ((rt_ubase_t) -1) - pool_bytes)
    {
        return -RT_ERROR;
    }

    pool_end = pool_start + pool_bytes;
    payload_limit = pool_end - TLSF_BLOCK_HEADER_OVERHEAD;
    max_steps = pool_bytes / (TLSF_BLOCK_HEADER_OVERHEAD + TLSF_BLOCK_SIZE_MIN) + 1U;
    block = _tlsf_offset_to_block(pool_mem, -(tlsfptr_t)TLSF_BLOCK_HEADER_OVERHEAD);

    if (_tlsf_block_is_prev_free(block))
    {
        return -RT_ERROR;
    }

    while (!_tlsf_block_is_last(block))
    {
        const rt_size_t bsize = _tlsf_block_size(block);
        const int is_free = _tlsf_block_is_free(block);
        const rt_ubase_t payload_addr = (rt_ubase_t)_tlsf_block_to_ptr(block);

        if (++steps > max_steps)
        {
            return -RT_ERROR;
        }
        if (bsize < TLSF_BLOCK_SIZE_MIN ||
            bsize >= TLSF_BLOCK_SIZE_MAX ||
            (bsize & (TLSF_ALIGN_SIZE - 1U)) != 0U)
        {
            return -RT_ERROR;
        }
        if (payload_addr < (pool_start + TLSF_BLOCK_HEADER_OVERHEAD) ||
            payload_addr > payload_limit ||
            bsize > (payload_limit - payload_addr))
        {
            return -RT_ERROR;
        }
        if ((_tlsf_block_is_prev_free(block) != 0) != (prev_free != 0))
        {
            return -RT_ERROR;
        }
        if (is_free && prev_free)
        {
            /* Two consecutive free blocks must never exist */
            return -RT_ERROR;
        }
        if (_tlsf_block_is_prev_free(block))
        {
            if (block->prev_phys_block != prev_block)
            {
                return -RT_ERROR;
            }
        }

#ifdef RT_USING_MEMTRACE
        if (!is_free)
        {
            const tlsf_trace_hdr_t *thdr = (const tlsf_trace_hdr_t *)payload_addr;
            if (bsize < TLSF_TRACE_HDR_SIZE ||
                thdr->magic != TLSF_TRACE_MAGIC ||
                thdr->req_size > (bsize - TLSF_TRACE_HDR_SIZE))
            {
                return -RT_ERROR;
            }
        }
#endif

        if (is_free)
        {
            ++free_count;
        }
        prev_block = block;
        prev_free = is_free;
        block = _tlsf_block_next(block);
    }

    if (_tlsf_block_is_free(block))
    {
        return -RT_ERROR;
    }
    if ((_tlsf_block_is_prev_free(block) != 0) != (prev_free != 0))
    {
        return -RT_ERROR;
    }
    if (_tlsf_block_is_prev_free(block) && block->prev_phys_block != prev_block)
    {
        return -RT_ERROR;
    }

    if (free_count_out != RT_NULL)
    {
        *free_count_out = free_count;
    }

    return RT_EOK;
}

static rt_bool_t _tlsf_find_pool_for_free_block(const struct rt_tlsf_heap  *heap,
        const tlsf_block_header_t  *block,
        rt_ubase_t                 *payload_limit_out)
{
    rt_list_t *node;
    rt_ubase_t baddr;
    rt_ubase_t payload_addr;

    if (block == RT_NULL)
    {
        return RT_FALSE;
    }

    baddr = (rt_ubase_t)block;
    if (baddr > ((rt_ubase_t) -1) - TLSF_BLOCK_START_OFFSET)
    {
        return RT_FALSE;
    }
    payload_addr = baddr + TLSF_BLOCK_START_OFFSET;
    if ((payload_addr & (TLSF_ALIGN_SIZE - 1U)) != 0U)
    {
        return RT_FALSE;
    }

    for (node = heap->pool_list.next; node != &heap->pool_list; node = node->next)
    {
        const tlsf_pool_node_t *pool = rt_list_entry(node, tlsf_pool_node_t, list);
        const rt_ubase_t pool_start = (rt_ubase_t)pool->pool_mem;
        const rt_ubase_t pool_end = pool_start + pool->pool_bytes;
        const rt_ubase_t payload_limit = pool_end - TLSF_BLOCK_HEADER_OVERHEAD;

        if (payload_addr >= (pool_start + TLSF_BLOCK_HEADER_OVERHEAD) &&
            payload_addr <= payload_limit)
        {
            *payload_limit_out = payload_limit;
            return RT_TRUE;
        }
    }

    return RT_FALSE;
}

static rt_err_t _tlsf_check_control(const struct rt_tlsf_heap *heap, rt_size_t expected_free_blocks)
{
    const tlsf_control_t *ctrl = (const tlsf_control_t *)heap->tlsf_ctrl;
    rt_size_t seen_free_blocks = 0U;
    int i;
    int j;

    if (ctrl == RT_NULL)
    {
        return -RT_ERROR;
    }

    for (i = 0; i < (int)TLSF_FL_INDEX_COUNT; ++i)
    {
        const rt_bool_t has_fl = (ctrl->fl_bitmap & (1U << i)) != 0U;

        for (j = 0; j < (int)TLSF_SL_INDEX_COUNT; ++j)
        {
            const rt_bool_t has_sl = (ctrl->sl_bitmap[i] & (1U << j)) != 0U;
            tlsf_block_header_t *block = ctrl->blocks[i][j];

            if (!has_fl && has_sl)
            {
                return -RT_ERROR;
            }

            if (!has_sl)
            {
                if (block != &ctrl->block_null)
                {
                    return -RT_ERROR;
                }
            }
            else
            {
                const tlsf_block_header_t *prev_free = &ctrl->block_null;

                if (block == &ctrl->block_null)
                {
                    return -RT_ERROR;
                }

                while (block != &ctrl->block_null)
                {
                    rt_ubase_t payload_limit = 0U;
                    rt_ubase_t payload_addr;
                    rt_size_t bsize;
                    tlsf_block_header_t *next;
                    int fl;
                    int sl;

                    if (++seen_free_blocks > expected_free_blocks)
                    {
                        return -RT_ERROR;
                    }
                    if (!_tlsf_find_pool_for_free_block(heap, block, &payload_limit))
                    {
                        return -RT_ERROR;
                    }
                    if (block->prev_free != prev_free)
                    {
                        return -RT_ERROR;
                    }
                    if (!_tlsf_block_is_free(block) || _tlsf_block_is_prev_free(block))
                    {
                        return -RT_ERROR;
                    }

                    bsize = _tlsf_block_size(block);
                    payload_addr = (rt_ubase_t)_tlsf_block_to_ptr(block);
                    if (bsize < TLSF_BLOCK_SIZE_MIN ||
                        bsize >= TLSF_BLOCK_SIZE_MAX ||
                        (bsize & (TLSF_ALIGN_SIZE - 1U)) != 0U ||
                        bsize > (payload_limit - payload_addr))
                    {
                        return -RT_ERROR;
                    }

                    next = _tlsf_block_next(block);
                    if (!_tlsf_block_is_prev_free(next) ||
                        _tlsf_block_is_free(next) ||
                        next->prev_phys_block != block)
                    {
                        return -RT_ERROR;
                    }

                    _tlsf_mapping_insert(bsize, &fl, &sl);
                    if (fl != i || sl != j)
                    {
                        return -RT_ERROR;
                    }

                    prev_free = block;
                    block = block->next_free;
                }
            }
        }

        if (has_fl && ctrl->sl_bitmap[i] == 0U)
        {
            return -RT_ERROR;
        }
    }

    if (seen_free_blocks != expected_free_blocks)
    {
        return -RT_ERROR;
    }

    return RT_EOK;
}

/* ========================================================================== */
/* RT-Thread TLSF multi-instance heap helpers                                 */
/* ========================================================================== */

#ifdef RT_USING_MEMTRACE
#ifdef RT_MEM_RECORD_THREAD_NAME
rt_inline void _rt_tlsf_set_thread_name(tlsf_trace_hdr_t *thdr)
{
    rt_thread_t self = rt_thread_self();
    const char *name = (self != RT_NULL) ? self->name : "INIT";
    rt_size_t idx;

    for (idx = 0U; idx < sizeof(thdr->thread); ++idx)
    {
        if (name[idx] == '\0')
        {
            break;
        }
        thdr->thread[idx] = (rt_uint8_t)name[idx];
    }
    for (; idx < sizeof(thdr->thread); ++idx)
    {
        thdr->thread[idx] = ' ';
    }
}
#endif /* RT_MEM_RECORD_THREAD_NAME */

rt_inline void _rt_tlsf_trace_fill(void *raw_ptr, rt_size_t req_size, rt_ubase_t ret_addr)
{
    tlsf_trace_hdr_t *thdr = (tlsf_trace_hdr_t *)raw_ptr;

    thdr->magic = TLSF_TRACE_MAGIC;
    thdr->req_size = req_size;
#ifdef RT_MEM_RECORD_THREAD_NAME
    _rt_tlsf_set_thread_name(thdr);
#endif
    thdr->tick = rt_tick_get();
    thdr->ret_addr = ret_addr;
}
#endif /* RT_USING_MEMTRACE */

rt_inline void *_rt_tlsf_raw_to_user(void *raw_ptr)
{
    return (void *)((rt_uint8_t *)raw_ptr + TLSF_TRACE_HDR_SIZE);
}

rt_inline void *_rt_tlsf_user_to_raw(const void *user_ptr)
{
    return (void *)((const rt_uint8_t *)user_ptr - TLSF_TRACE_HDR_SIZE);
}

static rt_bool_t _rt_tlsf_ptr_in_heap_locked(const struct rt_tlsf_heap *heap, const void *ptr)
{
    rt_list_t *node;
    const rt_ubase_t addr = (rt_ubase_t)ptr;

    if (heap == RT_NULL || heap->magic != RT_TLSF_HEAP_MAGIC || ptr == RT_NULL)
    {
        return RT_FALSE;
    }

    for (node = heap->pool_list.next; node != &heap->pool_list; node = node->next)
    {
        const tlsf_pool_node_t *pool = rt_list_entry(node, tlsf_pool_node_t, list);
        const rt_ubase_t start = (rt_ubase_t)pool->pool_mem +
                                 TLSF_BLOCK_HEADER_OVERHEAD +
                                 TLSF_TRACE_HDR_SIZE;
        const rt_ubase_t end = (rt_ubase_t)pool->pool_mem + pool->pool_capacity;

        if (addr >= start && addr < end)
        {
            return RT_TRUE;
        }
    }

    return RT_FALSE;
}

static rt_bool_t _rt_tlsf_validate_used_block_locked(const struct rt_tlsf_heap *heap,
        const void                *user_ptr)
{
    rt_list_t *node;
    const rt_ubase_t uaddr = (rt_ubase_t)user_ptr;

    if (heap == RT_NULL || user_ptr == RT_NULL || (uaddr & (TLSF_ALIGN_SIZE - 1U)) != 0U)
    {
        return RT_FALSE;
    }

    for (node = heap->pool_list.next; node != &heap->pool_list; node = node->next)
    {
        const tlsf_pool_node_t *pool = rt_list_entry(node, tlsf_pool_node_t, list);
        const rt_ubase_t raw_start = (rt_ubase_t)pool->pool_mem + TLSF_BLOCK_HEADER_OVERHEAD;
        const rt_ubase_t raw_end = (rt_ubase_t)pool->pool_mem + pool->pool_capacity;
        const rt_ubase_t user_start = raw_start + TLSF_TRACE_HDR_SIZE;

        if (uaddr >= user_start && uaddr < raw_end)
        {
            const rt_ubase_t raw_addr = uaddr - TLSF_TRACE_HDR_SIZE;
            const rt_size_t rem = (rt_size_t)(raw_end - raw_addr);
            const tlsf_block_header_t *block;
            const tlsf_block_header_t *next;
            rt_size_t bsize;

            if (rem < TLSF_BLOCK_SIZE_MIN)
            {
                return RT_FALSE;
            }

            block = _tlsf_block_from_ptr((const void *)raw_addr);
            if (_tlsf_block_is_free(block))
            {
                return RT_FALSE;
            }

            bsize = _tlsf_block_size(block);
            if (bsize < TLSF_BLOCK_SIZE_MIN ||
                (bsize & (TLSF_ALIGN_SIZE - 1U)) != 0U ||
                bsize > rem)
            {
                return RT_FALSE;
            }
            if (bsize != rem && (rem - bsize) < (TLSF_BLOCK_HEADER_OVERHEAD + TLSF_BLOCK_SIZE_MIN))
            {
                return RT_FALSE;
            }

            next = _tlsf_block_next(block);
            if (_tlsf_block_is_prev_free(next) ||
                ((bsize == rem) != (_tlsf_block_is_last(next) != 0)))
            {
                return RT_FALSE;
            }

#ifdef RT_USING_MEMTRACE
            {
                const tlsf_trace_hdr_t *thdr = (const tlsf_trace_hdr_t *)raw_addr;
                if (bsize < TLSF_TRACE_HDR_SIZE ||
                    thdr->magic != TLSF_TRACE_MAGIC ||
                    thdr->req_size > (bsize - TLSF_TRACE_HDR_SIZE))
                {
                    return RT_FALSE;
                }
            }
#endif
            return RT_TRUE;
        }
    }

    return RT_FALSE;
}

static struct rt_tlsf_heap *_rt_tlsf_find_and_pin_heap_by_ptr(const void *ptr)
{
    rt_base_t level;
    rt_list_t *node;
    struct rt_tlsf_heap *found = RT_NULL;

    if (ptr == RT_NULL)
    {
        return RT_NULL;
    }

    level = rt_hw_interrupt_disable();
#ifdef RT_USING_TLSF
    if (s_sys_tlsf_heap.magic == RT_TLSF_HEAP_MAGIC &&
        _rt_tlsf_ptr_in_heap_locked(&s_sys_tlsf_heap, ptr))
    {
        ++s_sys_tlsf_heap.in_flight;
        rt_hw_interrupt_enable(level);
        return &s_sys_tlsf_heap;
    }
#endif

    for (node = s_tlsf_heap_list.next; node != &s_tlsf_heap_list; node = node->next)
    {
        struct rt_tlsf_heap *heap = rt_list_entry(node, struct rt_tlsf_heap, list);
        if (_rt_tlsf_ptr_in_heap_locked(heap, ptr))
        {
            ++heap->in_flight;
            found = heap;
            break;
        }
    }
    rt_hw_interrupt_enable(level);

    return found;
}

static void _rt_tlsf_unpin_heap(struct rt_tlsf_heap *heap)
{
    rt_base_t level;

    if (heap == RT_NULL)
    {
        return;
    }

    level = rt_hw_interrupt_disable();
    RT_ASSERT(heap->in_flight > 0U);
    --heap->in_flight;
    rt_hw_interrupt_enable(level);
}

static rt_bool_t _rt_tlsf_heap_is_registered_locked(const struct rt_tlsf_heap *heap)
{
    rt_list_t *hnode;

    for (hnode = s_tlsf_heap_list.next; hnode != &s_tlsf_heap_list; hnode = hnode->next)
    {
        if (rt_list_entry(hnode, struct rt_tlsf_heap, list) == heap)
        {
            return RT_TRUE;
        }
    }

    return RT_FALSE;
}

static rt_bool_t _rt_tlsf_heap_is_pending_locked(const struct rt_tlsf_heap *heap)
{
    rt_list_t *pnode;

    for (pnode = s_tlsf_pending_list.next; pnode != &s_tlsf_pending_list; pnode = pnode->next)
    {
        const tlsf_pending_region_t *pend = rt_list_entry(pnode, tlsf_pending_region_t, list);
        if (pend->heap == heap)
        {
            return RT_TRUE;
        }
    }

    return RT_FALSE;
}

static rt_bool_t _rt_tlsf_pool_node_is_sane(const tlsf_pool_node_t *pool,
        const rt_list_t        *expected_prev,
        const rt_list_t        *expected_next)
{
    rt_ubase_t pstart;

    if (pool == RT_NULL || ((rt_ubase_t)pool & (TLSF_ALIGN_SIZE - 1U)) != 0U)
    {
        return RT_FALSE;
    }
    if (pool->magic != TLSF_POOL_MAGIC)
    {
        return RT_FALSE;
    }
    if (expected_prev != RT_NULL && pool->list.prev != expected_prev)
    {
        return RT_FALSE;
    }
    if (expected_next != RT_NULL && pool->list.next != expected_next)
    {
        return RT_FALSE;
    }
    if (pool->raw_start == RT_NULL || pool->raw_size == 0U)
    {
        return RT_FALSE;
    }

    pstart = (rt_ubase_t)pool->raw_start;
    if (pstart > ((rt_ubase_t) -1) - (TLSF_ALIGN_SIZE - 1U) ||
        (rt_ubase_t)pool->raw_size > ((rt_ubase_t) -1) - pstart)
    {
        return RT_FALSE;
    }
    if (_tlsf_align_up(pstart, TLSF_ALIGN_SIZE) != (rt_ubase_t)pool)
    {
        return RT_FALSE;
    }

    return RT_TRUE;
}

static rt_bool_t _rt_tlsf_range_overlaps_other_locked(const struct rt_tlsf_heap *exclude_heap,
        rt_ubase_t                 start,
        rt_ubase_t                 end)
{
    rt_list_t *hnode;
    rt_list_t *pnode;

    for (pnode = s_tlsf_pending_list.next; pnode != &s_tlsf_pending_list; pnode = pnode->next)
    {
        const tlsf_pending_region_t *pend = rt_list_entry(pnode, tlsf_pending_region_t, list);
        if (start < pend->end && pend->start < end)
        {
            return RT_TRUE;
        }
    }

    for (hnode = s_tlsf_heap_list.next; hnode != &s_tlsf_heap_list; hnode = hnode->next)
    {
        const struct rt_tlsf_heap *heap = rt_list_entry(hnode, struct rt_tlsf_heap, list);
        const rt_list_t *prev_node;

        if (heap == exclude_heap)
        {
            continue;
        }

        /* Check primary pool range from heap control block without touching pool memory */
        if (heap->start_addr != RT_NULL &&
            heap->primary_pool_size != 0U &&
            (rt_ubase_t)heap->primary_pool_size <= ((rt_ubase_t) -1) - (rt_ubase_t)heap->start_addr)
        {
            const rt_ubase_t pstart = (rt_ubase_t)heap->start_addr;
            const rt_ubase_t pend = pstart + (rt_ubase_t)heap->primary_pool_size;

            if (start < pend && pstart < end)
            {
                return RT_TRUE;
            }
        }

        /* Single-pool heaps have no secondary pools to inspect */
        if (heap->pool_list.next == &heap->pool_list || heap->pool_list.next == heap->pool_list.prev)
        {
            continue;
        }

        prev_node = &heap->pool_list;
        pnode = heap->pool_list.next;
        while (pnode != &heap->pool_list)
        {
            const tlsf_pool_node_t *pool = rt_list_entry(pnode, tlsf_pool_node_t, list);
            rt_ubase_t pstart;
            rt_ubase_t pend;

            if (!_rt_tlsf_pool_node_is_sane(pool, prev_node, RT_NULL))
            {
                /* Fallback: check tail node from .bss pool_list.prev in case primary SRAM is un-restored */
                if (heap->pool_list.prev != pnode && heap->pool_list.prev != &heap->pool_list)
                {
                    const tlsf_pool_node_t *tail = rt_list_entry(heap->pool_list.prev, tlsf_pool_node_t, list);
                    if (_rt_tlsf_pool_node_is_sane(tail, RT_NULL, &heap->pool_list))
                    {
                        pstart = (rt_ubase_t)tail->raw_start;
                        pend = pstart + (rt_ubase_t)tail->raw_size;
                        if (start < pend && pstart < end)
                        {
                            return RT_TRUE;
                        }
                    }
                }
                break;
            }

            pstart = (rt_ubase_t)pool->raw_start;
            pend = pstart + (rt_ubase_t)pool->raw_size;
            if (start < pend && pstart < end)
            {
                return RT_TRUE;
            }

            if (pnode == heap->pool_list.prev)
            {
                break;
            }
            prev_node = pnode;
            pnode = pnode->next;
        }
    }

    return RT_FALSE;
}

static rt_bool_t _rt_tlsf_range_overlaps_locked(rt_ubase_t start, rt_ubase_t end)
{
    return _rt_tlsf_range_overlaps_other_locked(RT_NULL, start, end);
}

rt_inline void _rt_tlsf_account_alloc(struct rt_tlsf_heap *heap, rt_size_t bsize, rt_size_t req_size)
{
    const rt_size_t charged = bsize + TLSF_BLOCK_HEADER_OVERHEAD;
    rt_base_t level;

#ifdef RT_USING_MEMTRACE
    const rt_size_t actual = req_size;
#else
    const rt_size_t actual = bsize;
    (void)req_size;
#endif

    level = rt_hw_interrupt_disable();
    heap->used_size += charged;
    if (heap->used_size > heap->max_used_size)
    {
        heap->max_used_size = heap->used_size;
    }

    heap->actual_used_size += actual;
    if (heap->actual_used_size > heap->max_actual_used_size)
    {
        heap->max_actual_used_size = heap->actual_used_size;
    }
    rt_hw_interrupt_enable(level);
}

rt_inline void _rt_tlsf_account_free(struct rt_tlsf_heap *heap, const void *raw_ptr)
{
    const tlsf_block_header_t *block = _tlsf_block_from_ptr(raw_ptr);
    const rt_size_t bsize = _tlsf_block_size(block);
    const rt_size_t charged = bsize + TLSF_BLOCK_HEADER_OVERHEAD;
    rt_base_t level;

#ifdef RT_USING_MEMTRACE
    const tlsf_trace_hdr_t *thdr = (const tlsf_trace_hdr_t *)raw_ptr;
    const rt_size_t actual = thdr->req_size;
    RT_ASSERT(thdr->magic == TLSF_TRACE_MAGIC);
#else
    const rt_size_t actual = bsize;
#endif

    level = rt_hw_interrupt_disable();
    RT_ASSERT(heap->used_size >= charged);
    RT_ASSERT(heap->actual_used_size >= actual);
    heap->used_size -= charged;
    heap->actual_used_size -= actual;
    rt_hw_interrupt_enable(level);
}

rt_inline void _rt_tlsf_account_realloc(struct rt_tlsf_heap *heap,
                                        rt_size_t            old_bsize,
                                        rt_size_t            old_req,
                                        rt_size_t            new_bsize,
                                        rt_size_t            new_req)
{
    const rt_size_t old_charged = old_bsize + TLSF_BLOCK_HEADER_OVERHEAD;
    const rt_size_t new_charged = new_bsize + TLSF_BLOCK_HEADER_OVERHEAD;
    rt_base_t level;

#ifdef RT_USING_MEMTRACE
    const rt_size_t new_actual = new_req;
#else
    const rt_size_t new_actual = new_bsize;
    (void)new_req;
#endif

    level = rt_hw_interrupt_disable();
    RT_ASSERT(heap->used_size >= old_charged);
    RT_ASSERT(heap->actual_used_size >= old_req);
    heap->used_size = heap->used_size - old_charged + new_charged;
    if (heap->used_size > heap->max_used_size)
    {
        heap->max_used_size = heap->used_size;
    }

    heap->actual_used_size = heap->actual_used_size - old_req + new_actual;
    if (heap->actual_used_size > heap->max_actual_used_size)
    {
        heap->max_actual_used_size = heap->actual_used_size;
    }
    rt_hw_interrupt_enable(level);
}

static void *_rt_tlsf_alloc_internal(struct rt_tlsf_heap *heap,
                                     rt_size_t align,
                                     rt_size_t size,
                                     rt_ubase_t ret_addr)
{
    rt_err_t result;
    void *raw_ptr;
    rt_size_t total_req;
    rt_size_t eff_align = align;

    RT_ASSERT(heap != RT_NULL);
    RT_ASSERT(heap->magic == RT_TLSF_HEAP_MAGIC);
    RT_DEBUG_NOT_IN_INTERRUPT;

    if (size == 0U || align == 0U || (align & (align - 1U)) != 0U)
    {
        return RT_NULL;
    }

    if (eff_align < RT_ALIGN_SIZE)
    {
        eff_align = RT_ALIGN_SIZE;
    }
    if (size > TLSF_BLOCK_SIZE_MAX - TLSF_TRACE_HDR_SIZE)
    {
        return RT_NULL;
    }
    total_req = size + TLSF_TRACE_HDR_SIZE;

    result = rt_sem_take(&heap->lock, RT_WAITING_FOREVER);
    if (result != RT_EOK)
    {
        rt_set_errno(result);
        return RT_NULL;
    }

    if (eff_align <= TLSF_ALIGN_SIZE)
    {
        raw_ptr = _tlsf_raw_malloc((tlsf_control_t *)heap->tlsf_ctrl, total_req);
    }
    else
    {
        raw_ptr = _tlsf_raw_memalign_offset((tlsf_control_t *)heap->tlsf_ctrl,
                                            eff_align,
                                            total_req,
                                            TLSF_TRACE_HDR_SIZE);
    }

    if (raw_ptr != RT_NULL)
    {
        const tlsf_block_header_t *block = _tlsf_block_from_ptr(raw_ptr);
        _rt_tlsf_account_alloc(heap, _tlsf_block_size(block), size);
#ifdef RT_USING_MEMTRACE
        _rt_tlsf_trace_fill(raw_ptr, size, ret_addr);
#else
        (void)ret_addr;
#endif
    }

    rt_sem_release(&heap->lock);

    return (raw_ptr != RT_NULL) ? _rt_tlsf_raw_to_user(raw_ptr) : RT_NULL;
}

static void *_rt_tlsf_realloc_internal(struct rt_tlsf_heap *heap,
                                       void *ptr,
                                       rt_size_t newsize,
                                       rt_ubase_t ret_addr)
{
    rt_err_t result;
    void *old_raw;
    void *new_raw;
    tlsf_block_header_t *old_block;
    rt_size_t old_bsize;
    rt_size_t old_req;
    rt_size_t total_req;

    RT_ASSERT(heap != RT_NULL);
    RT_ASSERT(heap->magic == RT_TLSF_HEAP_MAGIC);
    RT_DEBUG_NOT_IN_INTERRUPT;

    if (ptr == RT_NULL)
    {
        return _rt_tlsf_alloc_internal(heap, RT_ALIGN_SIZE, newsize, ret_addr);
    }

    if (newsize == 0U)
    {
        rt_tlsf_heap_free(heap, ptr);
        return RT_NULL;
    }

    if (newsize > TLSF_BLOCK_SIZE_MAX - TLSF_TRACE_HDR_SIZE)
    {
        return RT_NULL;
    }
    total_req = newsize + TLSF_TRACE_HDR_SIZE;

    result = rt_sem_take(&heap->lock, RT_WAITING_FOREVER);
    if (result != RT_EOK)
    {
        rt_set_errno(result);
        return RT_NULL;
    }

    if (!_rt_tlsf_validate_used_block_locked(heap, ptr))
    {
        rt_sem_release(&heap->lock);
        RT_ASSERT(0);
        rt_set_errno(-RT_EINVAL);
        return RT_NULL;
    }

    old_raw = _rt_tlsf_user_to_raw(ptr);
    old_block = _tlsf_block_from_ptr(old_raw);
    old_bsize = _tlsf_block_size(old_block);
#ifdef RT_USING_MEMTRACE
    {
        const tlsf_trace_hdr_t *old_thdr = (const tlsf_trace_hdr_t *)old_raw;
        old_req = old_thdr->req_size;
    }
#else
    old_req = old_bsize;
#endif

    new_raw = _tlsf_raw_realloc((tlsf_control_t *)heap->tlsf_ctrl,
                                old_raw,
                                total_req,
                                RT_ALIGN_SIZE,
                                TLSF_TRACE_HDR_SIZE);
    if (new_raw != RT_NULL)
    {
        const tlsf_block_header_t *new_block = _tlsf_block_from_ptr(new_raw);
        const rt_size_t new_bsize = _tlsf_block_size(new_block);

        _rt_tlsf_account_realloc(heap, old_bsize, old_req, new_bsize, newsize);
#ifdef RT_USING_MEMTRACE
        _rt_tlsf_trace_fill(new_raw, newsize, ret_addr);
#else
        (void)ret_addr;
#endif
    }

    rt_sem_release(&heap->lock);

    return (new_raw != RT_NULL) ? _rt_tlsf_raw_to_user(new_raw) : RT_NULL;
}

/* ========================================================================== */
/* Public RT-Thread TLSF multi-instance APIs                                  */
/* ========================================================================== */

rt_list_t *rt_tlsf_get_heap_list(void)
{
    return &s_tlsf_heap_list;
}
RTM_EXPORT(rt_tlsf_get_heap_list);

rt_err_t rt_tlsf_init(struct rt_tlsf_heap *heap,
                      const char          *name,
                      void                *start_addr,
                      rt_size_t            size)
{
    rt_ubase_t raw_begin;
    rt_ubase_t raw_end;
    rt_ubase_t base_align;
    rt_ubase_t end_align;
    rt_size_t min_required;
    rt_size_t pool_bytes;
    rt_size_t pool_cap;
    tlsf_pool_node_t *pool_node;
    tlsf_control_t *ctrl;
    tlsf_pending_region_t pending;
    void *pool_mem;
    rt_base_t level;

    RT_DEBUG_NOT_IN_INTERRUPT;

    if (heap == RT_NULL || start_addr == RT_NULL)
    {
        return -RT_EINVAL;
    }

    raw_begin = (rt_ubase_t)start_addr;
    if (size == 0U ||
        raw_begin > ((rt_ubase_t) -1) - (TLSF_ALIGN_SIZE - 1U) ||
        raw_begin > ((rt_ubase_t) -1) - size)
    {
        return -RT_EINVAL;
    }
    raw_end = raw_begin + size;

    base_align = _tlsf_align_up(raw_begin, TLSF_ALIGN_SIZE);
    end_align = _tlsf_align_down(raw_end, TLSF_ALIGN_SIZE);
    min_required = TLSF_POOL_NODE_SIZE + TLSF_CONTROL_SIZE + 2U * TLSF_BLOCK_HEADER_OVERHEAD + TLSF_BLOCK_SIZE_MIN;

    if (end_align <= base_align || (end_align - base_align) < min_required)
    {
        return -RT_ENOMEM;
    }

    pool_mem = (void *)(base_align + TLSF_POOL_NODE_SIZE + TLSF_CONTROL_SIZE);
    pool_bytes = (rt_size_t)(end_align - (rt_ubase_t)pool_mem);
    if (_tlsf_align_down(pool_bytes - 2U * TLSF_BLOCK_HEADER_OVERHEAD, TLSF_ALIGN_SIZE) >= TLSF_BLOCK_SIZE_MAX)
    {
        return -RT_ENOMEM;
    }

    rt_list_init(&pending.list);
    pending.heap = heap;
    pending.start = raw_begin;
    pending.end = raw_end;

    level = rt_hw_interrupt_disable();
    if (_rt_tlsf_heap_is_registered_locked(heap) ||
        _rt_tlsf_heap_is_pending_locked(heap) ||
        _rt_tlsf_range_overlaps_locked(raw_begin, raw_end))
    {
        rt_hw_interrupt_enable(level);
        return -RT_EBUSY;
    }
    rt_list_insert_before(&s_tlsf_pending_list, &pending.list);
    rt_hw_interrupt_enable(level);

    rt_memset(heap, 0, sizeof(*heap));
    if (name != RT_NULL)
    {
        rt_strncpy(heap->name, name, RT_NAME_MAX);
    }
    rt_list_init(&heap->list);
    rt_list_init(&heap->pool_list);

    pool_node = (tlsf_pool_node_t *)base_align;
    ctrl = (tlsf_control_t *)(base_align + TLSF_POOL_NODE_SIZE);

    _tlsf_control_construct(ctrl);
    pool_cap = _tlsf_raw_add_pool(ctrl, pool_mem, pool_bytes);
    if (pool_cap == 0U)
    {
        level = rt_hw_interrupt_disable();
        rt_list_remove(&pending.list);
        rt_hw_interrupt_enable(level);
        return -RT_ENOMEM;
    }

    pool_node->magic = TLSF_POOL_MAGIC;
    rt_list_init(&pool_node->list);
    pool_node->raw_start = start_addr;
    pool_node->raw_size = size;
    pool_node->pool_mem = pool_mem;
    pool_node->pool_bytes = pool_bytes;
    pool_node->pool_capacity = pool_cap;
    pool_node->is_primary = RT_TRUE;

    rt_list_insert_before(&heap->pool_list, &pool_node->list);

    heap->tlsf_ctrl = ctrl;
    heap->start_addr = start_addr;
    heap->primary_pool_size = size;
    heap->pool_size = size;
    heap->total_usable_size = pool_cap;
    heap->linked_to_sys_mem = RT_FALSE;
    heap->in_flight = 0U;

    rt_sem_init(&heap->lock, heap->name, 1, RT_IPC_FLAG_FIFO);

    level = rt_hw_interrupt_disable();
    rt_list_remove(&pending.list);
    heap->magic = RT_TLSF_HEAP_MAGIC;
    rt_list_insert_before(&s_tlsf_heap_list, &heap->list);
    rt_hw_interrupt_enable(level);

    return RT_EOK;
}
RTM_EXPORT(rt_tlsf_init);

rt_err_t rt_tlsf_detach(struct rt_tlsf_heap *heap)
{
    rt_base_t level;
    rt_err_t result;

    RT_DEBUG_NOT_IN_INTERRUPT;

    if (heap == RT_NULL)
    {
        return -RT_EINVAL;
    }
#ifdef RT_USING_TLSF
    if (heap == &s_sys_tlsf_heap)
    {
        return -RT_EINVAL;
    }
#endif

    level = rt_hw_interrupt_disable();
    if (!_rt_tlsf_heap_is_registered_locked(heap))
    {
        rt_hw_interrupt_enable(level);
        return -RT_EINVAL;
    }
    rt_hw_interrupt_enable(level);

    result = rt_sem_take(&heap->lock, RT_WAITING_FOREVER);
    if (result != RT_EOK)
    {
        return result;
    }

    level = rt_hw_interrupt_disable();
    if (!_rt_tlsf_heap_is_registered_locked(heap))
    {
        rt_hw_interrupt_enable(level);
        rt_sem_release(&heap->lock);
        return -RT_EINVAL;
    }
    if ((heap->linked_to_sys_mem && heap->used_size != 0U) || heap->in_flight != 0U)
    {
        rt_hw_interrupt_enable(level);
        rt_sem_release(&heap->lock);
        return -RT_EBUSY;
    }
    heap->magic = 0U;
    heap->linked_to_sys_mem = RT_FALSE;
    rt_list_remove(&heap->list);
    rt_hw_interrupt_enable(level);

    rt_sem_detach(&heap->lock);
    return RT_EOK;
}
RTM_EXPORT(rt_tlsf_detach);

rt_err_t rt_tlsf_add_pool(struct rt_tlsf_heap *heap,
                          void                *start_addr,
                          rt_size_t            size)
{
    rt_ubase_t raw_begin;
    rt_ubase_t raw_end;
    rt_ubase_t base_align;
    rt_ubase_t end_align;
    rt_size_t min_required;
    rt_size_t pool_bytes;
    rt_size_t pool_cap;
    tlsf_pool_node_t *pool_node;
    tlsf_pending_region_t pending;
    void *pool_mem;
    rt_err_t result;
    rt_base_t level;

    RT_DEBUG_NOT_IN_INTERRUPT;

    if (heap == RT_NULL || heap->magic != RT_TLSF_HEAP_MAGIC || start_addr == RT_NULL)
    {
        return -RT_EINVAL;
    }

    raw_begin = (rt_ubase_t)start_addr;
    if (size == 0U ||
        raw_begin > ((rt_ubase_t) -1) - (TLSF_ALIGN_SIZE - 1U) ||
        raw_begin > ((rt_ubase_t) -1) - size)
    {
        return -RT_EINVAL;
    }
    raw_end = raw_begin + size;

    base_align = _tlsf_align_up(raw_begin, TLSF_ALIGN_SIZE);
    end_align = _tlsf_align_down(raw_end, TLSF_ALIGN_SIZE);
    min_required = TLSF_POOL_NODE_SIZE + 2U * TLSF_BLOCK_HEADER_OVERHEAD + TLSF_BLOCK_SIZE_MIN;

    if (end_align <= base_align || (end_align - base_align) < min_required)
    {
        return -RT_ENOMEM;
    }

    result = rt_sem_take(&heap->lock, RT_WAITING_FOREVER);
    if (result != RT_EOK)
    {
        return result;
    }

    rt_list_init(&pending.list);
    pending.heap = RT_NULL;
    pending.start = raw_begin;
    pending.end = raw_end;

    level = rt_hw_interrupt_disable();
    if (heap->magic != RT_TLSF_HEAP_MAGIC ||
        !_rt_tlsf_heap_is_registered_locked(heap) ||
        _rt_tlsf_range_overlaps_locked(raw_begin, raw_end))
    {
        rt_hw_interrupt_enable(level);
        rt_sem_release(&heap->lock);
        return -RT_EBUSY;
    }
    rt_list_insert_before(&s_tlsf_pending_list, &pending.list);
    rt_hw_interrupt_enable(level);

    pool_node = (tlsf_pool_node_t *)base_align;
    pool_mem = (void *)(base_align + TLSF_POOL_NODE_SIZE);
    pool_bytes = (rt_size_t)(end_align - (rt_ubase_t)pool_mem);

    pool_cap = _tlsf_raw_add_pool((tlsf_control_t *)heap->tlsf_ctrl, pool_mem, pool_bytes);
    if (pool_cap == 0U)
    {
        level = rt_hw_interrupt_disable();
        rt_list_remove(&pending.list);
        rt_hw_interrupt_enable(level);
        rt_sem_release(&heap->lock);
        return -RT_ENOMEM;
    }

    pool_node->magic = TLSF_POOL_MAGIC;
    rt_list_init(&pool_node->list);
    pool_node->raw_start = start_addr;
    pool_node->raw_size = size;
    pool_node->pool_mem = pool_mem;
    pool_node->pool_bytes = pool_bytes;
    pool_node->pool_capacity = pool_cap;
    pool_node->is_primary = RT_FALSE;

    level = rt_hw_interrupt_disable();
    rt_list_remove(&pending.list);
    rt_list_insert_before(&heap->pool_list, &pool_node->list);
    heap->pool_size += size;
    heap->total_usable_size += pool_cap;
    rt_hw_interrupt_enable(level);

    rt_sem_release(&heap->lock);
    return RT_EOK;
}
RTM_EXPORT(rt_tlsf_add_pool);

rt_err_t rt_tlsf_remove_pool(struct rt_tlsf_heap *heap, void *start_addr)
{
    rt_err_t result;
    rt_list_t *node;
    tlsf_pool_node_t *target = RT_NULL;
    tlsf_block_header_t *first_block;
    rt_base_t level;
    int fl = 0;
    int sl = 0;

    RT_DEBUG_NOT_IN_INTERRUPT;

    if (heap == RT_NULL || heap->magic != RT_TLSF_HEAP_MAGIC || start_addr == RT_NULL)
    {
        return -RT_EINVAL;
    }

    result = rt_sem_take(&heap->lock, RT_WAITING_FOREVER);
    if (result != RT_EOK)
    {
        return result;
    }

    for (node = heap->pool_list.next; node != &heap->pool_list; node = node->next)
    {
        tlsf_pool_node_t *p = rt_list_entry(node, tlsf_pool_node_t, list);
        if (p->raw_start == start_addr)
        {
            target = p;
            break;
        }
    }

    if (target == RT_NULL || target->is_primary)
    {
        rt_sem_release(&heap->lock);
        return -RT_EINVAL;
    }

    first_block = _tlsf_offset_to_block(target->pool_mem, -(tlsfptr_t)TLSF_BLOCK_HEADER_OVERHEAD);
    if (!_tlsf_block_is_free(first_block) ||
        !_tlsf_block_is_last(_tlsf_block_next(first_block)) ||
        (_tlsf_block_size(first_block) + TLSF_BLOCK_HEADER_OVERHEAD) != target->pool_capacity)
    {
        rt_sem_release(&heap->lock);
        return -RT_EBUSY;
    }

    _tlsf_mapping_insert(_tlsf_block_size(first_block), &fl, &sl);
    _tlsf_remove_free_block((tlsf_control_t *)heap->tlsf_ctrl, first_block, fl, sl);

    level = rt_hw_interrupt_disable();
    rt_list_remove(&target->list);
    heap->pool_size -= target->raw_size;
    heap->total_usable_size -= target->pool_capacity;
    target->magic = 0U;
    rt_hw_interrupt_enable(level);

    rt_sem_release(&heap->lock);
    return RT_EOK;
}
RTM_EXPORT(rt_tlsf_remove_pool);

void *rt_tlsf_alloc(struct rt_tlsf_heap *heap, rt_size_t size)
{
    if (heap == RT_NULL || heap->magic != RT_TLSF_HEAP_MAGIC)
    {
        return RT_NULL;
    }
    return _rt_tlsf_alloc_internal(heap, RT_ALIGN_SIZE, size, TLSF_RET_ADDR);
}
RTM_EXPORT(rt_tlsf_alloc);

void *rt_tlsf_memalign(struct rt_tlsf_heap *heap, rt_size_t align, rt_size_t size)
{
    if (heap == RT_NULL || heap->magic != RT_TLSF_HEAP_MAGIC)
    {
        return RT_NULL;
    }
    return _rt_tlsf_alloc_internal(heap, align, size, TLSF_RET_ADDR);
}
RTM_EXPORT(rt_tlsf_memalign);

void *rt_tlsf_realloc(struct rt_tlsf_heap *heap, void *ptr, rt_size_t newsize)
{
    if (heap == RT_NULL || heap->magic != RT_TLSF_HEAP_MAGIC)
    {
        return RT_NULL;
    }
    return _rt_tlsf_realloc_internal(heap, ptr, newsize, TLSF_RET_ADDR);
}
RTM_EXPORT(rt_tlsf_realloc);

void *rt_tlsf_calloc(struct rt_tlsf_heap *heap, rt_size_t count, rt_size_t size)
{
    void *ptr;
    rt_size_t total;

    if (heap == RT_NULL || heap->magic != RT_TLSF_HEAP_MAGIC || count == 0U || size == 0U)
    {
        return RT_NULL;
    }
    if (count > ((rt_size_t) -1) / size)
    {
        return RT_NULL;
    }

    total = count * size;
    ptr = _rt_tlsf_alloc_internal(heap, RT_ALIGN_SIZE, total, TLSF_RET_ADDR);
    if (ptr != RT_NULL)
    {
        rt_memset(ptr, 0, total);
    }

    return ptr;
}
RTM_EXPORT(rt_tlsf_calloc);

void rt_tlsf_heap_free(struct rt_tlsf_heap *heap, void *ptr)
{
    rt_err_t result;
    void *raw_ptr;

    if (ptr == RT_NULL)
    {
        return;
    }

    RT_ASSERT(heap != RT_NULL);
    RT_ASSERT(heap->magic == RT_TLSF_HEAP_MAGIC);
    RT_DEBUG_NOT_IN_INTERRUPT;

    if (heap == RT_NULL || heap->magic != RT_TLSF_HEAP_MAGIC)
    {
        return;
    }

    result = rt_sem_take(&heap->lock, RT_WAITING_FOREVER);
    if (result != RT_EOK)
    {
        return;
    }

    if (!_rt_tlsf_validate_used_block_locked(heap, ptr))
    {
        rt_sem_release(&heap->lock);
        RT_ASSERT(0);
        return;
    }

    raw_ptr = _rt_tlsf_user_to_raw(ptr);
    _rt_tlsf_account_free(heap, raw_ptr);
#ifdef RT_USING_MEMTRACE
    ((tlsf_trace_hdr_t *)raw_ptr)->magic = 0U;
#endif
    _tlsf_raw_free((tlsf_control_t *)heap->tlsf_ctrl, raw_ptr);

    rt_sem_release(&heap->lock);
}
RTM_EXPORT(rt_tlsf_heap_free);

void rt_tlsf_free(void *ptr)
{
    struct rt_tlsf_heap *heap;

    if (ptr == RT_NULL)
    {
        return;
    }

    heap = _rt_tlsf_find_and_pin_heap_by_ptr(ptr);
    RT_ASSERT(heap != RT_NULL);
    if (heap != RT_NULL)
    {
        rt_tlsf_heap_free(heap, ptr);
        _rt_tlsf_unpin_heap(heap);
    }
}
RTM_EXPORT(rt_tlsf_free);

rt_size_t rt_tlsf_size(void *ptr)
{
    const void *raw_ptr;
    const tlsf_block_header_t *block;
    rt_size_t bsize;

    if (ptr == RT_NULL)
    {
        return 0U;
    }

    raw_ptr = _rt_tlsf_user_to_raw(ptr);
    block = _tlsf_block_from_ptr(raw_ptr);
    RT_ASSERT(!_tlsf_block_is_free(block));
    bsize = _tlsf_block_size(block);
    RT_ASSERT(bsize >= TLSF_TRACE_HDR_SIZE);

    return bsize - TLSF_TRACE_HDR_SIZE;
}
RTM_EXPORT(rt_tlsf_size);

void rt_tlsf_info(struct rt_tlsf_heap *heap,
                  rt_uint32_t         *total,
                  rt_uint32_t         *used,
                  rt_uint32_t         *max_used)
{
    rt_base_t level;
    rt_uint32_t t;
    rt_uint32_t u;
    rt_uint32_t m;

    if (heap == RT_NULL)
    {
        return;
    }

    level = rt_hw_interrupt_disable();
    if (heap->magic != RT_TLSF_HEAP_MAGIC)
    {
        rt_hw_interrupt_enable(level);
        return;
    }
    t = (rt_uint32_t)heap->total_usable_size;
    u = (rt_uint32_t)heap->used_size;
    m = (rt_uint32_t)heap->max_used_size;
    rt_hw_interrupt_enable(level);

    if (total != RT_NULL)
    {
        *total = t;
    }
    if (used != RT_NULL)
    {
        *used = u;
    }
    if (max_used != RT_NULL)
    {
        *max_used = m;
    }
}
RTM_EXPORT(rt_tlsf_info);

rt_uint32_t rt_tlsf_available_size(struct rt_tlsf_heap *heap)
{
    rt_base_t level;
    rt_size_t total;
    rt_size_t used;

    if (heap == RT_NULL)
    {
        return 0U;
    }

    level = rt_hw_interrupt_disable();
    if (heap->magic != RT_TLSF_HEAP_MAGIC)
    {
        rt_hw_interrupt_enable(level);
        return 0U;
    }
    total = heap->total_usable_size;
    used = heap->used_size;
    rt_hw_interrupt_enable(level);

    return (total >= used) ? (rt_uint32_t)(total - used) : 0U;
}
RTM_EXPORT(rt_tlsf_available_size);

rt_err_t rt_tlsf_check(struct rt_tlsf_heap *heap)
{
    rt_err_t result;
    rt_err_t check_err;
    rt_list_t *node;

    RT_DEBUG_NOT_IN_INTERRUPT;

    if (heap == RT_NULL || heap->magic != RT_TLSF_HEAP_MAGIC)
    {
        return -RT_EINVAL;
    }

    result = rt_sem_take(&heap->lock, RT_WAITING_FOREVER);
    if (result != RT_EOK)
    {
        return result;
    }

    check_err = RT_EOK;
    {
        rt_size_t total_free_blocks = 0U;

        for (node = heap->pool_list.next; node != &heap->pool_list; node = node->next)
        {
            const tlsf_pool_node_t *pool = rt_list_entry(node, tlsf_pool_node_t, list);
            rt_size_t pool_free_blocks = 0U;

            if (pool->magic != TLSF_POOL_MAGIC)
            {
                check_err = -RT_ERROR;
                break;
            }
            check_err = _tlsf_check_pool(pool->pool_mem, pool->pool_bytes, &pool_free_blocks);
            if (check_err != RT_EOK)
            {
                break;
            }
            total_free_blocks += pool_free_blocks;
        }

        if (check_err == RT_EOK)
        {
            check_err = _tlsf_check_control(heap, total_free_blocks);
        }
    }

    rt_sem_release(&heap->lock);
    return check_err;
}
RTM_EXPORT(rt_tlsf_check);

/* ========================================================================== */
/* Low-power retention backup/restore and coredump support                    */
/* ========================================================================== */

static rt_uint32_t _tlsf_backup_copy(void *dst,
                                     const void *src,
                                     rt_ubase_t copy_size,
                                     rt_uint32_t max_size,
                                     rt_compressor_cb_t compressor_cb)
{
    if (compressor_cb == RT_NULL)
    {
        if (copy_size <= max_size)
        {
            rt_memcpy(dst, src, copy_size);
            return (rt_uint32_t)copy_size;
        }
        return 0U;
    }

    return (rt_uint32_t)compressor_cb(dst, src, copy_size, max_size);
}

static rt_uint32_t _tlsf_restore_copy(void *dst,
                                      const void *src,
                                      rt_ubase_t copy_size,
                                      rt_ubase_t max_size,
                                      rt_compressor_cb_t decompressor_cb)
{
    if (decompressor_cb == RT_NULL)
    {
        if (copy_size > max_size)
        {
            return 0U;
        }
        rt_memcpy(dst, src, copy_size);
        return (rt_uint32_t)copy_size;
    }

    return (rt_uint32_t)decompressor_cb(dst, src, copy_size, max_size);
}

rt_bool_t rt_tlsf_has_pool(struct rt_tlsf_heap  *heap,
                           rt_tlsf_pool_filter_t pool_filter,
                           void                 *user_data)
{
    rt_list_t *node;

    if (heap == RT_NULL || heap->magic != RT_TLSF_HEAP_MAGIC)
    {
        return RT_FALSE;
    }

    for (node = heap->pool_list.next; node != &heap->pool_list; node = node->next)
    {
        const tlsf_pool_node_t *pool = rt_list_entry(node, tlsf_pool_node_t, list);

        if (pool->magic != TLSF_POOL_MAGIC)
        {
            return RT_FALSE;
        }
        if (pool_filter == RT_NULL || pool_filter(pool->raw_start, pool->raw_size, user_data))
        {
            return RT_TRUE;
        }
    }

    return RT_FALSE;
}
RTM_EXPORT(rt_tlsf_has_pool);

rt_err_t rt_tlsf_backup_filtered(struct rt_tlsf_heap  *heap,
                                 rt_uint8_t           *buf,
                                 rt_uint32_t           max_size,
                                 rt_uint32_t          *used_size,
                                 rt_compressor_cb_t    compressor_cb,
                                 rt_tlsf_pool_filter_t pool_filter,
                                 void                 *filter_data)
{
    tlsf_backup_hdr_t hdr;
    rt_uint32_t offset = 0U;
    rt_uint32_t pool_count = 0U;
    rt_list_t *node;

    if (heap == RT_NULL || heap->magic != RT_TLSF_HEAP_MAGIC || buf == RT_NULL || used_size == RT_NULL)
    {
        return RT_ERROR;
    }

    if (max_size < (rt_uint32_t)sizeof(tlsf_backup_hdr_t))
    {
        return RT_EFULL;
    }
    offset += (rt_uint32_t)sizeof(tlsf_backup_hdr_t);

    for (node = heap->pool_list.next; node != &heap->pool_list; node = node->next)
    {
        const tlsf_pool_node_t *pool = rt_list_entry(node, tlsf_pool_node_t, list);
        tlsf_backup_pool_hdr_t phdr;
        rt_uint32_t phdr_offset = offset;
        rt_uint32_t blk_count = 0U;
        rt_bool_t need_backup;

        if (pool->magic != TLSF_POOL_MAGIC)
        {
            return RT_ERROR;
        }

        if (max_size - offset < (rt_uint32_t)sizeof(tlsf_backup_pool_hdr_t))
        {
            return RT_EFULL;
        }
        offset += (rt_uint32_t)sizeof(tlsf_backup_pool_hdr_t);

        need_backup = (pool_filter == RT_NULL) ? RT_TRUE :
                      pool_filter(pool->raw_start, pool->raw_size, filter_data);

        if (need_backup)
        {
            tlsf_block_header_t *block = _tlsf_offset_to_block(pool->pool_mem,
                                         -(tlsfptr_t)TLSF_BLOCK_HEADER_OVERHEAD);
            while (!_tlsf_block_is_last(block))
            {
                const rt_size_t bsize = _tlsf_block_size(block);
                const rt_bool_t is_free = _tlsf_block_is_free(block) ? RT_TRUE : RT_FALSE;
                const rt_uint32_t tag = (rt_uint32_t)bsize | (is_free ? 1U : 0U);

                if (max_size - offset < (rt_uint32_t)sizeof(rt_uint32_t))
                {
                    return RT_EFULL;
                }
                rt_memcpy(buf + offset, &tag, sizeof(tag));
                offset += (rt_uint32_t)sizeof(rt_uint32_t);

                if (!is_free)
                {
                    rt_uint32_t comp_len;
                    rt_uint32_t raw_entry_len;
                    rt_uint32_t aligned_len;

                    if (max_size - offset <= (rt_uint32_t)sizeof(rt_uint32_t))
                    {
                        return RT_EFULL;
                    }

                    comp_len = _tlsf_backup_copy(buf + offset + sizeof(rt_uint32_t),
                                                 _tlsf_block_to_ptr(block),
                                                 bsize,
                                                 max_size - offset - (rt_uint32_t)sizeof(rt_uint32_t),
                                                 compressor_cb);
                    if (comp_len == 0U ||
                        comp_len > (max_size - offset - (rt_uint32_t)sizeof(rt_uint32_t)) ||
                        comp_len > (0xFFFFFFFFU - (rt_uint32_t)sizeof(rt_uint32_t) -
                                    ((rt_uint32_t)RT_ALIGN_SIZE - 1U)))
                    {
                        return RT_EFULL;
                    }

                    rt_memcpy(buf + offset, &comp_len, sizeof(comp_len));
                    raw_entry_len = (rt_uint32_t)sizeof(rt_uint32_t) + comp_len;
                    aligned_len = (rt_uint32_t)RT_ALIGN(raw_entry_len, (rt_uint32_t)RT_ALIGN_SIZE);
                    if (max_size - offset < aligned_len)
                    {
                        return RT_EFULL;
                    }
                    if (aligned_len > raw_entry_len)
                    {
                        rt_memset(buf + offset + raw_entry_len, 0, aligned_len - raw_entry_len);
                    }
                    offset += aligned_len;
                }

                if (blk_count == 0xFFFFFFFFU)
                {
                    return RT_ERROR;
                }
                ++blk_count;
                block = _tlsf_block_next(block);
            }
        }

        rt_memset(&phdr, 0, sizeof(phdr));
        phdr.raw_start = (rt_ubase_t)pool->raw_start;
        phdr.raw_size = pool->raw_size;
        phdr.pool_capacity = pool->pool_capacity;
        phdr.flags = (pool->is_primary ? TLSF_BKP_POOL_PRIMARY : 0U) |
                     (need_backup ? 0U : TLSF_BKP_POOL_RETAINED);
        phdr.block_count = blk_count;
        rt_memcpy(buf + phdr_offset, &phdr, sizeof(phdr));

        if (pool_count == 0xFFFFFFFFU)
        {
            return RT_ERROR;
        }
        ++pool_count;
    }

    if (pool_count == 0U)
    {
        return RT_ERROR;
    }

    rt_memset(&hdr, 0, sizeof(hdr));
    hdr.magic = TLSF_BACKUP_MAGIC;
    hdr.pool_count = pool_count;
    hdr.linked_to_sys_mem = heap->linked_to_sys_mem ? 1U : 0U;
    rt_memcpy(hdr.name, heap->name, RT_NAME_MAX);
    hdr.pool_size = heap->pool_size;
    hdr.total_usable_size = heap->total_usable_size;
    hdr.used_size = heap->used_size;
    hdr.max_used_size = heap->max_used_size;
    hdr.actual_used_size = heap->actual_used_size;
    hdr.max_actual_used_size = heap->max_actual_used_size;
    rt_memcpy(buf, &hdr, sizeof(hdr));

    *used_size = offset;
    return RT_EOK;
}
RTM_EXPORT(rt_tlsf_backup_filtered);

rt_err_t rt_tlsf_backup(struct rt_tlsf_heap *heap,
                        rt_uint8_t          *buf,
                        rt_uint32_t          max_size,
                        rt_uint32_t         *used_size,
                        rt_compressor_cb_t   compressor_cb)
{
    return rt_tlsf_backup_filtered(heap, buf, max_size, used_size, compressor_cb, RT_NULL, RT_NULL);
}
RTM_EXPORT(rt_tlsf_backup);

rt_err_t rt_tlsf_restore(void              *instance,
                         rt_uint8_t        *buf,
                         rt_uint32_t        size,
                         rt_compressor_cb_t decompressor_cb)
{
    struct rt_tlsf_heap *heap;
    tlsf_backup_hdr_t hdr;
    tlsf_control_t *primary_ctrl = RT_NULL;
    rt_ubase_t primary_raw_start = 0U;
    rt_size_t primary_raw_size = 0U;
    rt_uint32_t primary_count = 0U;
    rt_size_t sum_pool_size = 0U;
    rt_size_t sum_usable = 0U;
    rt_size_t sum_used = 0U;
    rt_bool_t was_registered;
    rt_base_t level;
    rt_uint32_t scan;
    rt_uint32_t offset;
    rt_uint32_t p_idx;

    if (buf == RT_NULL || size < (rt_uint32_t)sizeof(tlsf_backup_hdr_t))
    {
        return RT_ERROR;
    }

#ifdef RT_USING_TLSF
    heap = (instance != RT_NULL) ? (struct rt_tlsf_heap *)instance : &s_sys_tlsf_heap;
#else
    if (instance == RT_NULL)
    {
        return RT_ERROR;
    }
    heap = (struct rt_tlsf_heap *)instance;
#endif

    level = rt_hw_interrupt_disable();
    if (_rt_tlsf_heap_is_pending_locked(heap))
    {
        rt_hw_interrupt_enable(level);
        return RT_ERROR;
    }
    was_registered = _rt_tlsf_heap_is_registered_locked(heap);
    if (was_registered && heap->in_flight != 0U)
    {
        rt_hw_interrupt_enable(level);
        return RT_ERROR;
    }
    rt_hw_interrupt_enable(level);

    /* Pass 1: Read-only validation of header, pool descriptors, and block streams */
    rt_memcpy(&hdr, buf, sizeof(hdr));
    if (hdr.magic != TLSF_BACKUP_MAGIC ||
        hdr.pool_count == 0U ||
        hdr.total_usable_size > hdr.pool_size ||
        hdr.used_size > hdr.total_usable_size ||
        hdr.used_size > hdr.max_used_size ||
        hdr.actual_used_size > hdr.max_actual_used_size)
    {
        return RT_ERROR;
    }

    scan = (rt_uint32_t)sizeof(tlsf_backup_hdr_t);
    for (p_idx = 0U; p_idx < hdr.pool_count; ++p_idx)
    {
        tlsf_backup_pool_hdr_t phdr;
        rt_bool_t is_primary;
        rt_bool_t is_retained;
        rt_ubase_t raw_end;
        rt_ubase_t base_align;
        rt_ubase_t end_align;
        rt_size_t meta_bytes;
        rt_size_t min_required;
        rt_size_t pool_bytes;
        rt_size_t expected_usable;

        if (size - scan < (rt_uint32_t)sizeof(phdr))
        {
            return RT_ERROR;
        }
        rt_memcpy(&phdr, buf + scan, sizeof(phdr));
        scan += (rt_uint32_t)sizeof(phdr);

        if ((phdr.flags & ~(TLSF_BKP_POOL_PRIMARY | TLSF_BKP_POOL_RETAINED)) != 0U)
        {
            return RT_ERROR;
        }
        is_primary = (phdr.flags & TLSF_BKP_POOL_PRIMARY) ? RT_TRUE : RT_FALSE;
        is_retained = (phdr.flags & TLSF_BKP_POOL_RETAINED) ? RT_TRUE : RT_FALSE;

        if (phdr.raw_start == 0U ||
            phdr.raw_size == 0U ||
            phdr.raw_start > ((rt_ubase_t) -1) - (TLSF_ALIGN_SIZE - 1U) ||
            (rt_ubase_t)phdr.raw_size > ((rt_ubase_t) -1) - phdr.raw_start)
        {
            return RT_ERROR;
        }

        raw_end = phdr.raw_start + (rt_ubase_t)phdr.raw_size;
        base_align = _tlsf_align_up(phdr.raw_start, TLSF_ALIGN_SIZE);
        end_align = _tlsf_align_down(raw_end, TLSF_ALIGN_SIZE);

        meta_bytes = TLSF_POOL_NODE_SIZE + (is_primary ? TLSF_CONTROL_SIZE : 0U);
        min_required = meta_bytes + 2U * TLSF_BLOCK_HEADER_OVERHEAD + TLSF_BLOCK_SIZE_MIN;
        if (end_align <= base_align || (end_align - base_align) < min_required)
        {
            return RT_ERROR;
        }

        pool_bytes = (rt_size_t)(end_align - (base_align + meta_bytes));
        expected_usable = _tlsf_align_down(pool_bytes - 2U * TLSF_BLOCK_HEADER_OVERHEAD, TLSF_ALIGN_SIZE);
        if (expected_usable < TLSF_BLOCK_SIZE_MIN ||
            expected_usable >= TLSF_BLOCK_SIZE_MAX ||
            phdr.pool_capacity != expected_usable + TLSF_BLOCK_HEADER_OVERHEAD)
        {
            return RT_ERROR;
        }

        /* Check non-overlap against all earlier pools in this backup stream */
        {
            rt_uint32_t prev_scan = (rt_uint32_t)sizeof(tlsf_backup_hdr_t);
            rt_uint32_t prev_idx;

            for (prev_idx = 0U; prev_idx < p_idx; ++prev_idx)
            {
                tlsf_backup_pool_hdr_t prev_phdr;
                rt_ubase_t prev_end;
                rt_uint32_t prev_b_idx;

                rt_memcpy(&prev_phdr, buf + prev_scan, sizeof(prev_phdr));
                prev_scan += (rt_uint32_t)sizeof(prev_phdr);
                prev_end = prev_phdr.raw_start + (rt_ubase_t)prev_phdr.raw_size;

                if (phdr.raw_start < prev_end && prev_phdr.raw_start < raw_end)
                {
                    return RT_ERROR;
                }

                for (prev_b_idx = 0U; prev_b_idx < prev_phdr.block_count; ++prev_b_idx)
                {
                    rt_uint32_t prev_tag;

                    rt_memcpy(&prev_tag, buf + prev_scan, sizeof(prev_tag));
                    prev_scan += (rt_uint32_t)sizeof(prev_tag);
                    if ((prev_tag & 1U) == 0U)
                    {
                        rt_uint32_t prev_comp;

                        rt_memcpy(&prev_comp, buf + prev_scan, sizeof(prev_comp));
                        prev_scan += (rt_uint32_t)RT_ALIGN((rt_uint32_t)sizeof(rt_uint32_t) + prev_comp,
                                                           (rt_uint32_t)RT_ALIGN_SIZE);
                    }
                }
            }
        }

        if (was_registered && is_primary)
        {
            if (heap->start_addr == RT_NULL ||
                (void *)phdr.raw_start != heap->start_addr ||
                phdr.raw_size != heap->primary_pool_size)
            {
                return RT_ERROR;
            }
        }

        {
            rt_bool_t overlaps;

            level = rt_hw_interrupt_disable();
            overlaps = _rt_tlsf_range_overlaps_other_locked(was_registered ? heap : RT_NULL,
                       phdr.raw_start,
                       raw_end);
            rt_hw_interrupt_enable(level);
            if (overlaps)
            {
                return RT_ERROR;
            }
        }

        if (is_primary)
        {
            ++primary_count;
            if (primary_count > 1U)
            {
                return RT_ERROR;
            }
            primary_ctrl = (tlsf_control_t *)(base_align + TLSF_POOL_NODE_SIZE);
            primary_raw_start = phdr.raw_start;
            primary_raw_size = phdr.raw_size;
        }

        if (phdr.raw_size > ((rt_size_t) -1) - sum_pool_size ||
            phdr.pool_capacity > ((rt_size_t) -1) - sum_usable)
        {
            return RT_ERROR;
        }
        sum_pool_size += phdr.raw_size;
        sum_usable += phdr.pool_capacity;

        if (is_retained)
        {
            const tlsf_pool_node_t *pool_node = (const tlsf_pool_node_t *)base_align;
            const tlsf_block_header_t *block;
            const tlsf_block_header_t *prev_block = RT_NULL;
            rt_size_t pool_span = 0U;
            rt_bool_t prev_free = RT_FALSE;

            if (phdr.block_count != 0U)
            {
                return RT_ERROR;
            }

            if (pool_node->magic != TLSF_POOL_MAGIC ||
                pool_node->raw_start != (void *)phdr.raw_start ||
                pool_node->raw_size != phdr.raw_size ||
                pool_node->pool_mem != (void *)(base_align + meta_bytes) ||
                pool_node->pool_bytes != pool_bytes ||
                pool_node->pool_capacity != phdr.pool_capacity ||
                (pool_node->is_primary != RT_FALSE) != (is_primary != RT_FALSE))
            {
                return RT_ERROR;
            }

            block = _tlsf_offset_to_block(pool_node->pool_mem, -(tlsfptr_t)TLSF_BLOCK_HEADER_OVERHEAD);
            for (;;)
            {
                rt_size_t bsize;
                rt_size_t charged;
                rt_bool_t is_free;
                rt_bool_t is_prev_free;

                if ((rt_ubase_t)&block->size < (base_align + meta_bytes) ||
                    (rt_ubase_t)&block->size > (end_align - TLSF_BLOCK_HEADER_OVERHEAD))
                {
                    return RT_ERROR;
                }

                bsize = _tlsf_block_size(block);
                is_free = _tlsf_block_is_free(block) ? RT_TRUE : RT_FALSE;
                is_prev_free = _tlsf_block_is_prev_free(block) ? RT_TRUE : RT_FALSE;

                if (is_prev_free != prev_free)
                {
                    return RT_ERROR;
                }
                if (prev_free && block->prev_phys_block != prev_block)
                {
                    return RT_ERROR;
                }

                if (bsize == 0U)
                {
                    if (is_free || pool_span != phdr.pool_capacity)
                    {
                        return RT_ERROR;
                    }
                    break;
                }

                if (bsize < TLSF_BLOCK_SIZE_MIN ||
                    bsize >= TLSF_BLOCK_SIZE_MAX ||
                    (bsize & (TLSF_ALIGN_SIZE - 1U)) != 0U)
                {
                    return RT_ERROR;
                }
                if (is_free && prev_free)
                {
                    return RT_ERROR;
                }
                if (phdr.pool_capacity - pool_span < TLSF_BLOCK_HEADER_OVERHEAD ||
                    bsize > (phdr.pool_capacity - pool_span - TLSF_BLOCK_HEADER_OVERHEAD))
                {
                    return RT_ERROR;
                }

                charged = bsize + TLSF_BLOCK_HEADER_OVERHEAD;
                if (!is_free)
                {
                    if (charged > ((rt_size_t) -1) - sum_used)
                    {
                        return RT_ERROR;
                    }
                    sum_used += charged;
                }

                pool_span += charged;
                prev_free = is_free;
                prev_block = block;
                block = _tlsf_block_next(block);
            }
        }
        else
        {
            rt_size_t pool_span = 0U;
            rt_bool_t prev_free = RT_FALSE;
            rt_uint32_t b_idx;

            if (phdr.block_count == 0U)
            {
                return RT_ERROR;
            }

            for (b_idx = 0U; b_idx < phdr.block_count; ++b_idx)
            {
                rt_uint32_t tag;
                rt_size_t bsize;
                rt_size_t charged;
                rt_bool_t is_free;

                if (size - scan < (rt_uint32_t)sizeof(tag))
                {
                    return RT_ERROR;
                }
                rt_memcpy(&tag, buf + scan, sizeof(tag));
                scan += (rt_uint32_t)sizeof(tag);

                if ((tag & 2U) != 0U)
                {
                    return RT_ERROR;
                }

                bsize = (rt_size_t)(tag & ~3U);
                is_free = (tag & 1U) ? RT_TRUE : RT_FALSE;

                if (bsize < TLSF_BLOCK_SIZE_MIN ||
                    bsize >= TLSF_BLOCK_SIZE_MAX ||
                    (bsize & (TLSF_ALIGN_SIZE - 1U)) != 0U)
                {
                    return RT_ERROR;
                }
                if (is_free && prev_free)
                {
                    return RT_ERROR;
                }
                if (phdr.pool_capacity - pool_span < TLSF_BLOCK_HEADER_OVERHEAD ||
                    bsize > (phdr.pool_capacity - pool_span - TLSF_BLOCK_HEADER_OVERHEAD))
                {
                    return RT_ERROR;
                }

                charged = bsize + TLSF_BLOCK_HEADER_OVERHEAD;
                pool_span += charged;

                if (!is_free)
                {
                    rt_uint32_t comp_len;
                    rt_uint32_t aligned_len;

                    if (size - scan <= (rt_uint32_t)sizeof(comp_len))
                    {
                        return RT_ERROR;
                    }
                    rt_memcpy(&comp_len, buf + scan, sizeof(comp_len));

                    if (comp_len == 0U ||
                        comp_len > (size - scan - (rt_uint32_t)sizeof(rt_uint32_t)) ||
                        (decompressor_cb == RT_NULL && (rt_size_t)comp_len != bsize) ||
                        comp_len > (0xFFFFFFFFU - (rt_uint32_t)sizeof(rt_uint32_t) -
                                    ((rt_uint32_t)RT_ALIGN_SIZE - 1U)))
                    {
                        return RT_ERROR;
                    }

                    aligned_len = (rt_uint32_t)RT_ALIGN((rt_uint32_t)sizeof(rt_uint32_t) + comp_len,
                                                        (rt_uint32_t)RT_ALIGN_SIZE);
                    if (size - scan < aligned_len)
                    {
                        return RT_ERROR;
                    }
                    scan += aligned_len;

                    if (charged > ((rt_size_t) -1) - sum_used)
                    {
                        return RT_ERROR;
                    }
                    sum_used += charged;
                    prev_free = RT_FALSE;
                }
                else
                {
                    prev_free = RT_TRUE;
                }
            }

            if (pool_span != phdr.pool_capacity)
            {
                return RT_ERROR;
            }
        }
    }

    if (primary_count != 1U ||
        primary_ctrl == RT_NULL ||
        scan != size ||
        sum_pool_size != hdr.pool_size ||
        sum_usable != hdr.total_usable_size ||
        sum_used != hdr.used_size)
    {
        return RT_ERROR;
    }

    /* Pass 2: Reconstruct control structure, pools, and idempotently register heap */
    if (!was_registered)
    {
        rt_memset(heap, 0, sizeof(*heap));
        rt_memcpy(heap->name, hdr.name, RT_NAME_MAX);
        rt_list_init(&heap->list);
    }
    heap->linked_to_sys_mem = hdr.linked_to_sys_mem ? RT_TRUE : RT_FALSE;

    _tlsf_control_construct(primary_ctrl);
    heap->tlsf_ctrl = primary_ctrl;
    heap->start_addr = (void *)primary_raw_start;
    rt_list_init(&heap->pool_list);

    offset = (rt_uint32_t)sizeof(tlsf_backup_hdr_t);
    for (p_idx = 0U; p_idx < hdr.pool_count; ++p_idx)
    {
        tlsf_backup_pool_hdr_t phdr;
        rt_bool_t is_primary;
        rt_bool_t is_retained;
        rt_ubase_t base_align;
        rt_ubase_t end_align;
        rt_size_t meta_bytes;
        tlsf_pool_node_t *pool_node;
        void *pool_mem;
        rt_size_t pool_bytes;
        tlsf_block_header_t *block;

        rt_memcpy(&phdr, buf + offset, sizeof(phdr));
        offset += (rt_uint32_t)sizeof(phdr);

        is_primary = (phdr.flags & TLSF_BKP_POOL_PRIMARY) ? RT_TRUE : RT_FALSE;
        is_retained = (phdr.flags & TLSF_BKP_POOL_RETAINED) ? RT_TRUE : RT_FALSE;

        base_align = _tlsf_align_up(phdr.raw_start, TLSF_ALIGN_SIZE);
        end_align = _tlsf_align_down(phdr.raw_start + (rt_ubase_t)phdr.raw_size, TLSF_ALIGN_SIZE);
        meta_bytes = TLSF_POOL_NODE_SIZE + (is_primary ? TLSF_CONTROL_SIZE : 0U);

        pool_node = (tlsf_pool_node_t *)base_align;
        pool_mem = (void *)(base_align + meta_bytes);
        pool_bytes = (rt_size_t)(end_align - (rt_ubase_t)pool_mem);

        if (is_retained)
        {
            rt_list_init(&pool_node->list);
            rt_list_insert_before(&heap->pool_list, &pool_node->list);

            block = _tlsf_offset_to_block(pool_mem, -(tlsfptr_t)TLSF_BLOCK_HEADER_OVERHEAD);
            while (!_tlsf_block_is_last(block))
            {
                if (_tlsf_block_is_free(block))
                {
                    _tlsf_block_insert(primary_ctrl, block);
                }
                block = _tlsf_block_next(block);
            }
        }
        else
        {
            tlsf_block_header_t *prev_block = RT_NULL;
            rt_bool_t prev_free = RT_FALSE;
            rt_uint32_t b_idx;

            pool_node->magic = TLSF_POOL_MAGIC;
            rt_list_init(&pool_node->list);
            pool_node->raw_start = (void *)phdr.raw_start;
            pool_node->raw_size = phdr.raw_size;
            pool_node->pool_mem = pool_mem;
            pool_node->pool_bytes = pool_bytes;
            pool_node->pool_capacity = phdr.pool_capacity;
            pool_node->is_primary = is_primary;
            rt_list_insert_before(&heap->pool_list, &pool_node->list);

            block = _tlsf_offset_to_block(pool_mem, -(tlsfptr_t)TLSF_BLOCK_HEADER_OVERHEAD);
            for (b_idx = 0U; b_idx < phdr.block_count; ++b_idx)
            {
                rt_uint32_t tag;
                rt_size_t bsize;
                rt_bool_t is_free;

                rt_memcpy(&tag, buf + offset, sizeof(tag));
                offset += (rt_uint32_t)sizeof(tag);

                bsize = (rt_size_t)(tag & ~3U);
                is_free = (tag & 1U) ? RT_TRUE : RT_FALSE;

                if (prev_free)
                {
                    block->prev_phys_block = prev_block;
                }
                block->size = bsize |
                              (is_free ? TLSF_BLOCK_FREE_BIT : 0U) |
                              (prev_free ? TLSF_BLOCK_PREV_FREE_BIT : 0U);

                if (!is_free)
                {
                    rt_uint32_t comp_len;
                    rt_uint32_t wr_len;
                    rt_uint32_t aligned_len;

                    rt_memcpy(&comp_len, buf + offset, sizeof(comp_len));
                    aligned_len = (rt_uint32_t)RT_ALIGN((rt_uint32_t)sizeof(rt_uint32_t) + comp_len,
                                                        (rt_uint32_t)RT_ALIGN_SIZE);

                    wr_len = _tlsf_restore_copy(_tlsf_block_to_ptr(block),
                                                buf + offset + sizeof(rt_uint32_t),
                                                comp_len,
                                                bsize,
                                                decompressor_cb);
                    if ((rt_size_t)wr_len != bsize)
                    {
                        level = rt_hw_interrupt_disable();
                        heap->magic = 0U;
                        heap->tlsf_ctrl = RT_NULL;
                        rt_list_init(&heap->pool_list);
                        heap->pool_size = 0U;
                        heap->total_usable_size = 0U;
                        heap->used_size = 0U;
                        heap->actual_used_size = 0U;
                        rt_hw_interrupt_enable(level);
                        return RT_ERROR;
                    }
                    offset += aligned_len;
                    prev_free = RT_FALSE;
                }
                else
                {
                    _tlsf_block_insert(primary_ctrl, block);
                    prev_free = RT_TRUE;
                }

                prev_block = block;
                block = _tlsf_block_next(block);
            }

            /* Restore trailing busy sentinel block */
            if (prev_free)
            {
                block->prev_phys_block = prev_block;
            }
            block->size = prev_free ? TLSF_BLOCK_PREV_FREE_BIT : 0U;
        }
    }

    heap->primary_pool_size = primary_raw_size;
    heap->pool_size = hdr.pool_size;
    heap->total_usable_size = hdr.total_usable_size;
    heap->used_size = hdr.used_size;
    heap->max_used_size = hdr.max_used_size;
    heap->actual_used_size = hdr.actual_used_size;
    heap->max_actual_used_size = hdr.max_actual_used_size;

#ifdef RT_USING_TLSF
    if (heap == &s_sys_tlsf_heap)
    {
        s_sys_tlsf_heap.linked_to_sys_mem = RT_TRUE;
        s_sys_heap_end = (void *)(primary_raw_start + (rt_ubase_t)primary_raw_size);
    }
#endif

    if (!was_registered)
    {
        rt_sem_init(&heap->lock, heap->name, 1, RT_IPC_FLAG_FIFO);
        level = rt_hw_interrupt_disable();
        heap->magic = RT_TLSF_HEAP_MAGIC;
        rt_list_insert_before(&s_tlsf_heap_list, &heap->list);
        rt_hw_interrupt_enable(level);
    }
    else
    {
        level = rt_hw_interrupt_disable();
        heap->magic = RT_TLSF_HEAP_MAGIC;
        rt_hw_interrupt_enable(level);
    }

    return RT_EOK;
}
RTM_EXPORT(rt_tlsf_restore);

rt_err_t rt_tlsf_dump_filtered(struct rt_tlsf_heap  *heap,
                               rt_mem_dump_cb_t      dump_cb,
                               void                 *user_data,
                               rt_tlsf_pool_filter_t pool_filter,
                               void                 *filter_data,
                               rt_uint32_t          *dump_size,
                               rt_uint32_t          *actual_size)
{
    rt_list_t *node;
    rt_uint32_t total_dump = 0U;
    rt_uint32_t total_actual = 0U;

    if (heap == RT_NULL || heap->magic != RT_TLSF_HEAP_MAGIC || dump_cb == RT_NULL)
    {
        return RT_ERROR;
    }

    if (dump_size != RT_NULL)
    {
        *dump_size = 0U;
    }
    if (actual_size != RT_NULL)
    {
        *actual_size = 0U;
    }

    for (node = heap->pool_list.next; node != &heap->pool_list; node = node->next)
    {
        const tlsf_pool_node_t *pool = rt_list_entry(node, tlsf_pool_node_t, list);
        rt_ubase_t base_align;
        rt_ubase_t pool_start;
        rt_ubase_t pool_end;
        rt_uint32_t meta_len;
        rt_uint32_t cb_actual = 0U;
        rt_uint32_t ret_size;
        tlsf_block_header_t *block;

        if (pool->magic != TLSF_POOL_MAGIC ||
            pool->raw_start == RT_NULL ||
            pool->raw_size == 0U ||
            pool->pool_mem == RT_NULL ||
            pool->pool_capacity == 0U)
        {
            return RT_ERROR;
        }

        if (pool_filter != RT_NULL && !pool_filter(pool->raw_start, pool->raw_size, filter_data))
        {
            continue;
        }

        base_align = _tlsf_align_up((rt_ubase_t)pool->raw_start, TLSF_ALIGN_SIZE);
        pool_start = (rt_ubase_t)pool->pool_mem;
        if (pool_start <= base_align ||
            (rt_ubase_t)pool->pool_capacity > ((rt_ubase_t) -1) - pool_start)
        {
            return RT_ERROR;
        }
        pool_end = pool_start + (rt_ubase_t)pool->pool_capacity;
        meta_len = (rt_uint32_t)(pool_start - base_align);

        /* Dump pool descriptor and control table */
        ret_size = dump_cb((rt_uint32_t)base_align,
                           meta_len,
                           user_data,
                           (actual_size != RT_NULL) ? &cb_actual : RT_NULL);
        total_dump += ret_size;
        total_actual += cb_actual;
        if (dump_size != RT_NULL)
        {
            *dump_size = total_dump;
        }
        if (actual_size != RT_NULL)
        {
            *actual_size = total_actual;
        }
        if (ret_size < meta_len)
        {
            return RT_EFULL;
        }

        /* Walk physical blocks within validated pool bounds and dump headers + used payloads */
        block = _tlsf_offset_to_block(pool->pool_mem, -(tlsfptr_t)TLSF_BLOCK_HEADER_OVERHEAD);
        for (;;)
        {
            const rt_ubase_t hdr_addr = (rt_ubase_t)&block->size;
            rt_size_t remaining;
            rt_size_t bsize;
            rt_uint32_t len;

            if (hdr_addr < pool_start || hdr_addr > pool_end ||
                ((hdr_addr - pool_start) & (TLSF_ALIGN_SIZE - 1U)) != 0U)
            {
                return RT_ERROR;
            }
            if (_tlsf_block_is_last(block))
            {
                if (hdr_addr != pool_end)
                {
                    return RT_ERROR;
                }
                /* Dump trailing busy sentinel block header */
                cb_actual = 0U;
                ret_size = dump_cb((rt_uint32_t)hdr_addr,
                                   (rt_uint32_t)TLSF_BLOCK_HEADER_OVERHEAD,
                                   user_data,
                                   (actual_size != RT_NULL) ? &cb_actual : RT_NULL);
                total_dump += ret_size;
                total_actual += cb_actual;
                if (dump_size != RT_NULL)
                {
                    *dump_size = total_dump;
                }
                if (actual_size != RT_NULL)
                {
                    *actual_size = total_actual;
                }
                if (ret_size < (rt_uint32_t)TLSF_BLOCK_HEADER_OVERHEAD)
                {
                    return RT_EFULL;
                }
                break;
            }

            remaining = (rt_size_t)(pool_end - hdr_addr);
            bsize = _tlsf_block_size(block);
            if (bsize < TLSF_BLOCK_SIZE_MIN ||
                (bsize & (TLSF_ALIGN_SIZE - 1U)) != 0U ||
                remaining <= TLSF_BLOCK_HEADER_OVERHEAD ||
                bsize > remaining - TLSF_BLOCK_HEADER_OVERHEAD)
            {
                return RT_ERROR;
            }

            if (!_tlsf_block_is_free(block) || bsize == TLSF_BLOCK_SIZE_MIN)
            {
                len = (rt_uint32_t)(TLSF_BLOCK_HEADER_OVERHEAD + bsize);
            }
            else
            {
                /* Dump free-list header fields, skipping unused middle body */
                len = (rt_uint32_t)TLSF_BLOCK_SIZE_MIN;
                if (len > remaining)
                {
                    return RT_ERROR;
                }
            }

            cb_actual = 0U;
            ret_size = dump_cb((rt_uint32_t)hdr_addr,
                               len,
                               user_data,
                               (actual_size != RT_NULL) ? &cb_actual : RT_NULL);
            total_dump += ret_size;
            total_actual += cb_actual;
            if (dump_size != RT_NULL)
            {
                *dump_size = total_dump;
            }
            if (actual_size != RT_NULL)
            {
                *actual_size = total_actual;
            }
            if (ret_size < len)
            {
                return RT_EFULL;
            }

            if (_tlsf_block_is_free(block) && bsize > TLSF_BLOCK_SIZE_MIN)
            {
                /* Preserve next block's prev_phys_block back-pointer stored at the tail of this free block */
                const rt_ubase_t tail_addr = hdr_addr + bsize;
                const rt_uint32_t tail_len = (rt_uint32_t)sizeof(tlsf_block_header_t *);

                cb_actual = 0U;
                ret_size = dump_cb((rt_uint32_t)tail_addr,
                                   tail_len,
                                   user_data,
                                   (actual_size != RT_NULL) ? &cb_actual : RT_NULL);
                total_dump += ret_size;
                total_actual += cb_actual;
                if (dump_size != RT_NULL)
                {
                    *dump_size = total_dump;
                }
                if (actual_size != RT_NULL)
                {
                    *actual_size = total_actual;
                }
                if (ret_size < tail_len)
                {
                    return RT_EFULL;
                }
            }

            block = _tlsf_block_next(block);
        }
    }

    return RT_EOK;
}
RTM_EXPORT(rt_tlsf_dump_filtered);

rt_err_t rt_tlsf_dump(struct rt_tlsf_heap *heap,
                      rt_mem_dump_cb_t     dump_cb,
                      void                *user_data,
                      rt_uint32_t         *dump_size,
                      rt_uint32_t         *actual_size)
{
    return rt_tlsf_dump_filtered(heap, dump_cb, user_data, RT_NULL, RT_NULL, dump_size, actual_size);
}
RTM_EXPORT(rt_tlsf_dump);

#ifdef RT_USING_FINSH
#include <finsh.h>

typedef struct tlsf_heap_snap
{
    char      name[RT_NAME_MAX + 1];
    rt_size_t pool_size;
    rt_size_t total_usable_size;
    rt_size_t used_size;
    rt_size_t max_used_size;
} tlsf_heap_snap_t;

void list_tlsf(void)
{
    tlsf_heap_snap_t snaps[8];
    rt_size_t skip = 0U;
    rt_bool_t has_more = RT_TRUE;

    rt_kprintf("name     pool_size  usable     used       max_used   available\n");
    rt_kprintf("-------- ---------- ---------- ---------- ---------- ----------\n");

    while (has_more)
    {
        rt_list_t *node;
        rt_base_t level;
        rt_size_t seen = 0U;
        rt_size_t count = 0U;
        rt_size_t i;

        has_more = RT_FALSE;

        level = rt_hw_interrupt_disable();
        for (node = s_tlsf_heap_list.next; node != &s_tlsf_heap_list; node = node->next)
        {
            const struct rt_tlsf_heap *heap = rt_list_entry(node, struct rt_tlsf_heap, list);

            if (heap->magic != RT_TLSF_HEAP_MAGIC)
            {
                continue;
            }
            if (seen < skip)
            {
                ++seen;
                continue;
            }
            if (count >= (sizeof(snaps) / sizeof(snaps[0])))
            {
                has_more = RT_TRUE;
                break;
            }

            rt_memcpy(snaps[count].name, heap->name, RT_NAME_MAX);
            snaps[count].name[RT_NAME_MAX] = '\0';
            snaps[count].pool_size = heap->pool_size;
            snaps[count].total_usable_size = heap->total_usable_size;
            snaps[count].used_size = heap->used_size;
            snaps[count].max_used_size = heap->max_used_size;
            ++count;
            ++seen;
        }
        rt_hw_interrupt_enable(level);

        skip += count;

        for (i = 0U; i < count; ++i)
        {
            const rt_size_t avail = (snaps[i].total_usable_size >= snaps[i].used_size) ?
                                    (snaps[i].total_usable_size - snaps[i].used_size) : 0U;
            (void)avail;
            rt_kprintf("%-*.*s %-10lu %-10lu %-10lu %-10lu %-10lu\n",
                       RT_NAME_MAX, RT_NAME_MAX, snaps[i].name,
                       (unsigned long)snaps[i].pool_size,
                       (unsigned long)snaps[i].total_usable_size,
                       (unsigned long)snaps[i].used_size,
                       (unsigned long)snaps[i].max_used_size,
                       (unsigned long)avail);
        }
    }
}
MSH_CMD_EXPORT(list_tlsf, list TLSF memory heap status);
#endif /* RT_USING_FINSH */

/* ========================================================================== */
/* System Heap Adapter (enabled when Dynamic Memory Management selects TLSF)  */
/* ========================================================================== */

#ifdef RT_USING_TLSF

__ROM_USED void rt_system_heap_init(void *begin_addr, void *end_addr)
{
    rt_ubase_t begin = (rt_ubase_t)begin_addr;
    rt_ubase_t end = (rt_ubase_t)end_addr;
    rt_err_t err;

    RT_DEBUG_NOT_IN_INTERRUPT;

    if (end <= begin)
    {
        rt_kprintf("tlsf init, error begin address 0x%lx, and end address 0x%lx\n",
                   (unsigned long)begin, (unsigned long)end);
        return;
    }

    err = rt_tlsf_init(&s_sys_tlsf_heap, "heap", begin_addr, (rt_size_t)(end - begin));
    if (err != RT_EOK)
    {
        rt_kprintf("tlsf init failed (%d), begin 0x%lx, end 0x%lx\n",
                   (int)err, (unsigned long)begin, (unsigned long)end);
        return;
    }

    s_sys_tlsf_heap.linked_to_sys_mem = RT_TRUE;
    s_sys_heap_end = end_addr;
}

rt_err_t rt_system_heap_add_pool(void *begin_addr, void *end_addr)
{
    rt_ubase_t begin = (rt_ubase_t)begin_addr;
    rt_ubase_t end = (rt_ubase_t)end_addr;

    if (end <= begin || s_sys_tlsf_heap.magic != RT_TLSF_HEAP_MAGIC)
    {
        return -RT_EINVAL;
    }

    return rt_tlsf_add_pool(&s_sys_tlsf_heap, begin_addr, (rt_size_t)(end - begin));
}
RTM_EXPORT(rt_system_heap_add_pool);

rt_err_t rt_tlsf_add_to_sys(struct rt_tlsf_heap *heap)
{
    rt_base_t level;

    if (heap == RT_NULL)
    {
        return -RT_EINVAL;
    }

    level = rt_hw_interrupt_disable();
    if (heap->magic != RT_TLSF_HEAP_MAGIC)
    {
        rt_hw_interrupt_enable(level);
        return -RT_EINVAL;
    }
    heap->linked_to_sys_mem = RT_TRUE;
    rt_hw_interrupt_enable(level);

    return RT_EOK;
}
RTM_EXPORT(rt_tlsf_add_to_sys);

rt_err_t rt_tlsf_remove_from_sys(struct rt_tlsf_heap *heap)
{
    rt_base_t level;

    if (heap == RT_NULL || heap == &s_sys_tlsf_heap)
    {
        return -RT_EINVAL;
    }

    level = rt_hw_interrupt_disable();
    if (heap->magic != RT_TLSF_HEAP_MAGIC)
    {
        rt_hw_interrupt_enable(level);
        return -RT_EINVAL;
    }
    if (heap->linked_to_sys_mem && (heap->used_size != 0U || heap->in_flight != 0U))
    {
        rt_hw_interrupt_enable(level);
        return -RT_EBUSY;
    }
    heap->linked_to_sys_mem = RT_FALSE;
    rt_hw_interrupt_enable(level);

    return RT_EOK;
}
RTM_EXPORT(rt_tlsf_remove_from_sys);

static void *_rt_sys_tlsf_malloc_with_caller(rt_size_t size, rt_ubase_t ret_addr)
{
    void *ptr;

    if (s_sys_tlsf_heap.magic != RT_TLSF_HEAP_MAGIC || size == 0U)
    {
        return RT_NULL;
    }

    ptr = _rt_tlsf_alloc_internal(&s_sys_tlsf_heap, RT_ALIGN_SIZE, size, ret_addr);
    if (ptr == RT_NULL)
    {
        /* Try all secondary TLSF heaps linked to system memory without a fixed count limit */
        rt_list_t *node;
        rt_base_t level = rt_hw_interrupt_disable();

        node = s_tlsf_heap_list.next;
        while (node != &s_tlsf_heap_list)
        {
            struct rt_tlsf_heap *candidate = rt_list_entry(node, struct rt_tlsf_heap, list);

            if (candidate == &s_sys_tlsf_heap ||
                !candidate->linked_to_sys_mem ||
                candidate->magic != RT_TLSF_HEAP_MAGIC)
            {
                node = node->next;
                continue;
            }

            /* Pin candidate in s_tlsf_heap_list so rt_tlsf_detach() cannot unlink it mid-allocation */
            ++candidate->in_flight;
            rt_hw_interrupt_enable(level);

            ptr = _rt_tlsf_alloc_internal(candidate, RT_ALIGN_SIZE, size, ret_addr);

            level = rt_hw_interrupt_disable();
            node = candidate->list.next;
            RT_ASSERT(candidate->in_flight > 0U);
            --candidate->in_flight;

            if (ptr != RT_NULL)
            {
                break;
            }
        }
        rt_hw_interrupt_enable(level);
    }

    return ptr;
}

__ROM_USED void *rt_malloc(rt_size_t size)
{
    void *ptr = _rt_sys_tlsf_malloc_with_caller(size, TLSF_RET_ADDR);

    if (ptr != RT_NULL)
    {
        RT_OBJECT_HOOK_CALL(s_rt_malloc_hook, (ptr, size));
    }

    return ptr;
}
RTM_EXPORT(rt_malloc);

__ROM_USED void rt_free(void *rmem)
{
    struct rt_tlsf_heap *heap;

    if (rmem == RT_NULL)
    {
        return;
    }

    RT_OBJECT_HOOK_CALL(s_rt_free_hook, (rmem));

    /* Fast path: single range check when primary system heap has one pool */
    if ((rt_ubase_t)rmem >= (rt_ubase_t)s_sys_tlsf_heap.start_addr &&
        (rt_ubase_t)rmem < (rt_ubase_t)s_sys_heap_end &&
        s_sys_tlsf_heap.magic == RT_TLSF_HEAP_MAGIC)
    {
        rt_tlsf_heap_free(&s_sys_tlsf_heap, rmem);
        return;
    }

    heap = _rt_tlsf_find_and_pin_heap_by_ptr(rmem);
    RT_ASSERT(heap != RT_NULL);
    if (heap != RT_NULL)
    {
        rt_tlsf_heap_free(heap, rmem);
        _rt_tlsf_unpin_heap(heap);
    }
}
RTM_EXPORT(rt_free);

__ROM_USED void *rt_realloc(void *rmem, rt_size_t newsize)
{
    struct rt_tlsf_heap *heap;
    void *new_ptr;
    const rt_ubase_t ret_addr = TLSF_RET_ADDR;

    if (rmem == RT_NULL)
    {
        new_ptr = _rt_sys_tlsf_malloc_with_caller(newsize, ret_addr);
        if (new_ptr != RT_NULL)
        {
            RT_OBJECT_HOOK_CALL(s_rt_malloc_hook, (new_ptr, newsize));
        }
        return new_ptr;
    }

    if (newsize == 0U)
    {
        rt_free(rmem);
        return RT_NULL;
    }

    heap = _rt_tlsf_find_and_pin_heap_by_ptr(rmem);
    RT_ASSERT(heap != RT_NULL);
    if (heap == RT_NULL)
    {
        return RT_NULL;
    }

    new_ptr = _rt_tlsf_realloc_internal(heap, rmem, newsize, ret_addr);
    if (new_ptr != RT_NULL)
    {
        _rt_tlsf_unpin_heap(heap);
        RT_OBJECT_HOOK_CALL(s_rt_free_hook, (rmem));
        RT_OBJECT_HOOK_CALL(s_rt_malloc_hook, (new_ptr, newsize));
        return new_ptr;
    }

    if (heap == &s_sys_tlsf_heap || heap->linked_to_sys_mem)
    {
        rt_bool_t valid_block = RT_FALSE;
        rt_size_t oldsize = 0U;

        if (rt_sem_take(&heap->lock, RT_WAITING_FOREVER) == RT_EOK)
        {
            if (_rt_tlsf_validate_used_block_locked(heap, rmem))
            {
                valid_block = RT_TRUE;
                oldsize = rt_tlsf_size(rmem);
            }
            rt_sem_release(&heap->lock);
        }

        if (valid_block)
        {
            /* Fallback across other system-linked TLSF heaps */
            new_ptr = _rt_sys_tlsf_malloc_with_caller(newsize, ret_addr);
            if (new_ptr != RT_NULL)
            {
                const rt_size_t copysize = (newsize < oldsize) ? newsize : oldsize;
                rt_memcpy(new_ptr, rmem, copysize);
                RT_OBJECT_HOOK_CALL(s_rt_free_hook, (rmem));
                rt_tlsf_heap_free(heap, rmem);
                RT_OBJECT_HOOK_CALL(s_rt_malloc_hook, (new_ptr, newsize));
            }
        }
    }

    _rt_tlsf_unpin_heap(heap);
    return new_ptr;
}
RTM_EXPORT(rt_realloc);

__ROM_USED void *rt_calloc(rt_size_t count, rt_size_t size)
{
    void *ptr;
    rt_size_t total_size;

    if (count == 0U || size == 0U)
    {
        return RT_NULL;
    }
    if (count > ((rt_size_t) -1) / size)
    {
        return RT_NULL;
    }

    total_size = count * size;
    ptr = _rt_sys_tlsf_malloc_with_caller(total_size, TLSF_RET_ADDR);
    if (ptr != RT_NULL)
    {
        rt_memset(ptr, 0, total_size);
        RT_OBJECT_HOOK_CALL(s_rt_malloc_hook, (ptr, total_size));
    }

    return ptr;
}
RTM_EXPORT(rt_calloc);

rt_size_t rt_mem_size(void *rmem)
{
    return rt_tlsf_size(rmem);
}
RTM_EXPORT(rt_mem_size);

__ROM_USED void rt_memory_info(rt_uint32_t *total,
                               rt_uint32_t *used,
                               rt_uint32_t *max_used)
{
    rt_tlsf_info(&s_sys_tlsf_heap, total, used, max_used);
}
RTM_EXPORT(rt_memory_info);

__ROM_USED rt_uint32_t rt_mem_available_size(void)
{
    return rt_tlsf_available_size(&s_sys_tlsf_heap);
}

__ROM_USED rt_uint32_t rt_mem_base(void)
{
    return (rt_uint32_t)(rt_ubase_t)s_sys_tlsf_heap.start_addr;
}

__ROM_USED rt_uint32_t rt_mem_tail(void)
{
    return (rt_uint32_t)(rt_ubase_t)s_sys_heap_end;
}

__ROM_USED rt_uint32_t rt_mem_header_size(void)
{
    return (rt_uint32_t)(TLSF_BLOCK_HEADER_OVERHEAD + TLSF_TRACE_HDR_SIZE);
}

__ROM_USED rt_uint8_t rt_mem_is_sysheap(void *ptr)
{
    rt_base_t level;
    rt_list_t *node;
    rt_uint8_t is_sys = 0U;

    if (ptr == RT_NULL)
    {
        return 0U;
    }

    level = rt_hw_interrupt_disable();
    if (s_sys_tlsf_heap.magic == RT_TLSF_HEAP_MAGIC &&
        _rt_tlsf_ptr_in_heap_locked(&s_sys_tlsf_heap, ptr))
    {
        is_sys = 1U;
    }
    else
    {
        for (node = s_tlsf_heap_list.next; node != &s_tlsf_heap_list; node = node->next)
        {
            const struct rt_tlsf_heap *heap = rt_list_entry(node, struct rt_tlsf_heap, list);
            if (heap->linked_to_sys_mem && _rt_tlsf_ptr_in_heap_locked(heap, ptr))
            {
                is_sys = 1U;
                break;
            }
        }
    }
    rt_hw_interrupt_enable(level);

    return is_sys;
}

__ROM_USED rt_uint32_t rt_mem_ret_addr_offset(void)
{
#ifdef RT_USING_MEMTRACE
    return (rt_uint32_t)(TLSF_TRACE_HDR_SIZE - (rt_ubase_t)(&((tlsf_trace_hdr_t *)0)->ret_addr));
#else
    return 0U;
#endif
}

__ROM_USED rt_err_t rt_mem_backup(rt_uint8_t *buf,
                                  rt_uint32_t max_size,
                                  rt_uint32_t *used_size,
                                  rt_compressor_cb_t compressor_cb)
{
    return rt_tlsf_backup(&s_sys_tlsf_heap, buf, max_size, used_size, compressor_cb);
}

__ROM_USED rt_err_t rt_mem_restore(void *instance,
                                   rt_uint8_t *buf,
                                   rt_uint32_t size,
                                   rt_compressor_cb_t decompressor_cb)
{
    return rt_tlsf_restore(instance, buf, size, decompressor_cb);
}

__ROM_USED rt_err_t rt_mem_dump(rt_mem_dump_cb_t dump_cb,
                                void *user_data,
                                rt_uint32_t *dump_size,
                                rt_uint32_t *actual_size)
{
    return rt_tlsf_dump(&s_sys_tlsf_heap, dump_cb, user_data, dump_size, actual_size);
}

rt_uint32_t used_sram_size(void)
{
    rt_base_t level;
    rt_size_t used;

    level = rt_hw_interrupt_disable();
    used = s_sys_tlsf_heap.actual_used_size;
    rt_hw_interrupt_enable(level);

    return (rt_uint32_t)used;
}

rt_uint32_t max_sram_size(void)
{
    rt_base_t level;
    rt_size_t total;

    level = rt_hw_interrupt_disable();
    total = s_sys_tlsf_heap.total_usable_size;
    rt_hw_interrupt_enable(level);

    return (rt_uint32_t)total;
}

#ifdef RT_USING_FINSH
__ROM_USED void list_mem(void)
{
    rt_base_t level;
    rt_size_t total;
    rt_size_t used;
    rt_size_t max_used;
    rt_size_t actual_used;
    rt_size_t max_actual_used;

    level = rt_hw_interrupt_disable();
    total = s_sys_tlsf_heap.total_usable_size;
    used = s_sys_tlsf_heap.used_size;
    max_used = s_sys_tlsf_heap.max_used_size;
    actual_used = s_sys_tlsf_heap.actual_used_size;
    max_actual_used = s_sys_tlsf_heap.max_actual_used_size;
    rt_hw_interrupt_enable(level);

    (void)total;
    (void)used;
    (void)max_used;
    (void)actual_used;
    (void)max_actual_used;
    rt_kprintf("total memory: %lu ", (unsigned long)total);
    rt_kprintf("used memory : %lu ", (unsigned long)used);
    rt_kprintf("maximum allocated memory: %lu\n", (unsigned long)max_used);
    rt_kprintf("actual used memory : %lu ", (unsigned long)actual_used);
    rt_kprintf("maximum actual allocated memory: %lu\n", (unsigned long)max_actual_used);
}
MSH_CMD_EXPORT(list_mem, list memory usage information);

#ifdef RT_USING_MEMTRACE
__ROM_USED int memcheck(void)
{
    rt_err_t err = rt_tlsf_check(&s_sys_tlsf_heap);
    if (err != RT_EOK)
    {
        rt_kprintf("TLSF memory check failed (%d)\n", (int)err);
        return -1;
    }
    return 0;
}
MSH_CMD_EXPORT(memcheck, check memory data);

typedef struct tlsf_trace_snap
{
    rt_ubase_t addr;
    rt_size_t  bsize;
    rt_ubase_t ret_addr;
    rt_tick_t  tick;
#ifdef RT_MEM_RECORD_THREAD_NAME
    char       thread[4];
#endif
    rt_uint8_t is_free;
    rt_uint8_t magic_ok;
} tlsf_trace_snap_t;

__ROM_USED int memtrace(int argc, char **argv)
{
    tlsf_trace_snap_t snaps[8];
    rt_size_t pool_idx = 0U;

    (void)argc;
    (void)argv;

    if (s_sys_tlsf_heap.magic != RT_TLSF_HEAP_MAGIC)
    {
        rt_kprintf("TLSF system heap not initialized\n");
        return -1;
    }

    list_mem();
    rt_kprintf("\n--tlsf memory item information --\n");

    for (;;)
    {
        rt_size_t block_skip = 0U;
        rt_bool_t pool_header_printed = RT_FALSE;

        for (;;)
        {
            rt_list_t *node;
            rt_size_t cur_pool = 0U;
            const tlsf_pool_node_t *pool = RT_NULL;
            rt_ubase_t pool_raw_start = 0U;
            rt_size_t pool_raw_size = 0U;
            rt_size_t count = 0U;
            rt_bool_t has_more = RT_FALSE;
            rt_bool_t corrupt = RT_FALSE;
            rt_size_t i;

            if (rt_sem_take(&s_sys_tlsf_heap.lock, RT_WAITING_FOREVER) != RT_EOK)
            {
                return -1;
            }

            if (s_sys_tlsf_heap.magic != RT_TLSF_HEAP_MAGIC)
            {
                rt_sem_release(&s_sys_tlsf_heap.lock);
                return -1;
            }

            for (node = s_sys_tlsf_heap.pool_list.next;
                 node != &s_sys_tlsf_heap.pool_list;
                 node = node->next)
            {
                if (cur_pool == pool_idx)
                {
                    pool = rt_list_entry(node, tlsf_pool_node_t, list);
                    break;
                }
                ++cur_pool;
            }

            if (pool == RT_NULL)
            {
                rt_sem_release(&s_sys_tlsf_heap.lock);
                return 0;
            }

            if (pool->magic != TLSF_POOL_MAGIC ||
                pool->pool_mem == RT_NULL ||
                pool->pool_bytes < (2U * TLSF_BLOCK_HEADER_OVERHEAD + TLSF_BLOCK_SIZE_MIN) ||
                (rt_ubase_t)pool->pool_mem > ((rt_ubase_t) -1) - pool->pool_bytes)
            {
                corrupt = RT_TRUE;
            }
            else
            {
                const rt_ubase_t pool_start = (rt_ubase_t)pool->pool_mem;
                const rt_ubase_t pool_end = pool_start + pool->pool_bytes;
                const rt_ubase_t payload_limit = pool_end - TLSF_BLOCK_HEADER_OVERHEAD;
                const rt_size_t max_steps = pool->pool_bytes /
                                            (TLSF_BLOCK_HEADER_OVERHEAD + TLSF_BLOCK_SIZE_MIN) + 1U;
                tlsf_block_header_t *block = _tlsf_offset_to_block(pool->pool_mem,
                                             -(tlsfptr_t)TLSF_BLOCK_HEADER_OVERHEAD);
                rt_size_t seen = 0U;
                rt_size_t steps = 0U;

                pool_raw_start = (rt_ubase_t)pool->raw_start;
                pool_raw_size = pool->raw_size;

                while (!_tlsf_block_is_last(block))
                {
                    const rt_size_t bsize = _tlsf_block_size(block);
                    const int is_free = _tlsf_block_is_free(block);
                    const rt_ubase_t payload_addr = (rt_ubase_t)_tlsf_block_to_ptr(block);

                    if (++steps > max_steps ||
                        bsize < TLSF_BLOCK_SIZE_MIN ||
                        bsize >= TLSF_BLOCK_SIZE_MAX ||
                        (bsize & (TLSF_ALIGN_SIZE - 1U)) != 0U ||
                        payload_addr < (pool_start + TLSF_BLOCK_HEADER_OVERHEAD) ||
                        payload_addr > payload_limit ||
                        bsize > (payload_limit - payload_addr))
                    {
                        corrupt = RT_TRUE;
                        break;
                    }

                    if (seen >= block_skip)
                    {
                        if (count >= (sizeof(snaps) / sizeof(snaps[0])))
                        {
                            has_more = RT_TRUE;
                            break;
                        }

                        snaps[count].addr = (rt_ubase_t)&block->size;
                        snaps[count].bsize = bsize;
                        snaps[count].is_free = is_free ? 1U : 0U;
                        snaps[count].ret_addr = 0U;
                        snaps[count].tick = 0U;
                        snaps[count].magic_ok = 0U;
#ifdef RT_MEM_RECORD_THREAD_NAME
                        rt_memset(snaps[count].thread, ' ', sizeof(snaps[count].thread));
#endif
                        if (!is_free && bsize >= TLSF_TRACE_HDR_SIZE)
                        {
                            const tlsf_trace_hdr_t *thdr = (const tlsf_trace_hdr_t *)payload_addr;
                            snaps[count].ret_addr = thdr->ret_addr;
                            snaps[count].tick = thdr->tick;
                            snaps[count].magic_ok = (thdr->magic == TLSF_TRACE_MAGIC) ? 1U : 0U;
#ifdef RT_MEM_RECORD_THREAD_NAME
                            rt_memcpy(snaps[count].thread, thdr->thread, sizeof(snaps[count].thread));
#endif
                        }
                        ++count;
                    }
                    ++seen;
                    block = _tlsf_block_next(block);
                }
            }

            rt_sem_release(&s_sys_tlsf_heap.lock);

            if (!pool_header_printed)
            {
                rt_kprintf("pool: [0x%08lx - 0x%08lx]\n",
                           (unsigned long)pool_raw_start,
                           (unsigned long)(pool_raw_start + pool_raw_size));
                pool_header_printed = RT_TRUE;
            }

            for (i = 0U; i < count; ++i)
            {
                rt_kprintf("[0x%08lx - ", (unsigned long)snaps[i].addr);
                if (snaps[i].bsize < 1024U)
                {
                    rt_kprintf("%5lu", (unsigned long)snaps[i].bsize);
                }
                else if (snaps[i].bsize < 1024U * 1024U)
                {
                    rt_kprintf("%4luK", (unsigned long)(snaps[i].bsize / 1024U));
                }
                else
                {
                    rt_kprintf("%4luM", (unsigned long)(snaps[i].bsize / (1024U * 1024U)));
                }

                if (!snaps[i].is_free)
                {
#ifdef RT_MEM_RECORD_THREAD_NAME
                    rt_kprintf("] %c%c%c%c",
                               snaps[i].thread[0], snaps[i].thread[1],
                               snaps[i].thread[2], snaps[i].thread[3]);
#else
                    rt_kprintf("]");
#endif
                    rt_kprintf(" 0x%08lx %d %-12lu%s\n",
                               (unsigned long)snaps[i].ret_addr,
                               1,
                               (unsigned long)snaps[i].tick,
                               snaps[i].magic_ok ? "" : " : ***");
                }
                else
                {
                    rt_kprintf("] FREE\n");
                }
            }

            if (corrupt)
            {
                rt_kprintf("TLSF memtrace: corrupted pool/block detected\n");
                break;
            }
            if (!has_more)
            {
                break;
            }
            block_skip += count;
        }

        ++pool_idx;
    }
}
MSH_CMD_EXPORT(memtrace, dump memory trace information);
#endif /* RT_USING_MEMTRACE */
#endif /* RT_USING_FINSH */

#endif /* RT_USING_TLSF */

#endif /* RT_USING_TLSF || RT_USING_TLSF_HEAP */
