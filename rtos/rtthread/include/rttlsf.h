/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef __RT_TLSF_H__
#define __RT_TLSF_H__

#include <rtdef.h>
#include <rtthread.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(RT_USING_TLSF) || defined(RT_USING_TLSF_HEAP)

#define RT_TLSF_HEAP_MAGIC 0x544C5348U

/**
 * @brief TLSF memory heap object structure
 */
struct rt_tlsf_heap
{
    rt_uint32_t             magic;                  /**< magic number for validation */
    char                    name[RT_NAME_MAX];      /**< heap name */
    rt_list_t               list;                   /**< node in global TLSF heap list */
    rt_list_t               pool_list;              /**< list of attached memory pools */
    rt_bool_t               linked_to_sys_mem;      /**< whether linked as fallback to system heap */
    rt_uint32_t             in_flight;              /**< active fallback allocation reference count */
    void                   *tlsf_ctrl;              /**< internal TLSF control structure */
    void                   *start_addr;             /**< primary pool start address */
    rt_size_t               primary_pool_size;      /**< primary pool raw size in bytes */
    rt_size_t               pool_size;              /**< total raw bytes across all pools */
    rt_size_t               total_usable_size;      /**< total allocatable capacity in bytes */
    rt_size_t               used_size;              /**< allocated bytes including block overhead */
    rt_size_t               max_used_size;          /**< peak allocated bytes including block overhead */
    rt_size_t               actual_used_size;       /**< allocated payload bytes excluding overhead */
    rt_size_t               max_actual_used_size;   /**< peak allocated payload bytes */
    struct rt_semaphore     lock;                   /**< semaphore lock for thread safety */
};
typedef struct rt_tlsf_heap *rt_tlsf_heap_t;

/**
 * @brief Initialize a TLSF heap object with an initial memory pool.
 *
 * @param heap       pointer to the TLSF heap object
 * @param name       name of the TLSF heap
 * @param start_addr start address of the initial memory pool
 * @param size       size in bytes of the initial memory pool
 *
 * @return RT_EOK on success, negative error code on failure
 */
rt_err_t rt_tlsf_init(struct rt_tlsf_heap *heap,
                      const char          *name,
                      void                *start_addr,
                      rt_size_t            size);

/**
 * @brief Detach a TLSF heap object and release its semaphore lock.
 *
 * For standalone private heaps, detaching acts as an O(1) arena teardown: any
 * remaining allocated pointers become invalid immediately and must not be
 * passed to rt_tlsf_free(), rt_tlsf_heap_free(), or rt_tlsf_realloc().
 * Detaching the primary system heap returns -RT_EINVAL; detaching a secondary
 * heap still linked via rt_tlsf_add_to_sys() while non-empty returns -RT_EBUSY.
 *
 * @param heap pointer to the TLSF heap object
 *
 * @return RT_EOK on success, negative error code on failure
 */
rt_err_t rt_tlsf_detach(struct rt_tlsf_heap *heap);

/**
 * @brief Add an additional discontinuous memory pool to an existing TLSF heap.
 *
 * @param heap       pointer to the TLSF heap object
 * @param start_addr start address of the additional memory pool
 * @param size       size in bytes of the additional memory pool
 *
 * @return RT_EOK on success, negative error code on failure
 */
rt_err_t rt_tlsf_add_pool(struct rt_tlsf_heap *heap,
                          void                *start_addr,
                          rt_size_t            size);

/**
 * @brief Remove an unused additional memory pool from a TLSF heap.
 *
 * @param heap       pointer to the TLSF heap object
 * @param start_addr start address passed to rt_tlsf_add_pool()
 *
 * @return RT_EOK on success, -RT_EBUSY if blocks in the pool are still in use
 */
rt_err_t rt_tlsf_remove_pool(struct rt_tlsf_heap *heap, void *start_addr);

/**
 * @brief Allocate a memory block from a TLSF heap.
 *
 * @param heap pointer to the TLSF heap object
 * @param size requested size in bytes
 *
 * @return pointer to allocated memory, or RT_NULL on failure
 */
void *rt_tlsf_alloc(struct rt_tlsf_heap *heap, rt_size_t size);

/**
 * @brief Allocate an aligned memory block from a TLSF heap.
 *
 * @param heap  pointer to the TLSF heap object
 * @param align alignment in bytes (must be a power of two)
 * @param size  requested size in bytes
 *
 * @return pointer to aligned memory, or RT_NULL on failure
 */
void *rt_tlsf_memalign(struct rt_tlsf_heap *heap, rt_size_t align, rt_size_t size);

/**
 * @brief Resize an allocated memory block in a TLSF heap.
 *
 * Non-null @p ptr must be a currently allocated block belonging to @p heap.
 * On failure, RT_NULL is returned and the original block remains allocated.
 *
 * @param heap    pointer to the owning TLSF heap object
 * @param ptr     pointer to previously allocated block (or RT_NULL)
 * @param newsize new requested size in bytes
 *
 * @return pointer to resized block, or RT_NULL on failure / zero newsize
 */
void *rt_tlsf_realloc(struct rt_tlsf_heap *heap, void *ptr, rt_size_t newsize);

/**
 * @brief Allocate and zero-initialize an array from a TLSF heap.
 *
 * @param heap  pointer to the TLSF heap object
 * @param count number of elements
 * @param size  size of each element in bytes
 *
 * @return pointer to zero-initialized memory, or RT_NULL on failure
 */
void *rt_tlsf_calloc(struct rt_tlsf_heap *heap, rt_size_t count, rt_size_t size);

/**
 * @brief Free a memory block back to its owning TLSF heap in O(1) time.
 *
 * Non-null @p ptr must be a currently allocated block belonging to @p heap
 * (use rt_tlsf_free() when the owning TLSF heap is unknown). Passing an
 * out-of-heap, misaligned, or already-freed pointer triggers RT_ASSERT (and
 * safely aborts without mutating the heap when assertions are disabled).
 *
 * @param heap pointer to the owning TLSF heap object
 * @param ptr  pointer to memory block (RT_NULL is ignored)
 */
void rt_tlsf_heap_free(struct rt_tlsf_heap *heap, void *ptr);

/**
 * @brief Free a memory block allocated from any registered TLSF heap.
 *
 * @param ptr pointer to memory block (RT_NULL is ignored)
 */
void rt_tlsf_free(void *ptr);

/**
 * @brief Query the usable payload size of a block allocated from a TLSF heap.
 *
 * @param ptr pointer to allocated memory block
 *
 * @return usable block size in bytes, or 0 if ptr is RT_NULL
 */
rt_size_t rt_tlsf_size(void *ptr);

/**
 * @brief Query memory usage statistics of a TLSF heap.
 *
 * @param heap     pointer to the TLSF heap object
 * @param total    output total usable bytes (may be RT_NULL)
 * @param used     output currently used bytes (may be RT_NULL)
 * @param max_used output peak used bytes (may be RT_NULL)
 */
void rt_tlsf_info(struct rt_tlsf_heap *heap,
                  rt_uint32_t         *total,
                  rt_uint32_t         *used,
                  rt_uint32_t         *max_used);

/**
 * @brief Get currently available free bytes in a TLSF heap.
 *
 * @param heap pointer to the TLSF heap object
 *
 * @return available bytes
 */
rt_uint32_t rt_tlsf_available_size(struct rt_tlsf_heap *heap);

/**
 * @brief Check internal bitmap and block integrity of a TLSF heap.
 *
 * @param heap pointer to the TLSF heap object
 *
 * @return RT_EOK if intact, -RT_ERROR if corruption is detected
 */
rt_err_t rt_tlsf_check(struct rt_tlsf_heap *heap);

/**
 * @brief Pool region filter predicate used during selective backup or crash dump.
 *
 * @param pool_start raw start address of the memory pool
 * @param pool_size  raw byte size of the memory pool
 * @param user_data  opaque caller context
 *
 * @return RT_TRUE if the pool matches the target region, RT_FALSE otherwise
 */
typedef rt_bool_t (*rt_tlsf_pool_filter_t)(const void *pool_start,
        rt_size_t   pool_size,
        void       *user_data);

/**
 * @brief Check whether a TLSF heap contains at least one pool matching a filter.
 *
 * Intended for single-threaded interrupt-disabled sleep entry or fault/coredump
 * context (does not acquire the heap semaphore lock; callers in normal
 * multi-threaded context must stop concurrent operations on @p heap).
 *
 * @param heap        pointer to the TLSF heap object
 * @param pool_filter filter predicate (if RT_NULL, matches any attached pool)
 * @param user_data   opaque caller context forwarded to pool_filter
 *
 * @return RT_TRUE if at least one pool matches, RT_FALSE otherwise
 */
rt_bool_t rt_tlsf_has_pool(struct rt_tlsf_heap  *heap,
                           rt_tlsf_pool_filter_t pool_filter,
                           void                 *user_data);

/**
 * @brief Back up allocated blocks of a TLSF heap for low-power retention.
 *
 * Intended for single-threaded interrupt-disabled sleep entry context (does
 * not acquire semaphore lock; callers in normal multi-threaded context must
 * stop concurrent operations on @p heap while backing up).
 *
 * @param heap          pointer to the TLSF heap object
 * @param buf           destination buffer
 * @param max_size      capacity of destination buffer in bytes
 * @param used_size     output bytes written to destination buffer
 * @param compressor_cb optional compression callback (may be RT_NULL)
 *
 * @return RT_EOK on success, RT_EFULL if buffer is too small, RT_ERROR on invalid args
 */
rt_err_t rt_tlsf_backup(struct rt_tlsf_heap *heap,
                        rt_uint8_t          *buf,
                        rt_uint32_t          max_size,
                        rt_uint32_t         *used_size,
                        rt_compressor_cb_t   compressor_cb);

/**
 * @brief Selectively back up non-retained pools of a TLSF heap for low-power retention.
 *
 * Pools where @p pool_filter returns RT_TRUE have their allocated blocks
 * serialized; pools where @p pool_filter returns RT_FALSE are recorded as
 * hardware-retained so rt_tlsf_restore() re-links them in place without copying
 * their payloads. Intended for single-threaded interrupt-disabled sleep entry.
 *
 * @param heap          pointer to the TLSF heap object
 * @param buf           destination buffer
 * @param max_size      capacity of destination buffer in bytes
 * @param used_size     output bytes written to destination buffer
 * @param compressor_cb optional compression callback (may be RT_NULL)
 * @param pool_filter   pool selection predicate (RT_NULL backs up all pools)
 * @param filter_data   opaque context forwarded to pool_filter
 *
 * @return RT_EOK on success, RT_EFULL if buffer is too small, RT_ERROR on invalid args
 */
rt_err_t rt_tlsf_backup_filtered(struct rt_tlsf_heap  *heap,
                                 rt_uint8_t           *buf,
                                 rt_uint32_t           max_size,
                                 rt_uint32_t          *used_size,
                                 rt_compressor_cb_t    compressor_cb,
                                 rt_tlsf_pool_filter_t pool_filter,
                                 void                 *filter_data);

/**
 * @brief Restore a TLSF heap from a low-power retention backup buffer.
 *
 * Validates all pool bounds and block stream integrity before writing memory.
 * Intended for single-threaded interrupt-disabled wakeup restore context (does
 * not acquire semaphore locks; callers in normal multi-threaded context must
 * stop concurrent operations on all heaps while restoring).
 * If @p instance is not yet registered in the active TLSF heap list, initializes
 * its semaphore lock and registers it automatically.
 *
 * @param instance        pointer to target struct rt_tlsf_heap (or RT_NULL for system heap)
 * @param buf             source backup buffer
 * @param size            size of backup data in bytes
 * @param decompressor_cb optional decompression callback (may be RT_NULL)
 *
 * @return RT_EOK on success, RT_ERROR on invalid or corrupted backup stream
 */
rt_err_t rt_tlsf_restore(void              *instance,
                         rt_uint8_t        *buf,
                         rt_uint32_t        size,
                         rt_compressor_cb_t decompressor_cb);

/**
 * @brief Dump metadata and allocated blocks of a TLSF heap via callback.
 *
 * Intended for fault/assert coredump context (does not acquire semaphore lock;
 * callers in normal multi-threaded context must stop concurrent operations).
 *
 * @param heap        pointer to the TLSF heap object
 * @param dump_cb     dump output callback
 * @param user_data   opaque pointer forwarded to dump_cb
 * @param dump_size   output logical bytes dumped (may be RT_NULL)
 * @param actual_size output total encoded bytes reported by callback (may be RT_NULL)
 *
 * @return RT_EOK on success, RT_EFULL if dump target is full, RT_ERROR on invalid args
 */
rt_err_t rt_tlsf_dump(struct rt_tlsf_heap *heap,
                      rt_mem_dump_cb_t     dump_cb,
                      void                *user_data,
                      rt_uint32_t         *dump_size,
                      rt_uint32_t         *actual_size);

/**
 * @brief Selectively dump pools of a TLSF heap matching a region filter via callback.
 *
 * Intended for fault/assert coredump context (does not acquire semaphore lock).
 *
 * @param heap        pointer to the TLSF heap object
 * @param dump_cb     dump output callback
 * @param user_data   opaque pointer forwarded to dump_cb
 * @param pool_filter pool selection predicate (RT_NULL dumps all pools)
 * @param filter_data opaque context forwarded to pool_filter
 * @param dump_size   output logical bytes dumped (may be RT_NULL)
 * @param actual_size output total encoded bytes reported by callback (may be RT_NULL)
 *
 * @return RT_EOK on success, RT_EFULL if dump target is full, RT_ERROR on invalid args
 */
rt_err_t rt_tlsf_dump_filtered(struct rt_tlsf_heap  *heap,
                               rt_mem_dump_cb_t      dump_cb,
                               void                 *user_data,
                               rt_tlsf_pool_filter_t pool_filter,
                               void                 *filter_data,
                               rt_uint32_t          *dump_size,
                               rt_uint32_t          *actual_size);

/**
 * @brief Get the head of the global registered TLSF heap list.
 *
 * @return pointer to global rt_list_t head
 */
rt_list_t *rt_tlsf_get_heap_list(void);

#ifdef RT_USING_TLSF
/**
 * @brief Get end address of the primary TLSF system heap.
 *
 * @return end address
 */
rt_uint32_t rt_mem_tail(void);

/**
 * @brief Get per-block header overhead in bytes for the TLSF system heap.
 *
 * @return header overhead in bytes
 */
rt_uint32_t rt_mem_header_size(void);

/**
 * @brief Add an extra memory region directly to the TLSF system heap.
 *
 * @param begin_addr start address of memory region
 * @param end_addr   end address of memory region
 *
 * @return RT_EOK on success, negative error code on failure
 */
rt_err_t rt_system_heap_add_pool(void *begin_addr, void *end_addr);

/**
 * @brief Link an initialized TLSF heap object as fallback for rt_malloc().
 *
 * @param heap pointer to the TLSF heap object
 *
 * @return RT_EOK on success, negative error code on failure
 */
rt_err_t rt_tlsf_add_to_sys(struct rt_tlsf_heap *heap);

/**
 * @brief Unlink a TLSF heap object from rt_malloc() fallback list.
 *
 * @param heap pointer to the TLSF heap object
 *
 * @return RT_EOK on success, negative error code on failure
 */
rt_err_t rt_tlsf_remove_from_sys(struct rt_tlsf_heap *heap);
#endif /* RT_USING_TLSF */

#endif /* RT_USING_TLSF || RT_USING_TLSF_HEAP */

#ifdef __cplusplus
}
#endif

#endif /* __RT_TLSF_H__ */
