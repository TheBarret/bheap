#ifdef HEAP_BUDDY
#ifndef CORE_BHEAP_H
#define CORE_BHEAP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <core/cmd.h>

/* bheap: binary buddy / implicit-trie kernel heap (experimental).
 *
 * Trades extra footprint (32 KiB metadata per chunk + power-of-two rounding) for predictable log N,
 * split, merge, in-place-growth mechanics and clean power-of-two blocks fast buddy operations,
 * or large power-of-two blocks, not ideal for small footprints of allocation.
 * Same contract as heap.h. Built instead of heap.c with -DHEAP_BUDDY.
 */

/* codebase: 0.3.0 */

/* Core contract */

void  heap_init(void);                        /* panics if the first chunk cannot be allocated; double-call warns */
void *kmalloc(size_t size);                   /* 16-aligned, NULL on failure, contents undefined */
void *kzalloc(size_t size);                   /* zeroed, NULL on failure */
void  kfree(void *ptr);                       /* NULL is a no-op; bad pointer or double free panics in all builds */
void *krealloc(void *ptr, size_t new_size);   /* NULL->kmalloc, 0->kfree+NULL; a request that fits the existing
                                                 block returns the same pointer; on failure the original is untouched */

/* Diagnostics: backend-local, not a system-wide expectation.
 * heap_get_stats() is the shared floor so `mem` always has something to show. */

struct heap_stats {
    size_t chunks;
    size_t blocks;          /* user blocks only, bookkeeping excluded */
    size_t blocks_free;
    size_t bytes_used;      /* full rounded block sizes */
    size_t bytes_free;
    size_t largest_free;
};
struct heap_stats heap_get_stats(void);

void heapcheck(void);                         /* no-op unless SYM_MEMDEBUG */

/* Walk view. block_offset is relative to the chunk base; block_size is the
 * whole block (rounded size for buddy chunks). */
struct heap_block_view {
    size_t       chunk_index;
    uint64_t     chunk_phys;
    size_t       chunk_size;
    size_t       block_offset;
    size_t       block_size;
    bool         free;
    bool         sentinel;      /* trailing view, block_size == 0 */
    bool         meta;          /* allocator bookkeeping, not user memory (classic backend leaves it false) */
    const char  *owner;         /* SYM_MEMDEBUG only; NULL otherwise */
};

/* Visitor return: 0 continue, 1 skip rest of this chunk (sentinel still
 * emitted), 2 stop the whole walk. The visitor must not allocate or free. */
typedef int (*heap_block_visitor)(const struct heap_block_view *v, void *ctx);
size_t heap_walk(heap_block_visitor fn, void *ctx);

/* Command front-ends */
int cmd_heap_hc_fn(const struct cmd_args *a);
int cmd_bheap_info_fn(const struct cmd_args *a);   /* buddy only: free blocks per order, large chunks */

#endif
#endif
