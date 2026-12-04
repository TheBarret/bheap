/* codebase: 0.3.0 */

/* bheap: binary buddy / implicit-trie kernel heap (experimental).
 *
 * The tree is never stored. A block is (order, index):
 *   offset = index << (order + 4)     parent = index >> 1
 *   children = 2i, 2i+1               buddy  = i ^ 1
 *
 * State per buddy chunk, all out-of-band in the first 32 KiB:
 *   free_bm[o]    bit i set = order-o block i is free (2^(14-o) bits)
 *   free_count[o] number of free blocks at order o
 *   order_tab[]   one byte per 16 B min-block; 0 = no live allocation based
 *                 here, else order+1 at the allocation's base only
 *
 * Usable space is the upper 224 KiB, seeded as three free blocks:
 * (order 11, idx 1), (order 12, idx 1), (order 13, idx 1).
 * Requests above 128 KiB take a dedicated large chunk.
 *
 * revisions:
 * - krealloc can now grow a buddy block in place: while the right-hand
 *   buddy chain is free, buddies are absorbed up the trie and the block
 *   base (and the caller's pointer) never moves. Only rightward growth is
 *   taken, so a move/copy is still used whenever the block is a right
 *   child. On failure the chunk bitmaps are restored bit-for-bit.
 * - walk_buddy no longer masks corruption: an uncovered span panics in all
 *   builds (consistent with kfree's all-build misuse panics). heapcheck
 *   keeps the deeper invariant checks under SYM_MEMDEBUG.
 * - cmd_bheap_info_fn reframed for the buddy heap: per-order free
 *   histogram plus efficiency = largest_free / bytes_free. No
 *   address-adjacency / "coalescing problem" framing; buddy heaps coalesce
 *   by sibling relation.
 */


#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <lib/mem.h>
#include <core/arch/pmm.h>
#include <core/arch/bheap.h>     /* HEAP_CHUNK_SIZE, HEAP_MIN_BLOCK_SIZE and public interface */
#include <core/cmd.h>
#include <core/klog.h>
#include <core/panic.h>

/* geometry */

#define CHUNK_ORDER       18u
#define MIN_ORDER         4u
#define MAX_ORDER         (CHUNK_ORDER - MIN_ORDER)      /* 14: root, never free */
#define MAX_BUDDY_ORDER   (MAX_ORDER - 1)                /* 13: largest servable */
#define MAX_BUDDY_BYTES   ((size_t)HEAP_MIN_BLOCK_SIZE << MAX_BUDDY_ORDER)
#define META_BYTES        (32u * 1024u)
#define META_MIN_BLOCKS   (META_BYTES >> MIN_ORDER)
#define ORDER_TAB_LEN     (HEAP_CHUNK_SIZE / HEAP_MIN_BLOCK_SIZE)

_Static_assert(HEAP_CHUNK_SIZE == (1u << CHUNK_ORDER), "bheap: HEAP_CHUNK_SIZE must be 2^18");
_Static_assert(HEAP_MIN_BLOCK_SIZE == (1u << MIN_ORDER), "bheap: HEAP_MIN_BLOCK_SIZE must be 16");

#define BLOCKS_AT(o)  ((size_t)1 << (MAX_ORDER - (o)))
#define WORDS_AT(o)   ((BLOCKS_AT(o) + 63u) / 64u)

/* Word offset of order o's bitmap. Orders 0..8 take 2^(8-o) words, orders
 * 9..14 take one each, so the prefix sum has a closed form. */
#define BM_OFF(o)       ((o) <= 9 ? 512u - (512u >> (o)) : 502u + (o))
#define BM_WORDS_TOTAL  BM_OFF(MAX_ORDER + 1)

_Static_assert(BM_OFF(0) == 0 && BM_OFF(1) == WORDS_AT(0), "bheap: BM_OFF mismatch");
_Static_assert(BM_OFF(10) == BM_OFF(9) + WORDS_AT(9), "bheap: BM_OFF mismatch");
_Static_assert(BM_OFF(15) == BM_OFF(14) + WORDS_AT(14), "bheap: BM_OFF mismatch");

/* types */

enum chunk_kind { CHUNK_BUDDY = 1, CHUNK_LARGE = 2 };

struct chunk_hdr {
    struct chunk_hdr *next;
    uint64_t          base_phys;
    size_t            chunk_size;
    uint8_t           kind;
};

#define LARGE_HDR_SIZE  ((sizeof(struct chunk_hdr) + 15u) & ~(size_t)15u)

struct chunk_meta {
    struct chunk_hdr hdr;                   /* must be first */
    uint32_t free_count[MAX_ORDER + 1];
    uint64_t free_bm[BM_WORDS_TOTAL];
    uint8_t  order_tab[ORDER_TAB_LEN];
};

_Static_assert(sizeof(struct chunk_meta) <= META_BYTES, "bheap: chunk_meta must fit in META_BYTES");

/* global state */

static struct chunk_hdr *g_chunks;          /* newest first */
static bool g_busy;
static bool g_inited;

#ifdef SYM_MEMDEBUG
#define POISON(p, n, b)  memset((p), (b), (n))
#else
#define POISON(p, n, b)  ((void)(p), (void)(n))
#endif

#define POISON_ALLOC 0xAA
#define POISON_FREE  0xDD

/* basic helpers */

static inline size_t order_to_bytes(unsigned order) {
    return (size_t)HEAP_MIN_BLOCK_SIZE << order;
}

static inline uint8_t *chunk_base(const struct chunk_hdr *h) {
    return (uint8_t *)pmm_phys_to_virt(h->base_phys);
}

static inline unsigned size_to_order(size_t size) {
    if (size <= HEAP_MIN_BLOCK_SIZE)
        return 0;
    return (unsigned)(64 - __builtin_clzll((unsigned long long)(size - 1))) - MIN_ORDER;
}

static void enter_heap(const char *fn_name) {
    if (g_busy)
        PANIC("bheap: reentrant call");
    (void)fn_name;
    g_busy = true;
}

static void leave_heap(void) {
    g_busy = false;
}

/* bitmap helpers */

static inline uint64_t *bm(struct chunk_meta *c, unsigned o) {
    return &c->free_bm[BM_OFF(o)];
}

static inline bool bm_test(const struct chunk_meta *c, unsigned o, size_t i) {
    return ((const uint64_t *)&c->free_bm[BM_OFF(o)])[i >> 6] & (1ull << (i & 63));
}

static inline void mark_free(struct chunk_meta *c, unsigned o, size_t i) {
    bm(c, o)[i >> 6] |= 1ull << (i & 63);
    c->free_count[o]++;
}

static inline void mark_used(struct chunk_meta *c, unsigned o, size_t i) {
    bm(c, o)[i >> 6] &= ~(1ull << (i & 63));
    c->free_count[o]--;
}

static size_t bm_first(struct chunk_meta *c, unsigned o) {
    uint64_t *w = bm(c, o);
    for (size_t i = 0; i < WORDS_AT(o); i++) {
        if (w[i])
            return (i << 6) + (size_t)__builtin_ctzll(w[i]);
    }
    PANIC("bheap: free_count says free, bitmap is empty");
    return 0;
}

/* chunk lifecycle */

static void chunk_push(struct chunk_hdr *h) {
    h->next = g_chunks;
    g_chunks = h;
}

static void chunk_unlink(struct chunk_hdr *h) {
    for (struct chunk_hdr **pp = &g_chunks; *pp; pp = &(*pp)->next) {
        if (*pp == h) {
            *pp = h->next;
            return;
        }
    }
    PANIC("bheap: unlink of unknown chunk");
}

static struct chunk_meta *chunk_new(void) {
    uint64_t phys = pmm_alloc_contig(HEAP_CHUNK_SIZE / PMM_PAGE_SIZE);
    if (phys == 0)
        return NULL;

    struct chunk_meta *c = pmm_phys_to_virt(phys);
    memset(c, 0, META_BYTES);
    c->hdr.base_phys  = phys;
    c->hdr.chunk_size = HEAP_CHUNK_SIZE;
    c->hdr.kind       = CHUNK_BUDDY;

    mark_free(c, 11, 1);                    /* 32 KiB at offset 32 KiB  */
    mark_free(c, 12, 1);                    /* 64 KiB at offset 64 KiB  */
    mark_free(c, 13, 1);                    /* 128 KiB at offset 128 KiB */
    chunk_push(&c->hdr);
    return c;
}

static struct chunk_hdr *chunk_owner(const void *ptr) {
    uintptr_t p = (uintptr_t)ptr;
    for (struct chunk_hdr *h = g_chunks; h; h = h->next) {
        uintptr_t base = (uintptr_t)chunk_base(h);
        if (p >= base && p < base + h->chunk_size)
            return h;
    }
    return NULL;
}

/* buddy operations */

static void *buddy_alloc(struct chunk_meta *c, unsigned order) {
    unsigned o = order;
    while (o <= MAX_ORDER && c->free_count[o] == 0)
        o++;
    if (o > MAX_ORDER)
        return NULL;

    size_t idx = bm_first(c, o);
    mark_used(c, o, idx);
    while (o > order) {                     /* split: keep left, free right */
        o--;
        idx <<= 1;
        mark_free(c, o, idx | 1);
    }
    c->order_tab[idx << order] = (uint8_t)(order + 1);
    return chunk_base(&c->hdr) + (idx << (order + MIN_ORDER));
}

static unsigned buddy_validate(const struct chunk_meta *c, const void *ptr, size_t *min_idx_out) {
    size_t off = (uintptr_t)ptr - (uintptr_t)chunk_base(&c->hdr);

    if (off & (HEAP_MIN_BLOCK_SIZE - 1))
        PANIC("bheap: pointer not 16-aligned");
    if (off < META_BYTES)
        PANIC("bheap: pointer inside chunk metadata");

    size_t min_idx = off >> MIN_ORDER;
    uint8_t tab = c->order_tab[min_idx];
    if (tab == 0)
        PANIC("bheap: not a live allocation (double free?)");

    unsigned order = (unsigned)(tab - 1);
    if (order > MAX_BUDDY_ORDER)
        PANIC("bheap: order_tab holds impossible order");
    if (off & (order_to_bytes(order) - 1))
        PANIC("bheap: pointer is not a block base");

    *min_idx_out = min_idx;
    return order;
}

static void buddy_release(struct chunk_meta *c, void *ptr) {
    size_t min_idx;
    unsigned order = buddy_validate(c, ptr, &min_idx);

    POISON(ptr, order_to_bytes(order), POISON_FREE);
    c->order_tab[min_idx] = 0;

    size_t idx = min_idx >> order;
    for (;;) {
        mark_free(c, order, idx);
        if (order == MAX_ORDER || !bm_test(c, order, idx ^ 1))
            break;
        mark_used(c, order, idx);           /* both siblings free: merge up */
        mark_used(c, order, idx ^ 1);
        idx >>= 1;
        order++;
    }
}

static bool buddy_try_grow(struct chunk_meta *c, size_t min_idx,
                           unsigned order, unsigned new_order) {
    unsigned o = order;
    size_t i = min_idx >> order;

    while (o < new_order) {
        if ((i & 1) || !bm_test(c, o, i ^ 1))
            break;
        mark_used(c, o, i ^ 1);             /* absorb free right sibling */
        i >>= 1;
        o++;
    }
    if (o < new_order) {
        while (o > order) {                 /* restore bitmaps level by level */
            o--;
            i <<= 1;
            mark_free(c, o, i ^ 1);
        }
        return false;
    }
    return true;
}

/* large chunks */

static void *alloc_large(size_t size) {
    if (size > SIZE_MAX - LARGE_HDR_SIZE - PMM_PAGE_SIZE)
        return NULL;

    size_t frames = (size + LARGE_HDR_SIZE + PMM_PAGE_SIZE - 1) / PMM_PAGE_SIZE;
    uint64_t phys = pmm_alloc_contig(frames);
    if (phys == 0)
        return NULL;

    struct chunk_hdr *h = pmm_phys_to_virt(phys);
    memset(h, 0, sizeof(*h));
    h->base_phys  = phys;
    h->chunk_size = frames * PMM_PAGE_SIZE;
    h->kind       = CHUNK_LARGE;
    chunk_push(h);

    void *p = chunk_base(h) + LARGE_HDR_SIZE;
    POISON(p, size, POISON_ALLOC);
    return p;
}

static void large_check(const struct chunk_hdr *h, const void *ptr) {
    if ((const uint8_t *)ptr != chunk_base(h) + LARGE_HDR_SIZE)
        PANIC("bheap: pointer is not the large block base");
}

static void large_release(struct chunk_hdr *h, void *ptr) {
    large_check(h, ptr);
    POISON(ptr, h->chunk_size - LARGE_HDR_SIZE, POISON_FREE);
    uint64_t phys = h->base_phys;
    size_t frames = h->chunk_size / PMM_PAGE_SIZE;
    chunk_unlink(h);                        /* unlink before freeing backing frames */
    pmm_free(phys, frames);
}

/* allocation core */

static void *alloc_buddy(size_t size) {
    unsigned order = size_to_order(size);
    void *p = NULL;

    for (struct chunk_hdr *h = g_chunks; h && !p; h = h->next) {
        if (h->kind == CHUNK_BUDDY)
            p = buddy_alloc((struct chunk_meta *)h, order);
    }

    if (!p) {
        struct chunk_meta *c = chunk_new();
        if (!c)
            return NULL;
        p = buddy_alloc(c, order);
        if (!p)
            PANIC("bheap: fresh chunk cannot satisfy order");
    }

    POISON(p, order_to_bytes(order), POISON_ALLOC);
    return p;
}

static void *kmalloc_locked(size_t size) {
    return size <= MAX_BUDDY_BYTES ? alloc_buddy(size) : alloc_large(size);
}

static void kfree_locked(void *ptr) {
    struct chunk_hdr *h = chunk_owner(ptr);
    if (!h)
        PANIC("bheap: kfree of pointer not in any chunk");
    if (h->kind == CHUNK_LARGE)
        large_release(h, ptr);
    else
        buddy_release((struct chunk_meta *)h, ptr);
}

static void *krealloc_locked(void *ptr, size_t new_size) {
    if (ptr == NULL)
        return kmalloc_locked(new_size);
    if (new_size == 0) {
        kfree_locked(ptr);
        return NULL;
    }

    struct chunk_hdr *h = chunk_owner(ptr);
    if (!h)
        PANIC("bheap: krealloc of pointer not in any chunk");

    struct chunk_meta *m = NULL;
    size_t old_payload = 0;
    size_t min_idx = 0;
    unsigned order = 0;

    if (h->kind == CHUNK_LARGE) {
        large_check(h, ptr);
        old_payload = h->chunk_size - LARGE_HDR_SIZE;
    } else {
        m = (struct chunk_meta *)h;
        order = buddy_validate(m, ptr, &min_idx);
        old_payload = order_to_bytes(order);
    }

    if (new_size <= old_payload)
        return ptr;

    if (m) {
        unsigned new_order = size_to_order(new_size);
        if (new_order <= MAX_BUDDY_ORDER &&
            buddy_try_grow(m, min_idx, order, new_order)) {
            size_t new_bytes = order_to_bytes(new_order);
            m->order_tab[min_idx] = (uint8_t)(new_order + 1);
            POISON((uint8_t *)ptr + old_payload, new_bytes - old_payload, POISON_ALLOC);
            return ptr;
        }
    }

    void *fresh = kmalloc_locked(new_size);
    if (!fresh)
        return NULL;
    memcpy(fresh, ptr, old_payload);
    kfree_locked(ptr);
    return fresh;
}

/* public API */

void *kmalloc(size_t size) {
    enter_heap("kmalloc");
    void *p = kmalloc_locked(size);
    leave_heap();
    return p;
}

void *kzalloc(size_t size) {
    void *p = kmalloc(size);
    if (p)
        memset(p, 0, size);
    return p;
}

void kfree(void *ptr) {
    if (ptr == NULL)
        return;
    enter_heap("kfree");
    kfree_locked(ptr);
    leave_heap();
}

void *krealloc(void *ptr, size_t new_size) {
    enter_heap("krealloc");
    void *p = krealloc_locked(ptr, new_size);
    leave_heap();
    return p;
}

/* span lookup & walk */

static int free_order_at(const struct chunk_meta *c, size_t i) {
    for (int k = MAX_ORDER; k >= 0; k--) {
        if (i & (((size_t)1 << k) - 1))
            continue;
        size_t idx = i >> k;
        if (idx < BLOCKS_AT(k) && bm_test(c, (unsigned)k, idx))
            return k;
    }
    return -1;
}

static bool span_at(const struct chunk_meta *c, size_t i, unsigned *order, bool *is_free) {
    uint8_t tab = c->order_tab[i];
    if (tab) {
        unsigned o = (unsigned)(tab - 1);
        if (o > MAX_BUDDY_ORDER)
            return false;
        *order = o;
        *is_free = false;
        return true;
    }
    int f = free_order_at(c, i);
    if (f < 0)
        return false;
    *order = (unsigned)f;
    *is_free = true;
    return true;
}

enum { VF_FREE = 1, VF_META = 2, VF_SENTINEL = 4 };

static int emit(heap_block_visitor fn, void *ctx, size_t ci, const struct chunk_hdr *h,
                size_t off, size_t size, unsigned flags) {
    struct heap_block_view v = {
        .chunk_index  = ci,
        .chunk_phys   = h->base_phys,
        .chunk_size   = h->chunk_size,
        .block_offset = off,
        .block_size   = size,
        .free         = (flags & VF_FREE) != 0,
        .sentinel     = (flags & VF_SENTINEL) != 0,
        .meta         = (flags & VF_META) != 0,
        .owner        = NULL,
    };
    return fn(&v, ctx);
}

static int walk_buddy(struct chunk_hdr *h, size_t ci, heap_block_visitor fn, void *ctx) {
    struct chunk_meta *c = (struct chunk_meta *)h;
    int r = emit(fn, ctx, ci, h, 0, META_BYTES, VF_META);
    if (r)
        return r;

    size_t total = h->chunk_size >> MIN_ORDER;
    for (size_t i = META_MIN_BLOCKS; i < total; ) {
        unsigned order = 0;
        bool is_free = false;
        if (!span_at(c, i, &order, &is_free))
            PANIC("bheap: uncovered span in chunk (walk)");

        r = emit(fn, ctx, ci, h, i << MIN_ORDER, order_to_bytes(order),
                 is_free ? VF_FREE : 0);
        if (r)
            return r;
        i += (size_t)1 << order;
    }
    return 0;
}

static int walk_large(struct chunk_hdr *h, size_t ci, heap_block_visitor fn, void *ctx) {
    int r = emit(fn, ctx, ci, h, 0, LARGE_HDR_SIZE, VF_META);
    if (r)
        return r;
    return emit(fn, ctx, ci, h, LARGE_HDR_SIZE, h->chunk_size - LARGE_HDR_SIZE, 0);
}

size_t heap_walk(heap_block_visitor fn, void *ctx) {
    size_t ci = 0;
    for (struct chunk_hdr *h = g_chunks; h; h = h->next, ci++) {
        int r = (h->kind == CHUNK_LARGE)
            ? walk_large(h, ci, fn, ctx)
            : walk_buddy(h, ci, fn, ctx);
        if (r == 2)
            return ci + 1;
        if (emit(fn, ctx, ci, h, h->chunk_size, 0, VF_SENTINEL) == 2)
            return ci + 1;
    }
    return ci;
}

static int stats_visitor(const struct heap_block_view *v, void *ctx) {
    struct heap_stats *s = ctx;
    if (v->sentinel || v->meta || v->block_size == 0)
        return 0;
    s->blocks++;
    if (v->free) {
        s->blocks_free++;
        s->bytes_free += v->block_size;
        if (v->block_size > s->largest_free)
            s->largest_free = v->block_size;
    } else {
        s->bytes_used += v->block_size;
    }
    return 0;
}

struct heap_stats heap_get_stats(void) {
    struct heap_stats s = {0};
    s.chunks = heap_walk(stats_visitor, &s);
    return s;
}

/* diagnostics */

void heapcheck(void) {
#ifdef SYM_MEMDEBUG
    klog("Running bheap check...\n");
    for (struct chunk_hdr *h = g_chunks; h; h = h->next) {
        if (h->kind == CHUNK_LARGE)
            continue;
        struct chunk_meta *c = (struct chunk_meta *)h;

        for (unsigned o = 0; o <= MAX_ORDER; o++) {
            uint32_t pop = 0;
            for (size_t i = 0; i < WORDS_AT(o); i++)
                pop += (uint32_t)__builtin_popcountll(bm(c, o)[i]);
            if (pop != c->free_count[o])
                PANIC("bheap: free_count mismatch");

            if (o == MAX_ORDER)
                continue;
            for (size_t i = 0; i < BLOCKS_AT(o); i += 2) {
                if (bm_test(c, o, i) && bm_test(c, o, i + 1))
                    PANIC("bheap: uncoalesced free buddies");
            }
        }

        size_t total = h->chunk_size >> MIN_ORDER;
        size_t covered = 0;
        for (size_t i = META_MIN_BLOCKS; i < total; ) {
            unsigned order = 0;
            bool is_free = false;
            if (!span_at(c, i, &order, &is_free))
                PANIC("bheap: uncovered span in chunk");
            size_t span_blocks = (size_t)1 << order;
            covered += span_blocks;
            i += span_blocks;
        }
        if (covered != total - META_MIN_BLOCKS)
            PANIC("bheap: chunk accounting mismatch");
    }
    klog("success\n");
#endif
}

int cmd_heap_hc_fn(const struct cmd_args *a) {
    (void)a;
    heapcheck();
    return CMD_OK;
}

static void log_order_bucket(size_t bytes, uint32_t count) {
    if (bytes < 1024)
        klog("      %zu B x%u\n", bytes, (unsigned)count);
    else
        klog("      %zu KiB x%u\n", bytes / 1024, (unsigned)count);
}

int cmd_bheap_info_fn(const struct cmd_args *a) {
    (void)a;
    size_t ci = 0;
    for (struct chunk_hdr *h = g_chunks; h; h = h->next, ci++) {
        if (h->kind == CHUNK_LARGE) {
            klog("[%zu] large  %zu KiB in use\n", ci, h->chunk_size / 1024);
            continue;
        }
        struct chunk_meta *c = (struct chunk_meta *)h;

        uint64_t bytes_free = 0;
        size_t largest = 0;
        klog("[%zu] buddy  %zu KiB (meta %u KiB)\n", ci,
             h->chunk_size / 1024, META_BYTES / 1024);
        for (int o = MAX_BUDDY_ORDER; o >= 0; o--) {
            uint32_t cnt = c->free_count[o];
            if (!cnt)
                continue;
            size_t bytes = order_to_bytes((unsigned)o);
            log_order_bucket(bytes, cnt);
            bytes_free += (uint64_t)bytes * cnt;
            if (bytes > largest)
                largest = bytes;
        }
        if (!bytes_free) {
            klog("      free: none\n");
            continue;
        }
        unsigned pct = (unsigned)(((uint64_t)largest * 100u) / bytes_free);
        klog("      largest %zu KiB / free %llu KiB (%u%% usable)\n",
             largest / 1024, (unsigned long long)(bytes_free / 1024), pct);
    }
    return CMD_OK;
}

/* init */

void heap_init(void) {
    if (g_inited) {
        klog_warning("bheap: heap_init called twice\n");
        return;
    }
    if (chunk_new() == NULL)
        PANIC("bheap: cannot allocate initial chunk");
    g_inited = true;

    struct heap_stats s = heap_get_stats();
    klog("• HEAP     [OK] bheap chunk=%u KiB, chunks=%zu, free=%u KiB\n",
         (unsigned)(HEAP_CHUNK_SIZE / 1024), s.chunks, (unsigned)(s.bytes_free / 1024));
}

