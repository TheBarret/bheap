# bheap - Implicit-trie binary buddy heap
*Extracted from Symbiote-tiny 0.3.0 as an experimental artifact*

A kernel heap prototype using a Binary buddy allocator where the trie is **implicit in the address itself**, 
no nodes, no per-block headers, no pointer chasing. The address *is* the path.

## The idea

A chunk is a power-of-two region, `2^N` bytes. An order-`k` block is `2^k` min-blocks  
(`HEAP_MIN_BLOCK_SIZE`, 16 B by default).  

The tree is never materialised:  
- Block at `(order, index)` lives at `chunk_base + (index << (order+4))`.
- Parent: `index >> 1`. Children: `2i, 2i+1`. Buddy: `i ^ 1`.
- Address = `chunk_base + (path_bits << (N - depth))`.

Splitting is descending left: split `(o, i)` into `(o-1, 2i)` and `(o-1, 2i+1)`, take left, leave right free.  
Freeing is the reverse, set the bit, XOR the buddy index, merge upward by truncating the low path bit.   
**Alloc appends a bit. Free deletes a bit. Nothing is looked up, everything is computed from the address.**  

## Other heap Architectures

| Heap | What it stores | How it finds a block | Merge cost |
|---|---|---|---|
| **First-fit free-list** | Per-block header + free list | Walk the list from the front | Walk backward to find the predecessor |
| **Slab** | Per-slab freelist + object cache | Pop from slab freelist | Never (objects fixed-size) |
| **dlmalloc / jemalloc** | Tree of free chunks (bins) | Best-fit / segregated fit | Tree surgery |
| **Buddy (classic)** | Per-order free lists or bitmaps | First fit at smallest sufficient order | XOR-buddy, O(log N) |
| **trheap** | Per-order bitmaps, **no headers**, **implicit trie** | Bitmap scan per order + implicit descent | XOR-buddy, O(log N), no bookkeeping |

> **there is no tree structure, only a tree-shaped addressing convention.**
> The buddy relation `i ^ 1` and the parent relation `i >> 1` are the only "traversal",
> they're bit operations on the index, not pointer dereferences.
> Every internal node in a materialised buddy trie is *just the union of its two children*;
> trheap never stores that union. The bitmap at each order, plus the address arithmetic, is the whole structure.

## Pros

- **No per-block header.**  
  Payload is exactly the requested size, rounded up to the next order. No magic, no owner table, no free bit in the hot path.  

- **Bounded internal fragmentation.**  
  Worst-case 2× waste per block; worst-case zero when requests are already power-of-two sizes  
  (common for page-sized, cache-line-sized, and DMA-frame-sized allocations).  

- **Zero external fragmentation at the buddy level.**  
  Free space is always mergeable *up to the buddy constraint*. No free-list scan, no coalescing walk, no "adjacent free blocks not merged" pathology.

- **O(1) `largest_free`-per-order.**  
  Answer "can this allocation succeed?" without walking anything. Matters for hard real-time and driver DMA buffer pools.  

- **O(log N) alloc and free, no pointers.**
  Pure bitmap + bit-arithmetic. Cache-friendly, predictable, no branch-heavy list walks.
  
- **Simple correctness argument.**  
  The invariant, *no two same-order buddies are both free*, is a one-line check. Easy to verify, easy to audit.  

## Cons

- **Up to 2× internal fragmentation.**
  A 17 KiB request takes a 32 KiB block. Fine for pow2-clustered workloads, wasteful for arbitrary sizes.
  
- **Minimum block = `HEAP_MIN_BLOCK_SIZE` (16 B).**
  Tiny allocations (1–15 B) waste the rest. Slab allocators beat this for small objects.
  
- **Metadata is O(chunk_size / min_block).**
  Bitmaps + ownership table ≈ 8% of chunk size at 256 KiB / 16 B. Chunks must be large enough to amortize this; buddy doesn't scale down well.  

- **Chunks must be `2^N`-aligned virtually.**
  Free on any sane HHDM (any base `2^47`-aligned or better), but a real constraint if the mapping layer is exotic.
  
- **`krealloc` shrink window widens.**
  "Shrink that fits" returns the same pointer for any `new_size <= 2^k` (the block's power-of-two size), not `new_size <= requested_size`.
  Semantically fine, but a surprise for callers that assume `same pointer ⇒ same usable bytes`.  

- **Double-free detection needs a tombstone.**
  No `b->free` bit to check; a per-min-block `order_tab` byte carries the ownership. One byte per 16 B = 6% overhead. Works, but not free.  

- **Semantic drift from first-fit.**
  Alignment becomes `2^k`, shrink window widens, diagnostic vocabulary differs. Each is small (the sum is why trheap was shelved for now).  

---


