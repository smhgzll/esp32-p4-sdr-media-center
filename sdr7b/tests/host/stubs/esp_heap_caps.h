#pragma once
#include <stdlib.h>
#define MALLOC_CAP_INTERNAL 0
#define MALLOC_CAP_8BIT 0
#define MALLOC_CAP_SPIRAM 0
#define MALLOC_CAP_DMA 0
#define MALLOC_CAP_SPM 0
static inline void *heap_caps_calloc(size_t n, size_t s, int c) { (void)c; return calloc(n, s); }
static inline void *heap_caps_aligned_alloc(size_t a, size_t s, int c) { (void)c; return aligned_alloc(a, (s + a - 1) / a * a); }
static inline size_t heap_caps_get_free_size(int c) { (void)c; return 1u << 30; }
