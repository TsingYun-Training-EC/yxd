#include "dma_memory.h"

#include <cassert>

constexpr size_t g_DMABuffer_Size = 4096;

uint8_t g_DMABuffer[g_DMABuffer_Size] DMA_BUFFER_SECTION;
size_t g_DMABuffer_N = 0;

uint8_t* Allocate_DMABuffer(size_t size)
{
    // 32字节对齐
    size_t size_aligned = size % 32 == 0 ? size : (size / 32 + 1) * 32;
    assert(g_DMABuffer_Size - g_DMABuffer_N >= size_aligned);

    auto* buf = &g_DMABuffer[g_DMABuffer_N];
    g_DMABuffer_N += size_aligned;
    return buf;
}
