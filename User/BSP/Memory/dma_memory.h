#ifndef DMA_MEMORY_H
#define DMA_MEMORY_H

#include <stddef.h>
#include <stdint.h>

/*
 * STM32H7 DMA1/DMA2 cannot access DTCM. Put DMA buffers in .dma_buffer,
 * which the linker script places in RAM_D2, and keep them cache-line aligned.
 */
#define DMA_BUFFER_ALIGN 32U
#define DMA_BUFFER_SIZE(size) (((size) + (DMA_BUFFER_ALIGN - 1U)) & ~(DMA_BUFFER_ALIGN - 1U))

#if defined(__GNUC__) || defined(__clang__) || defined(__ARMCC_VERSION)
#define DMA_BUFFER_SECTION __attribute__((section(".dma_buffer"), aligned(DMA_BUFFER_ALIGN)))
#else
#error "Please define DMA_BUFFER_SECTION for this compiler."
#endif

uint8_t* Allocate_DMABuffer(size_t size);

constexpr size_t g_DMABuffer_Size = 8192;

extern size_t g_DMABuffer_N;

#endif  // DMA_MEMORY_H
