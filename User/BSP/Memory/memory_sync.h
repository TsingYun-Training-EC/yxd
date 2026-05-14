#ifndef MEMORY_SYNC_H
#define MEMORY_SYNC_H

#include "core_cm7.h"

class MemorySyncGuard
{
private:
    void* addr;
    size_t size;

public:
    MemorySyncGuard(void* addr, size_t size) : addr(addr), size(size)
    {
        SCB_InvalidateDCache_by_Addr(addr, size);
    }

    ~MemorySyncGuard()
    {
        SCB_CleanDCache_by_Addr((uint32_t*)addr, size);
    }

    MemorySyncGuard(const MemorySyncGuard&) = delete;

    MemorySyncGuard(MemorySyncGuard&&) = delete;
};

#define MEMORY_SYNC(addr, size) if (auto __memory_sync_guard = MemorySyncGuard((addr), (size)); true)

#endif // MEMORY_SYNC_H
