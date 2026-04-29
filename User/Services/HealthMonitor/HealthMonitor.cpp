#include "HealthMonitor.h"

#include "main.h"

#include "freertos.h"
#include "task.h"

#include <string.h>

HealthMonitor HealthMonitor::monitor;

void HealthMonitor::Init()
{
    Reset();
    initialized_ = 1U;
}

void HealthMonitor::Reset()
{
    memset(items_, 0, sizeof(items_));
    item_count_ = 0U;
    healthy_ = 1U;
    fault_bitmap_ = 0U;
}

uint8_t HealthMonitor::RegisterTask(const char* name, uint32_t timeout_ms, void* thread_handle)
{
    return RegisterItem(name, HEALTH_ITEM_TASK, timeout_ms, thread_handle);
}

uint8_t HealthMonitor::RegisterDevice(const char* name, uint32_t timeout_ms)
{
    return RegisterItem(name, HEALTH_ITEM_DEVICE, timeout_ms, nullptr);
}

uint8_t HealthMonitor::RegisterLink(const char* name, uint32_t timeout_ms)
{
    return RegisterItem(name, HEALTH_ITEM_LINK, timeout_ms, nullptr);
}

uint8_t HealthMonitor::RegisterCustom(const char* name, uint32_t timeout_ms)
{
    return RegisterItem(name, HEALTH_ITEM_CUSTOM, timeout_ms, nullptr);
}

uint8_t HealthMonitor::RegisterItem(const char* name, HealthItemType_e type, uint32_t timeout_ms, void* thread_handle)
{
    if (initialized_ == 0U)
    {
        Init();
    }

    for (uint8_t i = 0U; i < HEALTH_MONITOR_MAX_ITEMS; ++i)
    {
        if (items_[i].snapshot.enabled == 0U)
        {
            HealthItem_t& item = items_[i];
            memset(&item, 0, sizeof(item));

            CopyName(item.snapshot.name, name);
            item.snapshot.type = type;
            item.snapshot.state = HEALTH_STATE_OK;
            item.snapshot.enabled = 1U;
            item.snapshot.online = 1U;
            item.snapshot.timeout_ms = timeout_ms;
            item.snapshot.last_kick_ms = HAL_GetTick();
            item.thread_handle = thread_handle;

            item_count_++;
            return i;
        }
    }

    return HEALTH_MONITOR_INVALID_ID;
}

void HealthMonitor::BindThread(uint8_t id, void* thread_handle)
{
    if (IsValidId(id) == 0U)
    {
        return;
    }

    items_[id].thread_handle = thread_handle;
}

void HealthMonitor::Kick(uint8_t id)
{
    if (IsValidId(id) == 0U)
    {
        return;
    }

    HealthItem_t& item = items_[id];
    const HealthState_e old_state = item.snapshot.state;

    item.snapshot.last_kick_ms = HAL_GetTick();
    item.snapshot.online = 1U;
    item.snapshot.state = HEALTH_STATE_OK;

    if (old_state != HEALTH_STATE_OK)
    {
        item.snapshot.recover_count++;
    }
}

void HealthMonitor::SetOnline(uint8_t id, uint8_t online)
{
    if (IsValidId(id) == 0U)
    {
        return;
    }

    HealthItem_t& item = items_[id];
    const HealthState_e old_state = item.snapshot.state;

    item.snapshot.online = (online != 0U) ? 1U : 0U;
    item.snapshot.state = (online != 0U) ? HEALTH_STATE_OK : HEALTH_STATE_FORCED_OFFLINE;

    if ((old_state == HEALTH_STATE_OK) && (item.snapshot.state != HEALTH_STATE_OK))
    {
        item.snapshot.fault_count++;
    }
    else if ((old_state != HEALTH_STATE_OK) && (item.snapshot.state == HEALTH_STATE_OK))
    {
        item.snapshot.recover_count++;
        item.snapshot.last_kick_ms = HAL_GetTick();
    }
}

void HealthMonitor::Service(uint32_t now_ms)
{
    healthy_ = 1U;
    fault_bitmap_ = 0U;

    for (uint8_t i = 0U; i < HEALTH_MONITOR_MAX_ITEMS; ++i)
    {
        HealthItem_t& item = items_[i];

        if (item.snapshot.enabled == 0U)
        {
            continue;
        }

        if ((item.snapshot.timeout_ms != 0U) &&
            ((now_ms - item.snapshot.last_kick_ms) > item.snapshot.timeout_ms))
        {
            if (item.snapshot.state == HEALTH_STATE_OK)
            {
                item.snapshot.fault_count++;
                if (item.fault_callback != nullptr)
                {
                    item.fault_callback(i, item.fault_user);
                }
                else if (default_fault_callback_ != nullptr)
                {
                    default_fault_callback_(i, default_fault_user_);
                }
            }

            item.snapshot.online = 0U;
            item.snapshot.state = HEALTH_STATE_TIMEOUT;
        }

        UpdateTaskStackWatermark(item);

        if (item.snapshot.state != HEALTH_STATE_OK)
        {
            healthy_ = 0U;
            fault_bitmap_ |= (1UL << i);
        }
    }
}

uint8_t HealthMonitor::IsHealthy() const
{
    return healthy_;
}

uint32_t HealthMonitor::GetFaultBitmap() const
{
    return fault_bitmap_;
}

uint8_t HealthMonitor::GetItemSnapshot(uint8_t id, HealthItemSnapshot_t& out) const
{
    if (IsValidId(id) == 0U)
    {
        return 0U;
    }

    out = items_[id].snapshot;
    return 1U;
}

void HealthMonitor::GetSnapshot(HealthSnapshot_t& out) const
{
    memset(&out, 0, sizeof(out));
    out.now_ms = HAL_GetTick();
    out.item_count = item_count_;
    out.healthy = healthy_;
    out.fault_bitmap = fault_bitmap_;

    for (uint8_t i = 0U; i < HEALTH_MONITOR_MAX_ITEMS; ++i)
    {
        out.items[i] = items_[i].snapshot;
    }
}

void HealthMonitor::SetFaultCallback(HealthFaultCallback_t callback, void* user)
{
    default_fault_callback_ = callback;
    default_fault_user_ = user;
}

uint8_t HealthMonitor::IsValidId(uint8_t id) const
{
    if (id >= HEALTH_MONITOR_MAX_ITEMS)
    {
        return 0U;
    }

    return items_[id].snapshot.enabled;
}

void HealthMonitor::CopyName(char* dst, const char* src)
{
    if (dst == nullptr)
    {
        return;
    }

    memset(dst, 0, HEALTH_MONITOR_NAME_LEN);
    if (src == nullptr)
    {
        return;
    }

    strncpy(dst, src, HEALTH_MONITOR_NAME_LEN - 1U);
}

void HealthMonitor::UpdateTaskStackWatermark(HealthItem_t& item)
{
    if ((item.snapshot.type != HEALTH_ITEM_TASK) || (item.thread_handle == nullptr))
    {
        return;
    }

#if (INCLUDE_uxTaskGetStackHighWaterMark == 1)
    item.snapshot.stack_watermark_words =
        static_cast<uint32_t>(uxTaskGetStackHighWaterMark(static_cast<TaskHandle_t>(item.thread_handle)));
#else
    item.snapshot.stack_watermark_words = 0U;
#endif
}

extern "C" uint8_t HealthMonitor_RegisterTask(const char* name, uint32_t timeout_ms, void* thread_handle)
{
    return HealthMonitor::monitor.RegisterTask(name, timeout_ms, thread_handle);
}

extern "C" uint8_t HealthMonitor_RegisterDevice(const char* name, uint32_t timeout_ms)
{
    return HealthMonitor::monitor.RegisterDevice(name, timeout_ms);
}

extern "C" uint8_t HealthMonitor_RegisterLink(const char* name, uint32_t timeout_ms)
{
    return HealthMonitor::monitor.RegisterLink(name, timeout_ms);
}

extern "C" uint8_t HealthMonitor_RegisterCustom(const char* name, uint32_t timeout_ms)
{
    return HealthMonitor::monitor.RegisterCustom(name, timeout_ms);
}

extern "C" void HealthMonitor_BindThread(uint8_t id, void* thread_handle)
{
    HealthMonitor::monitor.BindThread(id, thread_handle);
}

extern "C" void HealthMonitor_Kick(uint8_t id)
{
    HealthMonitor::monitor.Kick(id);
}

extern "C" void HealthMonitor_SetOnline(uint8_t id, uint8_t online)
{
    HealthMonitor::monitor.SetOnline(id, online);
}

extern "C" void HealthMonitor_Service(uint32_t now_ms)
{
    HealthMonitor::monitor.Service(now_ms);
}

extern "C" uint8_t HealthMonitor_IsHealthy(void)
{
    return HealthMonitor::monitor.IsHealthy();
}

extern "C" uint32_t HealthMonitor_GetFaultBitmap(void)
{
    return HealthMonitor::monitor.GetFaultBitmap();
}

extern "C" uint8_t HealthMonitor_GetItemSnapshot(uint8_t id, HealthItemSnapshot_t* out)
{
    if (out == nullptr)
    {
        return 0U;
    }

    HealthItemSnapshot_t snapshot = {};
    const uint8_t ok = HealthMonitor::monitor.GetItemSnapshot(id, snapshot);
    if (ok != 0U)
    {
        *out = snapshot;
    }

    return ok;
}

extern "C" void HealthMonitor_GetSnapshot(HealthSnapshot_t* out)
{
    if (out == nullptr)
    {
        return;
    }

    HealthMonitor::monitor.GetSnapshot(*out);
}
