#ifndef HEALTH_MONITOR_H
#define HEALTH_MONITOR_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define HEALTH_MONITOR_MAX_ITEMS 32U
#define HEALTH_MONITOR_NAME_LEN 24U
#define HEALTH_MONITOR_INVALID_ID 0xFFU

typedef enum
{
    HEALTH_ITEM_UNUSED = 0,
    HEALTH_ITEM_TASK,
    HEALTH_ITEM_DEVICE,
    HEALTH_ITEM_LINK,
    HEALTH_ITEM_CUSTOM,
} HealthItemType_e;

typedef enum
{
    HEALTH_STATE_UNUSED = 0,
    HEALTH_STATE_OK,
    HEALTH_STATE_TIMEOUT,
    HEALTH_STATE_FORCED_OFFLINE,
} HealthState_e;

typedef void (*HealthFaultCallback_t)(uint8_t id, void* user);

typedef struct
{
    char name[HEALTH_MONITOR_NAME_LEN];
    HealthItemType_e type;
    HealthState_e state;
    uint8_t enabled;
    uint8_t online;
    uint32_t timeout_ms;
    uint32_t last_kick_ms;
    uint32_t fault_count;
    uint32_t recover_count;
    uint32_t stack_watermark_words;
} HealthItemSnapshot_t;

typedef struct
{
    uint32_t now_ms;
    uint8_t item_count;
    uint8_t healthy;
    uint32_t fault_bitmap;
    HealthItemSnapshot_t items[HEALTH_MONITOR_MAX_ITEMS];
} HealthSnapshot_t;

uint8_t HealthMonitor_RegisterTask(const char* name, uint32_t timeout_ms, void* thread_handle);
uint8_t HealthMonitor_RegisterDevice(const char* name, uint32_t timeout_ms);
uint8_t HealthMonitor_RegisterLink(const char* name, uint32_t timeout_ms);
uint8_t HealthMonitor_RegisterCustom(const char* name, uint32_t timeout_ms);
void HealthMonitor_BindThread(uint8_t id, void* thread_handle);
void HealthMonitor_Kick(uint8_t id);
void HealthMonitor_SetOnline(uint8_t id, uint8_t online);
void HealthMonitor_Service(uint32_t now_ms);
uint8_t HealthMonitor_IsHealthy(void);
uint32_t HealthMonitor_GetFaultBitmap(void);
uint8_t HealthMonitor_GetItemSnapshot(uint8_t id, HealthItemSnapshot_t* out);
void HealthMonitor_GetSnapshot(HealthSnapshot_t* out);

#ifdef __cplusplus
}
#endif

#ifdef __cplusplus

class HealthMonitor
{
public:
    static HealthMonitor monitor;

    void Init();
    void Reset();

    uint8_t RegisterTask(const char* name, uint32_t timeout_ms, void* thread_handle = nullptr);
    uint8_t RegisterDevice(const char* name, uint32_t timeout_ms);
    uint8_t RegisterLink(const char* name, uint32_t timeout_ms);
    uint8_t RegisterCustom(const char* name, uint32_t timeout_ms);

    void BindThread(uint8_t id, void* thread_handle);
    void Kick(uint8_t id);
    void SetOnline(uint8_t id, uint8_t online);
    void Service(uint32_t now_ms);

    uint8_t IsHealthy() const;
    uint32_t GetFaultBitmap() const;
    uint8_t GetItemSnapshot(uint8_t id, HealthItemSnapshot_t& out) const;
    void GetSnapshot(HealthSnapshot_t& out) const;

    void SetFaultCallback(HealthFaultCallback_t callback, void* user);

private:
    typedef struct
    {
        HealthItemSnapshot_t snapshot;
        void* thread_handle;
        HealthFaultCallback_t fault_callback;
        void* fault_user;
    } HealthItem_t;

    uint8_t RegisterItem(const char* name, HealthItemType_e type, uint32_t timeout_ms, void* thread_handle);
    uint8_t IsValidId(uint8_t id) const;
    void CopyName(char* dst, const char* src);
    void UpdateTaskStackWatermark(HealthItem_t& item);

private:
    HealthItem_t items_[HEALTH_MONITOR_MAX_ITEMS];
    uint8_t initialized_ = 0U;
    uint8_t item_count_ = 0U;
    uint8_t healthy_ = 1U;
    uint32_t fault_bitmap_ = 0U;
    HealthFaultCallback_t default_fault_callback_ = nullptr;
    void* default_fault_user_ = nullptr;
};

#endif

#endif /* HEALTH_MONITOR_H */
