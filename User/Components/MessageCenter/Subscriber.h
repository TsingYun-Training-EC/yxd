#ifndef SUBSCRIBER_H
#define SUBSCRIBER_H

#include "MessageCenter_Config.h"
#include <optional>
#include <cstring>
#include <cassert>
#include "stm32h7xx.h"
#include "IRQ.h"
#include "MessageCenter.h"

/**
 * @brief 话题订阅者
 * @tparam T 消息数据类型
 */
template<typename T>
class Subscriber
{
private:
    char name[TOPIC_NAME_MAX_LEN + 1] = {};  // 话题名称

    Topic* topic_cache = nullptr;  // 话题对象缓存

    std::optional<T> data_cache = std::nullopt;  // 数据缓存 (为空时表示数据不可用)
    uint32_t data_cache_timestamp = 0;           // 数据缓存时间戳
    uint32_t data_cache_version_id = 0;          // 缓存的数据版本ID

    bool update_flag = false;

public:
    Subscriber()
    {
    }

    Subscriber(const Subscriber&) = delete;
    Subscriber(Subscriber&&) = delete;

    /**
     * @brief 设置话题名称
     * @param str 话题名称 (长度上限15字符，超过将被截断)
     */
    void setName(const char* str)
    {
        if (std::strncmp(str, name, TOPIC_NAME_MAX_LEN) == 0)
            return;

        std::strncpy(name, str, TOPIC_NAME_MAX_LEN);
        name[TOPIC_NAME_MAX_LEN] = 0;

        invalidateTopicCache();
        invalidateDataCache();
    }

    /**
     * @brief 获取话题名称
     * @return 话题名称
     */
    const char* getName() const
    {
        return name;
    }

    /**
     * @brief 判断数据是否可用
     * @return 数据是否可用
     */
    bool available()
    {
        refreshTopicCache();
        refreshDataCache();

        return data_cache.has_value();
    }

    /**
     * @brief 获取数据 (请检查可用性)
     * @return 数据指针 (不可用时返回nullptr)
     */
    const T* get()
    {
        refreshTopicCache();
        refreshDataCache();

        return data_cache.has_value() ? &data_cache.value() : nullptr;
    }

    /**
     * @brief 获取数据 (请先通过available()检查可用性)
     * @details 若数据不可用则引发断言错误
     * @return 数据
     */
    const T& operator*()
    {
        auto* get_result = get();
        assert(get_result != nullptr);
        return *get_result;
    }

    /**
     * @brief 强制刷新数据缓存
     * @attention 间隔<1ms的任务，需要在每次执行前手动调用本函数
     */
    void forceRefresh()
    {
        invalidateDataCache();
        update_flag = false;
    }

    /**
     * @brief 判断数据是否有更新
     * @return 数据是否有更新
     */
    bool hasUpdate()
    {
        refreshTopicCache();
        refreshDataCache();

        return update_flag;
    }

private:
    void updateDataCache()
    {
        assert(topic_cache != nullptr);
        uint32_t current_time = MessageCenter::GetTimestamp();

        DISABLE_IRQ
        {
            bool data_available = topic_cache->data_ptr != nullptr && current_time < topic_cache->data_expiry_time;
            if (data_available)
            {
                if (topic_cache->data_version_id != data_cache_version_id)
                {
                    data_cache = *(T*)topic_cache->data_ptr;
                    data_cache_version_id = topic_cache->data_version_id;
                    update_flag = true;
                }
                else
                {
                    update_flag = false;
                }
            }
            else
            {
                data_cache = std::nullopt;
                data_cache_version_id = 0;
                update_flag = false;
            }
        }

        data_cache_timestamp = current_time;
    }

    void refreshDataCache()
    {
        if (data_cache_timestamp != MessageCenter::GetTimestamp())
        {
            updateDataCache();
        }
    }

    void invalidateDataCache()
    {
        data_cache_timestamp = 0;
    }

    void updateTopicCache()
    {
        topic_cache = MessageCenter::center.getTopic(name, typeid(T), true);

        assert(topic_cache != nullptr);
    }

    void refreshTopicCache()
    {
        if (topic_cache != nullptr)
        {
            updateTopicCache();
        }
    }

    void invalidateTopicCache()
    {
        topic_cache = nullptr;
    }
};

#endif  // SUBSCRIBER_H
