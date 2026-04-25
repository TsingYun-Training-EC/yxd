#ifndef PUBLISHER_H
#define PUBLISHER_H

#include "MessageCenter_Config.h"
#include <optional>
#include <cstring>
#include <cassert>
#include "MessageCenter.h"
#include "stm32h7xx_hal.h"
#include "IRQ.h"

constexpr uint32_t MESSAGE_NO_EXPIRY = UINT32_MAX;

/**
 * @brief 话题发布者
 * @tparam T 消息数据类型
 */
template<typename T>
class Publisher
{
private:
    char name[TOPIC_NAME_MAX_LEN + 1] = {};  // 话题名称

    std::optional<T> data;                // 要发布的消息数据
    uint32_t expiry = MESSAGE_NO_EXPIRY;  // 数据有效期

    Topic* topic_cache = nullptr;  // 话题对象缓存

    bool is_unique = false;  // 是否要求自己是唯一发布者

public:
    Publisher()
    {
    }

    Publisher(const Publisher&) = delete;
    Publisher(Publisher&&) = delete;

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
     * @brief 设置是否要求自己是唯一发布者
     * @param is_unique 是否要求自己是唯一发布者
     */
    void setUnique(bool is_unique)
    {
        if (is_unique == this->is_unique)
            return;

        this->is_unique = is_unique;

        if (topic_cache != nullptr)
        {
            uniquePubLogic();
        }
    }

    /**
     * @brief 是否要求自己是唯一发布者
     * @return 是否要求自己是唯一发布者
     */
    bool isUnique() const
    {
        return is_unique;
    }

    /**
     * @brief 设置数据有效期
     * @param expiry 数据有效期
     */
    void setExpiry(uint32_t expiry)
    {
        this->expiry = expiry;
    }

    /**
     * @brief 设置数据为永久有效
     */
    void setNoExpiry()
    {
        this->expiry = MESSAGE_NO_EXPIRY;
    }

    /**
     * @brief 获取数据有效期
     * @return 数据有效期
     */
    uint32_t getExpiry() const
    {
        return expiry;
    }

    /**
     * @brief 判断数据是否有有效期
     * @return 数据是否有有效期
     */
    bool hasExpiry() const
    {
        return expiry != MESSAGE_NO_EXPIRY;
    }

    /**
     * @brief 发布数据
     * @param data 数据内容
     */
    void publish(const T& data)
    {
        this->data = data;
        publishData();
    }

    /**
     * @brief 发布数据
     * @param data 数据内容
     */
    const T& operator=(const T& data)
    {
        publish(data);
        return data;
    }

    ~Publisher()
    {
        setUnique(false);
    }

private:
    void updateTopicCache()
    {
        topic_cache = MessageCenter::center.getTopic(name, typeid(T), true);
        assert(topic_cache != nullptr);

        uniquePubLogic();
    }

    void refreshTopicCache()
    {
        if (topic_cache == nullptr)
        {
            updateTopicCache();
        }
    }

    void invalidateTopicCache()
    {
        topic_cache = nullptr;
    }

    void publishData()
    {
        assert(data.has_value());

        uint32_t expiry_time;
        if (expiry == MESSAGE_NO_EXPIRY)
            expiry_time = MESSAGE_NO_EXPIRY;
        else
            expiry_time = MessageCenter::GetTimestamp() + expiry;

        refreshTopicCache();

        DISABLE_IRQ
        {
            topic_cache->data_ptr = &data.value();
            topic_cache->data_expiry_time = expiry_time;
            topic_cache->data_version_id++;
        }
    }

    void uniquePubLogic()
    {
        assert(topic_cache != nullptr);

        DISABLE_IRQ
        {
            bool unique_pub_is_me = topic_cache->has_unique_pub && topic_cache->unique_pub_addr == this;
            bool unique_pub_is_other = topic_cache->has_unique_pub && !unique_pub_is_me;

            if (is_unique)
            {
                if (topic_cache->has_unique_pub)
                {
                    assert(unique_pub_is_me);
                }
                else
                {
                    topic_cache->has_unique_pub = true;
                    topic_cache->unique_pub_addr = this;
                }
            }
            else
            {
                if (topic_cache->has_unique_pub && unique_pub_is_me)
                {
                    topic_cache->has_unique_pub = false;
                    topic_cache->unique_pub_addr = nullptr;
                }
                else if (topic_cache->has_unique_pub && unique_pub_is_other)
                {
                    assert(false);
                }
            }
        }
    }
};

#endif  // PUBLISHER_H
