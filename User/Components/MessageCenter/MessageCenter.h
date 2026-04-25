#ifndef MESSAGE_CENTER_H
#define MESSAGE_CENTER_H

#include "MessageCenter_Config.h"
#include <optional>
#include <typeindex>
#include <cstdint>

struct Topic
{
    char name[TOPIC_NAME_MAX_LEN + 1] = {};  // 话题名称

    std::optional<std::type_index> T_type;  // 数据类型
    void* data_ptr = nullptr;               // 数据指针
    uint32_t data_expiry_time = 0;          // 数据到期时间 (当前时间<该值时，数据有效)
    uint32_t data_version_id = 0;           // 数据版本ID (每次发布时自增)

    bool has_unique_pub = false;      // 是否有唯一发布者
    void* unique_pub_addr = nullptr;  // 唯一发布者的地址
};

class MessageCenter
{
private:
    Topic topics[TOPIC_MAX_N];
    size_t topics_n = 0;

public:
    MessageCenter()
    {
    }

    Topic* getTopic(const char* name, std::type_index T_type, bool create_if_nonexist);

public:
    static uint32_t GetTimestamp();

    static MessageCenter center;
};

#endif  // MESSAGE_CENTER_H
