#include "MessageCenter.h"

#include <cstring>
#include <cassert>
#include "IRQ.h"

Topic* MessageCenter::getTopic(const char* name, std::type_index T_type, bool create_if_nonexist)
{
    DISABLE_IRQ
    {
        for (size_t i = 0; i < topics_n; i++)
        {
            auto& topic = topics[i];
            if (std::strncmp(name, topic.name, TOPIC_NAME_MAX_LEN) == 0)
            {
                assert(T_type == topic.T_type);

                return &topic;
            }
        }

        if (create_if_nonexist)
        {
            assert(topics_n < TOPIC_MAX_N);

            topics_n++;
            auto& new_topic = topics[topics_n - 1];

            std::strncpy(new_topic.name, name, TOPIC_NAME_MAX_LEN);
            new_topic.name[TOPIC_NAME_MAX_LEN] = 0;
            new_topic.T_type = T_type;

            return &new_topic;
        }

        return nullptr;
    }
}

uint32_t MessageCenter::GetTimestamp()
{
    return HAL_GetTick();
}

MessageCenter MessageCenter::center;
