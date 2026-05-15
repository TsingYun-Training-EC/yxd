#ifndef MESSAGING_H
#define MESSAGING_H

#include <cstdint>
#include <cassert>
#include <atomic>
#include <optional>
#include <functional>

uint32_t GetMessagingTimestamp();  // 获取消息时间戳

template<typename T>
struct Message
{
    T data{};                  // 数据内容
    uint32_t timestamp = 0;    // 时间戳
    uint32_t expire_time = 0;  // 过期时间
    uint32_t version_id = 1;   // 数据版本ID
};

template<typename T>
class Output;

template<typename T>
class Input;

/**
 * @brief 数据传输话题
 * @tparam T 数据类型
 */
template<typename T>
class Topic
{
private:
    std::atomic_bool buf_flag = false;  // 双缓冲区标志位 (0/1代表当前应该向哪个缓冲区写入，读取反之)
    Message<T> buf_0{};                 // 缓冲区0
    Message<T> buf_1{};                 // 缓冲区1

    std::atomic_bool has_output = false;  // 是否有绑定的输出者
    uint32_t next_version_id = 1;         // 下一个数据版本ID

public:
    Topic()
    {
    }

    Topic(const Topic&) = delete;
    Topic(Topic&&) = delete;

    friend class Output<T>;
    friend class Input<T>;
};

/**
 * @brief 数据输出
 * @tparam T 数据类型
 * @attention 每个 Output 对象只应被一个任务/中断函数访问
 */
template<typename T>
class Output
{
private:
    Topic<T>* topic = nullptr;     // 绑定的话题指针
    uint32_t expiry = UINT32_MAX;  // 数据有效期

public:
    Output()
    {
    }

    Output(const Output& src) : topic(nullptr), expiry(src.expiry)
    {
        // 拷贝构造: 创建无绑定关系的新对象
    }

    Output(Output&& src) noexcept : topic(src.topic), expiry(src.expiry)
    {
        // 移动构造: 原对象的绑定关系被转移到新对象
        src.topic = nullptr;
    }

    ~Output()
    {
        // 析构函数: 解除与话题的绑定
        unbind();
    }

    /**
     * @brief 绑定到话题
     * @param new_topic 话题对象
     */
    void bind(Topic<T>& new_topic)
    {
        if (&new_topic == topic)
        {
            return;
        }

        unbind();

        bool new_topic_has_output = new_topic.has_output.exchange(true, std::memory_order_acq_rel);
        assert(!new_topic_has_output);

        topic = &new_topic;
    }

    /**
     * @brief 解除与话题的绑定
     */
    void unbind()
    {
        if (topic != nullptr)
        {
            topic->has_output.store(false, std::memory_order_acq_rel);
            topic = nullptr;
        }
    }

    /**
     * @brief 判断是否已绑定到话题
     * @return 是否已绑定到话题
     */
    bool hasBinding() const
    {
        return topic != nullptr;
    }

    /**
     * @brief 写入数据
     * @param data 数据
     */
    void write(const T& data)
    {
        if (topic == nullptr)
        {
            return;
        }

        // 计算有效期
        uint32_t timestamp = GetMessagingTimestamp();
        uint32_t expire_time = timestamp + expiry;
        expire_time = expire_time > timestamp ? expire_time : UINT32_MAX;  // 防溢出

        // 选择写入缓冲区
        bool buf_flag = topic->buf_flag.load(std::memory_order_acquire);
        auto* write_buf = buf_flag ? &topic->buf_1 : &topic->buf_0;

        // 写入数据
        write_buf->data = data;
        write_buf->timestamp = timestamp;
        write_buf->expire_time = expire_time;
        write_buf->version_id = topic->next_version_id++;

        // 读写缓冲区交换
        topic->buf_flag.store(!buf_flag, std::memory_order_release);
    }

    /**
     * @brief 写入数据
     * @param data 数据
     */
    const T& operator=(const T& data)
    {
        write(data);
        return data;
    }

    /**
     * @brief 设置数据有效期
     * @param expiry 有效期 (ms)
     */
    void setExpiry(uint32_t expiry)
    {
        this->expiry = expiry;
    }

    /**
     * @brief 设置数据永久有效
     */
    void setNoExpiry()
    {
        expiry = UINT32_MAX;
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
        return expiry != UINT32_MAX;
    }

    friend Topic<T>& operator>>(Output& output, Topic<T>& topic)
    {
        output.bind(topic);
        return topic;
    }
};

/**
 * @brief 数据输入
 * @tparam T 数据类型
 * @attention 每个 Input 对象只应被一个任务/中断函数访问
 * @attention 任务每次执行前需调用 refresh()
 */
template<typename T>
class Input
{
private:
    Topic<T>* topic = nullptr;                       // 绑定的话题指针
    std::optional<Message<T>> cache = std::nullopt;  // 数据缓存
    bool is_updated = false;                         // 数据是否有更新

public:
    Input()
    {
    }

    /**
     * @brief 绑定到话题
     * @param new_topic 话题对象
     */
    void bind(Topic<T>& new_topic)
    {
        topic = &new_topic;
    }

    /**
     * @brief 解除与话题的绑定
     */
    void unbind()
    {
        topic = nullptr;
    }

    /**
     * @brief 判断是否已绑定到话题
     * @return 是否已绑定到话题
     */
    bool hasBinding() const
    {
        return topic != nullptr;
    }

    /**
     * @brief 刷新数据缓存
     * @attention 任务每次执行前需调用 refresh()
     * @return 自身
     */
    Input& refresh()
    {
        if (topic == nullptr)
        {
            clearCache();
            return *this;
        }

        // 选择写入缓冲区
        bool buf_flag = topic->buf_flag.load(std::memory_order_acquire);
        const auto* read_buf = buf_flag ? &topic->buf_0 : &topic->buf_1;

        // 判断是否超有效期
        bool message_expired = GetMessagingTimestamp() >= read_buf->expire_time;
        if (message_expired)
        {
            clearCache();
            return *this;
        }

        // 判断是否有新版本，若有新版本则复制到本地
        is_updated = !cache.has_value() || cache->version_id != read_buf->version_id;
        if (is_updated)
        {
            cache = *read_buf;
        }

        return *this;
    }

    /**
     * @brief 判断数据是否有更新
     * @details 判断数据在两次调用 refresh() 之间是否有过更新
     * @return 数据是否有更新
     */
    bool updated() const
    {
        return is_updated;
    }

    /**
     * @brief 判断数据是否可用
     * @return 数据是否可用
     */
    bool available() const
    {
        return cache.has_value();
    }

    /**
     * @brief 判断数据是否可用
     * @return 数据是否可用
     */
    operator bool() const
    {
        return available();
    }

    /**
     * @brief 获取数据
     * @return 数据
     * @attention 请先检查数据可用性
     */
    const T& operator*() const
    {
        assert(available());
        return cache.value().data;
    }

    /**
     * @brief 获取数据
     * @return 数据
     * @attention 请注意处理空值
     */
    std::optional<std::reference_wrapper<const T>> read() const
    {
        return available() ? std::cref(cache.value().data) : std::nullopt;
    }

    /**
     * @brief 获取数据，若数据无效则取默认值
     * @param default_value 默认值
     * @return 数据，若数据无效则返回默认值
     */
    const T& getOrDefault(const T& default_value) const
    {
        return available() ? cache.value().data : default_value;
    }

    /**
     * @brief 获取数据时间戳
     * @return 数据时间戳 (数据写入时间)
     * @attention 请先检查数据可用性
     */
    uint32_t timestamp() const
    {
        assert(available());
        return cache.value().timestamp;
    }

private:
    void clearCache()
    {
        cache = std::nullopt;
        is_updated = false;
    }

public:
    friend Topic<T>& operator>>(Topic<T>& topic, Input& input_cache)
    {
        input_cache.bind(topic);
        return topic;
    }

    friend bool operator==(const Input& input, std::nullptr_t)
    {
        return !input.available();
    }

    friend bool operator==(std::nullptr_t, const Input& input)
    {
        return !input.available();
    }

    friend bool operator!=(const Input& input, std::nullptr_t)
    {
        return input.available();
    }

    friend bool operator!=(std::nullptr_t, const Input& input)
    {
        return input.available();
    }
};

#endif  // MESSAGING_H
