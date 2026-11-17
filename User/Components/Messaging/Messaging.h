#ifndef MESSAGING_H
#define MESSAGING_H

#include <cstdint>
#include <cassert>
#include <atomic>
#include <optional>
#include <functional>
#include <cstdlib>
#include "Debug_Config.h"

uint32_t GetMessagingTimestamp();  // 获取消息时间戳

bool IsMallocAllowed();  // 判断当前上下文是否允许动态分配内存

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

using TopicHook_Callback = void(void* data, uint32_t expiry, void* context);

struct TopicHook
{
    TopicHook_Callback* callback;
    void* context;
    TopicHook* next;
};

template<typename TCallable, typename T>
struct _CallableExtractor
{
    using TResult_Raw = std::invoke_result_t<TCallable, const T&>;
    using TResult = std::remove_cv_t<std::remove_reference_t<TResult_Raw>>;
};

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

    TopicHook* hook_head = nullptr;

public:
    Topic()
    {
    }

    Topic(const Topic&) = delete;
    Topic(Topic&&) = delete;

    friend class Output<T>;
    friend class Input<T>;

    template<typename U>
    friend class Topic;

private:
    static Topic& allocInstance()
    {
        assert(IsMallocAllowed());

        auto* topic = (Topic*)std::malloc(sizeof(Topic));
        assert(topic != nullptr);

        new (topic) Topic();

        return *topic;
    }

public:
    void publish(const T& data, uint32_t expiry)
    {
        // 计算有效期
        uint32_t timestamp = GetMessagingTimestamp();
        uint32_t expire_time = timestamp + expiry;
        expire_time = expire_time > timestamp ? expire_time : UINT32_MAX;  // 防溢出

        // 选择写入缓冲区
        bool buf_flag_0 = buf_flag.load(std::memory_order_acquire);
        auto* write_buf = buf_flag_0 ? &buf_1 : &buf_0;

        // 写入数据
        write_buf->data = data;
        write_buf->timestamp = timestamp;
        write_buf->expire_time = expire_time;
        write_buf->version_id = next_version_id++;

        // 读写缓冲区交换
        buf_flag.store(!buf_flag_0, std::memory_order_release);

        // 触发话题钩子
        for (auto* node = hook_head; node != nullptr; node = node->next)
        {
            (*node->callback)(&write_buf->data, expiry, node->context);
        }
    }

    /**
     * @brief 注册话题钩子 (数据发布时自动调用的回调函数)
     * @param callback 回调函数
     * @param context 上下文指针
     */
    void registerHook(TopicHook_Callback* callback, void* context)
    {
        assert(IsMallocAllowed());

        auto* hook = (TopicHook*)std::malloc(sizeof(TopicHook));
        assert(hook != nullptr);
        new (hook) TopicHook{.callback = callback, .context = context, .next = hook_head};
        hook_head = hook;
    }

    template<typename TCallable>
    Topic<typename _CallableExtractor<TCallable, T>::TResult>& transform(TCallable func)
    {
        assert(IsMallocAllowed());

        using TResult = typename _CallableExtractor<TCallable, T>::TResult;
        struct Context
        {
            TCallable func;
            Topic<TResult> new_topic{};
        };

        auto* context = (Context*)std::malloc(sizeof(Context));
        new (context) Context{.func = func};
        context->new_topic.has_output.store(true);

        auto hook_callback = [](void* data, uint32_t expiry, void* context_ptr)
        {
            auto* context = (Context*)context_ptr;

            auto result = std::invoke(context->func, *(const T*)data);
            context->new_topic.publish(result, expiry);
        };
        registerHook(hook_callback, context);

        return context->new_topic;
    }

    template<typename TCallable, typename = std::enable_if_t<std::is_invocable_v<TCallable, const T&>>>
    friend Topic<typename _CallableExtractor<TCallable, T>::TResult>& operator>>(Topic& topic, TCallable func)
    {
        return topic.transform(func);
    }

    std::optional<T> readDirect() const
    {
        const auto* read_buf = buf_flag.load(std::memory_order_acquire) ? &buf_0 : &buf_1;
        bool message_expired = GetMessagingTimestamp() >= read_buf->expire_time;
        if (!message_expired)
            return read_buf->data;
        else
            return std::nullopt;
    }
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

        topic->publish(data, expiry);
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

    Topic<T>& bindDirect(Input<T>& input)
    {
        auto& topic = _getOrCreateTopic();
        input.bind(topic);
        return topic;
    }

    friend Topic<T>& operator>>(Output& output, Input<T>& input)
    {
        return output.bindDirect(input);
    }

    template<typename TCallable>
    Topic<typename _CallableExtractor<TCallable, T>::TResult>& transformDirect(TCallable func)
    {
        auto& topic = Topic<T>::allocInstance();
        bind(topic);
        return topic.transform(func);
    }

    template<typename TCallable, typename = std::enable_if_t<std::is_invocable_v<TCallable, const T&>>>
    friend Topic<typename _CallableExtractor<TCallable, T>::TResult>& operator>>(Output& output, TCallable func)
    {
        return output.transformDirect(func);
    }

    Topic<T>& _getOrCreateTopic()
    {
        if (topic == nullptr)
        {
            bind(Topic<T>::allocInstance());
        }

        return *topic;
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

#ifdef CHECK_UNREFRESHED_INPUT_ACCESS
    bool ever_refreshed = false;  // 是否调用过refresh()
#endif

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
#ifdef CHECK_UNREFRESHED_INPUT_ACCESS
        ever_refreshed = true;
#endif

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
        accessCheck();

        return is_updated;
    }

    /**
     * @brief 判断数据是否可用
     * @return 数据是否可用
     */
    bool available() const
    {
        accessCheck();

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
        accessCheck();

        assert(available());
        return cache.value().data;
    }

    /**
     * @brief 获取数据
     * @return 数据
     * @attention 请先检查数据可用性
     */
    const T* operator->() const
    {
        accessCheck();

        assert(available());
        return &cache.value().data;
    }

    /**
     * @brief 获取数据
     * @return 数据
     * @attention 请注意处理空值
     */
    std::optional<std::reference_wrapper<const T>> read() const
    {
        accessCheck();

        return available() ? std::cref(cache.value().data) : std::nullopt;
    }

    /**
     * @brief 获取数据，若数据无效则取默认值
     * @param default_value 默认值
     * @return 数据，若数据无效则返回默认值
     */
    const T& getOrDefault(const T& default_value) const
    {
        accessCheck();

        return available() ? cache.value().data : default_value;
    }

    /**
     * @brief 获取数据时间戳
     * @return 数据时间戳 (数据写入时间)
     * @attention 请先检查数据可用性
     */
    uint32_t timestamp() const
    {
        accessCheck();

        assert(available());
        return cache.value().timestamp;
    }

private:
    void clearCache()
    {
        cache = std::nullopt;
        is_updated = false;
    }

    void accessCheck() const
    {
#ifdef CHECK_UNREFRESHED_INPUT_ACCESS
        assert(ever_refreshed);
#endif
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
