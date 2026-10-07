#ifndef MESSAGING_MOCK_H
#define MESSAGING_MOCK_H

#include "Messaging.h"

constexpr size_t MSG_MOCK_MAX_N = 16;

template<typename TCallable>
struct _CallableExtractor_Mock
{
    using TResult_Raw = std::invoke_result_t<TCallable>;
    using TResult = std::remove_cv_t<std::remove_reference_t<TResult_Raw>>;
};

using MsgMock_Callback = void(void* context, uint32_t cycle_cnt);

void MsgMockTask_Register(MsgMock_Callback* callback, void* context);

/**
 * @brief 创建一个模拟的消息输出端 (动态)
 * @param callable 生成模拟数据的函数
 * @param duration 生成模拟数据的周期
 * @param expiry 模拟数据的有效期
 * @return 消息输出端
 */
template<typename TCallable>
Output<typename _CallableExtractor_Mock<TCallable>::TResult>& MsgMock(TCallable callable, uint32_t duration = 1, uint32_t expiry = 10)
{
    assert(IsMallocAllowed());

    using T = typename _CallableExtractor_Mock<TCallable>::TResult;

    struct Context
    {
        TCallable callable;
        Output<T> output{};
        uint32_t duration;
    };

    auto* context = (Context*)std::malloc(sizeof(Context));
    assert(context != nullptr);
    new (context) Context{.callable = callable, .duration = duration};

    context->output.setExpiry(expiry);

    auto callback = [](void* context_ptr_, uint32_t cycle_cnt)
    {
        auto* context_ptr = (Context*)context_ptr_;

        if (cycle_cnt % context_ptr->duration != 0)
            return;

        context_ptr->output.write(std::invoke(context_ptr->callable));
    };
    MsgMockTask_Register(callback, context);

    return context->output;
}

#define MsgMockExpr(expr) MsgMock([]() -> auto { return (expr); })

/**
 * @brief 创建一个模拟的消息输出端 (常量)
 * @param value 模拟数据
 * @return 消息输出端
 */
template<typename T>
Output<T>& MsgMockConst(const T& value)
{
    assert(IsMallocAllowed());

    auto* output = (Output<T>*)std::malloc(sizeof(Output<T>));
    assert(output != nullptr);
    new (output) Output<T>{};

    output->setNoExpiry();
    output->write(value);

    return *output;
}

#endif  // MESSAGING_MOCK_H
