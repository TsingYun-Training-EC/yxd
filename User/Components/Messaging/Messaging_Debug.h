#ifndef MESSAGING_DEBUG_H
#define MESSAGING_DEBUG_H

#include "Messaging.h"
#include "elog.h"

#pragma region Callable Arg Extractor

template<class T>
struct _ArgExtractor;

template<class R, class... Args>
struct _ArgExtractor<R(Args...)>
{
    using TArgsTuple = std::tuple<Args...>;
    using TFirstArg = std::tuple_element_t<0, TArgsTuple>;
};

template<class R, class... Args>
struct _ArgExtractor<R (*)(Args...)> : _ArgExtractor<R(Args...)>
{
};

template<class R, class... Args>
struct _ArgExtractor<R (&)(Args...)> : _ArgExtractor<R(Args...)>
{
};

template<class C, class R, class... Args>
struct _ArgExtractor<R (C::*)(Args...)> : _ArgExtractor<R(Args...)>
{
};

template<class C, class R, class... Args>
struct _ArgExtractor<R (C::*)(Args...) const> : _ArgExtractor<R(Args...)>
{
};

template<class T>
struct _ArgExtractor : _ArgExtractor<decltype(&T::operator())>
{
};

#pragma endregion

template<typename TCallable>
struct _MsgHook
{
    TCallable callable;

    template<typename T>
    friend Topic<T>& operator>>(Topic<T>& topic, _MsgHook& hook)
    {
        topic.registerHook(HookCallback_Wrapper, &hook);
        return topic;
    }

    template<typename T>
    friend Topic<T>& operator>>(Output<T>& output, _MsgHook& hook)
    {
        return output._getOrCreateTopic() >> hook;
    }

private:
    void HookCallback(void* data, uint32_t expiry)
    {
        using TArg_Raw = typename _ArgExtractor<TCallable>::TFirstArg;
        using TArg = std::remove_cv_t<std::remove_reference_t<TArg_Raw>>;

        std::invoke(callable, *(TArg*)data);
    }

    static void HookCallback_Wrapper(void* data, uint32_t expiry, void* context)
    {
        auto* this_ = (_MsgHook*)context;
        this_->HookCallback(data, expiry);
    }
};

template<typename TCallable>
_MsgHook<TCallable>& MsgHook(TCallable callable)
{
    assert(IsMallocAllowed());

    using HookStruct = _MsgHook<TCallable>;
    auto* hook = (HookStruct*)std::malloc(sizeof(HookStruct));
    assert(hook != nullptr);
    new (hook) HookStruct{.callable = callable};

    return *hook;
}

#define MsgAssert(type_and_name, assert_expr) MsgHook([](type_and_name) { assert(assert_expr); })

#define MsgPrintf(type_and_name, fmt, ...) MsgHook([](type_and_name) { elog_verbose("Msg", fmt, ##__VA_ARGS__); })

#endif  // MESSAGING_DEBUG_H
