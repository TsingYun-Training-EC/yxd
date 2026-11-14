#include "Messaging_Mock.h"

#include "TaskManager.h"

static std::pair<MsgMock_Callback*, void*> s_mock_callbacks[MSG_MOCK_MAX_N];
static size_t s_mock_count = 0;
static bool s_mock_task_initialized = false;

static void MsgMockTask_Service(uint32_t);

static void MsgMockTask_Init()
{
    constexpr TaskPara TASK_PARA = {
        .period_ms = 1,
        .stack_words = 512,
        .priority = kPriorityService,
    };
    AddTask(MsgMockTask_Service, "MsgMockTask", TASK_PARA);
}

void MsgMockTask_Register(MsgMock_Callback* callback, void* context)
{
    assert(s_mock_count < MSG_MOCK_MAX_N);
    s_mock_callbacks[s_mock_count++] = {callback, context};

    if (!s_mock_task_initialized)
    {
        MsgMockTask_Init();
        s_mock_task_initialized = true;
    }
}

static void MsgMockTask_Service(uint32_t)
{
    static uint32_t s_cycle_cnt = 0;

    for (uint32_t i = 0; i < s_mock_count; i++)
    {
        (*s_mock_callbacks[i].first)(s_mock_callbacks[i].second, s_cycle_cnt);
    }

    s_cycle_cnt++;
}
