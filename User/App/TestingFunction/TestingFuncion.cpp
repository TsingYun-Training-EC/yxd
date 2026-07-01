/*
 * 测试场地
 * 在这里可以写一些临时性的测试代码
 * 不要提交到仓库里
 */

#include "TestingFunction.h"

#include "TaskManager.h"

void TestingFunction_Init()
{
    constexpr TaskPara task_para = {
        .period_ms = 1,
        .stack_words = 1024,
        .priority = kPriorityControl,
        .timeout = 1000,
        .bypass_health_check = true
    };
    AddTask(TestingFunction_Service, "TestingTask", task_para);
}

void TestingFunction_Service(uint32_t now_ms)
{

}
