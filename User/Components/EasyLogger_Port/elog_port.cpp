/*
 * This file is part of the EasyLogger Library.
 *
 * Copyright (c) 2015, Armink, <armink.ztl@gmail.com>
 *
 * Permission is hereby granted, free of charge, to any person obtaining
 * a copy of this software and associated documentation files (the
 * 'Software'), to deal in the Software without restriction, including
 * without limitation the rights to use, copy, modify, merge, publish,
 * distribute, sublicense, and/or sell copies of the Software, and to
 * permit persons to whom the Software is furnished to do so, subject to
 * the following conditions:
 *
 * The above copyright notice and this permission notice shall be
 * included in all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED 'AS IS', WITHOUT WARRANTY OF ANY KIND,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.
 * IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY
 * CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT,
 * TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE
 * SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 *
 * Function: Portable interface for each platform.
 * Created on: 2015-04-28
 */
 
#include <elog.h>

#include "stm32h7xx_hal.h"
#include <cstdio>
#include "freertos.h"
#include "task.h"
#include "SEGGER_RTT.h"
#include "Driver_RTT.h"

/**
 * EasyLogger port initialize
 *
 * @return result
 */
ElogErrCode elog_port_init(void) {
    ElogErrCode result = ELOG_NO_ERR;

    /* add your code here */
    
    return result;
}

/**
 * EasyLogger port deinitialize
 *
 */
void elog_port_deinit(void) {

    /* add your code here */

}

/**
 * output log port interface
 *
 * @param log output of log
 * @param size log size
 */
void elog_port_output(const char *log, size_t size) {
    
    /* add your code here */

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (SEGGER_RTT_GetAvailWriteSpace(RTT_BUFFER_INDEX))
    {
        SEGGER_RTT_SetTerminal(1);
        SEGGER_RTT_WriteSkipNoLock(RTT_BUFFER_INDEX, log, size);
    }

    __set_PRIMASK(primask);
}

/**
 * output lock
 */
void elog_port_output_lock(void) {
    
    /* add your code here */
    
}

/**
 * output unlock
 */
void elog_port_output_unlock(void) {
    
    /* add your code here */
    
}

/**
 * get current time interface
 *
 * @return current time
 */
const char *elog_port_get_time(void) {
    
    /* add your code here */

    static char time_str_buf[10];

    uint32_t tick = HAL_GetTick();
    std::snprintf(time_str_buf, sizeof(time_str_buf), "%d.%03d", (int)(tick / 1000), tick % 1000);

    return time_str_buf;
}

/**
 * get current process name interface
 *
 * @return current process name
 */
const char *elog_port_get_p_info(void) {
    
    /* add your code here */

    return "";
}

/**
 * get current thread name interface
 *
 * @return current thread name
 */
const char *elog_port_get_t_info(void) {
    
    /* add your code here */

    // 判断上下文类型
    // ISR-中断函数 Init-初始化阶段 Task-RTOS任务
    if (__get_IPSR() != 0)
    {
        return "ISR";
    }
    else if (xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED)
    {
        return "Init";
    }
    else if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)
    {
        return "Task";
    }
    else
    {
        return "";
    }
}