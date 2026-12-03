#include "MotorTest.h"

#include <cmath>

#include "Driver_math.h"
#include "Plot.h"
#include "elog.h"

namespace
{
constexpr float TWO_PI = 2.0f * PI;  // 2π

#if MOTOR_TEST_MODE == MOTOR_TEST_MODE_PID_6020
constexpr const char* MODE_NAME = "PID / 6020 (current)";
#elif MOTOR_TEST_MODE == MOTOR_TEST_MODE_PID_4340
constexpr const char* MODE_NAME = "PID / 4340 (DM)";
#elif MOTOR_TEST_MODE == MOTOR_TEST_MODE_SMC_4340
constexpr const char* MODE_NAME = "SMC / 4340 (DM)";
#else
constexpr const char* MODE_NAME = "SMC / 6020 (current)";
#endif

constexpr float DEG_S_TO_RPM = 1.0f / 6.0f;  // deg/s -> rpm
}  // namespace

void MotorTest::Init(const MotorTest_Para& para)
{
    this->para = para;

    motor.Init(para.driver_para, this->para.motor_para, para.ctrl_para, name);

    elog_info("MotorTest", "mode %s, amplitude %.1f deg, period %.2f s", MODE_NAME,
              MOTOR_TEST_AMPLITUDE_DEG, MOTOR_TEST_PERIOD_S);
#if MOTOR_TEST_SPEED_LOOP_ONLY
    elog_warn("MotorTest", "SPEED LOOP ONLY - NOT sine tracking! set MOTOR_TEST_SPEED_LOOP_ONLY=0 before recording");
#endif
}

void MotorTest::Service(uint32_t now_ms)
{
    if (!motor.Online())
    {
        // 电机不在线: 失能并等待重新上线 (重新上线后以新的角度为中心重新起振)
        if (test_started)
        {
            elog_warn("MotorTest", "motor offline, test paused");
            test_started = false;
        }
        motor.SetEnabled(false);
        return;
    }

    if (!test_started)
        Start_Test(now_ms);

#if MOTOR_TEST_SPEED_LOOP_ONLY && (MOTOR_TEST_MODE == MOTOR_TEST_MODE_PID_6020 || MOTOR_TEST_MODE == MOTOR_TEST_MODE_PID_4340)
    // 速度环单独调试：恒定目标转速 + 关角度环，专门整定 speed_pid
    (void)now_ms;
    motor.target = {
        .speed = MOTOR_TEST_SPEED_TEST_RPM,
        .angle = 0.0f,
        .enable_angle_loop = false,
        .torque_ff = 0.0f,
        .speed_ff = 0.0f
    };
    motor.SetEnabled(true);

    Plot_Set("MotorTest",
             {MOTOR_TEST_SPEED_TEST_RPM, motor.feedback.speed,
              MOTOR_TEST_SPEED_TEST_RPM - motor.feedback.speed, motor.feedback.torque},
             {"speed_ref", "speed_now", "speed_err", "torque"});
#else
    float ref, speed, acc;
    Compute_Reference(now_ms, &ref, &speed, &acc);

    Set_Target(ref, speed, acc);
    motor.SetEnabled(true);

    Plot_Set("MotorTest", {ref, motor.feedback.angle, ref - motor.feedback.angle, motor.feedback.torque},
             {"ref", "now", "err", "torque"});
#endif
}

bool MotorTest::HealthCheck()
{
    if (!motor.Online())
    {
        elog_warn("MotorTest", "motor %s offline", name);
        return false;
    }

    return motor.HealthCheck();
}

TaskPara MotorTest::GetTaskPara()
{
    return {
        .period_ms = 1,
        .stack_words = 1024,
        .priority = kPriorityControl
    };
}

void MotorTest::Start_Test(uint32_t now_ms)
{
    start_time_ms = now_ms;
    center_angle_deg = motor.feedback.angle;  // 以当前位置为摆动中心，避免上电瞬间跳动
    test_started = true;

    elog_info("MotorTest", "start at %.2f deg", center_angle_deg);
}

void MotorTest::Compute_Reference(uint32_t now_ms, float* ref, float* speed, float* acc) const
{
    const float elapsed_s = static_cast<float>(now_ms - start_time_ms) / 1000.0f;
    const float hold_s = static_cast<float>(MOTOR_TEST_HOLD_MS) / 1000.0f;

    // 起振前先原地保持，确认电机锁得住再动
    if (elapsed_s < hold_s)
    {
        *ref = center_angle_deg;
        *speed = 0.0f;
        *acc = 0.0f;
        return;
    }

    const float omega = TWO_PI / MOTOR_TEST_PERIOD_S;              // 角频率 (rad/s)
    const float phase = std::fmod(omega * (elapsed_s - hold_s), TWO_PI);  // 相位 (rad)

    // theta = A·sin(ωt)  =>  θ' = Aω·cos(ωt)  =>  θ'' = -Aω²·sin(ωt)
    *ref = center_angle_deg + MOTOR_TEST_AMPLITUDE_DEG * std::sin(phase);
    *speed = MOTOR_TEST_AMPLITUDE_DEG * omega * std::cos(phase);
    *acc = -MOTOR_TEST_AMPLITUDE_DEG * omega * omega * std::sin(phase);
}

void MotorTest::Set_Target(float ref, float speed, float acc)
{
#if MOTOR_TEST_MODE == MOTOR_TEST_MODE_PID_6020 || MOTOR_TEST_MODE == MOTOR_TEST_MODE_PID_4340
    // 双环 PID: 角度环给出目标转速，速度环给出力矩；速度作前馈，明显减小跟踪滞后
    motor.target = {
        .speed = 0.0f,
        .angle = ref,
        .enable_angle_loop = true,
        .torque_ff = 0.0f,
        .speed_ff = speed * DEG_S_TO_RPM
    };
    (void)acc;
#else
    // SMC: 直接把角度/角速度/角加速度参考交给滑模控制器
    motor.target = {
        .speed = speed * DEG_S_TO_RPM,
        .angle = ref,
        .enable_angle_loop = true,
        .torque_ff = 0.0f,
        .acc = acc,
        .use_target_vel_acc = true
    };
#endif
}
