#include "QuaternionEKF.h"

#include <cmath>

namespace
{
constexpr float K_PI = 3.14159265358979323846f;
constexpr float NORM_EPSILON = 1.0e-6f;
constexpr float MAX_DELTA_TIME_S = 0.1f;
constexpr float PROCESS_NOISE_QUATERNION = 10.0f;
constexpr float PROCESS_NOISE_GYRO_BIAS = 0.001f;
constexpr float MEASUREMENT_NOISE = 1000000.0f;
constexpr float COVARIANCE_FADING = 1.0f;
constexpr float ACCEL_LPF_TIME_CONSTANT_S = 0.0f;
constexpr float CHI_SQUARE_THRESHOLD = 1.0e-8f;
constexpr float STABLE_GYRO_THRESHOLD_RADPS = 0.3f;
constexpr float STABLE_ACCEL_TOLERANCE_MPS2 = 0.5f;
constexpr float GRAVITY_ACCELERATION = 9.8f;
constexpr uint32_t MAX_STABLE_REJECT_COUNT = 50;

template <int rows, int columns>
bool MatrixIsFinite(const Matrixf<rows, columns>& matrix)
{
    for (int row = 0; row < rows; ++row)
    {
        for (int column = 0; column < columns; ++column)
        {
            if (!std::isfinite(matrix[row][column]))
                return false;
        }
    }
    return true;
}

bool NormalizeQuaternion(Matrixf<6, 1>& state)
{
    float squared_norm = 0.0f;
    for (size_t index = 0; index < 4; ++index)
        squared_norm += state[index][0] * state[index][0];

    if (!std::isfinite(squared_norm) || squared_norm <= NORM_EPSILON)
        return false;

    float inverse_norm = 1.0f / sqrtf(squared_norm);
    for (size_t index = 0; index < 4; ++index)
        state[index][0] *= inverse_norm;
    return true;
}

Matrixf<3, 1> MakeAccelerationMeasurement(const float acceleration_mps2[3])
{
    Matrixf<3, 1> measurement = matrixf::zeros<3, 1>();
    float squared_norm = 0.0f;
    for (size_t axis = 0; axis < 3; ++axis)
    {
        measurement[axis][0] = acceleration_mps2[axis];
        squared_norm += acceleration_mps2[axis] * acceleration_mps2[axis];
    }
    if (!std::isfinite(squared_norm) || squared_norm <= NORM_EPSILON)
        return matrixf::zeros<3, 1>();
    return measurement / sqrtf(squared_norm);
}

Matrixf<3, 1> ObserveGravity(const Matrixf<6, 1>& state)
{
    const float q0 = state[0][0];
    const float q1 = state[1][0];
    const float q2 = state[2][0];
    const float q3 = state[3][0];
    float data[3] = {2.0f * (q1 * q3 - q0 * q2), 2.0f * (q0 * q1 + q2 * q3),
                     q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3};
    return Matrixf<3, 1>(data);
}

Matrixf<3, 6> MakeGravityJacobian(const Matrixf<6, 1>& state)
{
    const float q0 = 2.0f * state[0][0];
    const float q1 = 2.0f * state[1][0];
    const float q2 = 2.0f * state[2][0];
    const float q3 = 2.0f * state[3][0];
    float data[18] = {-q2, q3, -q0, q1, 0.0f, 0.0f, q1, q0, q3,
                      q2,  0.0f, 0.0f, q0, -q1, -q2, q3, 0.0f, 0.0f};
    return Matrixf<3, 6>(data);
}

Matrixf<3, 3> MakeMeasurementNoise()
{
    Matrixf<3, 3> noise = matrixf::zeros<3, 3>();
    for (size_t axis = 0; axis < 3; ++axis)
        noise[axis][axis] = MEASUREMENT_NOISE;
    return noise;
}

float Determinant3(const Matrixf<3, 3>& matrix)
{
    return matrix[0][0] * (matrix[1][1] * matrix[2][2] - matrix[1][2] * matrix[2][1]) -
           matrix[0][1] * (matrix[1][0] * matrix[2][2] - matrix[1][2] * matrix[2][0]) +
           matrix[0][2] * (matrix[1][0] * matrix[2][1] - matrix[1][1] * matrix[2][0]);
}
}  // namespace

bool QuaternionEKF::Init(const float accel_mps2[3])
{
    Matrixf<3, 1> acceleration = MakeAccelerationMeasurement(accel_mps2);
    if (acceleration.norm() <= NORM_EPSILON)
    {
        Reset();
        return false;
    }

    // 与SHARK一致：使用加速度方向到导航系重力方向的最短旋转初始化四元数。
    const float gravity_cosine = fmaxf(-1.0f, fminf(1.0f, acceleration[2][0]));
    const float half_angle = 0.5f * acosf(gravity_cosine);
    const float axis_norm =
        sqrtf(acceleration[0][0] * acceleration[0][0] + acceleration[1][0] * acceleration[1][0]);
    float state_data[6]{};
    if (axis_norm > NORM_EPSILON)
    {
        const float axis_scale = sinf(half_angle) / axis_norm;
        state_data[0] = cosf(half_angle);
        state_data[1] = acceleration[1][0] * axis_scale;
        state_data[2] = -acceleration[0][0] * axis_scale;
    }
    else if (gravity_cosine >= 0.0f)
    {
        state_data[0] = 1.0f;
    }
    else
    {
        // 完全倒置时旋转轴不唯一，固定选择X轴以避免除零。
        state_data[1] = 1.0f;
    }
    state_ = Matrixf<6, 1>(state_data);
    covariance_ = matrixf::zeros<6, 6>();
    for (size_t row = 0; row < 6; ++row)
    {
        for (size_t column = 0; column < 6; ++column)
            covariance_[row][column] = row == column ? (row < 4 ? 100000.0f : 100.0f) : 0.1f;
    }
    initialized_ = NormalizeQuaternion(state_);
    converged_ = false;
    stable_ = false;
    error_count_ = 0;
    update_count_ = 0;
    yaw_angle_last_rad_ = 0.0f;
    yaw_round_count_ = 0;
    for (size_t axis = 0; axis < 3; ++axis)
        accel_filtered_mps2_[axis] = accel_mps2[axis];
    UpdateResult();
    return initialized_;
}

bool QuaternionEKF::Update(const float gyro_radps[3], const float accel_mps2[3], float delta_time_s)
{
    if (!initialized_ || !std::isfinite(delta_time_s) || delta_time_s <= 0.0f ||
        delta_time_s > MAX_DELTA_TIME_S)
        return false;
    for (size_t axis = 0; axis < 3; ++axis)
    {
        if (!std::isfinite(gyro_radps[axis]) || !std::isfinite(accel_mps2[axis]))
            return false;
        accel_filtered_mps2_[axis] =
            accel_filtered_mps2_[axis] * ACCEL_LPF_TIME_CONSTANT_S /
                (delta_time_s + ACCEL_LPF_TIME_CONSTANT_S) +
            accel_mps2[axis] * delta_time_s / (delta_time_s + ACCEL_LPF_TIME_CONSTANT_S);
    }
    if (!Predict(gyro_radps, delta_time_s))
        return false;

    Matrixf<3, 1> measurement = MakeAccelerationMeasurement(accel_filtered_mps2_);
    if (measurement.norm() <= NORM_EPSILON)
        return false;

    const float gyro_norm = sqrtf(result_.corrected_gyro_radps[0] * result_.corrected_gyro_radps[0] +
                                  result_.corrected_gyro_radps[1] * result_.corrected_gyro_radps[1] +
                                  result_.corrected_gyro_radps[2] * result_.corrected_gyro_radps[2]);
    const float accel_norm = sqrtf(accel_filtered_mps2_[0] * accel_filtered_mps2_[0] +
                                  accel_filtered_mps2_[1] * accel_filtered_mps2_[1] +
                                  accel_filtered_mps2_[2] * accel_filtered_mps2_[2]);
    stable_ = gyro_norm < STABLE_GYRO_THRESHOLD_RADPS &&
              fabsf(accel_norm - GRAVITY_ACCELERATION) < STABLE_ACCEL_TOLERANCE_MPS2;

    Matrixf<3, 6> h = MakeGravityJacobian(state_);
    Matrixf<6, 3> h_transpose = h.trans();
    Matrixf<3, 3> measurement_noise = MakeMeasurementNoise();
    Matrixf<3, 3> innovation_covariance = h * covariance_ * h_transpose + measurement_noise;
    float innovation_determinant = Determinant3(innovation_covariance);
    if (!std::isfinite(innovation_determinant) || fabsf(innovation_determinant) <= NORM_EPSILON)
        return false;
    Matrixf<3, 3> innovation_covariance_inverse = matrixf::inv(innovation_covariance);
    if (!MatrixIsFinite(innovation_covariance_inverse))
        return false;

    Matrixf<3, 1> predicted_measurement = ObserveGravity(state_);
    Matrixf<3, 1> residual = measurement - predicted_measurement;
    result_.accel_chi_square_loss = static_cast<float>(residual.trans() * innovation_covariance_inverse * residual);
    for (size_t axis = 0; axis < 3; ++axis)
    {
        float cosine = fmaxf(-1.0f, fminf(1.0f, fabsf(predicted_measurement[axis][0])));
        result_.orientation_cosine_rad[axis] = acosf(cosine);
    }

    if (result_.accel_chi_square_loss < 0.5f * CHI_SQUARE_THRESHOLD)
        converged_ = true;
    if (result_.accel_chi_square_loss > CHI_SQUARE_THRESHOLD && converged_)
    {
        error_count_ = stable_ ? error_count_ + 1 : 0;
        if (error_count_ <= MAX_STABLE_REJECT_COUNT)
        {
            UpdateResult();
            return true;
        }
        converged_ = false;
    }
    else
    {
        error_count_ = 0;
    }

    float adaptive_gain_scale = 1.0f;
    if (converged_ && result_.accel_chi_square_loss > 0.1f * CHI_SQUARE_THRESHOLD)
        adaptive_gain_scale = (CHI_SQUARE_THRESHOLD - result_.accel_chi_square_loss) /
                              (0.9f * CHI_SQUARE_THRESHOLD);
    adaptive_gain_scale = fmaxf(0.0f, fminf(1.0f, adaptive_gain_scale));

    Matrixf<6, 3> kalman_gain = covariance_ * h_transpose * innovation_covariance_inverse;
    for (size_t axis = 0; axis < 3; ++axis)
    {
        for (size_t state_index = 0; state_index < 6; ++state_index)
            kalman_gain[state_index][axis] *= adaptive_gain_scale;
        kalman_gain[4][axis] *= result_.orientation_cosine_rad[0] / (K_PI * 0.5f);
        kalman_gain[5][axis] *= result_.orientation_cosine_rad[1] / (K_PI * 0.5f);
    }
    Matrixf<6, 1> correction = kalman_gain * residual;
    correction[3][0] = 0.0f;
    if (converged_)
    {
        correction[4][0] = fmaxf(-0.01f * delta_time_s, fminf(0.01f * delta_time_s, correction[4][0]));
        correction[5][0] = fmaxf(-0.01f * delta_time_s, fminf(0.01f * delta_time_s, correction[5][0]));
    }
    state_ += correction;
    if (!NormalizeQuaternion(state_))
        return false;

    Matrixf<6, 6> identity = matrixf::eye<6, 6>();
    covariance_ = (identity - kalman_gain * h) * covariance_;
    if (!MatrixIsFinite(covariance_))
        return false;
    ++update_count_;
    UpdateResult();
    return true;
}

const QuaternionEKFResult& QuaternionEKF::GetResult() const { return result_; }

void QuaternionEKF::Reset()
{
    state_ = matrixf::zeros<6, 1>();
    state_[0][0] = 1.0f;
    covariance_ = matrixf::eye<6, 6>();
    result_ = {};
    result_.quaternion[0] = 1.0f;
    initialized_ = false;
    converged_ = false;
    stable_ = false;
    error_count_ = 0;
    update_count_ = 0;
}

bool QuaternionEKF::Initialized() const { return initialized_; }

bool QuaternionEKF::Predict(const float gyro_radps[3], float delta_time_s)
{
    const float gx = gyro_radps[0] - state_[4][0];
    const float gy = gyro_radps[1] - state_[5][0];
    const float gz = gyro_radps[2];
    result_.corrected_gyro_radps[0] = gx;
    result_.corrected_gyro_radps[1] = gy;
    result_.corrected_gyro_radps[2] = gz;
    Matrixf<6, 6> transition = matrixf::eye<6, 6>();
    const float half_dt = 0.5f * delta_time_s;
    transition[0][1] = -gx * half_dt; transition[0][2] = -gy * half_dt; transition[0][3] = -gz * half_dt;
    transition[1][0] = gx * half_dt; transition[1][2] = gz * half_dt; transition[1][3] = -gy * half_dt;
    transition[2][0] = gy * half_dt; transition[2][1] = -gz * half_dt; transition[2][3] = gx * half_dt;
    transition[3][0] = gz * half_dt; transition[3][1] = gy * half_dt; transition[3][2] = -gx * half_dt;
    // SHARK在状态预测时保持右上角4x2分块为零，避免零偏被重复计入四元数。
    state_ = transition * state_;
    if (!NormalizeQuaternion(state_))
        return false;

    // 零偏雅可比只用于协方差预测，并使用归一化后的先验四元数进行线性化。
    const float q0 = state_[0][0]; const float q1 = state_[1][0];
    const float q2 = state_[2][0]; const float q3 = state_[3][0];
    transition[0][4] = q1 * half_dt; transition[0][5] = q2 * half_dt;
    transition[1][4] = -q0 * half_dt; transition[1][5] = q3 * half_dt;
    transition[2][4] = -q3 * half_dt; transition[2][5] = -q0 * half_dt;
    transition[3][4] = q2 * half_dt; transition[3][5] = -q1 * half_dt;
    covariance_[4][4] = fminf(10000.0f, covariance_[4][4] / COVARIANCE_FADING);
    covariance_[5][5] = fminf(10000.0f, covariance_[5][5] / COVARIANCE_FADING);
    Matrixf<6, 6> process_noise = matrixf::zeros<6, 6>();
    for (size_t index = 0; index < 4; ++index) process_noise[index][index] = PROCESS_NOISE_QUATERNION * delta_time_s;
    process_noise[4][4] = PROCESS_NOISE_GYRO_BIAS * delta_time_s;
    process_noise[5][5] = PROCESS_NOISE_GYRO_BIAS * delta_time_s;
    covariance_ = transition * covariance_ * transition.trans() + process_noise;
    return MatrixIsFinite(covariance_);
}

void QuaternionEKF::UpdateResult()
{
    const float q0 = state_[0][0]; const float q1 = state_[1][0];
    const float q2 = state_[2][0]; const float q3 = state_[3][0];
    result_.quaternion[0] = q0; result_.quaternion[1] = q1; result_.quaternion[2] = q2; result_.quaternion[3] = q3;
    result_.gyro_bias_radps[0] = state_[4][0]; result_.gyro_bias_radps[1] = state_[5][0]; result_.gyro_bias_radps[2] = 0.0f;
    result_.euler_angle_rad[0] = atan2f(2.0f * (q0 * q3 + q1 * q2), 2.0f * (q0 * q0 + q1 * q1) - 1.0f);
    result_.euler_angle_rad[1] = atan2f(2.0f * (q0 * q1 + q2 * q3), 2.0f * (q0 * q0 + q3 * q3) - 1.0f);
    result_.euler_angle_rad[2] = asinf(fmaxf(-1.0f, fminf(1.0f, -2.0f * (q1 * q3 - q0 * q2))));
    if (result_.euler_angle_rad[0] - yaw_angle_last_rad_ > K_PI)
        --yaw_round_count_;
    else if (result_.euler_angle_rad[0] - yaw_angle_last_rad_ < -K_PI)
        ++yaw_round_count_;
    yaw_angle_last_rad_ = result_.euler_angle_rad[0];
    result_.yaw_total_angle_rad =
        static_cast<float>(yaw_round_count_) * 2.0f * K_PI + result_.euler_angle_rad[0];
    result_.rotation_matrix[0][0] = 1.0f - 2.0f * (q2 * q2 + q3 * q3); result_.rotation_matrix[0][1] = 2.0f * (q1 * q2 - q0 * q3); result_.rotation_matrix[0][2] = 2.0f * (q1 * q3 + q0 * q2);
    result_.rotation_matrix[1][0] = 2.0f * (q1 * q2 + q0 * q3); result_.rotation_matrix[1][1] = 1.0f - 2.0f * (q1 * q1 + q3 * q3); result_.rotation_matrix[1][2] = 2.0f * (q2 * q3 - q0 * q1);
    result_.rotation_matrix[2][0] = 2.0f * (q1 * q3 - q0 * q2); result_.rotation_matrix[2][1] = 2.0f * (q2 * q3 + q0 * q1); result_.rotation_matrix[2][2] = 1.0f - 2.0f * (q1 * q1 + q2 * q2);
    result_.converged = converged_;
    result_.stable = stable_;
}
