#include "QuaternionEKF.h"

#include <cmath>

namespace
{
constexpr float K_PI = 3.14159265358979323846f;
constexpr float NORM_EPSILON = 1.0e-6f;
constexpr float MAX_DELTA_TIME_S = 0.1f;
constexpr float ACCEL_CHI_SQUARE_THRESHOLD = 0.5f;

// 参数与dm02_test中的BMI088四元数EKF保持一致。
constexpr float PROCESS_NOISE[3] = {0.865f, 0.975f, 1.077f};
constexpr float MEASUREMENT_NOISE[3] = {0.446f, 0.476f, 0.537f};

bool Normalize(Matrixf<4, 1>& quaternion)
{
    float norm = quaternion.norm();
    if (!std::isfinite(norm) || norm <= NORM_EPSILON)
        return false;

    quaternion /= norm;
    return true;
}

Matrixf<3, 1> NormalizeAccel(const float accel_mps2[3])
{
    float data[3] = {accel_mps2[0], accel_mps2[1], accel_mps2[2]};
    Matrixf<3, 1> acceleration(data);
    float norm = acceleration.norm();
    if (!std::isfinite(norm) || norm <= NORM_EPSILON)
        return matrixf::zeros<3, 1>();

    return acceleration / norm;
}

Matrixf<4, 4> MakeOmega(const float gyro_radps[3])
{
    Matrixf<4, 4> omega = matrixf::zeros<4, 4>();
    omega[0][1] = -gyro_radps[0];
    omega[0][2] = -gyro_radps[1];
    omega[0][3] = -gyro_radps[2];
    omega[1][0] = gyro_radps[0];
    omega[1][2] = gyro_radps[2];
    omega[1][3] = -gyro_radps[1];
    omega[2][0] = gyro_radps[1];
    omega[2][1] = -gyro_radps[2];
    omega[2][3] = gyro_radps[0];
    omega[3][0] = gyro_radps[2];
    omega[3][1] = gyro_radps[1];
    omega[3][2] = -gyro_radps[0];
    return omega;
}

Matrixf<4, 3> MakeQuaternionNoiseMatrix(Matrixf<4, 1>& quaternion)
{
    Matrixf<4, 3> matrix = matrixf::zeros<4, 3>();
    matrix[0][0] = -quaternion[1][0];
    matrix[0][1] = -quaternion[2][0];
    matrix[0][2] = -quaternion[3][0];
    matrix[1][0] = quaternion[0][0];
    matrix[1][1] = -quaternion[3][0];
    matrix[1][2] = quaternion[2][0];
    matrix[2][0] = quaternion[3][0];
    matrix[2][1] = quaternion[0][0];
    matrix[2][2] = -quaternion[1][0];
    matrix[3][0] = -quaternion[2][0];
    matrix[3][1] = quaternion[1][0];
    matrix[3][2] = quaternion[0][0];
    return matrix;
}

Matrixf<3, 1> ObserveGravity(Matrixf<4, 1>& quaternion)
{
    Matrixf<3, 1> gravity = matrixf::zeros<3, 1>();
    float q0 = quaternion[0][0];
    float q1 = quaternion[1][0];
    float q2 = quaternion[2][0];
    float q3 = quaternion[3][0];
    gravity[0][0] = 2.0f * (q1 * q3 - q0 * q2);
    gravity[1][0] = 2.0f * (q2 * q3 + q0 * q1);
    gravity[2][0] = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
    return gravity;
}

Matrixf<3, 4> MakeGravityJacobian(Matrixf<4, 1>& quaternion)
{
    Matrixf<3, 4> matrix = matrixf::zeros<3, 4>();
    float q0 = quaternion[0][0];
    float q1 = quaternion[1][0];
    float q2 = quaternion[2][0];
    float q3 = quaternion[3][0];

    matrix[0][0] = -2.0f * q2;
    matrix[0][1] = 2.0f * q3;
    matrix[0][2] = -2.0f * q0;
    matrix[0][3] = 2.0f * q1;
    matrix[1][0] = 2.0f * q1;
    matrix[1][1] = 2.0f * q0;
    matrix[1][2] = 2.0f * q3;
    matrix[1][3] = 2.0f * q2;
    matrix[2][0] = 2.0f * q0;
    matrix[2][1] = -2.0f * q1;
    matrix[2][2] = -2.0f * q2;
    matrix[2][3] = 2.0f * q3;
    return matrix;
}

Matrixf<3, 3> MakeDiagonal3(const float diagonal[3])
{
    Matrixf<3, 3> matrix = matrixf::zeros<3, 3>();
    for (size_t index = 0; index < 3; ++index)
        matrix[index][index] = diagonal[index];
    return matrix;
}

bool MatrixIsFinite(Matrixf<3, 3>& matrix)
{
    for (size_t row = 0; row < 3; ++row)
    {
        for (size_t column = 0; column < 3; ++column)
        {
            if (!std::isfinite(matrix[row][column]))
                return false;
        }
    }
    return true;
}

float Determinant3(Matrixf<3, 3>& matrix)
{
    return matrix[0][0] * (matrix[1][1] * matrix[2][2] - matrix[1][2] * matrix[2][1]) -
           matrix[0][1] * (matrix[1][0] * matrix[2][2] - matrix[1][2] * matrix[2][0]) +
           matrix[0][2] * (matrix[1][0] * matrix[2][1] - matrix[1][1] * matrix[2][0]);
}
}  // namespace

bool QuaternionEKF::Init(const float accel_mps2[3])
{
    Matrixf<3, 1> acceleration = NormalizeAccel(accel_mps2);
    float norm = acceleration.norm();
    if (!std::isfinite(norm) || norm <= NORM_EPSILON)
    {
        Reset();
        return false;
    }

    float pitch = asinf(fmaxf(-1.0f, fminf(1.0f, -acceleration[0][0])));
    float roll = atan2f(acceleration[1][0], acceleration[2][0]);
    float half_pitch = pitch * 0.5f;
    float half_roll = roll * 0.5f;

    float initial_quaternion[4] = {
        cosf(half_pitch) * cosf(half_roll),
        cosf(half_pitch) * sinf(half_roll),
        sinf(half_pitch) * cosf(half_roll),
        -sinf(half_pitch) * sinf(half_roll)
    };
    quaternion_ = Matrixf<4, 1>(initial_quaternion);
    covariance_ = matrixf::eye<4, 4>();
    initialized_ = Normalize(quaternion_);
    result_.accel_chi_square_loss = 0.0f;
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
    }

    if (!Predict(gyro_radps, delta_time_s))
        return false;

    Matrixf<3, 1> measurement = NormalizeAccel(accel_mps2);
    if (measurement.norm() <= NORM_EPSILON)
        return false;

    Matrixf<3, 4> measurement_jacobian = MakeGravityJacobian(quaternion_);
    Matrixf<3, 1> predicted_measurement = ObserveGravity(quaternion_);
    Matrixf<3, 1> residual = measurement - predicted_measurement;
    Matrixf<3, 3> measurement_noise = MakeDiagonal3(MEASUREMENT_NOISE);
    Matrixf<4, 3> measurement_jacobian_transpose = measurement_jacobian.trans();
    Matrixf<3, 3> residual_covariance =
        measurement_jacobian * covariance_ * measurement_jacobian_transpose + measurement_noise;
    float determinant = Determinant3(residual_covariance);
    if (!std::isfinite(determinant) || fabsf(determinant) <= NORM_EPSILON)
        return false;
    Matrixf<3, 3> residual_covariance_inverse = matrixf::inv(residual_covariance);
    if (!MatrixIsFinite(residual_covariance_inverse))
        return false;

    Matrixf<1, 3> residual_transpose = residual.trans();
    Matrixf<1, 1> chi_square = residual_transpose * residual_covariance_inverse * residual;
    result_.accel_chi_square_loss = chi_square[0][0];

    if (std::isfinite(result_.accel_chi_square_loss) &&
        result_.accel_chi_square_loss <= ACCEL_CHI_SQUARE_THRESHOLD)
    {
        Matrixf<4, 3> kalman_gain =
            covariance_ * measurement_jacobian_transpose * residual_covariance_inverse;
        quaternion_ += kalman_gain * residual;
        if (!Normalize(quaternion_))
            return false;

        // Joseph形式在有限精度下能更好地保持协方差矩阵半正定。
        Matrixf<4, 4> identity = matrixf::eye<4, 4>();
        Matrixf<4, 4> correction = identity - kalman_gain * measurement_jacobian;
        Matrixf<4, 4> correction_transpose = correction.trans();
        Matrixf<3, 4> kalman_gain_transpose = kalman_gain.trans();
        covariance_ = correction * covariance_ * correction_transpose +
                      kalman_gain * measurement_noise * kalman_gain_transpose;
    }

    UpdateResult();
    return true;
}

const QuaternionEKFResult& QuaternionEKF::GetResult() const
{
    return result_;
}

void QuaternionEKF::Reset()
{
    quaternion_ = matrixf::zeros<4, 1>();
    quaternion_[0][0] = 1.0f;
    covariance_ = matrixf::eye<4, 4>();
    result_ = {};
    result_.quaternion[0] = 1.0f;
    initialized_ = false;
}

bool QuaternionEKF::Initialized() const
{
    return initialized_;
}

bool QuaternionEKF::Predict(const float gyro_radps[3], float delta_time_s)
{
    Matrixf<4, 4> omega = MakeOmega(gyro_radps);
    Matrixf<4, 1> quaternion_before = quaternion_;
    Matrixf<4, 1> quaternion_delta = omega * quaternion_before;
    Matrixf<4, 1> quaternion_raw = quaternion_before + quaternion_delta * (0.5f * delta_time_s);
    float norm = quaternion_raw.norm();
    if (!std::isfinite(norm) || norm <= NORM_EPSILON)
        return false;

    float inverse_norm = 1.0f / norm;
    Matrixf<1, 4> quaternion_raw_transpose = quaternion_raw.trans();
    Matrixf<4, 4> normalization_jacobian =
        (matrixf::eye<4, 4>() - quaternion_raw * quaternion_raw_transpose * (inverse_norm * inverse_norm)) *
        inverse_norm;
    Matrixf<4, 4> state_jacobian =
        normalization_jacobian * (matrixf::eye<4, 4>() + omega * (0.5f * delta_time_s));
    Matrixf<4, 3> quaternion_noise_matrix = MakeQuaternionNoiseMatrix(quaternion_before);
    Matrixf<4, 3> noise_jacobian =
        normalization_jacobian * quaternion_noise_matrix * (0.5f * delta_time_s);
    Matrixf<3, 3> process_noise = MakeDiagonal3(PROCESS_NOISE);
    Matrixf<4, 4> state_jacobian_transpose = state_jacobian.trans();
    Matrixf<3, 4> noise_jacobian_transpose = noise_jacobian.trans();

    covariance_ = state_jacobian * covariance_ * state_jacobian_transpose +
                  noise_jacobian * process_noise * noise_jacobian_transpose;
    quaternion_ = quaternion_raw / norm;
    return true;
}

void QuaternionEKF::UpdateResult()
{
    float q0 = quaternion_[0][0];
    float q1 = quaternion_[1][0];
    float q2 = quaternion_[2][0];
    float q3 = quaternion_[3][0];
    result_.quaternion[0] = q0;
    result_.quaternion[1] = q1;
    result_.quaternion[2] = q2;
    result_.quaternion[3] = q3;

    result_.euler_angle_rad[0] =
        atan2f(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3));
    float sin_pitch = 2.0f * (q0 * q2 - q3 * q1);
    result_.euler_angle_rad[1] =
        fabsf(sin_pitch) >= 1.0f ? copysignf(K_PI * 0.5f, sin_pitch) : asinf(sin_pitch);
    result_.euler_angle_rad[2] =
        atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2));

    result_.rotation_matrix[0][0] = 1.0f - 2.0f * (q2 * q2 + q3 * q3);
    result_.rotation_matrix[0][1] = 2.0f * (q1 * q2 - q0 * q3);
    result_.rotation_matrix[0][2] = 2.0f * (q1 * q3 + q0 * q2);
    result_.rotation_matrix[1][0] = 2.0f * (q1 * q2 + q0 * q3);
    result_.rotation_matrix[1][1] = 1.0f - 2.0f * (q1 * q1 + q3 * q3);
    result_.rotation_matrix[1][2] = 2.0f * (q2 * q3 - q0 * q1);
    result_.rotation_matrix[2][0] = 2.0f * (q1 * q3 - q0 * q2);
    result_.rotation_matrix[2][1] = 2.0f * (q2 * q3 + q0 * q1);
    result_.rotation_matrix[2][2] = 1.0f - 2.0f * (q1 * q1 + q2 * q2);
}
