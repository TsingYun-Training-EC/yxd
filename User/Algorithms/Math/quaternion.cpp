#include "quaternion.h"

#include "Driver_math.h"
#include "matrix_print.h"
#include "matrix_print.h"
#include "matrix_print.h"

#include <cmath>
#include <cstdio>

float Quaternion::norm() const
{
    float sq = squaredNorm();
    float res;
    arm_sqrt_f32(sq, &res);
    return res;
}

Quaternion& Quaternion::normalize()
{
    float sq = squaredNorm();
    if (sq > 1e-12f)
    {
        float inv_n;
        arm_sqrt_f32(1.0f / sq, &inv_n);
        w *= inv_n;
        x *= inv_n;
        y *= inv_n;
        z *= inv_n;
    }
    return *this;
}

Quaternion Quaternion::inverse() const
{
    float sq = squaredNorm();
    if (sq > 1e-12f)
    {
        float inv_sq = 1.0f / sq;
        return Quaternion(w * inv_sq, -x * inv_sq, -y * inv_sq, -z * inv_sq);
    }
    return Quaternion(0.0f, 0.0f, 0.0f, 0.0f);  // 零四元数无逆
}

Quaternion Quaternion::operator*(const Quaternion& q) const
{
    return Quaternion(
        w * q.w - x * q.x - y * q.y - z * q.z,
        w * q.x + x * q.w + y * q.z - z * q.y,
        w * q.y - x * q.z + y * q.w + z * q.x,
        w * q.z + x * q.y - y * q.x + z * q.w
    );
}

Vectorf<3> Quaternion::operator*(const Vectorf<3>& v) const
{
    float vx = v[0][0], vy = v[1][0], vz = v[2][0];

    // t = 2 * cross(vec, v)
    float tx = 2.0f * (y * vz - z * vy);
    float ty = 2.0f * (z * vx - x * vz);
    float tz = 2.0f * (x * vy - y * vx);

    // result = v + w * t + cross(vec, t)
    Vectorf<3> result;
    result[0][0] = vx + w * tx + (y * tz - z * ty);
    result[1][0] = vy + w * ty + (z * tx - x * tz);
    result[2][0] = vz + w * tz + (x * ty - y * tx);

    return result;
}

Matrixf<3, 3> Quaternion::toRotationMatrix() const
{
    float x2 = x + x, y2 = y + y, z2 = z + z;
    float xx = x * x2, xy = x * y2, xz = x * z2;
    float yy = y * y2, yz = y * z2, zz = z * z2;
    float wx = w * x2, wy = w * y2, wz = w * z2;

    float data[9] = {
        1.0f - (yy + zz),
        xy - wz,
        xz + wy,
        xy + wz,
        1.0f - (xx + zz),
        yz - wx,
        xz - wy,
        yz + wx,
        1.0f - (xx + yy),
    };
    return Matrixf<3, 3>(data);
}

Vectorf<3> Quaternion::toEulerAngles() const
{
    // R = Rz(yaw) * Rx(pitch) * Ry(roll)
    float sinp = 2.0f * (w * x + y * z);
    float pitch;
    if (std::fabs(sinp) >= 1.0f)
    {
        pitch = sinp > 0.0f ? PI / 2 : -PI / 2;

        // 万向节锁时yaw和roll耦合，约定roll为0。
        float roll = 0.0f;
        float yaw = std::atan2(2.0f * (x * y + w * z),
                                1.0f - 2.0f * (y * y + z * z));
        float data[3] = {roll, pitch, yaw};
        return Vectorf<3>(data);
    }

    pitch = std::asin(sinp);
    float roll = std::atan2(2.0f * (w * y - x * z), 1.0f - 2.0f * (x * x + y * y));
    float yaw = std::atan2(2.0f * (w * z - x * y), 1.0f - 2.0f * (x * x + z * z));

    float data[3] = {roll, pitch, yaw};
    return Vectorf<3>(data);
}

Quaternion Quaternion::FromAngleAxis(float angle, const Vectorf<3>& axis)
{
    float half = angle * 0.5f;
    float s = arm_sin_f32(half);
    float c = arm_cos_f32(half);
    return Quaternion(c, axis[0][0] * s, axis[1][0] * s, axis[2][0] * s);
}

Quaternion Quaternion::FromEulerAngles(float roll, float pitch, float yaw)
{
    float cr = arm_cos_f32(roll * 0.5f);
    float sr = arm_sin_f32(roll * 0.5f);
    float cp = arm_cos_f32(pitch * 0.5f);
    float sp = arm_sin_f32(pitch * 0.5f);
    float cy = arm_cos_f32(yaw * 0.5f);
    float sy = arm_sin_f32(yaw * 0.5f);

    return Quaternion(
        cr * cp * cy - sr * sp * sy,
        cr * sp * cy - sr * cp * sy,
        sr * cp * cy + cr * sp * sy,
        cr * cp * sy + sr * sp * cy
    );
}

Quaternion Quaternion::FromEulerAngles(const EulerAngle& euler_angle)
{
    return FromEulerAngles(Math_Deg_To_Rad(euler_angle.roll), Math_Deg_To_Rad(euler_angle.pitch), Math_Deg_To_Rad(euler_angle.yaw));
}

namespace quat
{
    Quaternion lerp(const Quaternion& q1, const Quaternion& q2, float t)
    {
        float f0 = 1.0f - t, f1 = t;

        // 取最短路径
        if (dot(q1, q2) < 0.0f)
        {
            f1 = -f1;
        }

        Quaternion result(q1 * f0 + q2 * f1);
        return result.normalized();
    }

    Quaternion slerp(const Quaternion& q1, const Quaternion& q2, float t)
    {
        float cos_theta = dot(q1, q2);

        // 取最短路径
        Quaternion q2_adj = q2;
        if (cos_theta < 0.0f)
        {
            q2_adj = -q2;
            cos_theta = -cos_theta;
        }

        // 角度很小 (< 0.5°) 时退化为线性插值
        if (cos_theta > 0.99999f)
        {
            return lerp(q1, q2_adj, t);
        }

        float theta = std::acos(cos_theta);
        float sin_theta;
        arm_sqrt_f32(1.0f - cos_theta * cos_theta, &sin_theta);

        float inv_sin = 1.0f / sin_theta;
        float a = arm_sin_f32((1.0f - t) * theta) * inv_sin;
        float b = arm_sin_f32(t * theta) * inv_sin;

        return Quaternion(q1 * a + q2_adj * b);
    }

    void toAngleAxis(const Quaternion& q, float& angle, Vectorf<3>& axis)
    {
        float cos_ha = (q.w > 1.0f) ? 1.0f : ((q.w < -1.0f) ? -1.0f : q.w);
        float ha = std::acos(cos_ha);  // half-angle
        float sin_ha;
        arm_sqrt_f32(1.0f - cos_ha * cos_ha, &sin_ha);

        angle = 2.0f * ha;

        if (sin_ha > 1e-8f)
        {
            float inv_sin = 1.0f / sin_ha;
            axis[0][0] = q.x * inv_sin;
            axis[1][0] = q.y * inv_sin;
            axis[2][0] = q.z * inv_sin;
        }
        else
        {
            // angle ≈ 0, 轴无定义 → 取默认轴
            axis[0][0] = 0.0f;
            axis[1][0] = 1.0f;
            axis[2][0] = 0.0f;
        }
    }

#define BUF_APPEND(...) buf_len += std::snprintf(s_log_buf + buf_len, sizeof(s_log_buf) - buf_len, __VA_ARGS__)

    const char* format(const Quaternion& q, const char* float_fmt)
    {
        static char s_log_buf[128];
        size_t buf_len = 0;

        BUF_APPEND(float_fmt, q.w);
        BUF_APPEND("+");
        BUF_APPEND(float_fmt, q.x);
        BUF_APPEND("i+");
        BUF_APPEND(float_fmt, q.y);
        BUF_APPEND("j+");
        BUF_APPEND(float_fmt, q.z);
        BUF_APPEND("k");

        return s_log_buf;
    }

#undef BUF_APPEND

}  // namespace quat
