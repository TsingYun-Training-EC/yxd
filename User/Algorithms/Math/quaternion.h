#ifndef QUATERNION_H
#define QUATERNION_H

#include "arm_math.h"
#include "matrix.h"
#include <cmath>
#include "Attitude_Data_Core.h"

/**
 * @brief 四元数类 (float)
 */
class Quaternion
{
public:
    float w;  // 实部
    float x;  // 虚部 i 分量
    float y;  // 虚部 j 分量
    float z;  // 虚部 k 分量

    /**
     * @brief 默认构造 (单位四元数)
     */
    Quaternion() : w(1.0f), x(0.0f), y(0.0f), z(0.0f)
    {
    }

    /**
     * @brief 从系数直接构造
     * @param w 实部系数
     * @param x 虚部 x 分量
     * @param y 虚部 y 分量
     * @param z 虚部 z 分量
     */
    Quaternion(float w, float x, float y, float z) : w(w), x(x), y(y), z(z)
    {
    }

    /**
     * @brief 从向量构造，输入为 [w, x, y, z] (4×1 列向量)
     * @param coeff 系数列向量
     */
    explicit Quaternion(const Vectorf<4>& coeff) : w(coeff[0][0]), x(coeff[1][0]), y(coeff[2][0]), z(coeff[3][0])
    {
    }

    /**
     * @brief 系数列向量 (w, x, y, z)
     * @return 4×1 列向量 [w, x, y, z]^T
     */
    Vectorf<4> coeffs() const
    {
        float d[4] = {w, x, y, z};
        return Vectorf<4>(d);
    }

    /**
     * @brief 虚部向量 (x, y, z)
     * @return 3×1 列向量 [x, y, z]^T
     */
    Vectorf<3> vec() const
    {
        float d[3] = {x, y, z};
        return Vectorf<3>(d);
    }

    /**
     * @brief 模的平方
     */
    float squaredNorm() const
    {
        return w * w + x * x + y * y + z * z;
    }

    /**
     * @brief 模
     */
    float norm() const;

    /**
     * @brief 原地归一化
     * @return *this (已归一化)
     */
    Quaternion& normalize();

    /**
     * @brief 返回归一化后的副本
     */
    Quaternion normalized() const
    {
        Quaternion q(*this);
        q.normalize();
        return q;
    }

    /**
     * @brief 共轭四元数
     */
    Quaternion conjugate() const
    {
        return Quaternion(w, -x, -y, -z);
    }

    /**
     * @brief 逆四元数: conj(q) / |q|²
     */
    Quaternion inverse() const;

    /**
     * @brief 四元数乘法 (Hamilton积)
     */
    Quaternion operator*(const Quaternion& q) const;

    Quaternion& operator*=(const Quaternion& q)
    {
        *this = *this * q;
        return *this;
    }

    Quaternion operator*(float s) const
    {
        return Quaternion(w * s, x * s, y * s, z * s);
    }

    Quaternion operator/(float s) const
    {
        float inv_s = 1.0f / s;
        return Quaternion(w * inv_s, x * inv_s, y * inv_s, z * inv_s);
    }

    Quaternion operator+(const Quaternion& q) const
    {
        return Quaternion(w + q.w, x + q.x, y + q.y, z + q.z);
    }

    Quaternion operator-(const Quaternion& q) const
    {
        return Quaternion(w - q.w, x - q.x, y - q.y, z - q.z);
    }

    Quaternion operator-() const
    {
        return Quaternion(-w, -x, -y, -z);
    }

    /**
     * @brief 旋转 3D 向量
     * @param v 待旋转的列向量
     * @return 旋转后的列向量
     */
    Vectorf<3> operator*(const Vectorf<3>& v) const;

    /**
     * @brief 转换为 3×3 旋转矩阵
     */
    Matrixf<3, 3> toRotationMatrix() const;

    /**
     * @brief 转换为项目约定的欧拉角
     * @details 旋转顺序为Z轴yaw、X'轴pitch、Y''轴roll。
     * @return Vectorf<3> [roll, pitch, yaw]^T (rad)
     */
    Vectorf<3> toEulerAngles() const;

    /**
     * @brief 单位四元数
     */
    static Quaternion Identity()
    {
        return Quaternion(1.0f, 0.0f, 0.0f, 0.0f);
    }

    /**
     * @brief 从角轴构造 (axis‑angle)
     * @param angle 旋转角 (弧度)
     * @param axis  旋转轴 (应为单位向量)
     */
    static Quaternion FromAngleAxis(float angle, const Vectorf<3>& axis);

    /**
     * @brief 从项目约定的欧拉角构造四元数
     * @details 旋转顺序为 Z-X-Y
     * @param roll  绕Y''轴转角，单位弧度
     * @param pitch 绕X'轴转角，单位弧度
     * @param yaw   绕Z轴转角，单位弧度
     */
    static Quaternion FromEulerAngles(float roll, float pitch, float yaw);

    /**
     * @brief 从项目约定的欧拉角构造四元数
     * @details 旋转顺序为 Z-X-Y
     * @param euler_angle 欧拉角
     */
    static Quaternion FromEulerAngles(const EulerAngle& euler_angle);

    bool operator==(const Quaternion& q) const
    {
        return (w == q.w) && (x == q.x) && (y == q.y) && (z == q.z);
    }

    bool operator!=(const Quaternion& q) const
    {
        return !(*this == q);
    }

    /**
     * @brief 近似相等 (各系数差值的绝对值均小于 epsilon)
     */
    bool isApprox(const Quaternion& q, float eps = 1e-6f) const
    {
        return (std::fabs(w - q.w) < eps) && (std::fabs(x - q.x) < eps) &&
               (std::fabs(y - q.y) < eps) && (std::fabs(z - q.z) < eps);
    }
};

inline Quaternion operator*(float s, const Quaternion& q)
{
    return q * s;
}

namespace quat
{
    /**
     * @brief 四元数系数向量的点积
     */
    inline float dot(const Quaternion& q1, const Quaternion& q2)
    {
        return q1.w * q2.w + q1.x * q2.x + q1.y * q2.y + q1.z * q2.z;
    }

    /**
     * @brief 线性插值 (Lerp)
     */
    Quaternion lerp(const Quaternion& q1, const Quaternion& q2, float t);

    /**
     * @brief 球面线性插值 (Slerp)
     */
    Quaternion slerp(const Quaternion& q1, const Quaternion& q2, float t);

    /**
     * @brief 简化为角轴表示
     * @param[in]  q     输入四元数
     * @param[out] angle 旋转角 (弧度), [0, π]
     * @param[out] axis  旋转轴 (单位向量)
     */
    void toAngleAxis(const Quaternion& q, float& angle, Vectorf<3>& axis);

    /**
     * @brief 格式化四元数
     * @param q 四元数
     * @param float_fmt 浮点数格式
     * @return 格式化字符串
     */
    const char* format(const Quaternion& q, const char* float_fmt = "%f");

}  // namespace quat

#endif  // QUATERNION_H
