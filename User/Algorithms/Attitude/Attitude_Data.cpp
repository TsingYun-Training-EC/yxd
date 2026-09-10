#include "Attitude_Data.h"

#include <cassert>
#include <cmath>
#include "Driver_math.h"
#include "quaternion.h"

float AttitudeData::yaw_speed() const
{
    float r = Math_Deg_To_Rad(angle.roll), p = Math_Deg_To_Rad(angle.pitch);
    return (-arm_sin_f32(r) * speed.x + arm_cos_f32(r) * speed.z) / arm_cos_f32(p);
}

float AttitudeData::pitch_speed() const
{
    float r = Math_Deg_To_Rad(angle.roll);
    return arm_cos_f32(r) * speed.x + arm_sin_f32(r) * speed.z;
}

float AttitudeData::roll_speed() const
{
    float p = Math_Deg_To_Rad(angle.pitch);
    return speed.y - arm_sin_f32(p) * yaw_speed();
}

Quaternion AttitudeData::quaternion() const
{
    return Quaternion::FromEulerAngles(Math_Deg_To_Rad(angle.roll), Math_Deg_To_Rad(angle.pitch), Math_Deg_To_Rad(angle.yaw));
}

AttitudeData AttitudeData::transformed(const Quaternion& source_from_target) const
{
    assert(source_from_target.squaredNorm() > 1e-12f);
    Quaternion normalized_transform = source_from_target.normalized();
    Quaternion target_quaternion = quaternion() * normalized_transform;
    Vectorf<3> target_euler = target_quaternion.toEulerAngles();

    float speed_data[3] = {speed.x, speed.y, speed.z};
    Vectorf<3> target_speed = normalized_transform.inverse() * Vectorf<3>(speed_data);

    return {
        .angle = {
            .pitch = Math_Rad_To_Deg(target_euler[1][0]),
            .yaw = Math_Rad_To_Deg(target_euler[2][0]),
            .roll = Math_Rad_To_Deg(target_euler[0][0]),
        },
        .speed = {
            .x = target_speed[0][0],
            .y = target_speed[1][0],
            .z = target_speed[2][0],
        },
    };
}

AttitudeData::Transform::Transform(const EulerAngle& source_from_target)
{
    this->source_from_target = Quaternion::FromEulerAngles(source_from_target);
}
