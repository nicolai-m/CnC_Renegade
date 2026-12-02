// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef RBODYLATENCY_H
#define RBODYLATENCY_H

#include "quat.h"
#include "vector3.h"

struct RigidBodyHistoryMatch {
    float Fraction;
    float ErrorSquared;
};

inline float Rigid_Body_Quaternion_Dot(const Quaternion &a, const Quaternion &b)
{
    return a.X * b.X + a.Y * b.Y + a.Z * b.Z + a.W * b.W;
}

inline RigidBodyHistoryMatch Match_Rigid_Body_History_Pose(const Vector3 &target, const Quaternion &orientation,
    const Vector3 &start, const Quaternion &start_rotation, const Vector3 &end, Quaternion end_rotation)
{
    // At low speed, nearly identical positions can span a large turn. Include the quaternion's
    // shortest-arc chord in the projection, with about 10 cm of weight per 30 degrees of rotation.
    const float rotation_weight = 0.16f;
    end_rotation.Make_Closest(start_rotation);
    Quaternion target_rotation(orientation);
    target_rotation.Make_Closest(start_rotation);
    const Vector3 displacement = end - start;
    const Quaternion rotation = end_rotation - start_rotation;
    const float span = displacement.Length2() + rotation_weight * rotation.Length2();
    const float fraction = span > 0 ? WWMath::Clamp((Vector3::Dot_Product(target - start, displacement) +
        rotation_weight * Rigid_Body_Quaternion_Dot(target_rotation - start_rotation, rotation)) / span) : 0;
    const Vector3 position_error = target - (start + fraction * displacement);
    Quaternion sampled_rotation;
    Fast_Slerp(sampled_rotation, start_rotation, end_rotation, fraction);
    const float rotation_error = 2 * (1 - WWMath::Clamp(WWMath::Fabs(
        Rigid_Body_Quaternion_Dot(orientation, sampled_rotation))));
    RigidBodyHistoryMatch match = {fraction, position_error.Length2() + rotation_weight * rotation_error};
    return match;
}

inline bool Rigid_Body_Needs_Rotation_Correction(const Quaternion &error)
{
    return WWMath::Fabs(error.W) < 0.99999f;
}

inline bool Rigid_Body_Should_Snap(float position_error_squared, float server_speed_squared,
    const Quaternion &rotation_error, bool allow_rotation_snap)
{
    const bool far_away = position_error_squared > 3.0f * 3.0f;
    const bool large_turn = WWMath::Fabs(rotation_error.W) < 0.966f; // About 30 degrees.
    return (far_away && server_speed_squared < 0.5f * 0.5f) || ((far_away || allow_rotation_snap) && large_turn);
}

#endif
