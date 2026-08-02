/****************************************************************************
 *
 *   Copyright (c) 2026 L1 Quadrotor Project Contributors.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
 *
 ****************************************************************************/

#pragma once

#include "L1Adaptive.hpp"

#include <cstdint>

namespace l1_quad
{

struct NativeGeometricGains
{
	Vector3f k_position{18.f, 18.f, 27.6f};
	Vector3f k_velocity{4.f, 4.f, 6.f};
	Vector3f k_rotation{5.4f, 5.4f, 0.092f};
	Vector3f k_angular_velocity{0.6f, 0.6f, 0.023f};
};

struct NativeTrajectoryPoint
{
	Vector3f position_ned{};
	Vector3f velocity_ned{};
	Vector3f acceleration_ned{};
	Vector3f jerk_ned{};
	Vector3f snap_ned{};
	float yaw_rad{0.f};
	float yaw_rate_rad_s{0.f};
	float yaw_acceleration_rad_s2{0.f};
	bool valid{false};
};

struct NativeGeometricDebug
{
	Vector3f position_error_ned{};
	Vector3f velocity_error_ned{};
	Vector3f target_force_ned{};
	Vector3f attitude_error{};
	Vector3f angular_velocity_error_body{};
	float thrust_n{0.f};
	Vector3f moment_n_m{};
	bool valid{false};
};

struct NativeGeometricSelfTestResult
{
	bool passed{false};
	float maximum_error{0.f};
	float hover_thrust_n{0.f};
	float positive_roll_moment_n_m{0.f};
	float positive_pitch_moment_n_m{0.f};
	std::uint32_t checks{0};
	std::uint32_t failures{0};
};

class NativeGeometricController
{
public:
	NativeGeometricController(
		const NativeVehicleParameters &vehicle_parameters = NativeVehicleParameters{},
		const NativeGeometricGains &gains = NativeGeometricGains{});

	NativeThrustMomentCommand compute(
		const NativeVehicleState &state,
		const NativeTrajectoryPoint &reference,
		NativeGeometricDebug *debug = nullptr) const;

	static NativeGeometricSelfTestResult runSelfTest();

private:
	NativeVehicleParameters _vehicle_parameters{};
	NativeGeometricGains _gains{};
};

} // namespace l1_quad
