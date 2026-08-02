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

#include "GeometricController.hpp"

#include <cstdint>

namespace l1_quad
{

struct NativeQuaternion
{
	float w{1.f};
	float x{0.f};
	float y{0.f};
	float z{0.f};
};

struct NativeLiveShadowSelfTestResult
{
	bool passed{false};
	float maximum_error{0.f};
	float hover_thrust_n{0.f};
	float restoring_roll_moment_n_m{0.f};
	std::uint32_t checks{0};
	std::uint32_t failures{0};
};

class NativeLiveShadowBridge
{
public:
	static bool quaternionToRotationBodyNed(
		const NativeQuaternion &quaternion,
		Matrix3f &rotation_body_ned);

	static float yawFromRotationBodyNed(
		const Matrix3f &rotation_body_ned);

	static NativeTrajectoryPoint holdReference(
		const NativeVehicleState &state);

	static NativeLiveShadowSelfTestResult runSelfTest();
};

} // namespace l1_quad
