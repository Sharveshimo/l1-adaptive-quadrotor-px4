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

#include <cstdint>

namespace l1_quad
{

struct FlightEnvelopeParameters
{
	float enter_height_m{0.75f};
	float exit_height_m{0.50f};
};

struct FlightEnvelopeInput
{
	bool armed{false};
	bool basic_airborne{false};
	bool ground_contact{false};
	bool local_position_valid{false};
	bool takeoff_reference_valid{false};
	float position_z_ned{0.f};
	float takeoff_z_ned{0.f};
};

struct FlightEnvelopeOutput
{
	bool ground_reference_valid{false};
	bool height_valid{false};
	bool inside{false};
	bool entered{false};
	bool exited{false};
	float ground_z_ned{0.f};
	float height_above_takeoff_m{0.f};
};

struct FlightEnvelopeSelfTestResult
{
	bool passed{false};
	std::uint32_t checks{0};
	std::uint32_t failures{0};
	float maximum_error{0.f};
};

class FlightEnvelope
{
public:
	explicit FlightEnvelope(
		const FlightEnvelopeParameters &parameters =
			FlightEnvelopeParameters{});

	void reset();

	FlightEnvelopeOutput update(
		const FlightEnvelopeInput &input);

	const FlightEnvelopeParameters &parameters() const
	{
		return _parameters;
	}

	static FlightEnvelopeSelfTestResult runSelfTest();

private:
	FlightEnvelopeOutput output(
		bool entered,
		bool exited,
		bool height_valid,
		float height_above_takeoff_m) const;

	FlightEnvelopeParameters _parameters{};
	bool _ground_reference_valid{false};
	bool _inside{false};
	float _ground_z_ned{0.f};
};

} // namespace l1_quad
