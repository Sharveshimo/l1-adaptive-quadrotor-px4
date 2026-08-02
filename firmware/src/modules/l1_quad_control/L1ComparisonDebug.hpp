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

#include <cstddef>
#include <cstdint>

namespace l1_quad
{

constexpr std::uint16_t kComparisonDebugArrayId = 5102;
constexpr char kComparisonDebugArrayName[] = "l1compare";
constexpr float kComparisonDebugSchemaVersion = 2.f;

// One record contains both predictor legs. Keeping both legs in one uORB
// sample avoids same-topic queue and logger multi-instance ambiguity.
enum class ComparisonDebugIndex : std::size_t
{
	SchemaVersion = 0,
	ActivationState,
	StateValid,
	StateTimingValid,
	MotorTimingValid,
	AuthorityOk,
	Armed,
	Airborne,
	GeometricBaselineValid,
	MotorBaselineValid,
	GeometricL1Valid,
	MotorL1Valid,
	CallbackDtMs,
	MotorAgeMs,
	MotorRateSkewMs,
	AllocatorAgeMs,
	SetpointPairValid,
	MaximumUnallocatedNormalized,
	MotorControl0,
	MotorControl1,
	MotorControl2,
	MotorControl3,
	GeometricBaselineThrustN,
	GeometricBaselineRollMomentNm,
	GeometricBaselinePitchMomentNm,
	GeometricBaselineYawMomentNm,
	MotorBaselineThrustN,
	MotorBaselineRollMomentNm,
	MotorBaselinePitchMomentNm,
	MotorBaselineYawMomentNm,
	GeometricRawThrustN,
	GeometricRawRollMomentNm,
	GeometricRawPitchMomentNm,
	GeometricRawYawMomentNm,
	MotorRawThrustN,
	MotorRawRollMomentNm,
	MotorRawPitchMomentNm,
	MotorRawYawMomentNm,
	RequestedThrustZ,
	RequestedTorqueX,
	RequestedTorqueY,
	RequestedTorqueZ,
	GeometricMaximumRawAdaptive,
	MotorMaximumRawAdaptive,
	GeometricMaximumLimitedAdaptive,
	MotorMaximumLimitedAdaptive,
	GeometricLimitedCycles,
	MotorLimitedCycles,
	GeometricUpdates,
	MotorUpdates,
	GeometricResets,
	MotorResets,
	GeometricInvalidCycles,
	MotorInvalidCycles,
	TimestampRegressions,
	ControlPublications,
	DiagnosticPublications,
	FlightEnvelopeEnabled,
	Count
};

static_assert(
	static_cast<std::size_t>(ComparisonDebugIndex::Count) == 58,
	"l1compare schema must fill the 58-field debug_array payload");

} // namespace l1_quad
