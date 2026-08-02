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

constexpr std::uint16_t kShadowDebugArrayId = 5101;
constexpr char kShadowDebugArrayName[] = "l1shadow";
constexpr float kShadowDebugSchemaVersion = 1.f;

// Schema for debug_array.data. Keep append-only so recorded logs remain
// interpretable across later controller milestones.
enum class ShadowDebugIndex : std::size_t
{
	SchemaVersion = 0,
	ActivationState,
	StateValid,
	TimingValid,
	AuthorityOk,
	Armed,
	Airborne,
	ReferenceValid,
	ReferenceFrozen,
	BaselineValid,
	L1Valid,
	CallbackDtMs,
	AngularVelocityAgeMs,
	AttitudeAgeMs,
	PositionAgeMs,
	LandDetectorAgeMs,
	AllocatorAgeMs,
	AttitudeRateSkewMs,
	PositionRateSkewMs,
	BaselineThrustN,
	BaselineRollMomentNm,
	BaselinePitchMomentNm,
	BaselineYawMomentNm,
	CandidateThrustN,
	CandidateRollMomentNm,
	CandidatePitchMomentNm,
	CandidateYawMomentNm,
	RawThrustN,
	RawRollMomentNm,
	RawPitchMomentNm,
	RawYawMomentNm,
	AngularVelocityXRadS,
	AngularVelocityYRadS,
	AngularVelocityZRadS,
	PositionNorthM,
	PositionEastM,
	PositionDownM,
	VelocityNorthMS,
	VelocityEastMS,
	VelocityDownMS,
	QuaternionW,
	QuaternionX,
	QuaternionY,
	QuaternionZ,
	ReferenceNorthM,
	ReferenceEastM,
	ReferenceDownM,
	ReferenceYawRad,
	L1Updates,
	L1Resets,
	L1LimitedCycles,
	InvalidCycles,
	MaximumRawAdaptive,
	MaximumLimitedAdaptive,
	ActivationTransitions,
	TimestampRegressions,
	ControlPublications,
	DiagnosticPublications,
	Count
};

} // namespace l1_quad
