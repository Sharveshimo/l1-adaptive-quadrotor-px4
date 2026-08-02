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

constexpr std::uint16_t kProspectiveDebugArrayId = 5103;
constexpr char kProspectiveDebugArrayName[] = "l1prospect";
constexpr float kProspectiveDebugSchemaVersion = 1.f;

enum class ProspectiveDebugIndex : std::size_t
{
	SchemaVersion = 0,
	ActivationState,
	StateValid,
	StateTimingValid,
	MotorTimingValid,
	AuthorityOk,
	Armed,
	Airborne,
	FlightEnvelopeEnabled,
	MotorBaselineValid,
	MotorL1Valid,
	MapperGatesValid,
	MapperReady,
	MapperMagnitudeLimited,
	MapperSlewLimited,
	MapperHeadroomLimited,
	MapperNormalizedLimited,
	CallbackDtMs,
	MotorAgeMs,
	AllocatorAgeMs,
	MaximumUnallocatedNormalized,
	RequestedThrustZ,
	MotorBaselineThrustN,
	MotorRawThrustN,
	MotorRawRollMomentNm,
	MotorRawPitchMomentNm,
	MotorRawYawMomentNm,
	FilteredCorrectionN,
	MagnitudeLimitedCorrectionN,
	SlewLimitedCorrectionN,
	HeadroomLimitedCorrectionN,
	CurrentEquivalentControl,
	TargetEquivalentControl,
	ProposedThrustZDelta,
	ProposedThrustZ,
	UpwardHeadroomN,
	DownwardHeadroomN,
	AppliedCorrectionN,
	AppliedThrustZDelta,
	MotorMaximumRawAdaptive,
	MotorUpdates,
	MotorResets,
	MotorInvalidCycles,
	MapperUpdates,
	MapperResets,
	MapperReadyCycles,
	MapperMagnitudeLimitedCycles,
	MapperSlewLimitedCycles,
	MapperHeadroomLimitedCycles,
	MapperNormalizedLimitedCycles,
	TimestampRegressions,
	ControlPublications,
	DiagnosticPublications,
	MotorControl0,
	MotorControl1,
	MotorControl2,
	MotorControl3,
	SetpointPairValid,
	Count
};

static_assert(
	static_cast<std::size_t>(ProspectiveDebugIndex::Count) == 58,
	"l1prospect schema must fill the 58-field debug_array payload");

} // namespace l1_quad
