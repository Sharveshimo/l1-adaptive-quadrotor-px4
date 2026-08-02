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

constexpr std::uint16_t kMomentHandoffDebugArrayId = 5105;
constexpr char kMomentHandoffDebugArrayName[] = "l1moment";
constexpr float kMomentHandoffDebugSchemaVersion = 2.f;

enum class MomentHandoffDebugIndex : std::size_t
{
	SchemaVersion = 0,
	RequestSchemaVersion,
	RequestReceived,
	RequestUpdated,
	Fresh,
	SequenceValid,
	SampleValid,
	Finite,
	SourceFlagsValid,
	BoundsValid,
	ClampIdentityValid,
	ProposalIdentityValid,
	BaseMatch,
	AttitudeValid,
	TiltValid,
	BodyRateValid,
	LocalEligible,
	Accepted,
	ApplicationEnabled,
	ApplyRequested,
	CorrectionApplied,
	RequestReady,
	RequestShadowOnly,
	RequestEnvelopeValid,
	RequestObserverValid,
	RequestTimingValid,
	RequestAuthorityValid,
	RequestBodyFrameFrd,
	RequestUnitsNm,
	RequestAgeMs,
	SampleSkewMs,
	BaseError,
	TiltRad,
	BodyRateNormRadS,
	RawRollMomentNm,
	RawPitchMomentNm,
	RawYawMomentNm,
	TransportRollMomentNm,
	TransportPitchMomentNm,
	TransportYawMomentNm,
	AppliedRollMomentNm,
	AppliedPitchMomentNm,
	AppliedYawMomentNm,
	NormalizedRollTorque,
	NormalizedPitchTorque,
	NormalizedYawTorque,
	LocalTorqueX,
	LocalTorqueY,
	LocalTorqueZ,
	OutputTorqueX,
	OutputTorqueY,
	OutputTorqueZ,
	OutputError,
	MaximumAppliedRollPitchMomentNm,
	MaximumAppliedNormalizedTorque,
	RequestSequence,
	AcceptedCycles,
	RejectedCycles,
	Count
};

static_assert(
	static_cast<std::size_t>(MomentHandoffDebugIndex::Count) == 58,
	"l1moment schema must fill the 58-field debug_array payload");

} // namespace l1_quad
