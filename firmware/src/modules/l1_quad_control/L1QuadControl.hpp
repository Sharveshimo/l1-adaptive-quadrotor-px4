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
#include "L1Activation.hpp"
#include "L1Adaptive.hpp"
#include "LiveShadow.hpp"
#include "L1ShadowDebug.hpp"
#include "L1ComparisonDebug.hpp"
#include "L1ProspectiveDebug.hpp"
#include "L1FlightEnvelope.hpp"
#include "Px4MotorWrenchBridge.hpp"
#include "ProspectiveThrustMapper.hpp"

#include <drivers/drv_hrt.h>
#include <lib/perf/perf_counter.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/px4_work_queue/WorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/PublicationMulti.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/actuator_motors.h>
#include <uORB/topics/control_allocator_status.h>
#include <uORB/topics/debug_array.h>
#include <uORB/topics/home_position.h>
#include <uORB/topics/l1_moment_correction.h>
#include <uORB/topics/l1_thrust_correction.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/vehicle_thrust_setpoint.h>
#include <uORB/topics/vehicle_torque_setpoint.h>

#include <cstdint>

class L1QuadControl : public ModuleBase, public px4::WorkItem
{
public:
	static Descriptor desc;

	L1QuadControl();
	~L1QuadControl() override;

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);

	bool init();
	int print_status() override;

private:
	void Run() override;
	void updateDiagnostics(const vehicle_angular_velocity_s &angular_velocity);
	void updateLiveShadow(const vehicle_angular_velocity_s &angular_velocity);
	void updateInputConsistentShadow();
	void updateProspectiveThrustCorrection();
	void publishThrustCorrectionRequest(
		hrt_abstime now,
		const vehicle_angular_velocity_s &angular_velocity);
	void publishMomentCorrectionRequest(
		hrt_abstime now,
		const vehicle_angular_velocity_s &angular_velocity);
	void resetLivePredictors();
	void publishShadowDiagnostic(
		hrt_abstime now,
		const vehicle_angular_velocity_s &angular_velocity);
	void report() const;

	static float ageMs(hrt_abstime now, uint64_t timestamp);
	static float skewMs(uint64_t first_timestamp, uint64_t second_timestamp);
	static bool finite3(const float value[3]);
	static bool attitudeValid(const vehicle_attitude_s &attitude);
	static bool localPositionValid(const vehicle_local_position_s &local_position);
	static bool homePositionValid(const home_position_s &home_position);
	static float maximumAbsolute(const l1_quad::Vector4f &value);
	static float maximumAbsolute3(const float value[3]);

	uORB::SubscriptionCallbackWorkItem _vehicle_angular_velocity_sub{this, ORB_ID(vehicle_angular_velocity)};
	uORB::PublicationMulti<debug_array_s> _debug_array_pub{ORB_ID(debug_array)};
	uORB::Publication<l1_moment_correction_s> _l1_moment_correction_pub{ORB_ID(l1_moment_correction)};
	uORB::Publication<l1_thrust_correction_s> _l1_thrust_correction_pub{ORB_ID(l1_thrust_correction)};
	uORB::Subscription _vehicle_attitude_sub{ORB_ID(vehicle_attitude)};
	uORB::Subscription _vehicle_local_position_sub{ORB_ID(vehicle_local_position)};
	uORB::Subscription _home_position_sub{ORB_ID(home_position)};
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};
	uORB::Subscription _vehicle_land_detected_sub{ORB_ID(vehicle_land_detected)};
	uORB::Subscription _control_allocator_status_sub{ORB_ID(control_allocator_status)};
	uORB::Subscription _actuator_motors_sub{ORB_ID(actuator_motors)};
	uORB::Subscription _vehicle_thrust_setpoint_sub{ORB_ID(vehicle_thrust_setpoint)};
	uORB::Subscription _vehicle_torque_setpoint_sub{ORB_ID(vehicle_torque_setpoint)};

	vehicle_attitude_s _vehicle_attitude{};
	vehicle_local_position_s _vehicle_local_position{};
	home_position_s _home_position{};
	vehicle_status_s _vehicle_status{};
	vehicle_land_detected_s _vehicle_land_detected{};
	control_allocator_status_s _control_allocator_status{};
	actuator_motors_s _actuator_motors{};
	vehicle_thrust_setpoint_s _vehicle_thrust_setpoint{};
	vehicle_torque_setpoint_s _vehicle_torque_setpoint{};

	l1_quad::ActivationStateMachine _activation_state_machine;
	l1_quad::ActivationOutput _activation_output{};
	l1_quad::FlightEnvelope _flight_envelope{};
	l1_quad::FlightEnvelopeOutput _flight_envelope_output{};

	l1_quad::NativeGeometricController _live_geometric_controller{};
	l1_quad::NativeL1Adaptive _live_l1_adaptive;
	l1_quad::NativeTrajectoryPoint _live_hold_reference{};
	l1_quad::NativeVehicleState _live_vehicle_state{};
	l1_quad::NativeThrustMomentCommand _live_baseline_command{};
	l1_quad::NativeGeometricDebug _live_geometric_debug{};
	l1_quad::NativeL1Debug _live_l1_debug{};
	l1_quad::Vector4f _live_adaptive_candidate{};

	bool _live_reference_valid{false};
	bool _live_reference_frozen{false};
	bool _live_baseline_valid{false};
	bool _live_l1_valid{false};

	uint64_t _live_reference_capture_count{0};
	uint64_t _live_baseline_cycle_count{0};
	uint64_t _live_l1_update_count{0};
	uint64_t _live_l1_reset_count{0};
	uint64_t _live_l1_limit_count{0};
	uint64_t _live_invalid_cycle_count{0};
	uint64_t _diagnostic_publish_count{0};
	uint64_t _diagnostic_publish_failure_count{0};

	float _live_maximum_raw_adaptive{0.f};
	float _live_maximum_limited_adaptive{0.f};

	l1_quad::Px4MotorWrenchBridge _motor_wrench_bridge{};
	l1_quad::NativeL1Adaptive _input_l1_adaptive;
	l1_quad::Px4MotorWrenchDebug _input_wrench_debug{};
	l1_quad::NativeThrustMomentCommand _input_baseline_command{};
	l1_quad::NativeL1Debug _input_l1_debug{};
	l1_quad::Vector4f _input_adaptive_candidate{};

	bool _input_baseline_valid{false};
	bool _input_l1_valid{false};
	bool _motor_fresh{false};
	bool _motor_timing_valid{false};
	bool _thrust_setpoint_fresh{false};
	bool _torque_setpoint_fresh{false};
	bool _setpoint_pair_valid{false};
	bool _allocator_fresh{false};
	bool _allocator_achieved{false};

	uint64_t _input_l1_update_count{0};
	uint64_t _input_l1_reset_count{0};
	uint64_t _input_l1_limit_count{0};
	uint64_t _input_invalid_cycle_count{0};

	float _input_maximum_raw_adaptive{0.f};
	float _input_maximum_limited_adaptive{0.f};
	float _maximum_unallocated_normalized{0.f};

	l1_quad::ProspectiveThrustMapper _prospective_thrust_mapper{};
	l1_quad::ProspectiveThrustOutput _prospective_thrust_output{};
	uint64_t _prospective_thrust_update_count{0};
	uint64_t _prospective_thrust_reset_count{0};
	uint64_t _prospective_thrust_ready_count{0};
	uint64_t _prospective_magnitude_limit_count{0};
	uint64_t _prospective_slew_limit_count{0};
	uint64_t _prospective_headroom_limit_count{0};
	uint64_t _prospective_normalized_limit_count{0};
	uint64_t _handoff_sequence{0};
	uint64_t _handoff_publish_count{0};
	uint64_t _handoff_publish_failure_count{0};
	uint64_t _moment_handoff_sequence{0};
	uint64_t _moment_handoff_publish_count{0};
	uint64_t _moment_handoff_publish_failure_count{0};

	perf_counter_t _loop_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": cycle")};
	perf_counter_t _loop_interval_perf{perf_alloc(PC_INTERVAL, MODULE_NAME": interval")};

	hrt_abstime _first_sample_time{0};
	hrt_abstime _last_report_time{0};
	hrt_abstime _last_diagnostic_publish_time{0};
	uint64_t _last_angular_velocity_sample{0};
	uint64_t _last_attitude_sample{0};
	uint64_t _last_local_position_sample{0};
	uint64_t _last_motor_sample{0};
	uint64_t _last_thrust_setpoint_sample{0};
	uint64_t _last_torque_setpoint_sample{0};

	uint64_t _sample_count{0};
	uint64_t _dt_sample_count{0};
	uint64_t _timestamp_regression_count{0};
	uint64_t _activation_transition_count{0};
	uint64_t _shadow_cycle_count{0};
	uint64_t _flight_envelope_entry_count{0};
	uint64_t _flight_envelope_exit_count{0};

	double _sum_dt_s{0.0};
	float _minimum_dt_s{0.f};
	float _maximum_dt_s{0.f};

	float _current_dt_s{0.f};
	float _angular_velocity_age_ms{0.f};
	float _attitude_age_ms{0.f};
	float _local_position_age_ms{0.f};
	float _land_detector_age_ms{0.f};
	float _allocator_age_ms{0.f};
	float _attitude_rate_skew_ms{0.f};
	float _position_rate_skew_ms{0.f};
	float _motor_age_ms{0.f};
	float _motor_rate_skew_ms{0.f};
	float _thrust_setpoint_age_ms{0.f};
	float _torque_setpoint_age_ms{0.f};
	float _thrust_torque_skew_ms{0.f};
	float _thrust_rate_skew_ms{0.f};
	float _torque_rate_skew_ms{0.f};

	bool _state_valid{false};
	bool _timing_valid{false};
	bool _actuator_authority_ok{false};
	bool _armed{false};
	bool _airborne{false};
	bool _timestamp_monotonic{true};

	l1_quad::NativeL1SelfTestResult _l1_self_test{};
	l1_quad::NativeGeometricSelfTestResult _geometric_self_test{};
	l1_quad::NativeLiveShadowSelfTestResult _live_shadow_self_test{};
	l1_quad::Px4MotorWrenchSelfTestResult _motor_wrench_self_test{};
	l1_quad::FlightEnvelopeSelfTestResult _flight_envelope_self_test{};
	l1_quad::ProspectiveThrustSelfTestResult _prospective_thrust_self_test{};
};
