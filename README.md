# L1 Adaptive Quadrotor Control in PX4

A PX4-native integration of L1 adaptive control for quadrotor disturbance compensation, developed and validated in PX4 SITL with Gazebo.

## Browse the implementation

The repository includes the actual contributed source files, not only documentation:

- [`firmware/src/modules/l1_quad_control/`](firmware/src/modules/l1_quad_control/) — adaptive controller, predictor, envelope, and PX4 integration
- [`firmware/src/modules/mc_rate_control/`](firmware/src/modules/mc_rate_control/) — validated thrust and moment handoff into PX4 rate control
- [`firmware/msg/`](firmware/msg/) — L1 correction message definitions
- [`tools/validation/`](tools/validation/) — SITL configuration and ULog validation tools
- [`validation/contributed-files.txt`](validation/contributed-files.txt) — every file changed relative to the original PX4 base
- [`patches/px4-l1-phase2b.patch`](patches/px4-l1-phase2b.patch) — complete project patch

The `firmware/` directory is a focused, browseable snapshot of the files changed by this project. The linked PX4 fork remains the complete buildable firmware tree.

## Current status

The current validated milestone implements bounded active L1 augmentation for:

- Collective thrust
- Roll moment
- Pitch moment

L1 yaw authority is intentionally disabled at this stage. Invalid, stale, or ineligible L1 requests return the control path to the original PX4 output.

**Validated milestone:** Phase 2B  
**Validated commit:** `b39894d5e5`  
**Validated tag:** `l1-moment-active-phase2b-validated`

## What I implemented

- Native PX4 L1 control module
- Translational and rotational adaptive estimation path
- Active thrust correction handoff
- Active roll and pitch moment correction handoff
- Physical and normalized authority limits
- Slew-rate limiting
- Request freshness, sequence, timing, frame, unit, and validity checks
- Source-loss and airborne-restart handling
- Exact stock-PX4 fallback when augmentation is ineligible
- Multi-stream telemetry and automated ULog validation

## Validation completed

- Nominal stable hover
- Centered 0.20 kg payload disturbance test
- Source-loss and stale-request fallback
- Airborne source restart and recovery
- Positive and negative roll excitation
- Positive and negative pitch excitation
- Zero L1 yaw authority
- No failsafes, GCS losses, or logging dropouts in the final tests

## Relationship to the original L1Quad project

This work ports the L1 adaptive estimation and augmentation path into PX4 with an additional safety-focused handoff architecture.

It does **not yet claim full behavioral equivalence** with the original L1Quad repository. The current implementation retains PX4's existing flight-control stack as the baseline controller. The original project's complete geometric baseline controller, trajectory generator, and circle/figure-eight evaluation suite have not yet been fully reproduced.


## Code and contribution history

- Buildable PX4 firmware branch:  
  https://github.com/Sharveshimo/PX4-Autopilot/tree/l1-moment-active-phase2b

- Validated source tag:  
  https://github.com/Sharveshimo/PX4-Autopilot/tree/l1-moment-active-phase2b-validated

- Comparison showing the project changes:  
  https://github.com/Sharveshimo/PX4-Autopilot/compare/6fddba4037...l1-moment-active-phase2b

The `validation/` directory records the commit history, changed files, and validated milestone. The `patches/` directory contains the complete project diff against the original PX4 base.

## Demo

A short SITL demonstration and validation summary will be added here.

## Repository structure

```text
firmware/     Browseable snapshots of all contributed PX4 source files
tools/        Validation and SITL setup scripts
docs/         Architecture and design notes
validation/   Validated milestone and contribution summaries
patches/      Complete PX4 project patch
media/        Screenshots and diagrams
```
