<!--
SPDX-FileCopyrightText: 2025 James Harton

SPDX-License-Identifier: Apache-2.0
-->

# Change Log

All notable changes to this project will be documented in this file.
See [Conventional Commits](Https://conventionalcommits.org) for commit guidelines.

<!-- changelog -->

## [v0.39.0](https://github.com/beam-bots/bb/compare/v0.38.1...v0.39.0) (2026-12-18)
### Breaking Changes:

* size collision boxes by their side lengths, bound meshes by their box, and resolve relative mesh paths against `priv` (#397) by James Harton

* collect robot-level sensors into `robot.sensors`, and reject transmissions on sensors without a joint (#390) by James Harton

* fail the compile on DSL errors that verifiers only warned about (#389) by James Harton

* report a driver's refusal to a `reply_on_reject?` caller (#392) by James Harton

* hold the robot in a pre-disarm state while its disarm command runs, and latch `:error` when one ends with the robot still armed (#386) by James Harton

* let reactive controllers filter by message type, and trip a `Threshold` on a nil reading (#377) by James Harton



### Improvements:

* add an upgrade guide and a diagnosing `mix bb.upgrade` for the next release (#398) by James Harton

* let components refuse a parameter change (#396) by James Harton

* generate `new!/2` on message payloads, and bring the message types reference back in line with the schemas (#394) by James Harton

* add `BB.Robot.Units.to_kelvin/1`, and say message values are SI (#369) by James Harton

* deprecate `BB.Diagnostic` (#368) by James Harton

### Bug Fixes:

* add `BB.Loop.reset/1` so a re-armed loop can start a new run, and a telemetry `:label` (#391) by James Harton

* trip a `Threshold` on a non-numeric reading before crashing it, and make reactive controllers follow parameter changes (#393) by James Harton

* track commands the runtime drops until they stop, and let `cancel` and pre-disarm work wait for them without blocking the runtime (#395) by James Harton

* let a disarm cancel running commands, and bound how long cancelled commands have to stop (#380) by James Harton

## [v0.38.1](https://github.com/beam-bots/bb/compare/v0.38.0...v0.38.1) (2026-12-09)




### Bug Fixes:

* make `BB.Sensor.Mimic` follow only its source joint and scale velocities (#362) by James Harton

* keep command categories out of the runtime's command map (#360) by James Harton

* start robot-level controllers before robot-level sensors (#355) (#359) by James Harton

## [v0.38.0](https://github.com/beam-bots/bb/compare/v0.37.0...v0.38.0) (2026-12-06)




### Improvements:

* let an estimator's `terminate/2` publish outputs (#356) by James Harton

* let an estimator cap how often it handles inputs with `max_rate/1` (#358) by James Harton

## [v0.37.0](https://github.com/beam-bots/bb/compare/v0.36.0...v0.37.0) (2026-12-03)
### Breaking Changes:

* safety: one safety controller per robot, and close the open risks from #352 (#353) by James Harton



### Bug Fixes:

* safety: run every disarm callback after crashes, and survive a callback that dies (#352) by James Harton

* keep configured robot options when `SIMULATE` is set (#350) by James Harton

## [v0.36.0](https://github.com/beam-bots/bb/compare/v0.35.0...v0.36.0) (2026-12-02)
### Breaking Changes:

* default `bb.add_nx_backend` to the pure-Elixir binary backend (#348) by James Harton



## [v0.35.0](https://github.com/beam-bots/bb/compare/v0.34.1...v0.35.0) (2026-12-01)
### Breaking Changes:

* describe `BB.Motion.Tracker` as the process its implementations are (#347) by James Harton



### Bug Fixes:

* check command handlers at compile time, and don't crash the runtime on one that won't start (#346) by James Harton

* `BB.Motion.move_to_multi/3` chain merging, `BB.Command.MoveTo` targets, and late awaiters of a crashed command (#345) by James Harton

* parameter names only need to be unique among their siblings (#344) by James Harton

* pass `--yes` from `bb.install` through to `bb.add_nx_backend` (#343) by James Harton

## [v0.34.1](https://github.com/beam-bots/bb/compare/v0.34.0...v0.34.1) (2026-11-30)


* docs: Update usage-rules to reflect new framework features.


## [v0.34.0](https://github.com/beam-bots/bb/compare/v0.33.2...v0.34.0) (2026-11-30)
### Breaking Changes:

* estimator: pluggable estimator input sources, sensor-nested supervision and message capture times (#338) by James Harton



### Bug Fixes:

* estimator: count the input that ends `:lost` towards `recover_after` (#339) by James Harton

* estimator: stop handing the robot's `:simulation` option to estimators (#337) by James Harton

## [v0.33.2](https://github.com/beam-bots/bb/compare/v0.33.1...v0.33.2) (2026-11-24)




### Improvements:

* recover from topology failure with a single `force_disarm/1`, and log why a robot faulted (#331) by James Harton

## [v0.33.1](https://github.com/beam-bots/bb/compare/v0.33.0...v0.33.1) (2026-11-23)




### Improvements:

* record joint-state history and look up configurations at a past time (#329) by James Harton

## [v0.33.0](https://github.com/beam-bots/bb/compare/v0.32.0...v0.33.0) (2026-10-14)
### Breaking Changes:

* return late and missing actuators as errors instead of exiting (#293) by James Harton



## [v0.32.0](https://github.com/beam-bots/bb/compare/v0.31.2...v0.32.0) (2026-10-12)
### Breaking Changes:

* unify the actuator command delivery API (#272) by James Harton

* arm epochs — fence actuator commands to their arming session (#271) by James Harton



### Improvements:

* generic estimator intake freshness, liveness and timing fixes (#270) by James Harton

### Bug Fixes:

* validate a command's `result/1` return before it reaches the runtime (#277) by James Harton

* ci: install the OS packages subprojects declare before building them (#269) by James Harton

## [v0.31.2](https://github.com/beam-bots/bb/compare/v0.31.1...v0.31.2) (2026-09-18)




### Bug Fixes:

* stop restarting a robot's topology once it has given up (#263) by James Harton

## [v0.31.1](https://github.com/beam-bots/bb/compare/v0.31.0...v0.31.1) (2026-09-12)




### Improvements:

* register running commands so anyone can cancel them (#260) by James Harton

## [v0.31.0](https://github.com/beam-bots/bb/compare/v0.30.1...v0.31.0) (2026-08-27)
### Breaking Changes:

* convert a unit-typed parameter into the unit it declares (#244) by James Harton



### Improvements:

* re-check the subproject PLT outside `mix check`'s parallel section (#246) by James Harton

* hold the small math types as floats rather than Nx tensors (#249) by James Harton

## [v0.30.1](https://github.com/beam-bots/bb/compare/v0.30.0...v0.30.1) (2026-08-23)




### Bug Fixes:

* render units without CLDR in compile-time error messages (#242) by James Harton

## [v0.30.0](https://github.com/beam-bots/bb/compare/v0.29.0...v0.30.0) (2026-08-21)
### Breaking Changes:

* make `BB.Actuator.set_position/4` synchronous so a refusal reaches the caller (#235) by James Harton



### Improvements:

* enforce `min`/`max` bounds on parameters (#234) by James Harton

## [v0.29.0](https://github.com/beam-bots/bb/compare/v0.28.1...v0.29.0) (2026-08-09)
### Breaking Changes:

* waypoint rates are optional, and survive a transmission (#226) by James Harton



## [v0.28.1](https://github.com/beam-bots/bb/compare/v0.28.0...v0.28.1) (2026-08-07)




### Bug Fixes:

* break the compile-time cycle that deadlocks the Elixir 1.19 compiler (#223) by James Harton

## [v0.28.0](https://github.com/beam-bots/bb/compare/v0.27.0...v0.28.0) (2026-08-05)




### Bug Fixes:

* vectorise `link_transforms/9` over a batch axis (#220) by James Harton

## [v0.27.0](https://github.com/beam-bots/bb/compare/v0.26.0...v0.27.0) (2026-08-04)




### Breaking Changes:

* implement multi-DoF (`:planar` and `:floating`) joints (#217)

## [0.26.0](https://github.com/beam-bots/bb/compare/v0.25.0...0.26.0) (2026-08-03)




### Bug Fixes:

* discard an already-delivered tick in `BB.Loop.cancel/1` (#214) by James Harton

* export `locals_without_parens` from `.formatter.exs` (#211) by James Harton

### Improvements:

* add `BB.Loop` for periodic component timing and health (#212) by James Harton

## [v0.25.0](https://github.com/beam-bots/bb/compare/v0.24.0...v0.25.0) (2026-08-02)




### Features:

* let an actuator declare the command payloads it accepts (#209) by James Harton

## [v0.24.0](https://github.com/beam-bots/bb/compare/v0.23.0...v0.24.0) (2026-08-01)




### Features:

* address actuators by name or by full path (#205) by James Harton

## [v0.23.0](https://github.com/beam-bots/bb/compare/v0.22.3...v0.23.0) (2026-08-01)
### Breaking Changes:

* unify actuator command delivery behind `handle_command/2` (#204) by James Harton



## [v0.22.3](https://github.com/beam-bots/bb/compare/v0.22.2...v0.22.3) (2026-07-30)




### Improvements:

* support runtime robot parameter defaults (#199) by James Harton

## [v0.22.2](https://github.com/beam-bots/bb/compare/v0.22.1...v0.22.2) (2026-07-24)




### Improvements:

* add semantic math inspection (#191) by James Harton

* add `test-third-party` CI workflow for external bb consumers (#163) by James Harton

## [v0.22.1](https://github.com/beam-bots/bb/compare/v0.22.0...v0.22.1) (2026-06-29)




### Bug Fixes:

* stop commands gracefully so cancellation isn't logged as a crash (#167) by James Harton

## [0.22.0](https://github.com/beam-bots/bb/compare/v0.21.0...0.22.0) (2026-06-26)



### Improvements:

* `defn` math core, FK, all-link transforms, and analytical Jacobians (#147) (#161) by James Harton

## [v0.21.0](https://github.com/beam-bots/bb/compare/v0.20.3...v0.21.0) (2026-06-25)




### Features:

* add shared BB.Error.Invalid.Bridge.* error modules (#145) (#159) by James Harton

## [v0.20.3](https://github.com/beam-bots/bb/compare/v0.20.2...v0.20.3) (2026-06-10)




### Improvements:

* generate a `robot_opts/0` helper for new robots (#142) by James Harton

## [v0.20.2](https://github.com/beam-bots/bb/compare/v0.20.1...v0.20.2) (2026-05-28)




### Bug Fixes:

* apply `options_schema` defaults at runtime, enforce component behaviour at compile time (#123) by James Harton

## [v0.20.1](https://github.com/beam-bots/bb/compare/v0.20.0...v0.20.1) (2026-05-27)




### Improvements:

* application-env robot config via `set_robot_param_default/4` (#122) by James Harton

## [v0.20.0](https://github.com/beam-bots/bb/compare/v0.19.0...v0.20.0) (2026-05-26)




### Features:

* estimator health transitions and command dispatch (Phase 2) by James Harton

* Covariance3/6 math types, estimator payloads, error types by James Harton

* BB.Estimator behaviour, DSL entity, and runtime wiring (Phase 1) by James Harton

## [v0.19.0](https://github.com/beam-bots/bb/compare/v0.18.0...v0.19.0) (2026-05-24)




### Features:

* add `BB.Message.Sensor.PowerState` for generic V/I/P readings (#114) by James Harton

## [v0.18.0](https://github.com/beam-bots/bb/compare/v0.17.1...v0.18.0) (2026-05-21)




### Features:

* model URDF `<transmission>` in the BB DSL (#110) by James Harton

* add `mix bb.from_urdf` URDF importer (#107) by James Harton

* bridge `BB.Safety.arm/1`/`disarm/1` to user-defined commands (#106) by James Harton

### Improvements:

* merge `mix bb.from_urdf` output into existing modules (#109) by James Harton

* add `nx_eigen` to the Nx backend choices in `bb.add_nx_backend` (#105) by James Harton

## [v0.17.1](https://github.com/beam-bots/bb/compare/v0.17.0...v0.17.1) (2026-05-18)




### Bug Fixes:

* stop publishing synthetic target `JointState` from `BB.Motion` (#104) by James Harton

## [v0.17.0](https://github.com/beam-bots/bb/compare/v0.16.0...v0.17.0) (2026-05-18)




### Features:

* prompt for Nx backend during `mix igniter.install bb` (#103) by James Harton

### Improvements:

* add `test-subprojects` CI workflow (#102) by James Harton

## [v0.16.0](https://github.com/beam-bots/bb/compare/v0.15.4...v0.16.0) (2026-05-17)
### Breaking Changes:

* migrate from `ex_cldr_units` to `localize` (#96) by James Harton

* force-disarm via topology supervisor instead of `auto_disarm_on_error` (#95) by James Harton

* store wall-clock time and originating node on `BB.Message` (#37) (#94) by James Harton



### Bug Fixes:

* cover tuple argument types in typespec and `:map` example (#93) by James Harton

### Improvements:

* identify the publishing robot in pubsub deliveries (#91) (#92) by James Harton

* coerce command goal values to declared argument types (#88) by James Harton

## [v0.15.4](https://github.com/beam-bots/bb/compare/v0.15.3...v0.15.4) (2026-05-16)




### Improvements:

* `BB.Igniter` helpers for writing into the topology section (#87) by James Harton

## [v0.15.3](https://github.com/beam-bots/bb/compare/v0.15.2...v0.15.3) (2026-05-13)




### Improvements:

* add `BB.Igniter` helpers for add-on installers (#86) by James Harton

## [v0.15.2](https://github.com/beam-bots/bb/compare/v0.15.1...v0.15.2) (2026-05-12)




### Bug Fixes:

* docs: update README example to match Igniter output (#73) by James Harton

* docs: align tutorial with Igniter-generated code (#73) by James Harton

* docs: use `limits` instead of `limit` in first robot tutorial (#74) by James Harton

* docs: clarify Igniter quick start instructions (#72) by James Harton

* `OpenLoopPositionEstimator` crash on `set_position/3` in kinematic simulation (#59) by James Harton

### Improvements:

* Trapezoidal motion profile and accurate position tracking in `BB.Sim.Actuator` (#85) by James Harton

## [v0.15.1](https://github.com/beam-bots/bb/compare/v0.15.0...v0.15.1) (2026-02-08)




### Bug Fixes:

* docs: correct `BB.Message.Sensor.IMU` references to `BB.Message.Sensor.Imu` by James Harton

## [v0.15.0](https://github.com/beam-bots/bb/compare/v0.14.0...v0.15.0) (2026-01-18)




### Features:

* add extensible state system with category-based command concurrency (#35) by James Harton

* add extensible state system with category-based command concurrency by James Harton

## [v0.14.0](https://github.com/beam-bots/bb/compare/v0.13.2...v0.14.0) (2026-01-17)




### Features:

* add `BB.Sensor.Mimic` for mechanically-linked joints (#34) by James Harton

## [v0.13.2](https://github.com/beam-bots/bb/compare/v0.13.1...v0.13.2) (2026-01-13)




### Bug Fixes:

* enforce name uniqueness for bridges in DSL verifier (#31) by James Harton

## [v0.13.1](https://github.com/beam-bots/bb/compare/v0.13.0...v0.13.1) (2026-01-09)




### Improvements:

* auto-add `OpenLoopPositionEstimator` in simulation mode (#30) by James Harton

## [v0.13.0](https://github.com/beam-bots/bb/compare/v0.12.0...v0.13.0) (2026-01-05)




### Features:

* add reactive controllers for threshold and pattern matching (#28) by James Harton

## [v0.12.0](https://github.com/beam-bots/bb/compare/v0.11.0...v0.12.0) (2026-01-04)
### Breaking Changes:

* convert commands from Task-based to GenServer-based execution (#27) by James Harton

* convert commands from Task-based to GenServer-based execution by James Harton



### Improvements:

* add command options support and tests by James Harton

* use structured errors in MoveTo command (#26) by James Harton

## [v0.11.0](https://github.com/beam-bots/bb/compare/v0.10.0...v0.11.0) (2025-12-30)




### Features:

* add collision detection system (#25) by James Harton

* add collision detection module by James Harton

### Bug Fixes:

* pass all solver options through `BB.Motion` by James Harton

### Improvements:

* address credo issues and refine collision detection by James Harton

## [v0.10.0](https://github.com/beam-bots/bb/compare/v0.9.0...v0.10.0) (2025-12-29)




### Features:

* add simulation mode for running robots without hardware (#21) by James Harton

* add Vec3 and Quaternion modules with Transform integration (#22) by James Harton

## [v0.9.0](https://github.com/beam-bots/bb/compare/v0.8.0...v0.9.0) (2025-12-26)




### Features:

* add diagnostic and performance telemetry by James Harton

* add structured error handling with `splode` by James Harton

### Improvements:

* add `@type t` to `BB.Error.Invalid.JointConfig` by James Harton

* make `BB.Safety.disarm/2` timeout configurable by James Harton

## [v0.8.0](https://github.com/beam-bots/bb/compare/v0.7.0...v0.8.0) (2025-12-24)




### Features:

* add param() references and wrapper GenServer pattern (#19) by James Harton

* parameters: allow setting params via `start_link` options by James Harton

* dsl: add `param()` references for topology fields by James Harton

* dsl: add `param()` references in actuator/sensor/controller options by James Harton

### Improvements:

* fix arm/disarm actions by James Harton

## [v0.7.0](https://github.com/beam-bots/bb/compare/v0.6.0...v0.7.0) (2025-12-20)




### Features:

* safety: add hardware error reporting with auto-disarm (#16) by James Harton

## [v0.6.0](https://github.com/beam-bots/bb/compare/v0.5.0...v0.6.0) (2025-12-20)




### Features:

* add GenServer behaviours with options_schema callbacks (#15) by James Harton

## [v0.5.0](https://github.com/beam-bots/bb/compare/v0.4.0...v0.5.0) (2025-12-18)




### Features:

* add motion integration for IK solving and actuator commands (#14) by James Harton

### Bug Fixes:

* move argument type docs to entity docs field by James Harton

### Improvements:

* make alpha channel of color optional by James Harton

* motion: add joint state publishing and flexible target formats by James Harton

## [v0.4.0](https://github.com/beam-bots/bb/compare/v0.3.0...v0.4.0) (2025-12-13)




### Features:

* add BB.Safety system for centralised arm/disarm control (#10) by James Harton

* add BB.Safety system for centralised arm/disarm control by James Harton

### Improvements:

* concurrent disarm callbacks and :disarming state by James Harton

* refactor terminate callback and add safety docs to CLAUDE.md by James Harton

## [v0.3.0](https://github.com/beam-bots/bb/compare/v0.2.1...v0.3.0) (2025-12-13)




### Features:

* add standard actuator command interface (#9) by James Harton

* add `BB.Message.Actuator.EndMotion` (#8) by James Harton

* add `BB.Sensor.OpenLoopPositionEstimator` (#7) by James Harton

## [v0.2.1](https://github.com/beam-bots/bb/compare/v0.2.0...v0.2.1) (2025-12-09)




## [v0.2.0](https://github.com/beam-bots/bb/compare/v0.1.0...v0.2.0) (2025-12-06)
### Breaking Changes:

* rename project from Kinetix to Beam Bots by James Harton

* change axis DSL from translational to rotational units by James Harton

* move `name` option from `robot` to `settings` section by James Harton

* restructure DSL with top-level sections by James Harton

* refactor command execution to task-based model by James Harton

* add robot_sensors and controllers DSL sections by James Harton



### Features:

* add parameter system for runtime-adjustable configuration by James Harton

* add Igniter install tasks for project scaffolding by James Harton

* add URDF export mix task (#8) by James Harton

* add robot state machine for command control by James Harton

* add process communication functions and registry partitioning by James Harton

* add hierarchical pubsub system for robot component messages by James Harton

* add optimised robot representation with forward kinematics by James Harton

* add topology-based supervision tree for fault isolation by James Harton

* add actuator entity and sensors to joints by James Harton

* add sensor DSL entity for defining robot sensors by James Harton

* add foundational message system for robot component communication (#5) by James Harton

* Add basic robot definition DSL (#4) by James Harton

## [v0.1.0](https://github.com/beam-bots/bb/compare/v0.1.0...v0.1.0) (2025-11-27)



