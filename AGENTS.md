<!--
SPDX-FileCopyrightText: 2025 James Harton

SPDX-License-Identifier: Apache-2.0
-->

# AGENTS.md

This file provides guidance to coding assistances while working with this project.

## Project Overview

Beam Bots is a framework for building resilient robotics projects in Elixir. It provides a Spark DSL for defining robot topologies (links, joints, sensors, actuators) with automatic supervision tree generation that mirrors the physical structure for fault isolation.

## Documentation

See `documentation/tutorials/` for guided tutorials:

1. `01-first-robot.md` - defining robots with the DSL
2. `02-starting-and-stopping.md` - supervision trees and fault isolation
3. `03-sensors-and-pubsub.md` - publishing and subscribing to messages
4. `04-kinematics.md` - computing link positions with forward kinematics
5. `05-commands.md` - the command system and robot state machine
6. `06-urdf-export.md` - exporting to URDF for ROS tools
7. `07-parameters.md` - runtime-adjustable configuration
8. `08-parameter-bridges.md` - bidirectional parameter access with remote systems
9. `09-inverse-kinematics.md` - solving inverse kinematics
10. `10-simulation.md` - running robots in simulation mode

The DSL reference is in `documentation/dsls/DSL-BB.md`.

A breaking or behaviour change adds to the release's section of
`documentation/how-to/upgrade-bb.md`, and, where the places it affects can be
found in source, a check to `mix bb.upgrade` (`lib/mix/tasks/bb.upgrade.ex`)
under the release's version. The task only warns; it never rewrites a
project, because the right fix depends on what the robot is meant to do.

## Common Commands

```bash
# Run all checks (formatter, tests, credo, dialyzer, etc.)
mix check --no-retry

# Run tests
mix test
mix test path/to/test_file.exs           # Single file
mix test path/to/test_file.exs:42        # Single test at line

# Code quality
mix format
mix credo --strict
mix dialyzer

# Spark DSL tools
mix spark.formatter                       # Update formatter with DSL locals
mix spark.cheat_sheets                    # Generate DSL documentation

# URDF export
mix bb.to_urdf MyRobot              # Print URDF to stdout
mix bb.to_urdf MyRobot -o robot.urdf # Write to file
```

## Architecture

### Spark DSL (`lib/bb/dsl.ex`)

The core DSL defines robot structure using nested entities:
- **settings** - robot name, registry/supervisor modules
- **topology** - contains links, joints, sensors, actuators in a tree structure
- **sensors** - robot-level sensors (GPS, battery, etc.)
- **controllers** - robot-level controller processes
- **commands** - commands with handlers and state machine integration

Within the topology:
- **link** - kinematic link (solid body) with visual, collision, inertial properties
- **joint** - connection between links (revolute, prismatic, fixed, continuous, floating, planar)
- **sensor/actuator** - child processes attached to links or joints

The DSL supports physical units via `~u` sigil (e.g., `~u(0.1 meter)`, `~u(90 degree)`).

### DSL Transformers (compile-time)

Transformers in `lib/bb/dsl/` process the DSL at compile time. Spark orders
them by their `after?/1` and `before?/1` callbacks, not by the list in
`BB.Dsl`. The main ones:
- `DefaultNameTransformer` - sets robot name to module name if unset
- `TopologyTransformer` - validates link hierarchy
- `SupervisorTransformer` - generates supervision tree specs
- `RobotTransformer` - builds optimised `BB.Robot` struct, injects `robot/0` function

**Verifiers warn; transformers fail the build.** Spark runs verifiers in
`@after_verify` and reports their errors as warnings, because the Elixir
compiler doesn't tolerate errors raised there, so the module is compiled
anyway. A check that must stop the build is therefore a transformer:
`ValidateChildSpecBehavioursTransformer`, `ValidateLimitUnitsTransformer`,
`ValidateEstimatorsTransformer`, `ValidateStateRefsTransformer`,
`ValidateCategoryRefsTransformer` and `ValidateParamRefsTransformer`. Such a
transformer should need only the DSL state (entities, options and what earlier
transformers `persist`), not another module's compiled code, which creates
compile-time dependencies between modules. `ValidateChildSpecBehavioursTransformer`
is the deliberate exception: it asks `Code.ensure_compiled/1` for each
component module and leaves one it can't find to the verifier. Order it with care: one
that checks references to wildcard-expanded data (`allowed_states`, `cancel`)
runs after `WildcardExpansionTransformer`. Use a verifier only for advice
(`Verifiers.ValidatePositionFeedback`) or for what needs compiled modules
(`Verifiers.ValidateChildSpecs`, which runs a component's `options_schema/0`
and reports a module that doesn't exist).

### Runtime Components

**Robot struct** (`lib/bb/robot.ex`): Optimised representation with:
- Flat maps for O(1) lookup of links/joints/sensors/actuators
- All units converted to SI base (metres, radians, kg)
- Pre-computed topology for traversal

**Supervision tree** (`lib/bb/supervisor.ex`): Mirrors robot topology for fault isolation. Crashes propagate only within affected subtree.

**PubSub** (`lib/bb/pub_sub.ex`): Hierarchical message routing by path. Subscribers can match exact paths or entire subtrees.

**Kinematics** (`lib/bb/robot/kinematics.ex`): Forward kinematics using 4x4 homogeneous transform matrices (Nx tensors).

**Runtime** (`lib/bb/robot/runtime.ex`): Manages robot operational state with a state machine:
- `:disarmed` → `:idle` → `:executing` → `:idle`
- Commands only execute in allowed states
- Subscribes to sensor messages and updates joint positions

**Commands**: Short-lived GenServers defined in the DSL `commands` section. Handlers use `use BB.Command` and implement `handle_command/3` and `result/1` callbacks. Commands can react to messages during execution and handle safety state changes. Built-in commands include `BB.Command.Arm` and `BB.Command.Disarm`.

**URDF Export** (`lib/bb/urdf/exporter.ex`): Converts robot definitions to URDF XML format for use with ROS tools like RViz and Gazebo. Available via `mix bb.to_urdf`.

### Simulation Mode

Robots can run in simulation mode without hardware:

```elixir
# Start in kinematic simulation
MyRobot.start_link(simulation: :kinematic)

# Check simulation mode
BB.Robot.Runtime.simulation_mode(MyRobot)  # => :kinematic or nil
```

In simulation mode:
- Actuators are replaced with `BB.Sim.Actuator` which publishes `BeginMotion` messages with timing based on joint velocity limits
- Controllers are omitted by default (configurable per-controller with `simulation: :omit | :mock | :start`)
- Safety system still requires arming before commands work
- `OpenLoopPositionEstimator` works unchanged for position feedback

See `documentation/tutorials/10-simulation.md` for details.

### Safety System (CRITICAL)

See `documentation/topics/understanding-safety.md` for comprehensive safety documentation.

**Changes to safety-critical code require extra care** - bugs here could result in physical harm.

Key points:
- Components that drive hardware implement a `disarm/1` callback defined on their behaviour: `BB.Actuator` (required), `BB.Controller`/`BB.Sensor` (optional). `BB.Safety` is the arm/disarm API, not a behaviour.
- Components register with the safety system via `BB.Safety.register/2` in their `init/1`, under their own `bb.path`. Nothing registers for them, so arming refuses with `BB.Error.Safety.DisarmNotRegistered` while any running component exports `disarm/1` without having registered - including an actuator whose `disarm/1` is a no-op. Test doubles (`BB.Test.MockActuator` and friends, `BB.Sim.Actuator`) register for this reason
- `disarm/1` is called with the opts given at registration and must work without GenServer state (process may have crashed)
- Safety states: `:disarmed` → `:armed` → `:disarming` → `:disarmed` (or `:error` on failure)
- Disarm callbacks run concurrently with 5 second timeout
- The `:error` state means hardware may not be safe - requires `force_disarm/1` to recover, which also restarts a stopped topology supervisor
- Each robot has its own `BB.Safety.Controller`, a child of `BB.Supervisor` started before anything that touches hardware, so it stops last. It owns the robot's state and registrations in per-robot ETS tables, traps exits and disarms in `terminate/2`
- The root supervisor is `:rest_for_one`: if the controller (or the runtime, or any process the hardware depends on) dies, everything after it is restarted and the robot comes back `:disarmed`. `BB.Safety.DisarmOnStop`, the last child, disarms the robot before its topology is stopped, so stopping is never mistaken for a hardware failure
- A disarm always runs while armed: the `disarm`-flagged command cancels every running command in every category and ignores its `allowed_states` and category limit (`Runtime.start_disarm/4`, `check_operational_state/2`). Cancelled commands are stopped off the runtime process (`BB.Command.cancel/2`, which kills after the robot's `:cancel_timeout`, 3 seconds by default and at most 4, so a command waiting on cancelled commands is answered within its caller's 5 second `execute/3` call), with `{:shutdown, :disarmed}`, the reason a command gives itself on the safety transition, and the disarm doesn't wait for them. The runtime keeps each command it drops, for a disarm or a `cancel` option, in `stopping_commands` until its `:DOWN`, then publishes a `:cancelled` `BB.Command.Event` carrying its exit reason; its completion cast is ignored. A command with an ordinary `cancel` option does wait for them, without blocking the runtime: `stop_cancelled/2` stops them together off-process, keeps their slots taken (`holds_slot?`) and returns every stopping command in those categories, and the new command waits in `pending_starts` with its slot reserved and its caller's reply deferred, bounded by one `:cancel_timeout` however many there are, so their `terminate/2` can't land after the new command's first commands. `start_pending/3` re-checks the caller is alive, the arming (`{:error, :safety_state_changed}`) and the allowed state before starting it. The arming every command is checked against is the safety state and a generation the safety controller writes afresh on every transition, read together (`BB.Safety.Controller.arming/1`), because the epoch is the same for every period of being `:disarmed` and `:error` has none. It is taken when the command is requested, before any command is told to stop (which can block), and is checked again before it is admitted, by `BB.Command.Server.init/1` once it has subscribed to safety transitions, and before `handle_command/3`, after the command's own `init/1` (which can block), so a command never runs under an arming or safety state it wasn't requested in. A disarm request always wins, so the disarm command isn't refused with `:safety_state_changed` the first time its arming changes: if its arming has gone before it starts, `attempt_disarm/4` starts over on whatever the robot is by then (re-armed: a normal disarm of the new arming, pre-disarm work included; left disarmed: a disarm on a disarmed robot, fence and `allowed_states` included). It gives up after `@disarm_start_attempts` (5) and replies `{:error, :safety_state_changed}`, so a disarm handler whose own `init/1` changes the safety state can't hang the runtime; `BB.Safety.disarm/2` then disarms directly. Its server (`disarm?: true`) compares the arming for the last time as its `init/1` returns rather than in `handle_continue(:execute)`, so a change is still a failed start the runtime sees and retries, and `CommandInfo.ending_arming` is the epoch of the arming it actually ends. A disarm preempts every pending start, and a command whose `cancel` covers a pending start's category preempts that one, each with `BB.Error.State.Preempted`, so a disarm never waits behind one. While a disarm command runs on an armed robot, the runtime holds the robot in its pre-disarm state (`states` section `pre_disarm_state`, default `:preparing_to_disarm`; `enter_pre_disarm/2`), so only commands that name it in `allowed_states` can start, and those wait in `pending_starts` for every command in `stopping_commands` (`awaited_by_pre_disarm_work/1`), so pre-disarm work such as `park` can't overlap the commands the disarm dropped. The disarm command itself never waits, and a disarm handler driving actuators directly isn't covered. `:*` excludes it, `initial_state`, `SetState`, `next_state` and `BB.Command.transition_state/2` can't target it, and no other command can move the robot out of it; the disarm command leaves it for its result's `next_state` once disarmed, or for the state before (`CommandInfo.resume_state`) otherwise. A second disarm under the same arming joins it. A disarm command records the arm epoch it is ending (`CommandInfo.ending_arming`) and stops counting as running once the robot leaves that arming, even before its exit reaches the runtime. `BB.Safety.disarm/2` waits for it for its timeout plus 5 seconds, or 30 seconds without one, then kills it. If it still can't start, `BB.Safety.disarm/2` logs and calls `BB.Safety.Controller.disarm/2` directly, and a reactive controller's `command(:disarm)` goes through `BB.Safety.disarm/1`, in one task per robot at a time, to get the same fallback. If it fails, times out or reports success without disarming, `BB.Safety.Controller.transition_to_error/1` runs the disarm callbacks as it latches `:error`. The runtime escalates too, through `BB.Safety.Controller.transition_to_error/2`, which only acts while the robot is still armed under the disarm's epoch and returns once the robot is latched, before the disarm callbacks run, so the robot is in `:error` before it leaves its pre-disarm state, whenever a disarm command ends that arming unfinished - cancelled by execution id, killed, crashed, or started through `MyRobot.disarm()` - so `BB.Safety.disarm/2` reports a robot found in `:error` as `{:disarm_command_failed, reason}` too
- A disarm requested while an arm command runs, or waits in `pending_starts` to start, wins: `BB.Safety.Controller.arm/1` refuses commands that were running when any disarm was requested, with `{:error, :disarm_requested}`. Every disarm request on a disarmed robot (`disarm/2`, `fence_arming/1`, `hardware_stopping/1`) also writes a new generation without a transition (`renew_disarmed_generation/1`), so a command requested before it fails its arming check in `start_pending/3` or `BB.Command.Server`. The runtime's `attempt_disarm/4` calls `fence_arming/1` on a disarmed robot, on every attempt, before it checks the disarm command's allowed states, and preempts every pending start, so a disarm command refused on a disarmed robot - however it was requested, `BB.Safety.disarm/2` or `MyRobot.disarm()` - still stops a running or waiting arm command
- Tests: reach a robot's controller with `BB.Process.whereis(robot, BB.Safety.Controller)`; there is no global one

### Structured Errors

BB uses structured errors via `BB.Error` (built on Splode). All error types must implement the `BB.Error.Severity` protocol.

**Error classes:**
- `:hardware` - Communication failures with physical devices
- `:safety` - Safety system violations (always `:critical` severity)
- `:kinematics` - Motion planning failures
- `:invalid` - Configuration and validation errors
- `:state` - State machine violations (command not allowed, timeout, preempted)
- `:protocol` - Low-level protocol failures (Robotis, I2C, etc.)

**Severity levels:**
- `:critical` - Immediate safety response required
- `:error` - Operation failed, may retry or degrade
- `:warning` - Unusual condition, operation continues

**Creating new error types:**

```elixir
defmodule BB.Error.State.MyError do
  use BB.Error, class: :state, fields: [:field1, :field2]

  defimpl BB.Error.Severity do
    def severity(_), do: :error
  end

  def message(%{field1: f1, field2: f2}) do
    "Descriptive message: #{inspect(f1)}, #{f2}"
  end
end
```

**Prefer structured errors over tuples** - Use `{:error, %BB.Error.State.NotAllowed{}}` instead of `{:error, {:not_allowed, reason}}`.

### Message System

`BB.Message` wraps payloads with timestamp/frame_id. Payload types use `use BB.Message` with a schema for validation via Spark.Options.

Every `use BB.Message` payload in `lib/` needs a section in `documentation/reference/message-types.md` whose field table matches its schema's fields and required flags - `test/message_types_reference_test.exs` enforces it. Each schema field's `doc` states its unit, and the table's description repeats it.

**Payload physical quantities are SI** (metres, radians, kelvin, volts), converted by the publisher. Schema types carry no units, so subscribers depend on it. Known exceptions: times (envelope nanoseconds; actuator `duration`/`time_from_start`/`expected_arrival` in integer milliseconds; `LaserScan` seconds) and `BatteryState` charge/capacity in ampere-hours, following ROS.

**Payload naming conventions** under `BB.Message.Sensor.*` and `BB.Message.Actuator.*`:

- **`*State`** — multi-field snapshot of an identifiable entity's *current condition*. Used when several coupled fields together describe the entity at one moment in time. Examples: `BatteryState`, `JointState`, `PowerState`.
- **Naked noun** — a single-purpose reading where the message *is* the sample. Examples: `Range`, `LaserScan`. (`Imu` lives here too although it could have been `ImuState` — kept as-is for precedent.)
- **`VerbObject`** — events / notifications. Example: `BeginMotion`. Future likely candidates: `EndMotion`, `Stalled`, `LimitReached`.

When adding a new payload, pick the convention that matches its shape rather than inventing a new suffix.

## Key Patterns

- Units: Use `Localize.Unit` throughout DSL, converted to floats (SI) in Robot struct
- Transforms: 4x4 matrices in `BB.Math.Transform`, angles in radians
- Process registration: Uses Registry with `:via` tuples, names must be globally unique per robot
- DSL entities are structs in `lib/bb/dsl/` matching entity names
- Commands: Return `{:ok, result}` or `{:ok, result, next_state: state}` for state transitions
- State machine: Robots start `:disarmed`, transition to `:idle` when armed, `:executing` during commands
- **Errors**: Use structured `BB.Error` types instead of tuple-based errors. All errors must implement `BB.Error.Severity`
- **Parameter refusals**: `handle_options/2` (and `init/1`) return `{:error, reason}` to refuse a parameter value; a value failing the component's `options_schema/0` is refused the same way. The component keeps running on what it had, its server logs and emits `[:bb, :parameter, :rejected]`, and the runtime publishes `BB.Parameter.Rejected` on `[:param_rejected | path]` and puts the parameter back (compare-and-set, never twice). A refused `init/1` starts once more on the declared defaults. See "Refusing a value" in `BB.Parameter`
- **Periodic loops**: `BB.Loop` is a struct a component embeds, not a process. A rate-clocked loop's ticks arrive as `{:timeout, ref, :tick}` from `:erlang.start_timer/4`; the owner passes the whole message to `BB.Loop.tick/2`, which returns `:ignore` for any tick that isn't from the loop's pending timer (another loop's, or one that arrived after `cancel/1`). `arm/1` and `reset/1` raise `FunctionClauseError` on an armed loop, and `cancel/1` drains only its own tick. Tests drive a loop's timer with the `{:timeout, ref, :tick}` message rather than waiting for it where they can
- **Safety**: Components that drive hardware implement the `disarm/1` callback from their behaviour (`BB.Actuator` required; `BB.Controller`/`BB.Sensor` optional) and register via `BB.Safety.register/2`. Test disarm callbacks thoroughly - they run when things have already gone wrong

## Proposals

Feature proposals for new packages are tracked in the [proposals repository](https://github.com/beam-bots/proposals). Check there for planned features and their design documents.

## Licensing headers

Every source file must carry an SPDX header — a `#`-style comment for code, an
HTML comment for Markdown, or a `<file>.license` sidecar for files that can't
hold comments (binaries, JSON, lockfiles). `mix check` runs `reuse lint` and
fails the build if one is missing.

When you create a new file, its `SPDX-FileCopyrightText` line must credit **the
user you are working for** — not you (the agent), and not this repo's original
author. Take their name from `git config user.name` (add their `user.email` if
you include one) and use the current year. Match the neighbouring files'
`SPDX-License-Identifier` (usually `Apache-2.0`):

```
SPDX-FileCopyrightText: <current year> <your user's name>

SPDX-License-Identifier: Apache-2.0
```

Never copy an existing file's copyright line onto a new file — that credits the
wrong person. When you only edit an existing file, leave its headers unchanged.
