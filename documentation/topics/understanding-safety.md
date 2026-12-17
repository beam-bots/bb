<!--
SPDX-FileCopyrightText: 2025 James Harton

SPDX-License-Identifier: Apache-2.0
-->

# Understanding Safety in Beam Bots

This document explains the design and limitations of Beam Bots' safety system - what it does, why it works the way it does, and when you should rely on it.

## Overview

Beam Bots provides a software safety system through the `BB.Safety` module and a `BB.Safety.Controller` for each robot. The system coordinates disarm operations across all hardware-controlling processes in a robot.

## Why Software Safety Exists

Physical robots need a way to quickly disable actuators when something goes wrong. Common scenarios include:

- **Process crashes** - An actuator process dies while hardware is active
- **Application shutdown** - The entire system is stopping
- **Emergency stop** - User or code triggers immediate halt
- **Error conditions** - Hardware reports faults that require shutdown

The software safety system provides a centralised way to handle all these cases with consistent behaviour.

## The Safety State Machine

Every robot has a safety state managed by its own `BB.Safety.Controller`:

```
:disarmed ──arm──→ :armed
    ↑                  │
    │                  │ disarm
    │                  ↓
    └───────────── :disarming
                       │
                       │ (on failure)
                       ↓
                    :error
```

| State | Description |
|-------|-------------|
| `:disarmed` | Robot is safe, all disarm callbacks succeeded |
| `:armed` | Robot is ready to operate |
| `:disarming` | Disarm in progress, callbacks running concurrently |
| `:error` | Disarm attempted but callbacks failed; hardware may not be safe |

Commands are rejected while in `:disarming` state. The `:error` state prevents re-arming until an operator acknowledges the failure with `BB.Safety.force_disarm/1`.

## Each Robot Has Its Own Safety Controller

A robot's safety controller is part of the robot's own supervision tree: it is
started straight after the robot's registries and before everything else, so
it is the last of the robot's processes to stop. It owns the robot's safety
state and registrations, and runs the robot's disarm callbacks. Because each
robot has its own, one robot's slow disarm callback cannot hold up arming,
disarming or starting another robot.

The robot's root supervisor is `:rest_for_one`, so a process failing takes
down everything started after it. For the safety controller, that is
everything that touches hardware: the runtime, commands, bridges and the
whole topology. If the controller fails:

- **It crashes** - it still disarms every registered handler on its way down,
  while the hardware processes are still running. Then everything after it is
  stopped and restarted under a new controller, the components register
  again, and the robot comes back `:disarmed`.
- **It is killed outright** (`Process.exit(pid, :kill)`) - no disarm callback
  can run. Every hardware process and command is still stopped, and nothing
  can command motion until the robot is armed again, but the hardware is left
  in whatever state those processes leave it in when they stop.

The same holds for the processes the hardware depends on. If the runtime, the
command or task supervisor or the bridge supervisor fails, the robot is
disarmed and its hardware restarted, and the robot comes back `:disarmed`.

## Arm Epochs

`BB.Safety.armed?/1` answers "is the robot armed right now?". That is not the
same question as "has the robot been armed continuously since this command was
created?", and the difference matters: without the second answer, a command
created during one arming session can still be applied during a later one,
after an intervening disarm that was supposed to make the robot safe.

So each successful arm allocates an **arm epoch** — a fencing token for that
arming session, readable with `BB.Safety.epoch/1`:

```elixir
{:ok, epoch} = BB.Safety.epoch(MyRobot)   # while armed
:error = BB.Safety.epoch(MyRobot)         # any other state
```

The epoch is discarded on the transition to `:disarming`, *before* any disarm
callback runs, so nothing authorised against the session being torn down can
still be applied once a disarm has begun. `:disarmed` and `:error` have no
epoch at all, and a later arm allocates a fresh one rather than reinstating the
old.

`BB.Actuator`'s send functions stamp each outgoing command with the epoch
current at the moment it is sent — not when the message was built — and
`BB.Actuator.Server` refuses any command whose epoch is missing or belongs to
an earlier session, with a `BB.Error.State.StaleEpoch`.

A command built by hand and delivered straight to an actuator carries no epoch
and is refused. Use the `BB.Actuator` send functions, which stamp for you, or
stamp it yourself:

```elixir
{:ok, epoch} = BB.Safety.epoch(MyRobot)
message = %{BB.Message.new!(Command.Position, :motor, position: 1.57) | arm_epoch: epoch}
```

Epochs also give a long-lived process a way to notice that the ground moved
under it. A controller holding state gathered under one arming session can
compare the epoch it last acted under against the current one, and discard that
state if a disarm/re-arm cycle happened while it was idle.

## Why Stateless Disarm Callbacks?

The `disarm/1` callback receives only options, not GenServer state. This design choice exists because:

1. **Process may be dead** - When a supervisor detects a crash, the process state is gone
2. **Speed matters** - Opening fresh hardware connections is slower but reliable
3. **Isolation** - Each callback can fail independently without affecting others

The trade-off: you must pass all hardware access information at registration time.

## Registrations Outlive Their Processes

A registration belongs to the component at its path, not to the process that
made it:

- **The process crashes** - the registration is kept. A disarm that runs before
  the supervisor has restarted the component, or when it can't be restarted at
  all, still calls its `disarm/1` with the opts it registered.
- **The process restarts** - the new process registers under the same path,
  replacing the old registration. The next disarm calls `disarm/1` once, with
  the new opts.
- **The robot stops** - every registered handler is disarmed, then the robot's
  registrations go with its safety controller.

Keeping registrations for dead processes is what lets the safety controller
disarm hardware in the cases where it matters most. When the topology
supervisor gives up, it shuts every component down *before* it exits itself,
so by the time the safety controller hears that the topology has stopped,
every component behind it has already gone. Their `disarm/1` callbacks still
run.

Because a registration is identified by its path, always register with the
component's own `bb.path`. Two components registering under the same path
would replace each other, and only one of them would be disarmed.

## Arming Checks Every Disarm Is Registered

Nothing registers a component for it, so a component that implements
`disarm/1` but never calls `BB.Safety.register/2` would never be disarmed.
Arming refuses that robot. Every arm - `BB.Safety.arm/1`, the robot's arm
command, or `BB.Safety.Controller.arm/1` from a custom one - checks each
running actuator, sensor and controller, and returns
`{:error, %BB.Error.Safety.DisarmNotRegistered{}}` naming every one that
exports `disarm/1` but has no registration at its own `bb.path`. The robot
stays `:disarmed`.

- **Actuators** must implement `disarm/1`, so every actuator must register,
  even one whose `disarm/1` does nothing.
- **Sensors and controllers** are checked only if they implement `disarm/1`.
  One with nothing to make safe leaves it out and needn't register.
- **Simulation** checks what is actually running. `BB.Sim.Actuator` replaces
  each actuator and registers itself; a controller with `simulation: :omit`
  isn't running, and `BB.Sim.Controller` (`simulation: :mock`) has no
  `disarm/1`. A controller with `simulation: :start` is checked as usual.

The check runs on every arm rather than once at startup, because registration
has no deadline - a component may register from `handle_continue/2`, and a
restarted one registers again. Before checking, arming waits for each
unregistered component to finish its `init/1` and `handle_continue/2`, so a
component that registers there is not refused for being armed too soon after
it started. One that registers later than that - after connecting to its
hardware asynchronously, say - is refused until it has.

## Which Component Registers and Disarms?

Exactly one component owns each piece of hardware, and that component is
responsible for its safety: it registers with `BB.Safety.register/2` at init and
implements the `disarm/1` callback that makes its hardware safe. Other
components that share the same hardware gate their own commands on
`BB.Safety.armed?/1`, and don't implement `disarm/1` unless their behaviour
requires it - an actuator's does, so a delegating actuator registers a no-op.

Which component owns the hardware depends on the driver shape:

- **Standalone actuator** (independent channel — e.g. PWM servos like
  `bb_servo_pca9685`). Each actuator owns its own GPIO pin or PWM channel, so
  **each actuator registers and implements `disarm/1`**. Its disarm makes that
  one channel safe (e.g. zero the pulse width, disable the channel).

- **Controller + actuator** (shared serial bus — e.g. `bb_servo_feetech`,
  `bb_servo_robotis`). A single controller owns the serial port; the actuators
  cannot open it independently. So **the controller registers and implements
  `disarm/1`**, disabling torque on every servo on the bus in one bulk write. The
  actuators delegate: their `disarm/1` is `def disarm(_opts), do: :ok`, they
  still register it so that arming knows it was considered, and they gate
  commands on `BB.Safety.armed?/1`.

The rule is the same in both shapes: *whoever owns the hardware connection
registers and disarms.* A no-op `disarm/1` is only safe when another component —
the controller that owns the bus — has registered to disarm that hardware. Never
leave a hardware resource with no registered owner. Arming can tell that a
component hasn't registered, but not whether a registered `disarm/1` actually
makes anything safe.

See [How to Implement Safety Callbacks](../how-to/implement-safety-callbacks.md)
and [How to Integrate a Servo Driver](../how-to/integrate-servo-driver.md) for
worked examples of each shape.

## Concurrent Execution with Timeouts

Disarm callbacks run concurrently with a 5-second timeout per callback. This design reflects practical constraints:

- **Why concurrent?** - Waiting for slow hardware sequentially could take too long
- **Why 5 seconds?** - Long enough for most I2C/serial operations, short enough to be useful
- **Why timeout?** - Hung hardware shouldn't block system shutdown forever

If any callback fails, times out, or raises, the robot transitions to `:error` rather than `:disarmed`.

Each callback runs in its own task, unlinked from the robot's safety controller, so a
callback that dies cannot take the controller down with it. A callback that
`start_link`s a process which fails to start - reopening a serial port that has
gone away, say - is killed through that link even if it handles the
`{:error, reason}` that `start_link` returns. That is reported as an
`{:exit, reason}` failure for its path, the robot goes to `:error`, and every
other callback still runs to completion.

## Hardware Error Reporting and Escalation

Controllers and actuators can report hardware errors using `BB.Safety.report_error/3`. This publishes a `BB.Safety.HardwareError` message to `[:safety, :error]` for subscribers - it does not disarm the robot or change safety state.

Escalation is the supervisor's job. When a process detects an unrecoverable hardware fault, it should crash (raise, exit, or return `{:stop, reason, state}` from a GenServer callback). The supervision tree then decides what happens:

1. **Transient failure** - one crash, supervisor restarts the process, robot keeps running
2. **Persistent failure** - repeated crashes exhaust the subtree's restart budget, the subtree dies
3. **Topology failure** - if failures cascade up to the topology supervisor and exhaust *its* budget, the topology supervisor dies
4. **Force-disarm** - the safety controller monitors the topology supervisor; when it stops, the robot is force-disarmed and transitioned to `:error` state

This means there is no single "auto-disarm on error" switch. Instead, the restart budget on the topology supervisor (configurable via the `topology_max_restarts` and `topology_max_seconds` settings) controls how much failure the robot will tolerate before giving up.

### Recovering from topology failure

The topology supervisor stays stopped, but the rest of the robot — registry, PubSub, runtime, bridges — keeps running, so the failure can be observed and acknowledged. Once the hardware has been checked, a single call brings the robot back:

```elixir
:ok = BB.Safety.force_disarm(MyRobot)
```

This resets the robot to `:disarmed` and starts the topology supervisor again, which starts its sensors, controllers and actuators. If they can't start — the hardware is still missing, say — the robot goes back to `:error` and the reason is returned:

```elixir
{:error, {:topology_restart_failed, reason}} = BB.Safety.force_disarm(MyRobot)
```

If the hardware starts and then fails again, the topology gives up again and the robot latches `:error` as before.

A robot cannot be armed while its topology supervisor isn't running, whatever its safety state says. `BB.Safety.arm/1` returns `{:error, :topology_not_running}`, both directly and through an `arm`-flagged command.

Subscribers to `[:safety, :error]` can implement custom monitoring or alerting without affecting the escalation path.

## The Safety Hierarchy

Software safety is one layer in a multi-layered approach:

```
1. Physical E-stop (fastest, most reliable)
   ├── Manual button or switch
   ├── Directly interrupts power
   └── No software dependency

2. Hardware watchdog (fails safe on software crash)
   ├── Monitors heartbeat from Beam Bots
   ├── Automatic power cutoff if heartbeat stops
   └── Independent of BEAM VM

3. BB.Safety controller (software-managed, best effort)
   ├── One per robot, owning its arm/disarm state
   ├── Calls registered disarm callbacks
   └── Disarms when the robot stops or crashes

4. Individual process state (application-level)
   ├── Per-actuator enable/disable
   ├── Command validation
   └── Motion limits
```

Each layer handles failures that slip through the layer above.

## BEAM is Soft Real-Time

The BEAM virtual machine provides soft real-time guarantees, not hard real-time. This fundamental limitation shapes what the safety system can promise:

**What "soft real-time" means:**
- Processes get fair scheduling, but no guaranteed response times
- Garbage collection can pause any process
- Scheduler load affects message delivery timing
- The VM itself can crash (segfault, OOM, etc.)

**Implications for safety:**
- Disarm callbacks may be delayed by milliseconds to seconds
- If the VM crashes, no callbacks run
- High CPU load can delay safety responses

## When Software Safety is Sufficient

The software safety system is appropriate for:

- **Hobby projects and prototypes** - Where delayed shutdown is acceptable
- **Research platforms** - With human supervision during operation
- **Low-power systems** - Where uncontrolled motion causes no harm
- **Development and testing** - Before hardware safety is installed

## When to Add Hardware Safety

Add hardware-level safety for:

- **Systems that could cause injury** - Any robot near humans
- **Unattended operation** - No human to hit the stop button
- **High-power actuators** - Where runaway motion is dangerous
- **Production deployments** - Where reliability is critical

### Hardware Safety Options

**Watchdog heartbeat**: Beam Bots sends periodic pulses to a microcontroller. If pulses stop, hardware cuts power automatically. This catches VM crashes and hangs.

**Manual E-stop**: Physical button that immediately disconnects actuator power. Independent of all software.

**Dual-channel enable**: Both software command AND heartbeat required to enable actuators. Defense in depth.

## Bridging Arm/Disarm to User Commands

`BB.Safety.arm/1` and `BB.Safety.disarm/2` are the public entry points for
flipping safety state. By default they call straight into the safety
controller. If your robot needs to do work as part of arming or disarming
(e.g. moving joints to a home pose before disarming, running a self-check
before arming) you can mark a command as the canonical arm or disarm
command:

```elixir
commands do
  command :home_and_arm do
    handler MyApp.Commands.HomeAndArm
    arm true                  # ← this command IS arming
    allowed_states [:disarmed]
  end

  command :soft_disarm do
    handler MyApp.Commands.SoftDisarm
    disarm true               # ← this command IS disarming
    allowed_states [:idle]
  end
end
```

When set, `BB.Safety.arm/1` dispatches the flagged command via the runtime
(equivalent to calling `MyRobot.home_and_arm()`) and waits for its result.
The intent of "arm this robot" lives in one place regardless of whether
the caller is the safety API, an MCP client, or a Phoenix LiveView button.

Inside your command handler, call `BB.Safety.Controller.arm/1` or
`BB.Safety.Controller.disarm/2` to perform the actual state flip — these
bypass the routing layer to avoid recursion.

The built-in `BB.Command.Arm` and `BB.Command.Disarm` are implicitly
flagged, so robots using them automatically route through the command
pipeline. Default behaviour is preserved.

### A disarm always runs

The runtime never refuses a disarm-flagged command while the robot is armed
because of what else is running or what state the robot is in. When it starts,
it cancels every running command, in every category, whatever its own `cancel`
option says. It ignores its category's concurrency limit, and its
`allowed_states`, so it runs from any armed state, including a custom one a
command moved the robot into. Its `allowed_states` still decide whether it
runs while the robot is `:disarmed`.

The disarm doesn't wait for the cancelled commands to stop. They are told to
stop, and run their `terminate/2` and `result/1` while the disarm goes ahead,
so a command can't hold the disarm up by blocking or by calling the runtime
as it stops. One still running after the robot's `:cancel_timeout` (3
seconds by default) is killed. Until then it may still be commanding
actuators, so a custom disarm command's pre-disarm work waits for it: a
command started in the pre-disarm state (see below) starts only once every
cancelled command has stopped. That covers pre-disarm work done through
commands, which is the only way to do it. A disarm handler that drives
actuators itself, rather than through such a command, is not held back and
can overlap with commands that are stopping. So can a new arming, if the
robot is re-armed before they have stopped.

A command with an ordinary `cancel` option does wait for the commands it
cancels to stop, but the runtime goes on answering meanwhile: only that
command's caller waits, for at most the `:cancel_timeout`, which can't be
more than 4 seconds. A disarm requested then doesn't wait behind it: the
waiting command is refused with `BB.Error.State.Preempted`, as it would have
been cancelled had it already started, and so is one replaced by another
command that cancels its category. If the robot is disarmed directly, or
re-armed, while the command waits, it is refused with
`{:error, :safety_state_changed}` rather than started.

The same goes for every command but the disarm command: the runtime notes
the robot's safety state when a command is requested, before it tells any
other command to stop, and a command refuses to start if there has been any
safety transition since, even one that ends in the same state. A
disarm requested while the robot is already disarmed counts as one. So a
command never runs under an arming it wasn't requested in, or one allowed
while disarmed on a robot that has been armed, latched in `:error` or
force-disarmed meanwhile, however long stopping other commands, starting
its process or its own `init/1` takes. If the change comes while its
`init/1` runs, it has already been started, so `execute/3` returns its pid
and `BB.Command.await/2` returns `{:error, :safety_state_changed}`;
`handle_command/3` never runs.

A disarm request always wins, so the disarm command isn't refused that way
when its arming changes. If the robot is disarmed directly, and even re-armed, before it starts,
the runtime starts it on whatever the robot is by then, however the disarm
was requested. Re-armed, it runs normally on the new arming, pre-disarm
state and work included, and the robot ends up disarmed. Left disarmed, it
is treated as any disarm on a disarmed robot: running arm commands are
fenced off, and its `allowed_states` decide whether it runs. Its arming is
compared one last time as its own `init/1` returns, rather than before
`handle_command/3`, so after a change during its `init/1` the runtime starts
a fresh process for it, whose `init/1` runs again.

> #### Don't change the safety state from a disarm handler's `init/1` {: .warning}
>
> A disarm handler whose `init/1` disarms the robot, or changes its safety
> state any other way, changes it again on every fresh start. The runtime
> gives up after five starts and refuses the disarm command with
> `{:error, :safety_state_changed}`; `BB.Safety.disarm/2` then disarms the
> robot directly, skipping the pre-disarm work, and returns
> `{:error, :already_disarmed}` if the handler had already disarmed it. Disarm from
> `handle_command/3`, as `BB.Command.Disarm` does.

Once a cancelled command has stopped, its `[:command, name, execution_id]`
topic gets a final `BB.Command.Event` with status `:cancelled` and its exit
reason, whether a disarm or a `cancel` option stopped it.

While the disarm command runs on an armed robot, the robot is in its
pre-disarm state, `:preparing_to_disarm` unless the `states` section's
`pre_disarm_state` option names it otherwise. Only commands that list that
state in their `allowed_states` can start then, so nothing else starts under
the arming the disarm is ending, and no other command's `cancel` option can
cancel it. `:*` doesn't include the pre-disarm state, and no command can move
the robot into or out of it: only the disarm command does, as it ends. If the
robot is disarmed by then, it moves to the state the command's result names
in `next_state` (`:disarmed` for `BB.Command.Disarm`); otherwise it goes back
to the state it was in before the disarm, once it has been latched in
`:error` (see below).

This is how a custom disarm command does pre-disarm work, such as moving to a
home position through another command:

```elixir
commands do
  category :motion

  command :park do
    handler MyRobot.Park
    category :motion
    allowed_states [:idle, :preparing_to_disarm]
  end

  command :disarm do
    handler MyRobot.ParkThenDisarm
    disarm true
  end
end
```

The disarm command holds a slot in its own category, `:default` here, which
allows one command at a time unless you raise its `concurrency_limit`, so put
the commands it runs in another one, such as `:motion`. A second disarm waits
for the running one rather than starting another.

`park` starts only once the commands the disarm cancelled have stopped, so it
can't be overridden by a motion command's last position command. Its caller
waits for that, for at most the robot's `:cancel_timeout`. If the robot is
disarmed directly meanwhile, `park` is refused with
`{:error, :safety_state_changed}`.

`BB.Safety.disarm/2` waits for the disarm command for its `timeout` plus
five seconds, or for 30 seconds if it has no timeout. Pre-disarm work can
spend up to the `:cancel_timeout` waiting for cancelled commands to stop
before it starts, so leave room for that in a custom disarm command's
`timeout`. A disarm command still
running then is treated as failed (see below) and killed, so the next disarm
starts it afresh.

That holds however the disarm is requested: `BB.Safety.disarm/2`, the
generated `MyRobot.disarm()`, or a reactive controller's
`action: command(:disarm)`.

### Failure semantics

- **Arm command fails before flipping state** — the robot stays
  `:disarmed`. The caller receives the error.
- **Disarm requested while an arm command is running** — the disarm wins.
  The robot is still `:disarmed`, so the disarm itself has nothing to do,
  but `BB.Safety.Controller.arm/1` refuses any command that was already
  running when a disarm was requested, with `{:error, :disarm_requested}`.
  This holds whether or not the disarm went through a `disarm`-flagged
  command, and whether or not that command was allowed to run. An arm
  command that hadn't started yet, because it was waiting for the commands
  it cancels to stop, is refused too: with `BB.Error.State.Preempted` when
  the robot has a `disarm`-flagged command, whether the disarm goes through
  `BB.Safety.disarm/2` or `MyRobot.disarm()`, and otherwise with
  `{:error, :safety_state_changed}`, since every disarm request on a
  disarmed robot counts as a safety transition. Commands requested after the
  disarm arm as normal. The command is identified by its
  process, so call `BB.Safety.Controller.arm/1` from the command itself, not
  from a process it starts.
- **Disarm command can't start** — for example because the runtime has
  stopped. `BB.Safety.disarm/2` logs an error and disarms the hardware
  directly through the safety controller, skipping the command's pre-disarm
  work, rather than leaving the robot armed. A reactive controller's
  `command(:disarm)` goes through `BB.Safety.disarm/1`, in a task so the
  controller isn't held up, and is forced the same way. Calling
  `MyRobot.disarm()` directly returns the error instead, or exits if the
  runtime can't be reached.
- **Disarm command fails, is cancelled, is killed, crashes, runs out of
  time, or reports success without flipping state** — the robot is escalated
  to `:error`, and the disarm callbacks are run so the hardware is made safe
  however far the command got. The runtime does this whenever a disarm
  command ends with the robot still armed under the arming it was ending,
  however it was started and whatever stopped it, so cancelling one from a dashboard or by
  `BB.Command.cancel/2` doesn't leave the robot armed. `BB.Safety.disarm/2`
  returns `{:error, {:disarm_command_failed, reason}}`, with `:not_disarmed`
  as the reason for a command that claimed success. By the time a disarm
  sequence has been started, any partial completion may have left hardware
  in an unsafe state, so the operator must call `force_disarm/1` to
  acknowledge.
- **Disarm command flipped state then errored** — whatever state the
  controller left the robot in is preserved; the error is returned.

### DSL validation

The DSL transformer rejects:

- two commands with `arm true` (or `disarm true`),
- a single command with both flags set,
- arm-flagged commands whose `allowed_states` doesn't include `:disarmed`.

## Shutdown Behaviour

A robot is disarmed whenever it stops - stopped deliberately, or as its
application shuts down - and whatever its safety state, so hardware is made
safe even if the robot was never armed. The disarm runs first, before the
topology and its hardware processes are stopped, so a callback that talks to
a live process still can. An armed robot goes `:armed` → `:disarming` →
`:disarmed` exactly as on `BB.Safety.disarm/2`, each callback runs once, and a
deliberate stop is not mistaken for a hardware failure.

If the robot's supervisor is killed instead, the safety controller disarms as
it terminates, after the other processes have gone. This is best-effort:

- **Normal shutdown** - Callbacks have time to complete
- **Quick shutdown** - Callbacks may be interrupted
- **Safety controller killed outright** - No callbacks run
- **VM crash** - No callbacks run

Always design physical systems assuming software may not execute cleanup.

## Quick Reference

| Question | Answer |
|----------|--------|
| Can Beam Bots guarantee actuators stop within X ms? | No |
| Is the software safety system enough for hobby projects? | Yes |
| Should I use hardware safety for research robots? | Recommended |
| Is software safety enough for unattended operation? | No |
| Can disarm callbacks run if my actuator process crashed? | Yes, with the opts it registered, until a restarted process registers new ones |
| Does a crashing disarm callback stop the others from running? | No, it is reported as a failure and the robot enters `:error` |
| Will disarm callbacks run if the BEAM VM crashes? | No |
| What happens if a disarm callback fails? | Robot enters `:error` state |
| Can I arm a robot in `:error` state? | No, use `force_disarm/1` first |
| Do disarm callbacks run concurrently? | Yes, with 5 second timeout |
| Can commands execute while disarming? | No, rejected with `:disarming` error. While a disarm command does its pre-disarm work, only commands allowed in the pre-disarm state can |
| Can a running command stop a disarm? | No, the disarm cancels every running command, and doesn't wait for them to stop. A command waiting for others to stop is refused in its favour |
| Can a command outlive the arming session that authorised it? | No, it is refused as a stale arm epoch |
| How do I tell whether the robot re-armed while I wasn't looking? | Compare `BB.Safety.epoch/1` against the one you last acted under |
| Are robots disarmed on shutdown? | Yes, once, before their hardware processes are stopped |
| Can one robot's slow disarm delay another robot? | No, each robot has its own safety controller |
| What happens if the safety controller crashes? | It disarms on the way down, and the robot's hardware is restarted under a new one, `:disarmed` |
| Can a disarm requested during an arm command be undone? | No, that command's arm is refused with `{:error, :disarm_requested}` |
| What happens when a hardware error is reported? | Event is published to `[:safety, :error]`; no state change. Components escalate by crashing. |
| How is the robot force-disarmed on persistent failure? | When the topology supervisor exhausts its restart budget and stops, the safety controller force-disarms and transitions to `:error`. |
| How do I recover after the topology supervisor stops? | Call `force_disarm/1`; it acknowledges the fault and restarts the topology. |
| Can I arm a robot whose topology supervisor isn't running? | No, arming returns `{:error, :topology_not_running}` |
| Can I arm a robot with a component that implements `disarm/1` but never registered it? | No, arming returns a `BB.Error.Safety.DisarmNotRegistered` naming it |
| How do I tune how much failure the robot tolerates? | Set `topology_max_restarts` and `topology_max_seconds` in settings. |

## Related Documentation

- **[How to Implement Safety Callbacks](../how-to/implement-safety-callbacks.md)** - Step-by-step implementation guide
- **[How to Integrate a Servo Driver](../how-to/integrate-servo-driver.md)** - Includes safety registration patterns
