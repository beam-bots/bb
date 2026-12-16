<!--
SPDX-FileCopyrightText: 2026 James Harton

SPDX-License-Identifier: Apache-2.0
-->

# Actuators and Commanding Motion

Send an actuator a target with `BB.Actuator`. The robot must be **armed**
first (see `bb:safety-and-commands`) — commands to a disarmed robot are
refused.

```elixir
# By the actuator's unique name, value in radians:
:ok = BB.Actuator.set_position(MyRobot.Robot, :servo, 0.785)

# Or by its full path through the topology ([link, joint, actuator]):
:ok = BB.Actuator.set_position(MyRobot.Robot, [:base_link, :pan_joint, :servo], 0.785)

# Without waiting for an answer, for time-critical control:
:ok = BB.Actuator.set_position(MyRobot.Robot, :servo, 0.785, delivery: :direct)

# Not waiting, but still hearing about a refusal:
:ok =
  BB.Actuator.set_position(MyRobot.Robot, :servo, 0.785,
    delivery: :direct,
    reply_on_reject?: true
  )
```

The DSL takes `~u` sigil values; the runtime command functions take plain
numbers in SI base units (radians here).

- Every function accepts **either** the actuator's unique name or its full
  path — a name is resolved with `BB.Robot.actuator_path/2`. Naming an
  actuator the robot doesn't have raises `ArgumentError` under every delivery,
  rather than sending the command where nothing listens. A full path must be
  complete, and raises the same way if it isn't: every link and joint from
  the root, not just the joint.
- Every command — `set_position`, `set_velocity`, `set_effort`,
  `follow_trajectory`, `stop` and `hold` — takes the same `:delivery` option:
  - `:pubsub` publishes the command for observers **and** waits for the
    actuator, returning `:ok` or `{:error, reason}`. Match on it: a refusal
    means the joint is not moving. Two errors don't come from the actuator:
    - `BB.Error.State.CommandPending` (severity `:warning`) — the actuator
      didn't answer within `:timeout`. The command is **still queued and will
      be applied late**; it is not a rollback. Commands aren't coalesced, so
      a loop that sends its next target on top queues behind it.
    - `BB.Error.State.ActuatorNotRunning` — nothing received the command, and
      it wasn't published.

    Neither exits the caller. An actuator that **crashes** mid-command still
    does, as `GenServer.call/3` would.
  - `:broadcast` publishes and doesn't wait.
  - `:direct` casts, publishing nothing, for control paths that can't afford
    the round trip.
- The defaults differ, and are the behaviour each command already had:
  `set_position/4` defaults to `:pubsub`, the other five to `:broadcast`.
- `:broadcast` and `:direct` **always return `:ok`** — a refusal then reaches
  the log and telemetry (or, for the driver's own refusal, whatever the
  driver logs) only, so don't write an error branch that can never run. Pass
  `delivery: :pubsub` where the outcome matters.
- Under `:direct`, `reply_on_reject?: true` has the actuator send
  `{:bb, :command_rejected, actuator_name, command_id, error}` to the calling
  process on a refusal — the way to hear about one without waiting. It covers
  the framework's refusals and the driver's `{:error, reason}` reply alike;
  `error` is then the driver's `reason` as given, so don't assume it is an
  exception. A failure the driver notices after accepting the command, or a
  driver crash, is not reported. Set `:command_id` if you need to tell
  replies apart. It is `:direct`-only and raises anywhere else.
- Options are validated against a `Spark.Options` schema, so a misspelled key
  raises rather than being quietly ignored.
- Positions are in **radians**, velocities in rad/s — SI base units, the same
  units the compiled robot struct uses.

## Joint-space in, motor-space handled for you

You command joints in **joint-space**. BB applies the joint's `transmission`
(gearing, `offset`, `reversed?`) and hands the driver **motor-space** values.
By the time a `%BB.Message.Actuator.Command.Position{}` (or `Velocity`,
`Effort`, `Trajectory`) reaches an actuator callback, the numbers are already
in motor-space — the driver does no joint-to-motor maths.

## Writing an actuator

`use BB.Actuator`, define `init/1`, the **required** `handle_command/2`, and
the **required** `disarm/1`. Every command arrives at `handle_command/2`
whichever of the functions above sent it — a driver can't tell, and
doesn't need to:

```elixir
alias BB.Message.Actuator.Command

def handle_command(%BB.Message{payload: %Command.Position{} = cmd}, state) do
  drive_hardware(cmd, state)
  {:noreply, state}
end

def disarm(opts), do: cut_power(opts)   # must work without GenServer state
```

Return `{:reply, reply, state}` to answer a caller that is waiting —
`set_position/4`, `set_velocity_sync/5` and friends; `{:noreply, state}`
replies `{:ok, :accepted}` for you. Under cast delivery the reply is
discarded, except that an `{:error, reason}` reply reaches a caller that asked
for `reply_on_reject?`. So when a hardware write fails, reply
`{:error, %BB.Error.Hardware.DeviceError{...}}` (or another `BB.Error`) rather
than `{:noreply, state}` — it is the only way the caller hears about it.

If your driver reads position back from the hardware — a smart servo answering
position queries on its bus — say so, and publish what you read as
`BB.Message.Sensor.JointState`:

```elixir
@impl BB.Actuator
def capabilities(_opts), do: [:position_feedback]
```

`BB.Robot.State` is written from `JointState` messages and nothing else, so a
joint with neither a sensor nor a self-reporting driver never moves as far as
kinematics is concerned. The DSL warns at compile time when it finds one.

Don't check `BB.Safety.armed?/1` in a driver — `BB.Actuator.Server` refuses
commands to a disarmed robot before they reach you.

A command only reaches your driver if you declared it in `command_payloads/1`
**and** the robot is armed. Nothing is exempt, so a driver can't be handed a
payload it has no clause for.

`Command.Stop` is a *motion* command — cease travelling and go passive — and the
counterpart to `Command.Hold`, which maintains position and resists force. Its
`:decelerate` mode is the giveaway: nothing that slows smoothly is an emergency
stop. Making hardware safe is `disarm/1`, which is robot-wide and leaves the
robot unable to move until re-armed.

The default payload list includes `Stop`, so unless you narrow it, give it a
clause that actually stops driving rather than letting a catch-all swallow it:

```elixir
def handle_command(%BB.Message{payload: %Command.Stop{}}, state) do
  cut_drive(state)
  {:noreply, state}
end
```

`handle_info/2`, `handle_cast/2` and `handle_call/3` remain available for the
driver's own traffic (bus replies, timers, topics it subscribed to itself).
Those messages are passed through untouched.

To report position back in joint-space, either let BB publish for you
(`BB.Actuator.publish_begin_motion/3`) or translate with
`BB.Actuator.to_joint_space/3` and publish yourself.

See [Writing an Actuator](https://hexdocs.pm/bb/12-writing-an-actuator.html).
