<!--
SPDX-FileCopyrightText: 2026 James Harton

SPDX-License-Identifier: Apache-2.0
-->

# Safety and Commands

A robot has an operational state machine:
`:disarmed → :idle → :executing → :idle`. It starts `:disarmed` and **will not
move** until armed. Arming is not a flag you set — it runs the prearm checks a
robot may define and, for hardware components, the reverse (`disarm`) path.

## Arming and disarming

Arm and disarm are ordinary commands. Declare them in the DSL:

```elixir
commands do
  command :arm do
    handler BB.Command.Arm
    allowed_states [:disarmed]
  end

  command :disarm do
    handler BB.Command.Disarm
    allowed_states [:idle]
  end
end
```

Each declared command becomes a function on the robot module. Commands are
short-lived processes; call the generated function to start one, then
`BB.Command.await/2` for the result:

```elixir
{:ok, cmd} = MyRobot.Robot.arm()
{:ok, :armed, _opts} = BB.Command.await(cmd)
```

- **Never call `BB.Safety` (or its internal controller) directly to change
  state.** Going through the command system is what runs the user's prearm
  checks. Poking safety directly bypasses them.
- `allowed_states` gates when a command may run. A command invoked from a
  disallowed state fails with a `BB.Error.State` error rather than executing.
- An undeclared state in `allowed_states`, `initial_state` or a `SetState`
  target, and an undeclared `category` or `cancel` category, are compile
  errors. So is an `initial_state` or `SetState` target of the pre-disarm
  state, and a `SetState` handler without exactly one `to:` target.
- The disarm command is the exception. While the robot is armed it always
  runs: it cancels every running command, in every category, and ignores its
  `allowed_states` and its category's limit. If it can't start at all,
  `BB.Safety.disarm/2` disarms the hardware directly. Don't rely on a running
  command to hold off a disarm.
- While a disarm command runs, the robot is in its pre-disarm state
  (`:preparing_to_disarm`, or the `states` section's `pre_disarm_state`), and
  only commands that list it in `allowed_states` can start. That is how a
  custom disarm command runs pre-disarm work, such as a `park` command: allow
  `park` in that state. The disarm command takes a slot in its own category,
  so while that category allows one command at a time (the default), put
  `park` in another. A command started in the pre-disarm state waits until
  every command the disarm cancelled has stopped, so do pre-disarm motion
  through such a command rather than driving actuators from the disarm
  handler itself, which nothing holds back. `:*` doesn't include the
  pre-disarm state, and
  no command can move the robot into or out of it. A disarm command that ends
  with the robot still armed - cancelled, killed, or claiming success -
  latches the robot in `:error`.
- A command with `cancel` starts once the commands it cancels have stopped,
  so their `terminate/2` can't land after its first actuator commands. Its
  caller waits meanwhile, but the runtime doesn't. It is refused with
  `{:error, :safety_state_changed}` if the robot is disarmed or re-armed
  while they stop, and with `BB.Error.State.Preempted` if a disarm, or
  another command cancelling its category, arrives first. A disarm doesn't
  wait: their `terminate/2` and `result/1` may run after it has started. A
  cancelled command still running after the robot's `:cancel_timeout` (3
  seconds by default, at most 4) is killed without them.
- Any command but the disarm command is refused with
  `{:error, :safety_state_changed}` if the robot's safety state changes at
  all between its request and its start - disarmed, re-armed, latched in
  `:error`, or armed and disarmed again - so it never runs under an arming
  or safety state it wasn't requested in. A change during the command's own
  `init/1` comes from `BB.Command.await/2` instead, and `handle_command/3`
  never runs.
- A disarm request always wins. A disarm command whose robot is disarmed
  directly, and even re-armed, before it starts starts on whatever the robot
  is by then: re-armed, it runs normally on the new arming, pre-disarm work
  and all, and left disarmed, it is treated as a disarm on a disarmed robot.
  It is never refused with `:safety_state_changed`.
- A command the runtime drops - for another command's `cancel` option, or a
  disarm - publishes a final `BB.Command.Event` with status `:cancelled` on
  `[:command, name, execution_id]` once its process has gone, with the exit
  reason in `data.reason`. Every other command ends with `:succeeded` or
  `:failed`, including one stopped with `BB.Command.cancel/1,2`.

## Writing a command

`use BB.Command`, implement `handle_command/3` and `result/1`. Return
`{:ok, result}`, `{:error, reason}`, or `{:ok, result, next_state: state}` to
drive the state machine (this is how `Arm`/`Disarm` transition it). Those are
the only shapes `result/1` may return — anything else becomes
`{:error, %BB.Error.Invalid.CommandResult{}}`:

```elixir
defmodule MyRobot.Command.Home do
  use BB.Command

  def handle_command(_goal, context, state) do
    # context carries the compiled robot struct; move via BB.Motion / BB.Actuator
    {:ok, state}
  end

  def result(state), do: {:ok, :home}
end
```

A command can also react to messages mid-execution and to safety changes via
optional callbacks (`handle_info/2`, `handle_safety_state_change/2`).

## The disarm contract (hardware components)

Components that drive hardware implement a `disarm/1` callback from their
behaviour — required for `BB.Actuator`, optional for `BB.Controller` and
`BB.Sensor` — and register with `BB.Safety.register/2`. `disarm/1` receives the
opts given at registration and **must work without GenServer state**: it runs
when things have already gone wrong, possibly after the process has crashed.
Disarm callbacks run concurrently with a 5-second timeout; a failure moves the
robot to `:error`, which needs `BB.Safety.force_disarm/1` to clear.

When the topology supervisor exhausts its restart budget it stops and the robot
latches `:error`. `BB.Safety.force_disarm/1` is the whole recovery: it resets
the robot to `:disarmed` and restarts the topology. Don't call
`Supervisor.restart_child/2` yourself. If the topology can't start, the robot
returns to `:error` and you get `{:error, {:topology_restart_failed, reason}}`.
A robot whose topology isn't running can't be armed:
`{:error, :topology_not_running}`.

See [Commands and State Machine](https://hexdocs.pm/bb/05-commands.html) and
[Understanding Safety](https://hexdocs.pm/bb/understanding-safety.html).
