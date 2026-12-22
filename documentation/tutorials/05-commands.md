<!--
SPDX-FileCopyrightText: 2025 James Harton

SPDX-License-Identifier: Apache-2.0
-->

# Commands and State Machine

In this tutorial, you'll learn how to control your robot using commands and understand the robot state machine.

## Prerequisites

Complete [Starting and Stopping](02-starting-and-stopping.md). You should understand how to start a robot's supervision tree.

## The Robot State Machine

Every Beam Bots robot has a state machine with two core operational states:

```
:disarmed ──arm──→ :idle ──disarm──→ :disarmed
```

- **:disarmed** - Robot is safe, actuators won't respond
- **:idle** - Robot is ready, waiting for commands

When commands are running, the robot remains in its current operational state. For backwards compatibility, `BB.Robot.Runtime.state/1` returns `:executing` when commands are running in `:idle` state:

```elixir
BB.Robot.Runtime.state(MyRobot.Robot)  # => :executing (when commands running in :idle)
BB.Robot.Runtime.operational_state(MyRobot.Robot)  # => :idle (the actual state)
```

> **For Roboticists:** This is similar to the arming concept in flight controllers. A disarmed robot won't move even if commanded to.

> **For Elixirists:** Commands are short-lived GenServers with state machine guards. The robot only accepts certain commands based on its current state.

## Checking Robot State

Query the current state:

```elixir
iex> BB.Robot.Runtime.state(MyRobot.Robot)
:disarmed
```

New robots always start in `:disarmed`.

## Built-in Arm and Disarm Commands

To use the standard arm/disarm commands, add them to your robot:

```elixir
defmodule MyRobot.Robot do
  use BB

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

  topology do
    # ... your robot topology
  end
end
```

The DSL generates convenience functions on your module:

```elixir
iex> {:ok, cmd} = MyRobot.Robot.arm()
iex> {:ok, :armed, _opts} = BB.Command.await(cmd)

iex> BB.Robot.Runtime.state(MyRobot.Robot)
:idle
```

## Command Execution Model

Commands are short-lived GenServers. When you execute a command:

1. The Runtime spawns a supervised GenServer for the command
2. You receive the command's pid
3. Use `BB.Command.await/2` or `BB.Command.yield/2` to get the result

```elixir
# Execute and wait for result
{:ok, cmd} = MyRobot.Robot.arm()
{:ok, result, _opts} = BB.Command.await(cmd)

# Execute with timeout
{:ok, cmd} = MyRobot.Robot.move(shoulder: 0.5)
case BB.Command.yield(cmd, 5000) do
  {:ok, result} -> handle_result(result)
  {:error, reason} -> handle_error(reason)
  nil -> handle_still_running()
end
```

Commands run in supervised GenServers - if they crash, the robot returns to `:idle` (or the appropriate safe state) and awaiting callers receive an error.

## Defining Custom Commands

Add commands to your robot with the `commands` block:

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

  command :move_joint do
    handler MyMoveJointCommand
    allowed_states [:idle]
  end
end
```

Each command specifies:
- **handler** - Module using `BB.Command`
- **allowed_states** - Robot states where this command can execute

## Implementing a Command Handler

Create a module using `BB.Command`:

```elixir
defmodule MyMoveJointCommand do
  use BB.Command

  alias BB.Robot.State, as: RobotState

  @impl BB.Command
  def handle_command(goal, context, state) do
    # goal is a map of the arguments passed to the command
    # context provides access to robot state
    # state is the command's internal state (includes :result key)

    joint = Map.fetch!(goal, :joint)
    position = Map.fetch!(goal, :position)

    # Update joint configuration
    :ok = RobotState.set_configuration(context.robot_state, joint, position)

    # Get the new configuration and store result
    {:ok, new_position} = RobotState.get_configuration(context.robot_state, joint)
    {:stop, :normal, %{state | result: {:ok, %{joint: joint, position: new_position}}}}
  end

  @impl BB.Command
  def result(%{result: result}), do: result
end
```

### Required Callbacks

**`handle_command/3`** - The main entry point:
- **goal** - Map of arguments passed when executing the command
- **context** - Struct containing:
  - `robot_module` - The robot module
  - `robot` - The static robot struct
  - `robot_state` - The dynamic state (ETS-backed joint positions)
  - `execution_id` - Unique ID for this execution
- **state** - The command's internal state map (includes `:result` and `:next_state` keys)

Returns GenServer-style tuples:
- `{:noreply, state}` - Continue running (waiting for messages)
- `{:noreply, state, timeout | :hibernate | {:continue, term}}` - Continue with action
- `{:stop, reason, state}` - Complete the command

**`result/1`** - Extract the result when command stops:
- Called in `terminate/2` to get the result for awaiting callers
- Returns `{:ok, result}`, `{:ok, result, opts}`, or `{:error, reason}`

### Optional Callbacks

**`init/1`** - Initialise command state (default returns `{:ok, Map.new(opts)}`)

**`handle_safety_state_change/2`** - Handle safety transitions:
```elixir
@impl BB.Command
def handle_safety_state_change(:disarming, state) do
  # Robot is being disarmed - stop gracefully
  {:stop, :disarmed, state}
end

def handle_safety_state_change(_new_state, state) do
  # Continue execution (use with care!)
  {:continue, state}
end
```

The default implementation stops with `:disarmed` on any safety state change.

**`handle_info/2`**, **`handle_call/3`**, **`handle_cast/2`** - Standard GenServer callbacks for receiving messages during execution.

## Async Commands

Commands that wait for external events (sensors, timers) can use the full GenServer lifecycle:

```elixir
defmodule WaitForPositionCommand do
  use BB.Command

  alias BB.Message.Sensor.JointState
  alias BB.PubSub

  @impl BB.Command
  def handle_command(goal, context, state) do
    target = Map.fetch!(goal, :target_position)
    joint = Map.fetch!(goal, :joint)

    # Joint state arrives from whichever sensor, estimator or servo controller
    # reports this joint, each on its own path, so listen to them all.
    PubSub.subscribe(context.robot_module, [:sensor], message_types: [JointState])

    # Store target in state and wait
    {:noreply, %{state | target: target, joint: joint}}
  end

  @impl BB.Command
  def handle_info({:bb, _path, %{payload: %JointState{} = joint_state}}, state) do
    current =
      joint_state.names
      |> Enum.zip(joint_state.positions)
      |> Map.new()
      |> Map.get(state.joint)

    if current && abs(current - state.target) < 0.01 do
      # Reached target
      {:stop, :normal, %{state | result: {:ok, %{final_position: current}}}}
    else
      {:noreply, state}
    end
  end

  def handle_info(_msg, state), do: {:noreply, state}

  @impl BB.Command
  def result(%{result: result}), do: result
end
```

## State vs Physical Movement

**Important:** Calling `RobotState.set_configuration/3` only updates Beam Bots' internal representation of where joints are. It does **not** move physical hardware.

To actually move a robot, you need:

- **Actuators** - GenServer processes that subscribe to command messages and drive motors
- **Sensors** - GenServer processes that read encoders and publish `JointState` messages
- **Runtime** - subscribes to sensor messages and updates the internal state

Here's the typical flow:

```mermaid
sequenceDiagram
    participant Cmd as Command Handler
    participant Act as Actuator
    participant HW as Hardware
    participant Sens as Sensor
    participant RT as Runtime

    Cmd->>Act: publish target position
    loop Control Loop
        Act->>HW: drive motor (PWM/CAN)
        HW->>Sens: encoder signal
        Sens->>RT: publish JointState
        RT->>RT: update internal state
    end
    Cmd->>Cmd: await completion
```

A command handler might publish a target position:

```elixir
@impl BB.Command
def handle_command(goal, context, state) do
  target = Map.fetch!(goal, :position)

  # Subscribe to joint feedback from every sensor
  PubSub.subscribe(context.robot_module, [:sensor], message_types: [JointState])

  case BB.Actuator.set_position(context.robot_module, :shoulder_servo, target) do
    :ok -> {:noreply, %{state | target: target}}
    {:error, error} -> {:stop, :normal, %{state | result: {:error, error}}}
  end
end

@impl BB.Command
def handle_info({:bb, _path, %{payload: %JointState{} = joint_state}}, state) do
  if close_enough?(joint_state, :shoulder, state.target) do
    {:stop, :normal, %{state | result: {:ok, :moved}}}
  else
    {:noreply, state}
  end
end
```

## Command Arguments

Define expected arguments with the `argument` entity:

```elixir
command :move_joint do
  handler MyMoveJointCommand
  allowed_states [:idle]

  argument :joint, :atom do
    required true
    doc "The joint to move"
  end

  argument :position, :float do
    required true
    doc "Target position in radians"
  end

  argument :velocity, :float do
    required false
    default 1.0
    doc "Movement velocity in rad/s"
  end
end
```

Execute with keyword arguments:

```elixir
{:ok, cmd} = MyRobot.Robot.move_joint(joint: :shoulder, position: 0.5)
{:ok, result} = BB.Command.await(cmd)
```

## Return Values

The `result/1` callback returns:

```elixir
# Success - robot returns to :idle
{:ok, result}

# Success with state transition
{:ok, result, next_state: :disarmed}

# Failure - robot returns to :idle
{:error, reason}
```

Those three are the whole contract. Return anything else and the value is
dropped: callers get `{:error, %BB.Error.Invalid.CommandResult{}}` naming your
handler, and the robot carries on.

The `next_state` option is how `Arm` and `Disarm` control the state machine:

```elixir
# In BB.Command.Arm
@impl BB.Command
def result(%{result: {:ok, value}, next_state: next_state}) do
  {:ok, value, next_state: next_state}
end

# In BB.Command.Disarm - transitions to :disarmed
def result(%{result: {:ok, value}, next_state: next_state}) do
  {:ok, value, next_state: next_state}
end
```

## Error Handling

Commands should return structured errors from `BB.Error`:

```elixir
alias BB.Error.State.NotAllowed

@impl BB.Command
def handle_command(goal, context, state) do
  case validate_goal(goal) do
    :ok ->
      # proceed
      {:noreply, state}

    {:error, reason} ->
      {:stop, :normal, %{state | result: {:error, reason}}}
  end
end
```

When a command cannot start (wrong state), `execute/3` returns the error directly:

```elixir
iex> BB.Robot.Runtime.state(MyRobot.Robot)
:disarmed

iex> MyRobot.Robot.move_joint(joint: :shoulder, position: 0.5)
{:error, %BB.Error.State.NotAllowed{
  current_state: :disarmed,
  allowed_states: [:idle]
}}
```

## State Validation

Commands only execute in their allowed states:

```elixir
iex> BB.Robot.Runtime.state(MyRobot.Robot)
:disarmed

iex> MyRobot.Robot.move_joint(joint: :shoulder, position: 0.5)
{:error, %BB.Error.State.NotAllowed{
  current_state: :disarmed,
  allowed_states: [:idle]
}}
```

## A Complete Example

Here's a robot with arm, disarm, and a custom move command:

```elixir
defmodule SimpleArm do
  use BB

  defmodule MoveCommand do
    use BB.Command

    alias BB.Robot.State, as: RobotState

    @impl BB.Command
    def handle_command(goal, context, state) do
      positions =
        goal
        |> Enum.into(%{})
        |> Map.take([:shoulder, :elbow])

      :ok = RobotState.set_configurations(context.robot_state, positions)

      new_positions = RobotState.get_all_configurations(context.robot_state)
      {:stop, :normal, %{state | result: {:ok, new_positions}}}
    end

    @impl BB.Command
    def result(%{result: result}), do: result
  end

  commands do
    command :arm do
      handler BB.Command.Arm
      allowed_states [:disarmed]
    end

    command :disarm do
      handler BB.Command.Disarm
      allowed_states [:idle]
    end

    command :move do
      handler MoveCommand
      allowed_states [:idle]
    end
  end

  topology do
    link :base do
      joint :shoulder do
        type :revolute

        axis do
        end

        limit do
          effort(~u(50 newton_meter))
          velocity(~u(2 radian_per_second))
        end

        link :upper_arm do
          joint :elbow do
            type :revolute

            axis do
            end

            limit do
              effort(~u(30 newton_meter))
              velocity(~u(3 radian_per_second))
            end

            link :forearm do
            end
          end
        end
      end
    end
  end
end
```

Use it:

```elixir
iex> {:ok, _} = BB.Supervisor.start_link(SimpleArm)

# Arm the robot
iex> {:ok, cmd} = SimpleArm.arm()
iex> {:ok, :armed, _} = BB.Command.await(cmd)

# Move joints
iex> {:ok, cmd} = SimpleArm.move(shoulder: 0.5, elbow: 1.0)
iex> {:ok, positions} = BB.Command.await(cmd)

# Disarm
iex> {:ok, cmd} = SimpleArm.disarm()
iex> {:ok, :disarmed, _} = BB.Command.await(cmd)
```

## Subscribing to State Transitions

Monitor state machine changes via PubSub:

```elixir
BB.PubSub.subscribe(MyRobot.Robot, [:state_machine])

{:ok, cmd} = MyRobot.Robot.arm()
BB.Command.await(cmd)

# Receive transition messages
receive do
  {:bb, [:state_machine], %BB.Message{payload: transition}} ->
    IO.puts("#{transition.from} → #{transition.to}")
end
```

## Command Cancellation

By default, when a command's category is at capacity (typically 1 command), starting another command in that category returns an error. But sometimes you want commands that can cancel running commands to make room.

Use the `cancel` option to specify which categories a command can cancel:

```elixir
commands do
  command :move_to do
    handler MoveToCommand
    allowed_states [:idle]
    cancel [:default]  # Can cancel other commands in :default category
  end

  command :emergency_stop do
    handler EmergencyStopCommand
    allowed_states :*    # Can run in any state
    cancel :*            # Cancels all running commands
  end
end
```

When a command with `cancel` starts:
1. Running commands in the specified categories are told to stop
2. Cancelled commands' `terminate/2` and `result/1` run, and awaiting callers receive whatever `result/1` returns
3. Once they have all stopped, the new command starts and its caller gets `{:ok, pid}`

The runtime stops them together, and the new command's caller waits while this happens; the runtime itself goes on answering. A cancelled command that is blocked in a callback and hasn't stopped within the robot's `:cancel_timeout` (3 seconds by default and at most 4, see `BB.Supervisor.start_link/2`) is killed, without its `terminate/2` or `result/1` running, and the new command then starts. If a disarm, or another command that cancels the same category, arrives while the new command waits, the new command is refused with `{:error, %BB.Error.State.Preempted{}}`, just as it would have been cancelled had it already started.

The `cancel` option accepts:
- `:*` - cancels all categories (expanded to all defined categories at compile time)
- `[:category1, :category2]` - cancels specific categories
- `[]` (default) - cannot cancel anything, errors if category is full

This is useful for:
- **Motion commands** - send a new target without waiting for the previous move to complete
- **Emergency stop** - immediately halt regardless of what's running
- **Trajectory updates** - smoothly blend into a new path

Example with cancellable motion:

```elixir
# Start moving to position A
{:ok, cmd_a} = MyRobot.Robot.move_to(position: 1.0)

# Before it completes, redirect to position B
# This cancels cmd_a automatically
{:ok, cmd_b} = MyRobot.Robot.move_to(position: 2.0)

# cmd_a returns whatever its result/1 says
# cmd_b continues to completion
```

> **Caution:** Only enable cancellation for commands where interruption is safe. A calibration routine or homing sequence probably shouldn't be cancellable.
>
> The disarm command is the exception: it cancels every running command, whatever their categories, so no command can opt out of being stopped by a disarm. A command with cleanup to do when it is stopped should do it in `terminate/2`, not in `handle_safety_state_change/2`, which a cancelled command doesn't get.

## Cancelling Commands

If you hold the command's pid, cancel it directly:

```elixir
{:ok, cmd} = MyRobot.Robot.long_running_command()

# Later, if needed
BB.Command.cancel(cmd)

# The command's result/1 is called and awaiting callers receive the result
```

Often the process that wants to stop a command isn't the one that started it —
an operator hitting "stop" in a LiveView has no pid for a command that some
automation kicked off. Every running command is registered under its execution
id, so anything with the robot module can find and stop it:

```elixir
iex> BB.Command.list(MyRobot.Robot)
[
  %{
    name: :long_running_command,
    execution_id: #Reference<0.1.2.3>,
    pid: #PID<0.312.0>,
    category: :motion,
    started_at: ~U[2026-09-11 03:14:15.926Z]
  }
]

iex> BB.Command.cancel(MyRobot.Robot, execution_id)
:ok
```

`BB.Command.list/1` reads the robot's registry rather than asking the runtime,
so entries vanish the moment a command process does and a busy runtime can't
stall the listing. `BB.Command.whereis/2` returns just the pid if that's all you
need, and both return `:undefined`/`{:error, :not_found}` once the command has
finished.

Execution ids are references, which don't survive JSON, a URL or a DOM
attribute. `BB.Command.encode_execution_id/1` renders one as a string, and
`whereis/2` and `cancel/2` accept that string back:

```elixir
# Rendering a stop button
encoded = BB.Command.encode_execution_id(execution_id)

# Handling the click
BB.Command.cancel(MyRobot.Robot, encoded)
```

The same execution id appears in the command's PubSub path, so a UI subscribed
to `[:command]` can match the `:started` event it saw against the entry it wants
to cancel:

```elixir
BB.PubSub.subscribe(MyRobot.Robot, [:command])
# => {:bb, [:command, :long_running_command, execution_id], %BB.Message{...}}
```

After `:started`, each command publishes exactly one of `:succeeded`, `:failed`
or `:cancelled`, so a UI can drop the entry when it sees one. `:cancelled` is
for a command the runtime dropped, because another command's `cancel` option or
a disarm replaced it. It is published once the command's process has gone, with
its exit reason in `data.reason`, such as `{:shutdown, :cancelled}` or
`{:shutdown, :disarmed}`. A command you stop yourself with `BB.Command.cancel/1`
or `cancel/2` reports what its `result/1` returns instead, as `:succeeded` or
`:failed`.

## What's Next?

You now understand the command system and robot state machine. In the next tutorial, we'll:

- Export your robot to URDF format
- Visualise it in external tools
- Understand URDF limitations

Continue to [Exporting to URDF](06-urdf-export.md).

For more advanced state management, see [Custom States and Command Categories](11-custom-states.md) to learn about:

- Defining custom operational modes beyond `:idle` (e.g., `:recording`, `:reacting`)
- Running multiple commands concurrently with category-based concurrency
- Mid-execution state transitions
