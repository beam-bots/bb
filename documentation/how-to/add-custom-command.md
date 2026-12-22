<!--
SPDX-FileCopyrightText: 2025 James Harton

SPDX-License-Identifier: Apache-2.0
-->

# How to Add a Custom Command

Create a command handler that integrates with the robot state machine and provides structured feedback.

## Prerequisites

- Familiarity with the BB DSL (see [First Robot](../tutorials/01-first-robot.md))
- Understanding of the command system (see [Commands and State Machine](../tutorials/05-commands.md))

## Step 1: Define the Command in DSL

Add the command to your robot's `commands` block:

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

    command :move_to do
      handler MyRobot.MoveToCommand
      allowed_states [:idle]

      argument :target, {:map, :atom, :float} do
        required true
        doc "Target joint positions in radians"
      end

      argument :velocity, :float do
        required false
        default 1.0
        doc "Movement velocity multiplier"
      end
    end
  end

  topology do
    # ... your robot topology
  end
end
```

## Step 2: Create the Handler Module

Create a module using `BB.Command`:

```elixir
defmodule MyRobot.MoveToCommand do
  use BB.Command

  alias BB.Message.Sensor.JointState
  alias BB.PubSub

  @impl BB.Command
  def handle_command(goal, context, state) do
    target = Map.fetch!(goal, :target)
    velocity = Map.get(goal, :velocity, 1.0)

    # A joint's state may come from its own sensor, the open-loop estimator
    # or a servo bus controller, each on a different path, so listen to them all.
    PubSub.subscribe(context.robot_module, [:sensor], message_types: [JointState])

    case BB.Motion.send_positions(context, target) do
      :ok ->
        {:noreply, Map.merge(state, %{
          target: target,
          velocity: velocity,
          positions: %{}
        })}

      {:error, error} ->
        {:stop, :normal, %{state | result: {:error, error}}}
    end
  end

  @impl BB.Command
  def handle_info({:bb, _path, %{payload: %JointState{} = joint_state}}, state) do
    reached =
      joint_state.names
      |> Enum.zip(joint_state.positions)
      |> Enum.filter(fn {joint_name, current} ->
        target = Map.get(state.target, joint_name)
        target && close_enough?(current, target)
      end)
      |> Map.new()

    new_positions = Map.merge(state.positions, reached)

    if all_complete?(new_positions, state.target) do
      {:stop, :normal, %{state | result: {:ok, new_positions}}}
    else
      {:noreply, %{state | positions: new_positions}}
    end
  end

  def handle_info(_msg, state), do: {:noreply, state}

  @impl BB.Command
  def result(%{result: result}), do: result

  defp close_enough?(current, target), do: abs(current - target) < 0.01

  defp all_complete?(positions, target) do
    Enum.all?(target, fn {joint, _} -> Map.has_key?(positions, joint) end)
  end
end
```

## Step 3: Use the Command

The DSL generates a convenience function on your robot module:

```elixir
# Start the robot
{:ok, _} = BB.Supervisor.start_link(MyRobot.Robot)

# Arm first (commands need :idle state)
{:ok, cmd} = MyRobot.Robot.arm()
{:ok, :armed, _} = BB.Command.await(cmd)

# Execute your command
{:ok, cmd} = MyRobot.Robot.move_to(target: %{shoulder: 0.5, elbow: 1.0})

# Wait for completion
case BB.Command.await(cmd, 10_000) do
  {:ok, positions} ->
    IO.puts("Moved to: #{inspect(positions)}")

  {:error, reason} ->
    IO.puts("Movement failed: #{inspect(reason)}")
end
```

## Adding Timeout Handling

For commands that might hang, add timeout logic:

```elixir
defmodule MyRobot.MoveToCommand do
  use BB.Command

  alias BB.Message.Sensor.JointState

  @timeout_ms 5000

  @impl BB.Command
  def handle_command(goal, context, state) do
    # ... setup code ...

    # Schedule timeout
    timer_ref = Process.send_after(self(), :timeout, @timeout_ms)

    {:noreply, Map.put(state, :timer_ref, timer_ref)}
  end

  @impl BB.Command
  def handle_info(:timeout, state) do
    {:stop, :normal, %{state | result: {:error, :timeout}}}
  end

  def handle_info({:bb, _path, %{payload: %JointState{} = joint_state}}, state) do
    # Every sensor's joint states arrive here, including those for joints this
    # command isn't moving. Only feedback on a target joint restarts the
    # timeout, or a stalled move would never time out.
    state =
      if Enum.any?(joint_state.names, &Map.has_key?(state.target, &1)) do
        Process.cancel_timer(state.timer_ref)
        %{state | timer_ref: Process.send_after(self(), :timeout, @timeout_ms)}
      else
        state
      end

    # ... existing joint state handling ...

    {:noreply, state}
  end
end
```

## Handling Safety State Changes

React to safety transitions during execution:

```elixir
@impl BB.Command
def handle_safety_state_change(:disarming, state) do
  # Robot is being disarmed - stop gracefully
  {:stop, :disarmed, %{state | result: {:error, :disarmed}}}
end

def handle_safety_state_change(_new_state, state) do
  # Continue execution (use with care!)
  {:continue, state}
end
```

The default implementation stops with `:disarmed` on any safety state change.

## Command Cancellation

Allow your command to be cancelled by other commands:

```elixir
command :move_to do
  handler MyRobot.MoveToCommand
  allowed_states [:idle]
  cancel [:default]  # Can be cancelled by other :default commands
end

command :emergency_stop do
  handler MyRobot.EmergencyStopCommand
  allowed_states :*     # Run in any state
  cancel :*             # Cancel all running commands
end
```

When cancelled, awaiting callers receive `{:error, :cancelled}`.

## State Transitions

Commands can transition the robot to a new state:

```elixir
@impl BB.Command
def result(%{result: {:ok, value}, next_state: next_state}) do
  {:ok, value, next_state: next_state}
end
```

This is how `BB.Command.Arm` and `BB.Command.Disarm` work - they set `next_state` to the robot's `initial_state` and `:disarmed` respectively.

## Custom Arm / Disarm Commands

If your robot needs to do work as part of arming or disarming (e.g. moving
to a home pose before disarming), define a command and flag it with
`arm true` or `disarm true`:

```elixir
commands do
  command :home_and_arm do
    handler MyRobot.HomeAndArmCommand
    arm true
    allowed_states [:disarmed]
  end
end
```

When set, `BB.Safety.arm/1` (and `BB.Safety.disarm/2`) dispatch the
flagged command via the runtime instead of flipping safety state
directly — every caller (LiveView button, MCP client, external operator)
goes through the same sequence.

Inside the handler, call `BB.Safety.Controller.arm/1` /
`BB.Safety.Controller.disarm/2` to perform the actual state flip
(these bypass the routing layer to avoid recursion):

```elixir
defmodule MyRobot.HomeAndArmCommand do
  use BB.Command

  alias BB.Safety.Controller

  @impl BB.Command
  def handle_command(_goal, context, state) do
    :ok = move_to_home(context.robot_module)

    case Controller.arm(context.robot_module) do
      :ok ->
        {:stop, :normal, %{state | result: {:ok, :armed}, next_state: :idle}}

      {:error, reason} ->
        {:stop, :normal, %{state | result: {:error, reason}}}
    end
  end

  @impl BB.Command
  def result(%{result: {:ok, value}, next_state: ns}), do: {:ok, value, next_state: ns}
  def result(%{result: result}), do: result
end
```

At most one command can have `arm true` and one can have `disarm true`.
The built-in `BB.Command.Arm` and `BB.Command.Disarm` are implicitly
flagged.

If a disarm command fails before flipping safety state, the robot is
escalated to `:error` and requires `force_disarm/1` to recover.

If a disarm is requested while an arm command like this one is still
homing, the disarm wins: `Controller.arm/1` returns
`{:error, :disarm_requested}` and the robot stays `:disarmed`. An arm command
still waiting to start, for the commands it cancels to stop, is refused
before it starts. The command
is recognised by its process, so call `Controller.arm/1` from the command
itself rather than from a process it starts.

## Structured Errors

Return structured errors from `BB.Error`:

```elixir
alias BB.Error.State.NotAllowed

@impl BB.Command
def handle_command(goal, context, state) do
  case validate_goal(goal, context) do
    :ok ->
      # proceed
      {:noreply, state}

    {:error, reason} ->
      {:stop, :normal, %{state | result: {:error, reason}}}
  end
end

defp validate_goal(goal, context) do
  target = goal[:target] || %{}
  joints = Map.keys(context.robot.joints)

  invalid = Map.keys(target) -- joints
  if invalid == [] do
    :ok
  else
    {:error, BB.Error.Invalid.UnknownJoints.exception(joints: invalid)}
  end
end
```

## Testing Commands

Test command handlers with the robot in simulation mode:

```elixir
defmodule MyRobot.MoveToCommandTest do
  use ExUnit.Case

  setup do
    {:ok, _} = BB.Supervisor.start_link(MyRobot.Robot, simulation: :kinematic)
    {:ok, cmd} = MyRobot.Robot.arm()
    {:ok, :armed, _} = BB.Command.await(cmd)
    :ok
  end

  test "moves to target positions" do
    {:ok, cmd} = MyRobot.Robot.move_to(target: %{shoulder: 0.5})
    assert {:ok, %{shoulder: position}} = BB.Command.await(cmd, 5000)
    assert_in_delta position, 0.5, 0.02
  end

  test "returns error for invalid joints" do
    {:ok, cmd} = MyRobot.Robot.move_to(target: %{nonexistent: 0.5})
    assert {:error, %BB.Error.Invalid.UnknownJoints{}} = BB.Command.await(cmd)
  end
end
```

## Common Issues

### Command not starting

Check that:
- The robot is in one of the `allowed_states` for the command
- The command handler module is compiled and available

### Command hangs forever

Ensure you:
- Call `{:stop, reason, state}` when complete
- Handle timeout cases
- Subscribe to the correct PubSub paths for feedback

### State transition not working

The `result/1` callback must return `{:ok, value, next_state: state}` - the third element must be a keyword list with `:next_state`, and the state must be one declared in the `states` section. An undeclared state is logged and ignored, leaving the robot where it was.

## Next Steps

- Learn about [Custom States and Command Categories](../tutorials/11-custom-states.md) for advanced state machines
- Understand the [Command System](../topics/command-system.md) architecture
