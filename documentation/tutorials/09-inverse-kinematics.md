<!--
SPDX-FileCopyrightText: 2025 James Harton

SPDX-License-Identifier: Apache-2.0
-->

# Inverse Kinematics

In this tutorial, you'll learn how to compute joint angles from target positions using the FABRIK inverse kinematics solver.

## Prerequisites

Complete [Forward Kinematics](04-kinematics.md) and [Commands and State Machine](05-commands.md). You should understand how joint angles map to link positions, and how a command handler works.

## What is Inverse Kinematics?

> **For Elixirists:** Inverse kinematics is the opposite of forward kinematics. Instead of asking "where is my end-effector given these joint angles?", we ask "what joint angles do I need to reach this target position?"

Inverse kinematics (IK) is fundamental for robot control:

- **Input:** Target position in 3D space (x, y, z), and optionally an orientation
- **Output:** Joint angles that position the end-effector at that target

This is harder than forward kinematics because:
1. There may be multiple solutions (or none)
2. The equations are often non-linear
3. Joint limits must be respected

## Installing bb_ik_fabrik

FABRIK (Forward And Backward Reaching Inverse Kinematics) is an iterative algorithm that works well for serial chains like robot arms. It ships in its own package, `bb_ik_fabrik`.

Add it to your project with Igniter:

```bash
mix igniter.install bb_ik_fabrik
```

This adds `bb_ik_fabrik` to your dependencies and fetches it. It doesn't change your robot module, because a solver isn't part of the robot definition. You choose one where you use it: call `BB.IK.FABRIK` directly, or pass `solver: BB.IK.FABRIK` to `BB.Motion`. The installer prints a short reminder of this.

### Manual Installation

If you prefer not to use Igniter, add the package to your dependencies:

```elixir
# mix.exs
def deps do
  [
    # ... existing deps ...
    {:bb_ik_fabrik, "~> 0.8"}
  ]
end
```

Then run `mix deps.get`.

## The Example Arm

The pan-tilt head from [Your First Robot](01-first-robot.md) can't be used here. Its `:camera_link` sits on the tilt axis, so no joint moves it and there is nothing to solve for.

This tutorial uses a three-joint arm instead. Replace the `topology` section of `MyRobot.Robot` with this one, keeping the generated `commands` section:

```elixir
topology do
  link :base_link do
    joint :waist do
      type(:revolute)

      origin do
        z(~u(0.05 meter))
      end

      limit do
        lower(~u(-180 degree))
        upper(~u(180 degree))
        effort(~u(5 newton_meter))
        velocity(~u(90 degree_per_second))
      end

      actuator(:waist_motor, BB.Sim.Actuator)
      sensor(:waist_position, {BB.Sensor.OpenLoopPositionEstimator, actuator: :waist_motor})

      link :turret do
        joint :shoulder do
          type(:revolute)

          origin do
            z(~u(0.05 meter))
          end

          axis do
            roll(~u(-90 degree))
          end

          limit do
            lower(~u(-90 degree))
            upper(~u(90 degree))
            effort(~u(5 newton_meter))
            velocity(~u(90 degree_per_second))
          end

          actuator(:shoulder_motor, BB.Sim.Actuator)

          sensor(
            :shoulder_position,
            {BB.Sensor.OpenLoopPositionEstimator, actuator: :shoulder_motor}
          )

          link :upper_arm do
            joint :elbow do
              type(:revolute)

              origin do
                z(~u(0.3 meter))
              end

              axis do
                roll(~u(-90 degree))
              end

              limit do
                lower(~u(-135 degree))
                upper(~u(135 degree))
                effort(~u(5 newton_meter))
                velocity(~u(90 degree_per_second))
              end

              actuator(:elbow_motor, BB.Sim.Actuator)

              sensor(
                :elbow_position,
                {BB.Sensor.OpenLoopPositionEstimator, actuator: :elbow_motor}
              )

              link :forearm do
                joint :wrist do
                  type(:fixed)

                  origin do
                    z(~u(0.25 meter))
                  end

                  link :tip do
                  end
                end
              end
            end
          end
        end
      end
    end
  end
end
```

The waist turns the arm about the vertical axis. The shoulder and elbow axes are rolled onto Y, so they swing the arm forwards and backwards. At zero the arm points straight up, with `:tip` 0.65 m above the base.

The actuators are `BB.Sim.Actuator`, the driver simulation mode substitutes for real ones, so the arm moves without hardware. On a real arm, name your servo driver's actuator instead. Each joint also has a `BB.Sensor.OpenLoopPositionEstimator`, so the robot's state follows its commands. See [Simulation](10-simulation.md) for both.

Start it with `iex -S mix`.

## Basic Usage

```elixir
alias BB.IK.FABRIK
alias BB.Math.Vec3
alias BB.Robot.State

robot = MyRobot.Robot.robot()
{:ok, state} = State.new(robot)

# Where the end-effector should go, in metres
target = Vec3.new(0.3, 0.2, 0.1)

case FABRIK.solve(robot, state, :base_link, :tip, target) do
  {:ok, positions, %{reached: true} = meta} ->
    IO.puts("Solved in #{meta.iterations} iterations")
    IO.puts("Distance to target: #{Float.round(meta.residual * 1000, 2)}mm")
    IO.inspect(positions, label: "Joint angles")

  {:ok, _positions, meta} ->
    IO.puts("Got within #{Float.round(meta.residual * 1000, 2)}mm, but not within tolerance")

  {:error, error} ->
    IO.puts(Exception.message(error))
end
```

Output:

```
Solved in 8 iterations
Distance to target: 0.07mm
Joint angles: %{waist: 0.588, shoulder: 0.815, elbow: 1.721, wrist: 0.0}
```

The result covers every joint in the robot, including the fixed `:wrist`.

> **Note:** This example only solves for joint angles. To move the robot, see [Motion Integration](#motion-integration) below.

## Scoping the chain

Every solve takes **both ends** of the chain: a `source_link` and a `target_link`. There is no default for the source.

For a fixed-base arm like this one, the root is the right source. For a robot whose base moves, it is the wrong one. A legged robot solving for a foot wants the chain from its body, which contains only revolute joints. Starting at the root instead drags the 6-DoF floating base into the problem.

The source decides which joints the solver may move. Starting at `:turret` leaves the waist out:

```elixir
FABRIK.solve(robot, state, :turret, :tip, target)
```

The waist stays at 0, so the arm can only reach targets in the plane it faces. This target is 0.2 m out of that plane:

```elixir
{:ok, %{waist: 0.0, shoulder: 0.831, elbow: 1.941, wrist: 0.0},
 %{reached: false, iterations: 50, residual: 0.203, orientation_residual: nil}}
```

When you do mean the whole tree, say so with `BB.Robot.root_link(robot)`:

```elixir
FABRIK.solve(robot, state, BB.Robot.root_link(robot), :tip, target)
```

The call then records which chain was intended, so a reader can tell whether root-to-target was a decision or an accident.

`source_link` must be an ancestor of `target_link`. Passing two links that only share an ancestor, or passing them the wrong way round, returns `BB.Error.Kinematics.NotAnAncestor`. Its message names the nearest common ancestor:

```elixir
{:error, error} = FABRIK.solve(robot, state, :tip, :turret, target)
Exception.message(error)
# => ":tip is not an ancestor of :turret; their nearest common ancestor is :turret"
```

### Multi-DoF joints

A chain can contain `:planar` and `:floating` joints, whose configurations are a `BB.Math.Transform2D` and a `BB.Math.Transform` rather than an angle. Not every algorithm copes. A Jacobian-based solver like `BB.IK.DLS` handles them with no special case. FABRIK repositions joints along a chain, which has no meaning for a 6-DoF base, so it refuses such chains.

That is a property of the **chain**, not the robot. A legged robot whose body floats is a good FABRIK problem when each leg is solved from body to foot, which is what `source_link` lets you ask for.

## Understanding the Result

A successful solve returns `{:ok, positions, meta}`. The `meta` map has these fields:

| Field | Description |
|-------|-------------|
| `iterations` | Number of FABRIK iterations performed |
| `residual` | Distance from end-effector to target (metres) |
| `orientation_residual` | Angle between the achieved and target orientation (radians), or `nil` for a position-only target |
| `reached` | Whether the solve got within tolerance |

`{:ok, ...}` doesn't mean the target was reached. When the solver runs out of iterations, or joint limits stop it, it still returns its best positions with `reached: false`. Check `reached` before acting on the result.

A solve that can't start returns `{:error, error}`, where `error` is a struct from `BB.Error.Kinematics`: `Unreachable` for a target beyond the chain's reach, or `UnknownLink`, `NotAnAncestor` or `NoDofs` for a chain that doesn't make sense. FABRIK adds `BB.Error.Kinematics.FABRIK.UnsupportedJoint` for a chain containing a `:planar` or `:floating` joint.

## Practical Example: Validating Reachability

This example solves IK and checks the result with forward kinematics:

```elixir
defmodule IKDemo do
  alias BB.IK.FABRIK
  alias BB.Math.Vec3
  alias BB.Robot.Kinematics

  def check_reachability(robot, state, target_link, target) do
    case FABRIK.solve(robot, state, BB.Robot.root_link(robot), target_link, target) do
      {:ok, positions, %{reached: true} = meta} ->
        achieved = Kinematics.link_position(robot, positions, target_link)

        IO.puts("Target:   #{format_point(Vec3.to_list(target))}")
        IO.puts("Achieved: #{format_point(Tuple.to_list(achieved))}")
        IO.puts("Error:    #{Float.round(meta.residual * 1000, 2)}mm")

        {:ok, positions}

      {:ok, _positions, meta} ->
        {:error, {:not_reached, meta.residual}}

      {:error, error} ->
        {:error, error}
    end
  end

  defp format_point(coordinates) do
    "(" <> Enum.map_join(coordinates, ", ", &Float.round(&1, 3)) <> ")"
  end
end

robot = MyRobot.Robot.robot()
{:ok, state} = BB.Robot.State.new(robot)
IKDemo.check_reachability(robot, state, :tip, BB.Math.Vec3.new(0.3, 0.2, 0.1))
```

Output:

```
Target:   (0.3, 0.2, 0.1)
Achieved: (0.3, 0.2, 0.1)
Error:    0.07mm
```

> **Note:** This validates reachability without moving the robot. To move it, use `BB.Motion.move_to/4` as shown in [Motion Integration](#motion-integration).

## Solver Options

Fine-tune the solver behaviour with options:

```elixir
FABRIK.solve(robot, state, :base_link, :tip, target,
  max_iterations: 100,          # Default: 50
  tolerance: 0.001,             # Default: 1.0e-4 (0.1mm)
  orientation_tolerance: 0.05,  # Default: 0.01 radians
  respect_limits: true          # Default: true
)
```

### When to Adjust Options

- **Increase `max_iterations`** if the solver returns `reached: false` but is getting close
- **Increase `tolerance`** if you don't need sub-millimetre precision
- **Increase `orientation_tolerance`** if an orientation target only needs to be roughly right
- **Set `respect_limits: false`** to see what the "ideal" solution would be (useful for debugging)

## Handling Unreachable Targets

Not all targets can be reached:

```elixir
alias BB.Error.Kinematics.Unreachable

# Target far beyond the arm's reach
target = Vec3.new(10.0, 0.0, 0.0)

case FABRIK.solve(robot, state, :base_link, :tip, target) do
  {:ok, _positions, %{reached: true}} ->
    IO.puts("Reached")

  {:ok, _positions, %{reached: false, residual: residual}} ->
    IO.puts("Closest approach: #{Float.round(residual, 3)}m away")

  {:error, %Unreachable{residual: shortfall}} ->
    IO.puts("Target is #{Float.round(shortfall, 2)}m beyond the arm's reach")
end
```

Output:

```
Target is 9.35m beyond the arm's reach
```

FABRIK checks the distance before iterating. A target further from the chain's root than the chain is long returns `Unreachable` straight away, with `iterations: 0`. Its `positions` are the starting configuration, not a stretched-out arm.

A target within that distance can still be out of reach, because of joint limits or the chain's shape. Those solves return `{:ok, positions, %{reached: false}}`. The positions are the closest the solver got, and you can send them with `BB.Motion.send_positions/3` if that is good enough.

## Target Formats

A target is a `BB.Math.Vec3`, a `{Vec3, orientation}` tuple, or a `BB.Math.Transform`:

```elixir
alias BB.Math.{Quaternion, Transform, Vec3}

# Position only
target = Vec3.new(0.3, 0.2, 0.1)

# Position, with the tip's Z axis pointing along a direction
target = {Vec3.new(0.43, 0.0, 0.34), {:axis, Vec3.unit_x()}}

# Position and full orientation
orientation = Quaternion.from_axis_angle(Vec3.unit_y(), :math.pi() / 2)
target = {Vec3.new(0.43, 0.0, 0.34), {:quaternion, orientation}}

# A 4x4 homogeneous transform, carrying position and orientation
target = Transform.from_position_quaternion(Vec3.new(0.43, 0.0, 0.34), orientation)
```

The last three all ask for the tip at (0.43, 0, 0.34), pointing along X. This arm can hold that pose, and each solves to it:

```elixir
{:ok, %{waist: 0.0, shoulder: 0.644, elbow: 0.927, wrist: 0.0},
 %{reached: true, iterations: 23, residual: 6.8e-5, orientation_residual: 1.8e-4}}
```

With an orientation, `meta.orientation_residual` reports how far the tip's orientation is from the target, in radians.

A transform is always a full pose. `Transform.translation(Vec3.new(0.3, 0.2, 0.1))` has no rotation, so it asks for the tip at that point and pointing straight up. This arm can't do both. It returns `reached: false` with a residual of 0.18 m and an orientation residual of 1.9 radians. Use a `Vec3` when only the position matters.

## Using solve_and_update/6

`solve_and_update/6` solves and writes the result into the state in one call:

```elixir
case FABRIK.solve_and_update(robot, state, :base_link, :tip, target) do
  {:ok, _positions, _meta} ->
    # State has already been updated
    IO.puts("Solved and updated state")

  {:error, error} ->
    # State is unchanged on error
    IO.puts("Failed: #{Exception.message(error)}")
end
```

Use it on a state of your own, like the one from `BB.Robot.State.new/1` here. A running robot's state belongs to its sensors.

> **Note:** This updates `BB.Robot.State` but doesn't send actuator commands. Use `BB.Motion.move_to/4` to move the robot.

## Motion Integration

The `BB.Motion` module connects IK solving to actuator commands. Use it directly, or through `BB.IK.FABRIK.Motion` for FABRIK-specific defaults.

The robot must be armed before it accepts commands:

```elixir
{:ok, cmd} = MyRobot.Robot.arm()
{:ok, :armed, _} = BB.Command.await(cmd)
```

### Moving to a Target

```elixir
alias BB.Motion

case Motion.move_to(MyRobot.Robot, :tip, Vec3.new(0.3, 0.2, 0.1),
       source_link: :base_link,
       solver: BB.IK.FABRIK
     ) do
  {:ok, meta} ->
    IO.puts("Moved in #{meta.iterations} iterations")

  {:error, error} ->
    IO.puts("Failed: #{Exception.message(error)}")
end
```

Output:

```
Moved in 8 iterations
```

This solves IK and sends position commands to the actuators. It does **not** write the solved positions into `BB.Robot.State`, because a commanded position isn't a measured one. The joints' sensors report where they end up, which is why the arm has an `OpenLoopPositionEstimator` on each joint (the DSL warns at compile time if one is missing). Once the joints arrive, about a second later:

```elixir
BB.Robot.Runtime.configurations(MyRobot.Robot)
# => %{waist: 0.588, shoulder: 0.815, elbow: 1.721, wrist: 0.0}
```

### Using FABRIK Convenience Functions

`BB.IK.FABRIK.Motion` sets the solver for you. It still needs `source_link`:

```elixir
alias BB.IK.FABRIK.Motion

# Same as above, with FABRIK pre-configured
case Motion.move_to(MyRobot.Robot, :tip, Vec3.new(0.2, 0.0, 0.3), source_link: :base_link) do
  {:ok, _meta} -> :moved
  {:error, _error} -> :failed
end

# Solve without moving (for validation)
case Motion.solve(MyRobot.Robot, :tip, Vec3.new(0.3, 0.2, 0.1), source_link: :base_link) do
  {:ok, positions, _meta} -> IO.inspect(positions, label: "Would set")
  {:error, _error} -> :unreachable
end
```

### Multi-Target Motion

For coordinated motion like walking gaits, solve several targets together. This example is for a robot with two legs whose feet are `:left_foot` and `:right_foot`, solved from its `:body`:

```elixir
targets = %{
  left_foot: Vec3.new(0.1, 0.1, -0.3),
  right_foot: Vec3.new(-0.1, -0.1, -0.3)
}

case BB.Motion.move_to_multi(MyRobot.Robot, targets,
       source_link: :body,
       solver: BB.IK.FABRIK
     ) do
  {:ok, results} ->
    Enum.each(results, fn {link, {:ok, _positions, meta}} ->
      IO.puts("#{link}: #{meta.iterations} iterations")
    end)

  {:error, %BB.Error.Kinematics.MultiFailed{failed_link: link} = error} ->
    IO.puts("#{link} failed: #{Exception.message(error)}")

  {:error, error} ->
    IO.puts("An actuator refused its command: #{Exception.message(error)}")
end
```

Each target is solved on its own, in parallel. The joints from every solution are then commanded together, so both legs move at once. `results` maps each foot to its `{:ok, positions, meta}`. If any target fails to solve, nothing is sent, and the error names the link that failed.

### Continuous Tracking

To follow a moving target, for example from a camera, use `BB.IK.FABRIK.Tracker`:

```elixir
alias BB.IK.FABRIK.Tracker

# Start tracking
{:ok, tracker} =
  Tracker.start_link(
    robot: MyRobot.Robot,
    target_link: :tip,
    source_link: :base_link,
    initial_target: Vec3.new(0.3, 0.2, 0.1),
    update_rate: 30
  )

# Update the target (from a vision callback, etc.)
Tracker.update_target(tracker, Vec3.new(0.35, 0.25, 0.15))

# Check status
%{residual: residual, tracking: true} = Tracker.status(tracker)

# Stop when done
{:ok, final_positions} = Tracker.stop(tracker)
```

The tracker solves at `update_rate` times a second and sends actuator commands after each successful solve. `stop/1` returns the positions from the last solve:

```elixir
{:ok, %{waist: 0.62, shoulder: 0.859, elbow: 1.335, wrist: 0.0}}
```

### In Custom Commands

A command handler receives a `BB.Command.Context`, which `BB.Motion` accepts in place of the robot module:

```elixir
defmodule MyRobot.Commands.Reach do
  use BB.Command

  @impl BB.Command
  def handle_command(%{target: target}, context, state) do
    result =
      case BB.Motion.move_to(context, :tip, target,
             source_link: :base_link,
             solver: BB.IK.FABRIK
           ) do
        {:ok, meta} -> {:ok, %{residual: meta.residual, iterations: meta.iterations}}
        {:error, error} -> {:error, error}
      end

    {:stop, :normal, %{state | result: result}}
  end

  @impl BB.Command
  def result(%{result: result}), do: result
end
```

Add it to the robot's `commands` section:

```elixir
command :reach do
  handler(MyRobot.Commands.Reach)
  allowed_states([:idle])

  argument :target, BB.Math.Vec3 do
    required(true)
    doc("Where to move the tip, in metres")
  end
end
```

Then run it like any other command:

```elixir
{:ok, cmd} = MyRobot.Robot.reach(target: Vec3.new(0.25, -0.15, 0.35))
{:ok, %{iterations: iterations, residual: residual}} = BB.Command.await(cmd)
```

For the common case, `BB.Command.MoveTo` is a ready-made handler that does this.

## Working with Joint Limits

By default, the solver respects the joint limits defined in your robot. The arm's elbow is limited to ±135°:

```elixir
joint :elbow do
  type(:revolute)

  limit do
    lower(~u(-135 degree))
    upper(~u(135 degree))
    # ...
  end
end
```

The solver clamps joint values to these limits, which can stop it reaching targets that are geometrically possible.

To see the unconstrained solution:

```elixir
target = Vec3.new(0.1, 0.0, 0.0)

{:ok, unconstrained, _} =
  FABRIK.solve(robot, state, :base_link, :tip, target, respect_limits: false)

{:ok, constrained, _} =
  FABRIK.solve(robot, state, :base_link, :tip, target, respect_limits: true)

IO.inspect(unconstrained, label: "Without limits")
IO.inspect(constrained, label: "With limits")
```

Output:

```
Without limits: %{waist: 0.0, shoulder: 1.38, elbow: 2.654, wrist: 0.0}
With limits: %{waist: 0.0, shoulder: 1.388, elbow: 2.356, wrist: 0.0}
```

This target, low and close to the base, needs the elbow bent to 152°. With limits, the elbow stops at 135° (2.356 radians) and the solve returns `reached: false`, 74 mm short.

## Limitations

FABRIK works well for many use cases but has some limitations:

1. **Serial chains** - It assumes a single chain from source to target (no branching), and can't solve a chain containing a `:planar` or `:floating` joint
2. **Orientation needs joints** - A chain can only hold the orientations its joints allow. This three-joint arm can choose the tip's position, but at most positions not also its direction. Orientation targets also take more iterations
3. **Collinear targets** - It can struggle when the target is directly in line with a straight chain

For other requirements, use a different solver, such as `BB.IK.DLS` from `bb_ik_dls`, or write your own using the `BB.IK.Solver` behaviour.

## What's Next?

You now know how to:
- Compute joint angles for target positions
- Handle unreachable targets
- Fine-tune solver parameters
- Work with joint limits
- Use the Motion API to send actuator commands
- Track moving targets with the Tracker

Inverse kinematics combined with Motion gives you position-based robot control. Use these primitives to build higher-level behaviours like gait generators, pick-and-place routines, or visual servoing systems.
