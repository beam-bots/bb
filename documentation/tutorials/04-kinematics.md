<!--
SPDX-FileCopyrightText: 2025 James Harton

SPDX-License-Identifier: Apache-2.0
-->

# Forward Kinematics

In this tutorial, you'll learn how to compute link positions from joint angles using Beam Bots' forward kinematics system.

## Prerequisites

Complete [Your First Robot](01-first-robot.md). You should have a `MyRobot.Robot` module with at least two joints.

For what links, joints and frames are in the first place, see [Robotics Vocabulary](../topics/robotics-vocabulary.md).

## What is Forward Kinematics?

> **For Elixirists:** Forward kinematics answers the question "if my joints are at these angles, where is my end effector?" It's the mathematical relationship between joint angles and Cartesian positions.

Forward kinematics computes the position and orientation of any link given the current joint positions. For a robot arm:

- **Input:** Joint angles (e.g., shoulder at 45°, elbow at 30°)
- **Output:** Position of the hand in 3D space (x, y, z)

BB uses 4x4 homogeneous transformation matrices internally, leveraging Nx tensors for efficient computation.

## Computing Link Position

Pass a map of joint positions to compute where a link is:

```elixir
iex> robot = MyRobot.Robot.robot()
iex> alias BB.Robot.Kinematics

iex> positions = %{
...>   pan_joint: :math.pi() / 4,
...>   tilt_joint: :math.pi() / 6
...> }

iex> Kinematics.link_position(robot, positions, :camera_link)
{0.0, 0.0, 0.08}
```

The result is an `{x, y, z}` tuple in metres, relative to the base link's origin.

A link's position is the position of its frame's origin, which sits on the joint that moves it. `:camera_link`'s origin is on the tilt axis, which is directly above the pan axis, so it stays at (0, 0, 0.08) whatever the joint angles. The joints change which way the camera faces. To see that, look at its orientation, or at a point on the camera away from its origin. Both are covered below.

Positions are in **radians** for revolute joints and **metres** for prismatic joints.

> **Tip:** Use `:math.pi()` for readable angle values. π/4 = 45°, π/2 = 90°, etc.

## Querying a Running Robot

For a running robot, query the Runtime for current joint configurations:

```elixir
iex> configurations = BB.Robot.Runtime.configurations(MyRobot.Robot)
%{pan_joint: 0.0, tilt_joint: 0.0}

iex> robot = MyRobot.Robot.robot()
iex> Kinematics.link_position(robot, configurations, :camera_link)
{0.0, 0.0, 0.08}
```

The Runtime maintains joint positions based on sensor feedback. See [Commands and State Machine](05-commands.md) for how sensors update positions.

## Getting the Full Transform

For orientation as well as position, get the link's full transform, a `BB.Math.Transform`:

```elixir
iex> positions = %{pan_joint: :math.pi() / 4, tilt_joint: :math.pi() / 6}
iex> transform = Kinematics.forward_kinematics(robot, positions, :camera_link)
%BB.Math.Transform{
  m: {0.6123724356957946, -0.7071067811865475, 0.35355339059327373, 0.0,
   0.6123724356957945, 0.7071067811865476, 0.3535533905932737, 0.0,
   -0.49999999999999994, 8.203578021122312e-18, 0.8660254037844387, 0.08, 0.0,
   0.0, 0.0, 1.0}
}
```

Extract components:

```elixir
iex> alias BB.Math.{Transform, Vec3}

# Get position
iex> Transform.get_translation(transform)
BB.Math.Vec3.new(0.0, 0.0, 0.08)

# Get rotation matrix (3x3 Nx tensor)
iex> rotation = Transform.get_rotation(transform)
```

`Transform.apply_to_point/2` takes a point in the link's frame and returns where it is in the base frame. The camera's box is 5 cm long in X, so its lens is 2.5 cm in front of the link's origin:

```elixir
iex> Transform.apply_to_point(transform, Vec3.new(0.025, 0.0, 0.0))
BB.Math.Vec3.new(0.015309310892394866, 0.015309310892394862, 0.0675)
```

The pan has turned the lens 45° towards Y, and the tilt has pointed it 30° down.

## All Link Transforms

Compute transforms for every link at once:

```elixir
iex> transforms = Kinematics.all_link_transforms(robot, positions)
%{
  base_link: %BB.Math.Transform{...},
  pan_link: %BB.Math.Transform{...},
  camera_link: %BB.Math.Transform{...}
}
```

This is more efficient than calling `forward_kinematics/3` multiple times.

## Working with Transforms

Transforms are 4x4 homogeneous matrices. Here are common operations:

```elixir
alias BB.Math.{Transform, Vec3}

# Identity transform (no translation, no rotation)
identity = Transform.identity()

# Create from position
t1 = Transform.translation(Vec3.new(0.1, 0.0, 0.5))

# Create rotation around Z axis
t2 = Transform.rotation_z(:math.pi() / 4)

# Compose transforms: the matrix product t1 · t2, so t2 is applied to a point first
combined = Transform.compose(t1, t2)

# Invert a transform
inverse = Transform.inverse(transform)
```

Applying `combined` to a point rotates it 45° about Z, then moves it by (0.1, 0, 0.5):

```elixir
iex> Transform.apply_to_point(combined, Vec3.new(1.0, 0.0, 0.0))
BB.Math.Vec3.new(0.8071067811865476, 0.7071067811865475, 0.5)
```

> **For Roboticists:** These are standard SE(3) operations on homogeneous transforms. Each joint's transform comes from its `origin` and `axis`, as in URDF.

## Practical Example: Sweeping Joint Angles

Here's a complete example that tracks the camera's lens as we sweep the pan joint:

```elixir
defmodule KinematicsDemo do
  alias BB.Math.{Transform, Vec3}
  alias BB.Robot.Kinematics

  @lens Vec3.new(0.025, 0.0, 0.0)

  def sweep_pan(robot) do
    for angle <- -90..90//30 do
      radians = angle * :math.pi() / 180
      positions = %{pan_joint: radians, tilt_joint: 0.0}

      lens =
        robot
        |> Kinematics.forward_kinematics(positions, :camera_link)
        |> Transform.apply_to_point(@lens)

      IO.puts("Pan #{angle}°: x=#{round_mm(lens.x)}, y=#{round_mm(lens.y)}, z=#{round_mm(lens.z)}")
    end
  end

  defp round_mm(metres), do: Float.round(metres, 3)
end

# Run it
robot = MyRobot.Robot.robot()
KinematicsDemo.sweep_pan(robot)
```

Output:

```
Pan -90°: x=0.0, y=-0.025, z=0.08
Pan -60°: x=0.013, y=-0.022, z=0.08
Pan -30°: x=0.022, y=-0.012, z=0.08
Pan 0°: x=0.025, y=0.0, z=0.08
Pan 30°: x=0.022, y=0.012, z=0.08
Pan 60°: x=0.013, y=0.022, z=0.08
Pan 90°: x=0.0, y=0.025, z=0.08
```

## Unit Conventions

BB uses SI units throughout:

| Quantity | Unit |
|----------|------|
| Position | metres |
| Angle | radians |
| Velocity | m/s or rad/s |
| Force | newtons |
| Torque | newton-metres |

This differs from the DSL where you can use degrees and other units. The `~u()` sigil handles conversion automatically.

## Coordinate Frames

Each link has its own coordinate frame. The transform returned by `forward_kinematics/3` describes how to get from the base frame to the link's frame.

For a pan-tilt camera:
- **base_link** frame: fixed to the world
- **pan_link** frame: rotates with the pan joint
- **camera_link** frame: rotates with both pan and tilt

When the camera looks at a point, you need to transform that point from world coordinates into the camera's frame.

## What's Next?

Forward kinematics tells you where links are given joint angles. But how do you control the robot? In the next tutorial, we'll:

- Understand the robot state machine (disarmed → idle → executing)
- Use built-in arm/disarm commands
- Implement custom commands

Continue to [Commands and State Machine](05-commands.md).
