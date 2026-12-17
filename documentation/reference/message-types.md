<!--
SPDX-FileCopyrightText: 2025 James Harton

SPDX-License-Identifier: Apache-2.0
-->

# Message Types Reference

All message payloads in BB PubSub. Messages are wrapped in `BB.Message`:

```elixir
%BB.Message{
  monotonic_time: integer(),      # System.monotonic_time(:nanosecond)
  wall_time: integer(),           # System.system_time(:nanosecond)
  node: node(),                   # Node that produced the message
  frame_id: atom(),               # Coordinate frame (typically joint/link name)
  payload: struct(),              # One of the message types below
  robot: module() | nil,          # Publishing robot, filled in by BB.PubSub.publish/3
  arm_epoch: pos_integer() | nil  # Arm epoch an actuator command was sent under
}
```

See the `BB.Message` moduledoc for when `robot` and `arm_epoch` are set.

**Note on units:** physical quantities in a payload are in SI units — metres,
radians, kelvin, volts, amperes, newtons — never the hardware's native unit.
Schemas record a field's type but not its unit, so subscribers rely on this.
Convert in the publisher. The exceptions:

- Times are documented per field. The envelope's are integer nanoseconds, the
  actuator messages' (`duration`, `time_from_start`, `expected_arrival`) are
  integer milliseconds, and `LaserScan`'s (`time_increment`, `scan_time`) are
  seconds.
- `BatteryState` follows ROS in giving `charge` and `capacity` in ampere-hours.

**Note on timing fields:**
- `monotonic_time` is monotonic nanoseconds from `System.monotonic_time/1`. Use it for ordering events and measuring durations within a single node. It is **not** comparable across nodes or BEAM restarts.
- `wall_time` is system time in nanoseconds from `System.system_time/1`. Use it for correlation with real-world time, log alignment, and recording/playback. Subject to NTP jumps.
- `node` is the originating BEAM node, useful for disambiguating messages in distributed deployments.

**Note on topics:** sensors publish to `[:sensor | path]` and actuators to
`[:actuator | path]`, where `path` is the component's full path through the
DSL — for example `[:sensor, :base_link, :shoulder, :encoder]`, or
`[:sensor, :battery]` for a robot-level sensor named `:battery`.

## Sensor Messages

### JointState

State of one or more joints.

**Module:** `BB.Message.Sensor.JointState`

**Fields:**

| Field | Type | Required | Description |
|-------|------|----------|-------------|
| `names` | `[atom]` | Yes | Joint names |
| `positions` | `[configuration]` | No | Configurations, shaped to each joint's type. Defaults to `[]`. |
| `velocities` | `[velocity]` | No | Velocities, shaped to each joint's type. Defaults to `[]`. |
| `efforts` | `[effort]` | No | Efforts, shaped to each joint's type. Defaults to `[]`. |

Element types depend on the joint's degrees of freedom, and line up positionally
with `names`:

| Joint type | `positions` | `velocities` | `efforts` |
|---|---|---|---|
| single-DoF | `float` — radians (revolute) or metres (prismatic) | `float` — rad/s or m/s | `float` — Nm or N |
| `:planar` | `BB.Math.Transform2D` | `BB.Message.Geometry.Twist2D` | `BB.Message.Geometry.Wrench2D` |
| `:floating` | `BB.Math.Transform` | `BB.Message.Geometry.Twist` | `BB.Message.Geometry.Wrench` |

Most consumers only ever see single-DoF joints, so their handling is unchanged in
practice — but a consumer that pattern matches on a float, or does arithmetic on
an element, should state which joint types it supports.

**Published to:** `[:sensor | path]`

**Example:**
```elixir
JointState.new!(:shoulder,
  names: [:shoulder, :elbow],
  positions: [0.5, 1.2],
  velocities: [0.1, 0.0]
)

# A mobile base reports its whole pose in the same message as its mast, so a
# consumer never has to correlate two topics to reconstruct one instant.
JointState.new!(:base,
  names: [:base, :mast],
  positions: [BB.Math.Transform2D.new(12.4, -3.1, 1.57), 0.5]
)
```

### BatteryState

Battery status information.

**Module:** `BB.Message.Sensor.BatteryState`

**Fields:**

| Field | Type | Required | Description |
|-------|------|----------|-------------|
| `voltage` | `float` | Yes | Voltage in volts |
| `current` | `float` | No | Current in amperes, negative when discharging. `0.0` when not measured. |
| `charge` | `float` | No | Charge in ampere-hours. `0.0` when not measured. |
| `capacity` | `float` | No | Capacity in ampere-hours. `0.0` when not measured. |
| `percentage` | `float \| nil` | No | State of charge as a fraction, `0.0` to `1.0`. `nil` when unknown. |
| `power_supply_status` | `atom` | No | `:unknown` (default), `:charging`, `:discharging`, `:not_charging` or `:full` |
| `power_supply_health` | `atom` | No | `:unknown` (default), `:good`, `:overheat`, `:dead`, `:overvoltage` or `:cold` |
| `present` | `boolean` | No | Whether the battery is present. Defaults to `true`. |

**Published to:** `[:sensor | path]`, for example `[:sensor, :battery]`

### PowerState

Instantaneous electrical state of a circuit, bus or device — a raw snapshot from
a power monitor or a device reporting its own draw. State of charge belongs in
`BatteryState`.

**Module:** `BB.Message.Sensor.PowerState`

**Fields:**

| Field | Type | Required | Description |
|-------|------|----------|-------------|
| `voltage` | `float` | Yes | Bus voltage in volts |
| `current` | `float` | Yes | Current in amperes (signed) |
| `power` | `float \| nil` | No | Power in watts. `nil` when not measured. |
| `shunt_voltage` | `float \| nil` | No | Shunt voltage in volts, for diagnostics. `nil` when not exposed. |

**Published to:** `[:sensor | path]`

### IMU

Inertial measurement unit data.

**Module:** `BB.Message.Sensor.Imu`

**Fields:**

| Field | Type | Required | Description |
|-------|------|----------|-------------|
| `orientation` | `Quaternion` | Yes | Orientation quaternion |
| `angular_velocity` | `Vec3` | Yes | Angular velocity in rad/s |
| `linear_acceleration` | `Vec3` | Yes | Linear acceleration in m/s² |
| `orientation_covariance` | `Covariance3 \| nil` | No | 3x3 covariance over orientation. `nil` when unknown. |
| `angular_velocity_covariance` | `Covariance3 \| nil` | No | 3x3 covariance over angular velocity. `nil` when unknown. |
| `linear_acceleration_covariance` | `Covariance3 \| nil` | No | 3x3 covariance over linear acceleration. `nil` when unknown. |

Drivers with known noise characteristics populate the covariance fields; ones that don't leave them `nil`. Algorithms that require covariance check for `nil` and either fall back to a configured default or raise `BB.Error.Estimator.MissingCovariance`. Mirrors the ROS `sensor_msgs/Imu` shape.

**Published to:** `[:sensor | path]`, for example `[:sensor, :imu]`

### LaserScan

2D laser range finder data.

**Module:** `BB.Message.Sensor.LaserScan`

**Fields:**

| Field | Type | Required | Description |
|-------|------|----------|-------------|
| `angle_min` | `float` | Yes | Start angle in radians |
| `angle_max` | `float` | Yes | End angle in radians |
| `angle_increment` | `float` | Yes | Angular distance between measurements in radians |
| `time_increment` | `float` | Yes | Time between measurements in seconds |
| `scan_time` | `float` | Yes | Time between scans in seconds |
| `range_min` | `float` | Yes | Minimum range in metres |
| `range_max` | `float` | Yes | Maximum range in metres |
| `ranges` | `[float]` | Yes | Range measurements in metres |
| `intensities` | `[float]` | No | Intensity values, in the device's own units. Defaults to `[]`. |

**Published to:** `[:sensor | path]`, for example `[:sensor, :lidar]`

### Range

Single distance measurement.

**Module:** `BB.Message.Sensor.Range`

**Fields:**

| Field | Type | Required | Description |
|-------|------|----------|-------------|
| `radiation_type` | `atom` | Yes | `:ultrasound` or `:infrared` |
| `field_of_view` | `float` | Yes | Size of the arc in radians |
| `min_range` | `float` | Yes | Minimum valid range in metres |
| `max_range` | `float` | Yes | Maximum valid range in metres |
| `range` | `float \| :infinity` | Yes | Measured distance in metres, or `:infinity` when nothing is in range |

**Published to:** `[:sensor | path]`

## Actuator Messages

### BeginMotion

Published when an actuator starts moving.

**Module:** `BB.Message.Actuator.BeginMotion`

**Fields:**

| Field | Type | Required | Description |
|-------|------|----------|-------------|
| `initial_position` | `float` | Yes | Starting position in radians or metres |
| `target_position` | `float` | Yes | Target position in radians or metres |
| `expected_arrival` | `integer` | Yes | Expected arrival time, in monotonic milliseconds |
| `command_id` | `reference` | No | Correlation ID from the originating command |
| `command_type` | `atom` | No | `:position`, `:velocity`, `:effort` or `:trajectory` |
| `acceleration` | `float \| nil` | No | Acceleration magnitude in rad/s² or m/s² for a trapezoidal profile. `nil` means a rectangular profile. |
| `peak_velocity` | `float \| nil` | No | Peak velocity magnitude in rad/s or m/s during the motion. Paired with `acceleration`. |

**Published to:** `[:actuator | path]`

**Used by:** `BB.Sensor.OpenLoopPositionEstimator` for position feedback without encoders.

### EndMotion

Published when an actuator's motion ends, for whatever reason.

**Module:** `BB.Message.Actuator.EndMotion`

**Fields:**

| Field | Type | Required | Description |
|-------|------|----------|-------------|
| `position` | `float` | Yes | Position when the motion ended, in radians or metres |
| `reason` | `atom` | Yes | `:completed`, `:cancelled`, `:limit_reached` or `:fault` |
| `detail` | `atom` | No | More context about the reason |
| `message` | `String.t` | No | Human-readable information for operators |
| `command_id` | `reference` | No | Correlation ID from the originating command |

**Published to:** `[:actuator | path]`

## Actuator Command Messages

Commands sent to actuators. Send them with `BB.Actuator.set_position/4`,
`set_velocity/4`, `set_effort/4`, `follow_trajectory/4`, `hold/3` and
`stop/3`, which stamp the envelope's `arm_epoch`. An actuator refuses a command
whose epoch is missing or belongs to an earlier arming session, so a command
built and published by hand is refused unless it is stamped too — see "Arm
epochs" in the `BB.Actuator` moduledoc.

Published to `[:actuator | path]`, except under `delivery: :direct`.

### Command.Position

Position target command.

**Module:** `BB.Message.Actuator.Command.Position`

**Fields:**

| Field | Type | Required | Description |
|-------|------|----------|-------------|
| `position` | `float` | Yes | Target position in radians or metres |
| `velocity` | `float \| nil` | No | Velocity hint in rad/s or m/s |
| `duration` | `pos_integer \| nil` | No | Duration hint in milliseconds |
| `command_id` | `reference \| nil` | No | Correlation ID for feedback |

### Command.Velocity

Velocity command.

**Module:** `BB.Message.Actuator.Command.Velocity`

**Fields:**

| Field | Type | Required | Description |
|-------|------|----------|-------------|
| `velocity` | `float` | Yes | Target velocity in rad/s or m/s |
| `duration` | `pos_integer \| nil` | No | Duration in milliseconds. `nil` means until stopped. |
| `command_id` | `reference \| nil` | No | Correlation ID for feedback |

### Command.Effort

Effort (torque/force) command.

**Module:** `BB.Message.Actuator.Command.Effort`

**Fields:**

| Field | Type | Required | Description |
|-------|------|----------|-------------|
| `effort` | `float` | Yes | Target effort in Nm or N |
| `duration` | `pos_integer \| nil` | No | Duration in milliseconds. `nil` means until stopped. |
| `command_id` | `reference \| nil` | No | Correlation ID for feedback |

### Command.Trajectory

Multi-point trajectory command.

**Module:** `BB.Message.Actuator.Command.Trajectory`

**Fields:**

| Field | Type | Required | Description |
|-------|------|----------|-------------|
| `waypoints` | `[keyword]` | Yes | Trajectory waypoints, described below |
| `repeat` | `pos_integer \| :forever` | No | Number of times to run the trajectory. Defaults to `1`. |
| `command_id` | `reference \| nil` | No | Correlation ID for feedback |

Each waypoint is a keyword list:

| Key | Type | Required | Description |
|-----|------|----------|-------------|
| `position` | `float` | Yes | Position in radians or metres |
| `velocity` | `float \| nil` | No | Velocity in rad/s or m/s. Omitted means the driver decides. |
| `acceleration` | `float \| nil` | No | Acceleration in rad/s² or m/s². Omitted means the driver decides. |
| `time_from_start` | `non_neg_integer` | Yes | Time from the start of the trajectory in milliseconds |

### Command.Hold

Hold the current position.

**Module:** `BB.Message.Actuator.Command.Hold`

**Fields:**

| Field | Type | Required | Description |
|-------|------|----------|-------------|
| `command_id` | `reference \| nil` | No | Correlation ID for feedback |

### Command.Stop

Stop motion.

**Module:** `BB.Message.Actuator.Command.Stop`

**Fields:**

| Field | Type | Required | Description |
|-------|------|----------|-------------|
| `mode` | `atom` | No | `:immediate` (default) or `:decelerate` |
| `command_id` | `reference \| nil` | No | Correlation ID for feedback |

## Geometry Messages

Geometric primitives used as components in other messages.

### Point3D

3D point.

**Module:** `BB.Message.Geometry.Point3D`

**Fields:**

| Field | Type | Required | Description |
|-------|------|----------|-------------|
| `vec` | `Vec3` | Yes | Point in metres |

### Pose

Position and orientation.

**Module:** `BB.Message.Geometry.Pose`

**Fields:**

| Field | Type | Required | Description |
|-------|------|----------|-------------|
| `transform` | `Transform` | Yes | Pose as a 4x4 homogeneous transform, translation in metres |

### Twist

Linear and angular velocity.

**Module:** `BB.Message.Geometry.Twist`

**Fields:**

| Field | Type | Required | Description |
|-------|------|----------|-------------|
| `linear` | `Vec3` | Yes | Linear velocity in m/s |
| `angular` | `Vec3` | Yes | Angular velocity in rad/s |

### Twist2D

In-plane linear and angular velocity, as reported for a `:planar` joint.

**Module:** `BB.Message.Geometry.Twist2D`

**Fields:**

| Field | Type | Required | Description |
|-------|------|----------|-------------|
| `vx` | `float` | Yes | In-plane linear velocity along x in m/s |
| `vy` | `float` | Yes | In-plane linear velocity along y in m/s |
| `omega` | `float` | Yes | Angular velocity about the plane's normal in rad/s |

### Accel

Linear and angular acceleration.

**Module:** `BB.Message.Geometry.Accel`

**Fields:**

| Field | Type | Required | Description |
|-------|------|----------|-------------|
| `linear` | `Vec3` | Yes | Linear acceleration in m/s² |
| `angular` | `Vec3` | Yes | Angular acceleration in rad/s² |

### Wrench

Force and torque.

**Module:** `BB.Message.Geometry.Wrench`

**Fields:**

| Field | Type | Required | Description |
|-------|------|----------|-------------|
| `force` | `Vec3` | Yes | Force in N |
| `torque` | `Vec3` | Yes | Torque in Nm |

### Wrench2D

In-plane force and torque, as reported for a `:planar` joint.

**Module:** `BB.Message.Geometry.Wrench2D`

**Fields:**

| Field | Type | Required | Description |
|-------|------|----------|-------------|
| `fx` | `float` | Yes | In-plane force along x in N |
| `fy` | `float` | Yes | In-plane force along y in N |
| `tau` | `float` | Yes | Torque about the plane's normal in Nm |

## Estimator Messages

Payloads published by `BB.Estimator` implementations. Distinguished from `Geometry.*` by carrying optional uncertainty (covariance) alongside the geometric value. Subscribers wanting fused outputs specifically can filter on these payload types to separate them from waypoints or command goals.

### Estimator.Pose

A 6-DOF pose estimate with optional covariance.

**Module:** `BB.Message.Estimator.Pose`

**Fields:**

| Field | Type | Required | Description |
|-------|------|----------|-------------|
| `transform` | `Transform` | Yes | Pose as a 4x4 homogeneous transform, translation in metres |
| `covariance` | `Covariance6 \| nil` | No | 6x6 covariance over translation (x/y/z) and rotation (r/p/y). `nil` when unknown. |

Canonical output for any estimator publishing a fused pose (AHRS, EKF, visual SLAM front-end).

### Estimator.Odometry

A pose-and-twist odometry estimate with separate optional covariances.

**Module:** `BB.Message.Estimator.Odometry`

**Fields:**

| Field | Type | Required | Description |
|-------|------|----------|-------------|
| `pose` | `Transform` | Yes | Pose component, translation in metres |
| `twist` | `Twist` | Yes | Linear and angular velocity (as `BB.Message.Geometry.Twist`) |
| `pose_covariance` | `Covariance6 \| nil` | No | 6x6 covariance over the pose. `nil` when unknown. |
| `twist_covariance` | `Covariance6 \| nil` | No | 6x6 covariance over the twist. `nil` when unknown. |

Mirrors ROS `nav_msgs/Odometry`. Canonical output for IMU-plus-wheel-odometry EKFs and any other fusion stage publishing both a pose and a velocity simultaneously.

## System Messages

### StateMachine.Transition

Robot state machine transition.

**Module:** `BB.StateMachine.Transition`

**Published to:** `[:state_machine]`

**Fields:**

| Field | Type | Required | Description |
|-------|------|----------|-------------|
| `from` | `atom` | Yes | The state being transitioned from |
| `to` | `atom` | Yes | The state being transitioned to |

### Safety.HardwareError

Hardware error report.

**Module:** `BB.Safety.HardwareError`

**Published to:** `[:safety, :error]`

**Fields:**

| Field | Type | Required | Description |
|-------|------|----------|-------------|
| `path` | `[atom]` | Yes | Path to the component that reported the error |
| `error` | `term` | Yes | The error details (component-specific) |

### Command.Event

A command's lifecycle event.

**Module:** `BB.Command.Event`

**Published to:** `[:command, command_name, execution_id]`

**Fields:**

| Field | Type | Required | Description |
|-------|------|----------|-------------|
| `status` | `atom` | Yes | `:started`, `:succeeded`, `:failed` or `:cancelled` |
| `data` | `map` | No | Data about the event. Defaults to `%{}`. |

`data` holds the command's `goal` on `:started`, its `result` on `:succeeded`
and the `reason` on `:failed`.

### Parameter.Changed

A runtime parameter's value changed.

**Module:** `BB.Parameter.Changed`

**Published to:** `[:param | path]`, where `path` is the parameter's path

**Fields:**

| Field | Type | Required | Description |
|-------|------|----------|-------------|
| `path` | `[atom]` | Yes | The parameter path that changed |
| `old_value` | `term` | No | The previous value. `nil` if newly created. |
| `new_value` | `term` | Yes | The new value |
| `source` | `atom` | No | Where the change came from: `:local` (default), `:remote`, `:init`, `:persisted` or `:startup` |

### Parameter.Rejected

A component refused a runtime parameter's value. Unless the refused value was
itself a revert, the runtime puts the parameter back to the value the
component kept. See "Refusing a value" in `BB.Parameter`.

**Module:** `BB.Parameter.Rejected`

**Published to:** `[:param_rejected | path]`, where `path` is the parameter's path

**Fields:**

| Field | Type | Required | Description |
|-------|------|----------|-------------|
| `path` | `[atom]` | Yes | The parameter path whose value was refused |
| `value` | `term` | No | The refused value |
| `component` | `[atom] \| module` | Yes | The refusing component: its path in the robot, or its handler module for a command |
| `error` | `BB.Error.Invalid.Parameter.Rejected` | Yes | Why the value was refused |

## Creating Messages

Every payload module has a generated `new/2` and `new!/2`. The first argument
is the `frame_id`, the second the payload attributes:

```elixir
# Returns {:ok, message} or {:error, reason}
{:ok, msg} = JointState.new(:shoulder, names: [:shoulder], positions: [0.5])

# Raises on validation error
msg = JointState.new!(:shoulder, names: [:shoulder], positions: [0.5])
```

Both build the `BB.Message` envelope through `BB.Message.new/4` and
`BB.Message.new!/4`, which also take the payload module, and the options for a
reading taken before the message is built:

```elixir
BB.Message.new!(JointState, :shoulder, [names: [:shoulder], positions: [0.5]],
  monotonic_time: captured_monotonic,
  wall_time: captured_wall
)
```

## Message Wrapper

Messages are wrapped in `BB.Message`:

```elixir
%BB.Message{
  payload: %JointState{...},
  monotonic_time: -576_460_748_776_542,
  wall_time: 1_737_201_600_000_000_000,
  node: :nonode@nohost,
  frame_id: :shoulder,
  robot: MyRobot,
  arm_epoch: nil
}
```
