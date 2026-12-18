<!--
SPDX-FileCopyrightText: 2025 James Harton

SPDX-License-Identifier: Apache-2.0
-->

# Understanding the PubSub System

This document explains Beam Bots' hierarchical publish-subscribe system - how it addresses messages, routes them efficiently, and enables loose coupling between components.

## The Core Idea

BB's PubSub uses hierarchical paths for addressing. Messages are published to paths, and subscribers can match exact paths or entire subtrees:

```elixir
# Publish to a specific path
BB.publish(MyRobot.Robot, [:sensor, :base_link, :shoulder, :shoulder_encoder], joint_state)

# Subscribe to exact path
BB.subscribe(MyRobot.Robot, [:sensor, :base_link, :shoulder, :shoulder_encoder])

# Subscribe to all sensors (subtree)
BB.subscribe(MyRobot.Robot, [:sensor])
```

## Why Hierarchical Addressing?

### Mirrors Robot Structure

Robot components naturally form hierarchies:
- Sensors grouped by type or location
- Actuators organised by kinematic chain
- Controllers managing multiple devices

Hierarchical paths capture this structure:

```
[:sensor, :base_link, :shoulder, :shoulder_encoder]                 # Shoulder position sensor
[:sensor, :base_link, :shoulder, :upper_arm, :elbow, :elbow_encoder] # Elbow position sensor
[:actuator, :base_link, :shoulder, :shoulder_servo]                  # Shoulder servo
[:actuator, :base_link, :shoulder, :upper_arm, :elbow, :elbow_servo] # Elbow servo
[:controller, :pca9685]                                              # PWM controller
[:state_machine]                                                     # State transitions
[:safety]                                                            # Safety events
[:safety, :error]                                                    # Hardware errors
```

A sensor or actuator's path follows the links and joints it sits under, so the
encoder on the elbow joint is published beneath the shoulder joint's subtree.

### Flexible Subscription

Different consumers need different granularity:

- **Runtime**: Subscribes to `[:sensor]` - needs all sensor data
- **Logger**: Subscribes to `[:safety]` - only safety events
- **Dashboard**: Subscribes to `[]` (root) - everything
- **Actuator**: Subscribes to `[:actuator, :base_link, :shoulder, :shoulder_servo]` - just its commands

### Topic Discovery

New components can publish without coordinating with subscribers. The hierarchy provides natural namespacing:

```elixir
# New sensor added - just publish to its path
BB.publish(MyRobot.Robot, [:sensor, :base_link, :lidar], lidar_data)

# Existing [:sensor] subscribers automatically receive it
```

## Message Format

All messages are wrapped in `BB.Message`:

```elixir
%BB.Message{
  payload: %BB.Message.Sensor.JointState{...},
  monotonic_time: -576_460_748_776_542,
  wall_time: 1_737_201_600_000_000_000,
  node: :nonode@nohost,
  frame_id: :shoulder
}
```

Subscribers receive:

```elixir
{:bb, path, %BB.Message{} = message}
```

The tuple format lets you pattern match on the path, the payload, or both:

```elixir
def handle_info({:bb, [:sensor | _path], %{payload: %JointState{} = joint_state}}, state) do
  # Handle joint state from any sensor; joint_state.names says which joints it covers
end

def handle_info({:bb, [:safety, :error], %{payload: error}}, state) do
  # Handle safety errors specifically
end
```

## Publishing

### Basic Publishing

Messages are created using the payload module's `new!/2` function, which returns a `BB.Message` struct:

```elixir
# Create a message (returns %BB.Message{payload: %JointState{...}, ...})
message = JointState.new!(:shoulder, names: [:shoulder], positions: [0.5])

# Publish the message
BB.publish(MyRobot.Robot, [:sensor, :base_link, :shoulder, :shoulder_encoder], message)
```

The first argument to `new!/2` is the `frame_id` (typically the joint or link name), and the second is a keyword list of payload attributes.

### Publish Patterns

Common publishing patterns:

```elixir
# Sensor publishing its readings
BB.publish(robot_module, bb.path, sensor_message)

# Actuator publishing motion start
BB.publish(robot_module, bb.path, begin_motion_message)

# Command publishing events
BB.publish(robot_module, [:command, command_name], progress_message)

# Controller publishing status
BB.publish(robot_module, [:controller, controller_name], status_message)
```

## Subscribing

### Exact Path

```elixir
BB.subscribe(MyRobot.Robot, [:sensor, :base_link, :shoulder, :shoulder_encoder])
# Receives: [:sensor, :base_link, :shoulder, :shoulder_encoder] only
```

### Subtree (Prefix)

```elixir
BB.subscribe(MyRobot.Robot, [:sensor])
# Receives: every sensor message, wherever the sensor sits

BB.subscribe(MyRobot.Robot, [:sensor, :base_link, :shoulder])
# Receives: the shoulder joint's sensors and every sensor further down the arm,
# such as [:sensor, :base_link, :shoulder, :upper_arm, :elbow, :elbow_encoder]
```

### Root (Everything)

```elixir
BB.subscribe(MyRobot.Robot, [])
# Receives: all messages for this robot
```

### Filtering by Message Type

By default, subscriptions receive all message types published to matching paths. Use the `:message_types` option to filter by payload type:

```elixir
# Only receive JointState messages from sensors
BB.subscribe(MyRobot.Robot, [:sensor], message_types: [BB.Message.Sensor.JointState])

# Only receive IMU data from a specific sensor
BB.subscribe(MyRobot.Robot, [:sensor, :base_link, :imu], message_types: [BB.Message.Sensor.Imu])

# Multiple types
BB.subscribe(MyRobot.Robot, [:sensor], message_types: [
  BB.Message.Sensor.JointState,
  BB.Message.Sensor.Imu
])
```

An empty list (the default) means no filtering - receive all message types at matching paths.

### Unsubscribing

```elixir
BB.unsubscribe(MyRobot.Robot, [:sensor, :base_link, :shoulder, :shoulder_encoder])
```

## Routing Mechanics

Under the hood, BB uses Elixir's `Registry` with `keys: :duplicate`:

1. Each robot has its own Registry (started with duplicate keys mode)
2. Subscriptions register the calling process with a path
3. On publish, `Registry.dispatch/3` sends to all processes registered at matching paths
4. BB publishes to the exact path and all ancestor paths (prefix matching)

This is efficient:
- O(1) dispatch per path (Registry handles fan-out)
- No central broker process
- Messages delivered directly to subscribers

## Common Paths

BB uses consistent paths for standard message types:

| Path Pattern | Purpose |
|--------------|---------|
| `[:sensor \| path]` | Sensor readings, under the sensor's DSL path |
| `[:actuator \| path]` | Actuator commands and motion events, under the actuator's DSL path |
| `[:controller, name]` | Controller events |
| `[:state_machine]` | State transitions |
| `[:safety]` | Safety events |
| `[:safety, :error]` | Hardware errors |
| `[:param]` | Parameter updates |
| `[:param, name]` | Specific parameter |

## Message Types

BB provides typed message payloads. Key types are below; the
[message types reference](../reference/message-types.md) lists them all.

### Sensor Messages

```elixir
%BB.Message.Sensor.JointState{
  names: [:shoulder],
  positions: [0.5],
  velocities: [0.1],
  efforts: [0.0]
}
```

### Actuator Messages

```elixir
%BB.Message.Actuator.Command.Position{
  position: 0.5,
  velocity: nil,
  duration: nil,
  command_id: nil
}

%BB.Message.Actuator.BeginMotion{
  initial_position: 0.0,
  target_position: 0.5,
  expected_arrival: 1_234_567,
  command_id: nil,
  command_type: :position,
  acceleration: nil,
  peak_velocity: nil
}
```

### Safety Messages

```elixir
%BB.Safety.HardwareError{
  path: [:actuator, :shoulder],
  error: {:overheating, 85.0}
}
```

### State Machine Messages

```elixir
%BB.StateMachine.Transition{
  from: :disarmed,
  to: :idle
}
```

## Design Patterns

### Sensor → Runtime → State

The standard flow for position feedback:

```
Sensor ──publish──→ [:sensor | path] ──subscribe──→ Runtime
                                                        │
                                                        ▼
                                              Update joint state
```

### Actuator → Sensor (via OpenLoop)

For servos without feedback:

```
Command ──publish──→ [:actuator | path] ──subscribe──→ Actuator
                                                           │
                                                    send to hardware
                                                           │
                          publish BeginMotion ─────────────┘
                                  │
                                  ▼
                        OpenLoopPositionEstimator
                                  │
                          publish JointState ──→ [:sensor | path]
```

### Dashboard Aggregation

Dashboards subscribe broadly:

```elixir
def mount(_params, _session, socket) do
  BB.subscribe(robot_module, [:sensor])
  BB.subscribe(robot_module, [:state_machine])
  BB.subscribe(robot_module, [:safety])
  ...
end
```

### Command Feedback

A joint's state can come from a sensor on the joint, from the
`BB.Sensor.OpenLoopPositionEstimator` added for its actuator, or from a servo
bus controller publishing under its own name, and each uses a different path.
Commands therefore subscribe to every sensor's joint state, the way
`BB.Robot.Runtime` does, and pick their joint out of the message:

```elixir
def handle_command(goal, context, state) do
  BB.subscribe(context.robot_module, [:sensor], message_types: [JointState])
  ...
end

def handle_info({:bb, _path, %{payload: %JointState{} = joint_state}}, state) do
  if state.joint in joint_state.names do
    # Check if target reached
  end
  ...
end
```

## Performance Considerations

### High-Frequency Messages

Sensors might publish at 100Hz+. Subscribers should:
- Process quickly or buffer
- Consider throttling if display-only
- Use async handling if processing is slow

### Many Subscribers

With many processes subscribing to the same path:
- Each gets a copy of the message
- Consider a single aggregator if processing is identical
- Registry dispatch is efficient but not free

### Large Messages

The PubSub system copies messages to each subscriber. For large payloads:
- Consider reference-passing (ETS, :persistent_term)
- Publish only changed data
- Compress if over network

For streams too large or fast for fan-out, delivery needs demand and a bounded
buffer. Sharing a large binary avoids copying its bytes, but every queued
message still keeps that binary alive. The camera hub in
[`bb_camera`](https://hexdocs.pm/bb_camera) keeps only the newest frame and
hands it to each consumer when requested; it never publishes frames on PubSub.
Estimators consume such streams through `BB.Estimator.Source`, selected by the
sensor's `c:BB.Sensor.estimator_source/0`. See
[Where inputs come from](understanding-estimators.md#where-inputs-come-from).

## Debugging

### See All Messages

```elixir
BB.subscribe(MyRobot.Robot, [])
# In iex, you'll see all {:bb, path, message} tuples
```

### Message Counts

```elixir
# In a GenServer
def init(_) do
  BB.subscribe(MyRobot.Robot, [])
  {:ok, %{counts: %{}}}
end

def handle_info({:bb, path, _msg}, %{counts: counts} = state) do
  key = Enum.take(path, 2) |> Enum.join(".")
  {:noreply, %{state | counts: Map.update(counts, key, 1, &(&1 + 1))}}
end
```

### Path Discovery

```elixir
# List all paths that have been published (requires custom tracking)
# Or use the Event Stream widget in bb_liveview/bb_kino
```

## Related Documentation

- [Sensors and PubSub](../tutorials/03-sensors-and-pubsub.md) - Tutorial
- [Reference: Message Types](../reference/message-types.md) - All message types
