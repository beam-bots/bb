<!--
SPDX-FileCopyrightText: 2025 James Harton

SPDX-License-Identifier: Apache-2.0
-->

# Simulation Mode

Beam Bots supports running robots in simulation mode, allowing you to develop and test robot behaviour without physical hardware. A single robot definition works for both hardware and simulation - you just change how you start it.

## Prerequisites

Complete [Your First Robot](01-first-robot.md) and [Starting and Stopping](02-starting-and-stopping.md) first.

The examples move an actuator, so they use the three-joint arm from [Inverse Kinematics](09-inverse-kinematics.md). Its `:shoulder` joint is driven by `:shoulder_motor`, and an `OpenLoopPositionEstimator` called `:shoulder_position` reports where the joint is.

## Starting in Simulation Mode

Your robot's child spec calls the generated `robot_opts/0` (in `application.ex`), which boots it in kinematic simulation when the `SIMULATE` environment variable is set (see [Starting and Stopping](02-starting-and-stopping.md)). So to run the whole app in simulation, set it when you launch:

```sh
SIMULATE=1 iex -S mix
```

The robot is now running entirely in software. Actuators receive commands and publish motion messages, but no hardware communication occurs.

## Checking Simulation Mode

You can check whether a robot is running in simulation mode:

```elixir
iex> BB.Robot.Runtime.simulation_mode(MyRobot.Robot)
:kinematic

# Hardware mode returns nil
iex> BB.Robot.Runtime.simulation_mode(MyRobot.Robot)
nil
```

## How Simulation Works

In simulation mode:

1. **Actuators are replaced** - Real actuator modules are swapped for `BB.Sim.Actuator`
2. **Controllers are omitted** - By default, hardware controllers don't start
3. **Messages flow normally** - Commands, `BeginMotion`, and `JointState` messages work as usual
4. **Safety system is active** - You must still arm the robot before sending commands

The simulated actuator:

- Receives position commands via the normal API
- Calculates motion timing from joint velocity limits in your DSL
- Publishes `BeginMotion` messages with realistic timing
- Clamps positions to joint limits

The existing `OpenLoopPositionEstimator` sensor works unchanged, estimating position from `BeginMotion` messages.

## Example: Testing Motion

With your robot running in simulation (see [Starting in Simulation Mode](#starting-in-simulation-mode) above):

```elixir
# Arm the robot (required even in simulation)
:ok = BB.Safety.arm(MyRobot.Robot)

# Send a position command
:ok = BB.Actuator.set_position(MyRobot.Robot, :shoulder_motor, 1.57)
```

The shoulder's velocity limit is 90°/s, so the move takes about a second. The `OpenLoopPositionEstimator` reports the joint's position as it goes, and the Runtime records it:

```elixir
BB.Robot.Runtime.configurations(MyRobot.Robot).shoulder
# => 1.57
```

## Controller Behaviour in Simulation

By default, controllers are omitted in simulation mode. You can customise this per-controller using the `simulation` option in the DSL:

```elixir
controllers do
  # Won't start in simulation (default)
  controller :pca9685, {BB.Servo.PCA9685.Controller, bus: "i2c-1"},
    simulation: :omit

  # Starts a mock controller that accepts but ignores commands
  controller :dynamixel, {BB.Servo.Robotis.Controller, port: "/dev/ttyUSB0"},
    simulation: :mock

  # Starts the real controller (for external simulator integration)
  controller :gazebo_bridge, {MyApp.GazeboBridge, url: "localhost:11345"},
    simulation: :start
end
```

The three options are:

| Option | Behaviour |
|--------|-----------|
| `:omit` | Controller not started (default) |
| `:mock` | Mock controller started - accepts commands but does nothing |
| `:start` | Real controller started |

### When to Use Each Option

- **`:omit`** - Most hardware controllers (I2C, serial, GPIO). The simulated actuator doesn't need them.
- **`:mock`** - When actuators query the controller for state during initialisation.
- **`:start`** - For external simulator bridges (Gazebo, MuJoCo) that need to run in simulation.

## Bridge Behaviour in Simulation

Parameter bridges also support the `simulation` option, with the same three modes:

```elixir
parameters do
  # Won't start in simulation (default)
  bridge :mavlink, {BBMavLink.ParameterBridge, conn: "/dev/ttyACM0"},
    simulation: :omit

  # Starts a mock bridge that accepts but ignores operations
  bridge :gcs, {MyApp.GCSBridge, url: "ws://gcs.local/socket"},
    simulation: :mock

  # Starts the real bridge (for external system integration)
  bridge :phoenix, {BBPhoenix.ParameterBridge, url: "ws://localhost:4000/socket"},
    simulation: :start
end
```

| Option | Behaviour |
|--------|-----------|
| `:omit` | Bridge not started (default) |
| `:mock` | Mock bridge started - accepts operations but does nothing |
| `:start` | Real bridge started |

## Kinematic Simulation

The `:kinematic` simulation mode provides position/velocity interpolation without physics:

- Positions are clamped to joint limits (`lower`, `upper`)
- Travel time is calculated from velocity limits
- No acceleration, inertia, or gravity simulation

This is sufficient for:

- Testing control logic and state machines
- Verifying command sequences
- UI development without hardware
- Integration testing

## Future Simulation Modes

The `simulation` option is an atom so that other modes can be added later, such as an external physics engine (`:external`) or built-in physics (`:physics`). Only `:kinematic` exists today. Any other atom is accepted and reported by `BB.Robot.Runtime.simulation_mode/1`, but the robot behaves exactly as it does under `:kinematic`.

## Environment-Based Mode Selection

The generated `robot_opts/0` reads the robot's options from config and, when the `SIMULATE` environment variable is set, adds `simulation: :kinematic` to them. So `SIMULATE=1 iex -S mix` runs in simulation and a plain start runs on hardware, with the same configured parameters either way.

To pin a mode per environment, set it in the robot's options in config:

```elixir
# config/dev.exs
config :my_robot, MyRobot.Robot, simulation: :kinematic

# config/prod.exs (or target.exs for Nerves) — hardware is the default
```

A project made with `mix igniter.new` has no `config/` directory. Create `config/config.exs` that loads the file for the current environment, then add `dev.exs`, `test.exs` and `prod.exs` beside it, each starting with `import Config`:

```elixir
# config/config.exs
import Config

import_config "#{config_env()}.exs"
```

If you need richer logic, edit `robot_opts/0` in `application.ex` directly.

## Testing with Simulation

Run your robot in simulation for integration tests by selecting the mode in `config/test.exs`:

```elixir
# config/test.exs
config :my_robot, MyRobot.Robot, simulation: :kinematic
```

Your application then starts the robot in simulation for the test run, so tests drive the already-running robot.

Don't wait a fixed time for a joint to arrive. Subscribe to its position sensor and wait for the reading that shows it got there:

```elixir
defmodule MyRobotTest do
  use ExUnit.Case

  alias BB.Message
  alias BB.Message.Sensor.JointState

  setup do
    on_exit(fn -> BB.Safety.disarm(MyRobot.Robot) end)
  end

  test "the shoulder moves to its target" do
    BB.subscribe(MyRobot.Robot, [:sensor])
    :ok = BB.Safety.arm(MyRobot.Robot)

    :ok = BB.Actuator.set_position(MyRobot.Robot, :shoulder_motor, 1.0)

    assert_receive {:bb, _path,
                    %Message{payload: %JointState{names: [:shoulder], positions: [1.0]}}},
                   5_000
  end
end
```

The estimator publishes positions throughout the move, and the exact target once the joint arrives. The 5 second timeout is an upper bound, not a guess at how long the move takes, and the test passes as soon as the final reading arrives.

## Subscribing to Simulated Motion

You can subscribe to motion messages from simulated actuators:

```elixir
# Subscribe to actuator messages
BB.subscribe(MyRobot.Robot, [:actuator, :base_link, :waist, :turret, :shoulder, :shoulder_motor])

# Send a command
:ok = BB.Actuator.set_position(MyRobot.Robot, :shoulder_motor, 1.0)

# Receive the BeginMotion message
receive do
  {:bb, _path, %BB.Message{payload: %BB.Message.Actuator.BeginMotion{} = motion}} ->
    arrives_in = motion.expected_arrival - System.monotonic_time(:millisecond)
    IO.puts("Moving from #{motion.initial_position} to #{motion.target_position}")
    IO.puts("Arriving in #{arrives_in}ms")
end
```

An actuator's path is the chain of links and joints above it, followed by its name. The same topic also carries the position command itself, which the `receive` above skips. `expected_arrival` is a monotonic timestamp in milliseconds, so subtract the current monotonic time to get how long the move will take.

## Limitations

Kinematic simulation doesn't model:

- Physics (gravity, inertia, friction, collisions)
- Sensor noise or latency
- Hardware-specific behaviour
- External disturbances

For high-fidelity simulation, consider integrating with an external physics engine like Gazebo or MuJoCo using `simulation: :start` controllers.

## What's Next?

You now know how to:

- Run robots in simulation mode
- Configure controller behaviour in simulation
- Use simulation for development and testing

For more advanced topics, see:

- [Custom States and Command Categories](11-custom-states.md) - Define operational modes and concurrent commands
- [Safety](../topics/understanding-safety.md) - Understanding the safety system
- [Parameters](07-parameters.md) - Runtime-adjustable configuration
