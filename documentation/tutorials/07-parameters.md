<!--
SPDX-FileCopyrightText: 2025 James Harton

SPDX-License-Identifier: Apache-2.0
-->

# Parameters

In this tutorial, you'll learn how to define runtime-adjustable parameters for your robot and modify them while the robot is running.

## Prerequisites

Complete [Commands](05-commands.md). You should understand how BB manages robot state and processes.

## What Are Parameters?

Parameters are configuration values that can be changed at runtime without recompiling your code. They're useful for:

- **Tuning controllers** - Adjust PID gains while testing
- **Configuring behaviour** - Change speed limits or safety thresholds
- **Adapting to conditions** - Modify settings based on environment

> **For Roboticists:** Parameters work similarly to ROS2 parameters or ArduPilot's parameter system. You define schemas, get/set values at runtime, and receive change notifications.

> **For Elixirists:** Parameters are validated key-value pairs stored in ETS with PubSub change notifications. Think of them as a typed, observable configuration system.

## Defining Parameters in the DSL

Add a `parameters` section to your robot definition:

```elixir
defmodule MyRobot.Robot do
  use BB

  parameters do
    param :max_speed, type: :float, default: 1.0,
      min: 0.0, max: 10.0, doc: "Maximum velocity in m/s"

    param :safety_enabled, type: :boolean, default: true,
      doc: "Enable collision avoidance"
  end

  topology do
    link :base_link
  end
end
```

Each `param` declaration takes:
- A name (atom)
- `type` - The value type (`:float`, `:integer`, `:boolean`, `:string`, `:atom`, or `{:unit, unit_type}` for physical quantities)
- `default` - Initial value (required)
- `min`/`max` - Optional bounds for numeric types
- `doc` - Description for documentation

### Bounds

`min` and `max` are enforced on every write - at startup, from `set/3`, and
through a bridge - so a parameter that stands for a hardware register can't be
handed a value the hardware doesn't have room for. Either bound can be given on
its own, and bounds on a `{:unit, unit_type}` parameter are units rather than
bare numbers:

```elixir
parameters do
  param :tap_duration, type: :integer, default: 4, max: 127,
    doc: "Tap detection window, a 7-bit register field"

  param :reach, type: {:unit, :meter}, default: ~u(0.5 meter),
    min: ~u(0 meter), max: ~u(1.2 meter)
end
```

Bounds on a non-numeric type, a `min` above its `max`, or a `default` outside
its own bounds are compile errors rather than surprises at runtime.

A bound need only be *compatible* with the parameter's unit, not identical to
it, and is checked against the value as written - so a `max` of `~u(1.2 meter)`
still rejects `~u(200 centimeter)`.

## Organising Parameters with Groups

Use `group` to organise related parameters:

```elixir
parameters do
  group :motion do
    param :max_linear_speed, type: :float, default: 1.0,
      min: 0.0, max: 5.0

    param :max_angular_speed, type: :float, default: 0.5,
      min: 0.0, max: 2.0
  end

  group :safety do
    param :collision_distance, type: :float, default: 0.3,
      min: 0.1, max: 2.0

    param :emergency_stop_enabled, type: :boolean, default: true
  end
end
```

Groups create hierarchical paths: `[:motion, :max_linear_speed]`, `[:safety, :collision_distance]`.

Groups can be nested:

```elixir
parameters do
  group :controller do
    group :pid do
      param :kp, type: :float, default: 1.0
      param :ki, type: :float, default: 0.1
      param :kd, type: :float, default: 0.01
    end
  end
end
```

This creates paths like `[:controller, :pid, :kp]`.

## Passing Parameters at Startup

You override default values with a `params` option passed where the robot starts. The generated `robot_opts/0` reads runtime options from your application config, so set startup params under `config :my_robot, MyRobot.Robot`. The value is a nested keyword list matching your group structure:

```elixir
# config/config.exs

# Override a single parameter
config :my_robot, MyRobot.Robot,
  params: [motion: [max_linear_speed: 2.0]]

# Override multiple parameters
config :my_robot, MyRobot.Robot,
  params: [
    motion: [max_linear_speed: 2.0, max_angular_speed: 1.0],
    safety: [enabled: false]
  ]

# Nested groups use nested keyword lists
config :my_robot, MyRobot.Robot,
  params: [controller: [pid: [kp: 2.5, ki: 0.2]]]
```

Startup parameters are validated against the schema. Invalid values or unknown parameter names cause the robot to fail to start — and because it's a supervised child, your application won't boot:

```elixir
# Type mismatch
config :my_robot, MyRobot.Robot,
  params: [motion: [max_linear_speed: "fast"]]  # Expected float

# Unknown parameter
config :my_robot, MyRobot.Robot,
  params: [motion: [unknown_param: 1.0]]
```

The precedence for parameter values is:

1. **DSL defaults** - Applied first from your `param` declarations
2. **Persisted values** - If using a parameter store, these override defaults
3. **Startup params** - The `params` option overrides everything else

This lets you define sensible defaults in the DSL, persist tuned values across restarts, and still override specific values for testing or special configurations.

## Reading Parameters

Read parameter values:

```elixir
iex> BB.Parameter.get(MyRobot.Robot, [:motion, :max_linear_speed])
{:ok, 1.0}

iex> BB.Parameter.get(MyRobot.Robot, [:safety, :collision_distance])
{:ok, 0.3}
```

Use `get!/2` if you want to raise on missing parameters:

```elixir
iex> BB.Parameter.get!(MyRobot.Robot, [:motion, :max_linear_speed])
1.0
```

## Listing Parameters

Enumerate all parameters or filter by prefix:

```elixir
iex> BB.Parameter.list(MyRobot.Robot)
[
  {[:motion, :max_linear_speed], %{value: 1.0, type: :float, min: 0.0, max: 5.0, ...}},
  {[:motion, :max_angular_speed], %{value: 0.5, type: :float, min: 0.0, max: 2.0, ...}},
  {[:safety, :collision_distance], %{value: 0.3, type: :float, ...}},
  ...
]

iex> BB.Parameter.list(MyRobot.Robot, prefix: [:motion])
[
  {[:motion, :max_linear_speed], %{value: 1.0, type: :float, ...}},
  {[:motion, :max_angular_speed], %{value: 0.5, type: :float, ...}}
]
```

## Writing Parameters

Change parameter values at runtime:

```elixir
iex> BB.Parameter.set(MyRobot.Robot, [:motion, :max_linear_speed], 2.0)
:ok

iex> BB.Parameter.get(MyRobot.Robot, [:motion, :max_linear_speed])
{:ok, 2.0}
```

Values are validated against the schema. Invalid values are rejected:

```elixir
iex> BB.Parameter.set(MyRobot.Robot, [:motion, :max_linear_speed], -1.0)
{:error, %Spark.Options.ValidationError{
  message: "invalid value for :max_linear_speed option: expected value to be at least 0.0, got: -1.0"
}}

iex> BB.Parameter.set(MyRobot.Robot, [:motion, :max_linear_speed], "fast")
{:error, %Spark.Options.ValidationError{
  message: "invalid value for :max_linear_speed option: expected float, got: \"fast\""
}}
```

The stored value is left alone when validation fails, so a rejected `set/3`
can't leave a component reading a value its hardware won't accept.

## Atomic Batch Updates

Update multiple parameters atomically with `set_many/2`:

```elixir
iex> BB.Parameter.set_many(MyRobot.Robot, [
...>   {[:controller, :pid, :kp], 2.0},
...>   {[:controller, :pid, :ki], 0.2},
...>   {[:controller, :pid, :kd], 0.05}
...> ])
:ok
```

If any parameter fails validation, none are changed:

```elixir
iex> BB.Parameter.set_many(MyRobot.Robot, [
...>   {[:controller, :pid, :kp], 2.0},
...>   {[:controller, :pid, :ki], -0.5}  # Invalid: negative
...> ])
{:error, [{[:controller, :pid, :ki], "must be at least 0.0"}]}
```

## Subscribing to Parameter Changes

Parameter changes are published via PubSub. Subscribe to receive notifications:

```elixir
iex> BB.PubSub.subscribe(MyRobot.Robot, [:param])
{:ok, #PID<0.234.0>}

iex> BB.Parameter.set(MyRobot.Robot, [:motion, :max_linear_speed], 3.0)
:ok

iex> flush()
{:bb, [:param, :motion, :max_linear_speed], %BB.Message{
  payload: %BB.Parameter.Changed{
    path: [:motion, :max_linear_speed],
    old_value: 2.0,
    new_value: 3.0,
    source: :local
  }
}}
```

Subscribe to specific parameter paths:

```elixir
# All motion parameters
BB.PubSub.subscribe(MyRobot.Robot, [:param, :motion])

# Just the max speed
BB.PubSub.subscribe(MyRobot.Robot, [:param, :motion, :max_linear_speed])
```

## When a Component Refuses a Change

A component that takes an option from a parameter with `param([...])` gets the
new value through its `handle_options/2` callback. The declared schema knows
the parameter's type and bounds, but only the driver knows whether *this*
hardware can use the value, so `handle_options/2` can refuse it by returning
`{:error, reason}`:

```elixir
sensor :camera, {MyCamera, width: param([:camera, :width])}

# in MyCamera:
def handle_options(new_opts, state) do
  if supported_width?(new_opts[:width]),
    do: {:ok, reconfigure(state, new_opts)},
    else: {:error, :unsupported_width}
end
```

The camera keeps capturing at the width it had. `set/3` has already returned
`:ok` - changes are applied after they are stored - so the refusal is
published instead, and the runtime puts the parameter back to the value the
camera kept:

```elixir
iex> BB.PubSub.subscribe(MyRobot.Robot, [:param_rejected])
{:ok, #PID<0.234.0>}

iex> BB.Parameter.set(MyRobot.Robot, [:camera, :width], 3840)
:ok

iex> flush()
{:bb, [:param_rejected, :camera, :width], %BB.Message{
  payload: %BB.Parameter.Rejected{
    path: [:camera, :width],
    value: 3840,
    component: [:base_link, :camera],
    error: %BB.Error.Invalid.Parameter.Rejected{reason: :unsupported_width}
  }
}}

iex> BB.Parameter.get(MyRobot.Robot, [:camera, :width])
{:ok, 1280}
```

The value going back is published on `[:param, :camera, :width]` like any
other change, with `source: :rejected`, and persisted if the robot has a
parameter store. A value that fails the component's own `options_schema/0` is
refused the same way.

A component started on a value it can't use - a stored one, say, written for
different hardware - refuses it from `init/1` with `{:error, reason}`. Its
parameters go back to their declared defaults and it starts on those. If it
refuses the defaults too, it stops, as any component failing to start does.
That happens whenever the component starts, including when its supervisor
restarts it while the robot is armed. A parameter going back to its default
goes back for every component that takes it, not just the one that refused.
The defaults may be less conservative than the stored values - a higher speed
limit, say - so give a parameter that limits the hardware a conservative
default. A parameter the robot's topology reads - a joint's limits, say, or a
transmission - is never put back, whichever component refused it, because
every other component depends on it.

Refusing keeps the old value in force, so a driver should never refuse a
change that makes the hardware safer, such as a lower speed or effort limit.
It should return `{:stop, reason}` instead.

## Parameters in Components

Controllers, sensors, and actuators can define inline parameters:

```elixir
topology do
  link :base_link do
    joint :shoulder do
      type :revolute

      controller :position, {MyPIDController, []} do
        param :kp, type: :float, default: 1.0, min: 0.0
        param :ki, type: :float, default: 0.1, min: 0.0
        param :kd, type: :float, default: 0.01, min: 0.0
      end
    end
  end
end
```

These parameters are accessible via their full path:

```elixir
BB.Parameter.get(MyRobot.Robot, [:base_link, :shoulder, :position, :kp])
```

## Implementing a Parameterised Controller

Here's a complete PID controller that uses parameters:

```elixir
defmodule MyPIDController do
  use GenServer
  @behaviour BB.Parameter

  # Define the parameter schema
  @impl BB.Parameter
  def param_schema do
    Spark.Options.new!(
      kp: [type: :float, required: true, doc: "Proportional gain"],
      ki: [type: :float, default: 0.0, doc: "Integral gain"],
      kd: [type: :float, default: 0.0, doc: "Derivative gain"]
    )
  end

  def start_link(opts) do
    GenServer.start_link(__MODULE__, opts)
  end

  @impl GenServer
  def init(opts) do
    %{robot: robot, path: path} = Keyword.fetch!(opts, :bb)

    # Register our parameters with the runtime
    BB.Parameter.register(robot, path, __MODULE__)

    # Subscribe to parameter changes for our path
    BB.PubSub.subscribe(robot, [:param | path])

    {:ok, %{robot: robot, path: path, integral: 0.0, last_error: 0.0}}
  end

  @impl GenServer
  def handle_info({:bb, [:param | _], _message}, state) do
    # Parameters changed - gains will be read fresh on next compute
    {:noreply, state}
  end

  def compute(pid, setpoint, measurement) do
    GenServer.call(pid, {:compute, setpoint, measurement})
  end

  @impl GenServer
  def handle_call({:compute, setpoint, measurement}, _from, state) do
    # Read current gains
    {:ok, kp} = BB.Parameter.get(state.robot, state.path ++ [:kp])
    {:ok, ki} = BB.Parameter.get(state.robot, state.path ++ [:ki])
    {:ok, kd} = BB.Parameter.get(state.robot, state.path ++ [:kd])

    error = setpoint - measurement
    integral = state.integral + error
    derivative = error - state.last_error

    output = kp * error + ki * integral + kd * derivative

    {:reply, output, %{state | integral: integral, last_error: error}}
  end
end
```

Key points:

1. Implement `BB.Parameter` behaviour with `param_schema/0`
2. Call `BB.Parameter.register/3` in `init/1` to register the schema
3. Subscribe to `[:param | path]` for change notifications
4. Read parameters when needed (they're fast ETS lookups)

## Unit-Typed Parameters

Parameters can use physical units:

```elixir
parameters do
  group :motion do
    param :max_speed, type: {:unit, :meter_per_second}, default: ~u(1.0 meter_per_second),
      min: ~u(0 m/s), max: ~u(10 m/s)

    param :acceleration, type: {:unit, :meter_per_second_squared},
      default: ~u(0.5 meter_per_second_squared)
  end
end
```

A unit parameter accepts any value compatible with its declared unit, and
converts it into that unit before storing it. Whatever a writer uses, every
reader sees the unit the parameter declares:

```elixir
iex> BB.Parameter.set(MyRobot.Robot, [:motion, :max_speed], ~u(2.0 meter_per_second))
:ok

iex> BB.Parameter.get(MyRobot.Robot, [:motion, :max_speed])
{:ok, ~u(2.0 meter_per_second)}

# A compatible unit is converted rather than stored as written
iex> BB.Parameter.set(MyRobot.Robot, [:motion, :max_speed], ~u(300 centimeter_per_second))
:ok

iex> BB.Parameter.get(MyRobot.Robot, [:motion, :max_speed])
{:ok, ~u(3.0 meter_per_second)}
```

Bounds are checked against the value as written, so a bound declared in one
unit still rejects an out-of-range value given in another. Conversion happens
on every write - `set/3`, `set_many/2`, a `params:` override at startup, a
declared `default`, and a value replayed from a `BB.Parameter.Store`.

## Complete Example

Here's a robot with a tuneable motion system:

```elixir
defmodule TuneableRobot do
  use BB

  parameters do
    group :motion do
      param :max_linear_speed, type: :float, default: 1.0,
        min: 0.0, max: 5.0, doc: "Maximum forward velocity"

      param :max_angular_speed, type: :float, default: 0.5,
        min: 0.0, max: 2.0, doc: "Maximum rotation rate"

      param :acceleration_limit, type: :float, default: 0.5,
        min: 0.1, max: 2.0, doc: "Acceleration ramp rate"
    end

    group :safety do
      param :obstacle_distance, type: :float, default: 0.5,
        min: 0.1, max: 2.0, doc: "Minimum obstacle clearance"

      param :enabled, type: :boolean, default: true,
        doc: "Enable safety systems"
    end
  end

  topology do
    link :base do
      sensor :lidar, MyLidarSensor

      joint :left_wheel do
        type :continuous

        limit effort: ~u(5 newton_meter), velocity: ~u(60 degree_per_second)

        actuator :left_motor, MyMotor

        link :left_wheel_link do
        end
      end

      joint :right_wheel do
        type :continuous

        limit effort: ~u(5 newton_meter), velocity: ~u(60 degree_per_second)

        actuator :right_motor, MyMotor

        link :right_wheel_link do
        end
      end
    end
  end
end
```

Tune it from IEx:

```elixir
iex> {:ok, _} = BB.Supervisor.start_link(TuneableRobot)

# Check current settings
iex> BB.Parameter.list(TuneableRobot, prefix: [:motion])
[
  {[:motion, :max_linear_speed], %{value: 1.0, ...}},
  {[:motion, :max_angular_speed], %{value: 0.5, ...}},
  {[:motion, :acceleration_limit], %{value: 0.5, ...}}
]

# Increase speed limit
iex> BB.Parameter.set(TuneableRobot, [:motion, :max_linear_speed], 2.0)
:ok

# Disable safety for testing (carefully!)
iex> BB.Parameter.set(TuneableRobot, [:safety, :enabled], false)
:ok
```

## What's Next?

You can now configure robots at runtime with validated parameters. In the next tutorial, we'll:

- Connect to remote systems via parameter bridges
- Access parameters from ground control stations
- Implement bidirectional parameter sync

Continue to [Parameter Bridges](08-parameter-bridges.md).
