<!--
SPDX-FileCopyrightText: 2025 James Harton

SPDX-License-Identifier: Apache-2.0
-->

# How to Implement Safety Callbacks

Implement `disarm/1` callbacks for actuators and controllers that control physical hardware.

## Prerequisites

- Understanding of the BB safety system (see [Understanding Safety](../topics/understanding-safety.md))
- An actuator or controller that controls physical hardware

## The Core Requirement

The `disarm/1` callback must make hardware safe **without access to GenServer state**. The safety controller calls it from a task of its own, never from your process, and by then your process may have crashed or be stuck.

## Step 1: Register with the Safety Controller

In your `init/1`, register with the safety controller and provide all options needed for stateless disarm:

```elixir
defmodule MyActuator do
  use BB.Actuator,
    options_schema: [
      enable_pin: [type: :pos_integer, required: true, doc: "GPIO pin enabling the driver"]
    ]

  @impl BB.Actuator
  def init(opts) do
    bb = Keyword.fetch!(opts, :bb)

    BB.Safety.register(__MODULE__,
      robot: bb.robot,
      path: bb.path,
      # Everything disarm/1 needs, and nothing else - this list is all it gets
      opts: [enable_pin: Keyword.fetch!(opts, :enable_pin)]
    )

    {:ok, %{bb: bb, enable_pin: Keyword.fetch!(opts, :enable_pin)}}
  end
end
```

`:robot` and `:path` identify the registration. Only the keyword list under
`:opts` is stored for `disarm/1`.

Register under your component's own `bb.path`. Arming checks every running
actuator, sensor and controller that implements `disarm/1` for a registration
at its path, and refuses with `BB.Error.Safety.DisarmNotRegistered` if one is
missing - nothing else would ever call that `disarm/1`. Registering from
`handle_continue/2` is fine: arming waits for it to finish. Registering any
later than that - once some asynchronous connection comes up, say - means the
robot can't be armed until it has.

## Step 2: Implement the disarm/1 Callback

The callback receives exactly the keyword list you registered under `:opts` -
here `[enable_pin: 17]`, say. It does not receive `:robot` or `:path`; if
`disarm/1` needs either, put it in `:opts` yourself.

```elixir
@impl BB.Actuator
def disarm(opts) do
  enable_pin = Keyword.fetch!(opts, :enable_pin)

  # Open a fresh handle - don't rely on one held by the actuator process
  with {:ok, enable} <- Circuits.GPIO.open(enable_pin, :output) do
    Circuits.GPIO.write(enable, 0)
    Circuits.GPIO.close(enable)
  end
end
```

`Circuits.GPIO.open/2` returns `{:error, reason}` when it can't open the pin,
and the `with` passes that straight back, so a failed disarm is reported rather
than mistaken for success.

## Common Patterns

### Drivers with an enable pin

The example above is the general shape for a driver the actuator owns outright:
reopen the hardware from the registered opts and drive it to its safe state.
The same applies to any output the actuator can reach on its own - an enable
line, a brake, a relay cutting motor power.

### PCA9685 PWM servos (`bb_servo_pca9685`)

`bb_servo_pca9685` takes a different approach, and it is worth knowing why. The
PCA9685's I²C bus handle, and its output-enable (OE) GPIO if one is wired, live
inside the controller's device process. So neither component reopens the
hardware: both disarm by calling the live controller.

Each actuator registers its robot, controller name and channel, and zeroes that
channel's pulse width:

```elixir
BB.Safety.register(__MODULE__,
  robot: state.bb.robot,
  path: state.bb.path,
  opts: [robot: state.bb.robot, controller: state.controller, channel: state.channel]
)

@impl BB.Actuator
def disarm(opts) do
  robot = Keyword.fetch!(opts, :robot)
  controller = Keyword.fetch!(opts, :controller)
  channel = Keyword.fetch!(opts, :channel)

  case BB.Process.call(robot, controller, {:pulse_width, channel, 0}) do
    :ok -> :ok
    {:ok, _} -> :ok
    {:error, reason} -> {:error, reason}
  end
end
```

The robot module goes in `:opts` because `disarm/1` isn't given it any other way.

The controller registers too, and its `disarm/1` pulls the OE pin high, cutting
every output at once (it returns `:ok` when no OE pin is configured, leaving the
channels to the actuators).

The trade-off is that this only works while the controller process is alive. If
it has crashed or is stuck, the call exits, `disarm/1` fails, and the robot goes
to `:error` - which is the honest answer, because the outputs may still be
driving. Wiring the OE pin gives you a kill that covers every channel at once,
and a clean controller shutdown pulls it high on the way out.

### Serial-based servos

This pattern applies when the **actuator owns the serial port** (a single servo
on its own port). The packet encoding is your driver's own -
`MyServo.Protocol.torque_off_packet/1` stands in for it here:

```elixir
@impl BB.Actuator
def disarm(opts) do
  servo_id = Keyword.fetch!(opts, :servo_id)
  port = Keyword.fetch!(opts, :port)
  baud = Keyword.fetch!(opts, :baud)

  # Open a fresh serial connection
  {:ok, uart} = Circuits.UART.start_link()

  try do
    with :ok <- Circuits.UART.open(uart, port, speed: baud) do
      Circuits.UART.write(uart, MyServo.Protocol.torque_off_packet(servo_id))
    end
  after
    GenServer.stop(uart)
  end
end
```

When many servos **share one serial bus** (the usual case — `bb_servo_feetech`,
`bb_servo_robotis`), the controller owns the port, not the actuators. There the
*controller* registers and implements `disarm/1` (disabling torque on every
servo in one bulk write), and each actuator's `disarm/1` is `def disarm(_opts),
do: :ok`. The actuator still registers that no-op, with no `:opts`, or the
robot can't be armed:

```elixir
BB.Safety.register(__MODULE__, robot: bb.robot, path: bb.path)
```

See [Which Component Registers and
Disarms?](../topics/understanding-safety.md#which-component-registers-and-disarms)
for the rule, and [How to Integrate a Servo
Driver](integrate-servo-driver.md) for the controller-side example.

## Step 3: Handle Registration Options

Pass everything `disarm/1` needs to reach the hardware - and only that, since
the list is all it gets:

```elixir
# A driver that reopens its own hardware
BB.Safety.register(__MODULE__,
  robot: bb.robot,
  path: bb.path,
  opts: [enable_pin: opts[:enable_pin]]
)

# A driver that disarms through a controller process
BB.Safety.register(__MODULE__,
  robot: bb.robot,
  path: bb.path,
  opts: [robot: bb.robot, controller: opts[:controller], channel: opts[:channel]]
)
```

## Testing Safety Callbacks

Call `disarm/1` directly, with no robot running. Your process isn't there, so
this is the situation the callback has to cope with:

```elixir
# test/test_helper.exs
Mimic.copy(Circuits.GPIO)
```

```elixir
defmodule MyActuator.SafetyTest do
  use ExUnit.Case
  use Mimic

  setup :verify_on_exit!

  test "disarm reopens the enable pin and drives it low" do
    expect(Circuits.GPIO, :open, fn 17, :output -> {:ok, :enable} end)
    expect(Circuits.GPIO, :write, fn :enable, 0 -> :ok end)
    expect(Circuits.GPIO, :close, fn :enable -> :ok end)

    assert :ok = MyActuator.disarm(enable_pin: 17)
  end

  test "disarm reports a pin it can't open" do
    expect(Circuits.GPIO, :open, fn 17, :output -> {:error, :not_found} end)

    assert {:error, :not_found} = MyActuator.disarm(enable_pin: 17)
  end
end
```

## Error Handling

If disarm fails, the robot enters `:error` state:

```elixir
@impl BB.Actuator
def disarm(opts) do
  case attempt_disarm(opts) do
    :ok ->
      :ok

    {:error, reason} ->
      # Log the failure - operator will need to manually intervene
      Logger.error("Failed to disarm #{inspect(opts)}: #{inspect(reason)}")
      {:error, reason}
  end
end
```

Recovery from `:error` state requires manual intervention:

```elixir
# After fixing the hardware issue
BB.Safety.force_disarm(MyRobot.Robot)
```

## Common Mistakes

### Relying on process state

```elixir
# BAD - state is not available in disarm/1
def disarm(_opts) do
  Circuits.GPIO.write(@enable_handle, 0)  # Module attributes won't help
end

# GOOD - use only opts
def disarm(opts) do
  with {:ok, enable} <- Circuits.GPIO.open(Keyword.fetch!(opts, :enable_pin), :output) do
    Circuits.GPIO.write(enable, 0)
    Circuits.GPIO.close(enable)
  end
end
```

### Caching hardware references

```elixir
# BAD - cached reference may be stale
def init(opts) do
  {:ok, enable} = Circuits.GPIO.open(opts[:enable_pin], :output)
  BB.Safety.register(__MODULE__, ..., opts: [enable: enable])  # Reference may not outlive this process
end

# GOOD - open a fresh handle in disarm
def disarm(opts) do
  with {:ok, enable} <- Circuits.GPIO.open(Keyword.fetch!(opts, :enable_pin), :output) do
    # ...
  end
end
```

### Not handling connection failures

The safety controller catches a callback that raises and treats it as a failed
disarm, so the robot still goes to `:error` - but the reason it records is the
exception, not what went wrong with the hardware.

```elixir
# BAD - a failed open raises a MatchError
def disarm(opts) do
  {:ok, device} = SomeHardware.open(Keyword.fetch!(opts, :bus))
  # ...
end

# GOOD - return the failure
def disarm(opts) do
  case SomeHardware.open(Keyword.fetch!(opts, :bus)) do
    {:ok, device} ->
      SomeHardware.disable(device)
      :ok

    {:error, reason} ->
      {:error, {:connection_failed, reason}}
  end
end
```

## Verification Checklist

Before deploying your actuator:

- [ ] The component registers under its own `bb.path` - even with a no-op `disarm/1` - or the robot can't be armed
- [ ] `disarm/1` works without GenServer state
- [ ] `disarm/1` reads its options from the keyword list registered under `:opts`
- [ ] `disarm/1` opens fresh hardware connections, or returns an error when the process it depends on is gone
- [ ] `disarm/1` handles connection failures gracefully
- [ ] Tests call `disarm/1` directly, with no robot running
- [ ] All hardware-specific options are passed at registration
- [ ] Timeout is considered (5 second limit per callback)

## Next Steps

- Understand the full safety system in [Understanding Safety](../topics/understanding-safety.md)
- Learn about [Hardware Error Reporting and Escalation](../topics/understanding-safety.md#hardware-error-reporting-and-escalation)
