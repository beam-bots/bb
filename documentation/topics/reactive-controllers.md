<!--
SPDX-FileCopyrightText: 2026 James Harton

SPDX-License-Identifier: Apache-2.0
-->

# Reactive Controllers

## Overview

Reactive controllers monitor PubSub messages and trigger actions when conditions are met. They provide a declarative way to implement common reactive patterns like threshold monitoring and event-driven responses without writing custom controller code.

## Controller Types

BB provides two reactive controller types:

| Controller | Purpose |
|------------|---------|
| `BB.Controller.PatternMatch` | Triggers when a message matches a predicate function |
| `BB.Controller.Threshold` | Triggers when a numeric field exceeds min/max bounds |

`Threshold` is a convenience wrapper around `PatternMatch` - internally it generates a match function from the field and bounds configuration.

## Actions

When a condition is met, the controller executes an action. Two action types are available:

### Command Action

Invokes a robot command:

```elixir
action: command(:disarm)
action: command(:move_to, target: :home)
```

The command must be defined in the robot's `commands` section. `command(:disarm)`
calls `MyRobot.Robot.disarm/1`, which only exists if the robot declares a
`:disarm` command.

### Callback Action

Calls a function with the triggering message and context:

```elixir
defmodule MyRobot.Alerts do
  require Logger

  def threshold_exceeded(msg, ctx) do
    Logger.warning("[#{ctx.controller_name}] Threshold exceeded: #{inspect(msg.payload)}")
    :ok
  end
end
```

```elixir
action: handle_event(&MyRobot.Alerts.threshold_exceeded/2)
```

The callback receives:
- `msg` - The `BB.Message` that triggered the action
- `ctx` - A `BB.Controller.Action.Context` struct with `robot_module`, `robot`,
  `robot_state` and `controller_name`

### Functions in the DSL

`handle_event/1` needs a remote capture, such as
`&MyRobot.Alerts.threshold_exceeded/2`. An anonymous function,
`handle_event(fn msg, ctx -> ... end)`, fails to compile with "cannot escape
#Function": `handle_event/1` runs while the robot module compiles, and the
struct it builds is stored in the module, which can't hold an anonymous
function. Put the callback in a module of your own and capture it.

A PatternMatch `:match` predicate can be an inline `fn`. It is an option value,
which the DSL turns into a function on the robot module.

## Configuration

### PatternMatch Options

| Option | Type | Required | Description |
|--------|------|----------|-------------|
| `:topic` | `[atom]` | Yes | PubSub topic path to subscribe to |
| `:message_types` | `[module]` | No | Payload modules to receive (default: `[]`, every message under the topic) |
| `:match` | `fn msg -> boolean` | Yes | Predicate that returns true when action should trigger |
| `:action` | action | Yes | Action to execute (see Actions above) |
| `:cooldown_ms` | integer | No | Minimum ms between triggers (default: 1000) |

### Threshold Options

| Option | Type | Required | Description |
|--------|------|----------|-------------|
| `:topic` | `[atom]` | Yes | PubSub topic path to subscribe to |
| `:message_types` | `[module]` | No | Payload modules to receive (default: `[]`, every message under the topic) |
| `:field` | atom or `[atom]` | Yes | Field path to extract from message payload; not `nil` or empty |
| `:min` | float | One required | Minimum acceptable value |
| `:max` | float | One required | Maximum acceptable value |
| `:allow_nil?` | boolean | No | Ignore a `nil` reading (default: `false`) |
| `:action` | action | Yes | Action to execute when threshold exceeded |
| `:cooldown_ms` | integer | No | Minimum ms between triggers (default: 1000) |

At least one of `:min` or `:max` must be provided for Threshold, and when both
are, `:min` must be no greater than `:max`. A Threshold given an inverted band
doesn't start, since every reading would be out of range.

### Runtime Limits

A Threshold's `:min`, `:max`, `:allow_nil?`, `:field` and `:cooldown_ms`, and a
PatternMatch's `:cooldown_ms`, can reference a parameter with `param/1`, so an
operator can adjust them while the robot runs:

```elixir
parameters do
  group :limits do
    param :max_current, type: :float, default: 1.21, min: 0.5, max: 2.0
  end
end

controllers do
  controller :over_current, {BB.Controller.Threshold,
    topic: [:sensor, :dynamixel],
    message_types: [BB.Servo.Robotis.Message.ServoStatus],
    field: :current,
    max: param([:limits, :max_current]),
    action: command(:disarm)
  }
end
```

The next reading after a change is checked against the new value. A `:min` or
`:max` parameter must be a `:float`. `:topic`, `:message_types`, `:match` and
`:action` are fixed when the controller starts - no parameter type holds a list,
a function or an action. A shortened `:cooldown_ms` counts from the last
trigger, not from the change.

A change that leaves a Threshold's `:min` above its `:max` is refused with a
`Spark.Options.ValidationError`, as any parameter change that fails an
option's validation is: the controller keeps checking against the band it had,
and the parameter is put back and a `BB.Parameter.Rejected` published (see
"Refusing a value" in `BB.Parameter`). A Threshold started with an inverted
band stops instead, and its restarts read the same stored value and fail too,
so the failure escalates through supervision, the safety system disarms the
robot, and it latches `:error`. Fix the parameter, then call
`BB.Safety.force_disarm/1`. Giving the `min` parameter a range that lies
entirely at or below the `max` parameter's rules this out. Otherwise, each
change is checked on its own, so widen the band before narrowing it: to move it
up, raise `max` before `min`; to move it down, lower `min` before `max`.

### Choosing Messages

A controller receives every message published at its `:topic` or beneath it.
A topic often carries more than one payload type: a servo driver publishes each
joint's `JointState` and its status message at the same path. Set
`:message_types` to receive only the payloads you mean to check. A PatternMatch
predicate that reads a field another payload lacks raises, and crashes the
controller.

### Missing Readings

A Threshold treats a field that holds `nil` as a reading it couldn't get, such
as a status message whose read failed, and triggers the action. A threshold
that can't see its reading can't tell whether the limit has been crossed. Set
`allow_nil?: true` to ignore `nil` instead.

While readings keep arriving `nil`, the action fires again on the first one
after each `:cooldown_ms`. A strict threshold on an optional field the hardware
never reports, such as `BatteryState`'s `percentage` without a fuel gauge,
triggers for as long as the battery publishes.

A message without the field at all is a different kind of message, and is
ignored. For a nested `:field`, a `nil` anywhere along the path counts as a
`nil` reading, and a map that lacks the next key is ignored. Anything else
along the path that isn't a map is a non-numeric reading.

### Non-numeric Readings

A field that holds anything other than a number or `nil` - `:error`, a
string, a list, a map - can't be checked against a limit. It means either the
publisher reports a failed read as something other than `nil`, or `:field`
points at the wrong part of the message: `field: :positions` on a `JointState`
finds a list of positions, not one reading. The same goes for a nested
`:field` whose path runs through something other than a map or `nil`: with
`field: [:battery, :voltage]`, a payload holding `battery: :error` has no
voltage to check.

A Threshold doesn't compare such a value. Under Elixir's term ordering every
atom, string, list and map sorts above every number, so the comparison would
trip every `:max` and never trip a `:min`. Instead the controller treats the
reading as a trip and fires its action, subject to `:cooldown_ms`, then raises
`BB.Error.Invalid.Reading`, naming itself, the field and the value, and
crashes. A `command(:disarm)` action has already started disarming the robot
by then, in a task that doesn't depend on the controller, so the robot is not
left armed while the controller restarts.

Its supervisor restarts it, which has consequences you should plan for:

- A one-off non-numeric reading fires the action once and costs a restart.
- The restarted controller has forgotten its last trigger, so its cooldown
  starts again.
- Readings that keep arriving non-numeric fire the action and crash the
  controller again and again. Once the restarts exceed the controller
  supervisor's budget the failure escalates through supervision, the safety
  system disarms the robot, and it latches `:error` until
  `BB.Safety.force_disarm/1`.

If your publisher can't help reporting failures as something other than `nil`,
use a PatternMatch with a predicate that decides what those values mean.

## Examples

### Current Limiting

Disarm the robot if servo current exceeds safe limits:

```elixir
controllers do
  controller :over_current, {BB.Controller.Threshold,
    topic: [:sensor, :dynamixel],
    message_types: [BB.Servo.Robotis.Message.ServoStatus],
    field: :current,
    max: 1.21,
    action: command(:disarm)
  }
end
```

### Collision Detection

React to proximity sensor readings:

```elixir
controllers do
  controller :collision, {BB.Controller.PatternMatch,
    topic: [:sensor, :proximity],
    message_types: [MyRobot.Message.Proximity],
    match: fn msg -> msg.payload.distance < 0.05 end,
    action: command(:disarm)
  }
end
```

### Temperature Monitoring with Callback

Log warnings when temperature is outside safe range. Message values are SI,
so the temperature is in kelvin, and so are the thresholds: 10 °C to 45 °C.

```elixir
defmodule MyRobot.Alerts do
  require Logger

  def temperature_out_of_range(msg, ctx) do
    Logger.warning("[#{ctx.controller_name}] Temperature out of range: #{msg.payload.value} K")
    :ok
  end
end
```

```elixir
controllers do
  controller :temp_monitor, {BB.Controller.Threshold,
    topic: [:sensor, :temperature],
    field: :value,
    min: 283.15,
    max: 318.15,
    cooldown_ms: 5000,
    action: handle_event(&MyRobot.Alerts.temperature_out_of_range/2)
  }
end
```

### Nested Field Access

Access nested fields in message payloads:

```elixir
controllers do
  controller :voltage_monitor, {BB.Controller.Threshold,
    topic: [:sensor, :power],
    field: [:battery, :voltage],  # Accesses msg.payload.battery.voltage
    min: 11.0,
    action: command(:disarm)
  }
end
```

## Cooldown Behaviour

The `:cooldown_ms` option prevents rapid repeated triggering. After an action executes, the controller ignores matching messages until the cooldown period elapses. This is useful for:

- Preventing command spam from noisy sensors
- Allowing time for the triggered action to take effect
- Reducing log noise from callback actions

The first matching message always triggers immediately (no initial delay).

## Integration with Commands

Reactive controllers work alongside the command system. When a controller triggers `command(:disarm)`, it's equivalent to calling `MyRobot.Robot.disarm()` - the command goes through the normal command execution flow with state machine validation.

This means:
- Commands are logged via telemetry
- State machine rules apply (can't disarm if already disarmed)
- Command results are returned (but typically ignored by the controller)

## When to Use Reactive Controllers

**Good use cases:**
- Safety limits (current, temperature, force thresholds)
- Event-driven responses (collision detection, limit switches)
- Monitoring and alerting (logging unusual conditions)

**Consider alternatives when:**
- You need complex logic spanning multiple messages (use a custom controller)
- You need to modify robot state directly (use a custom controller with `handle_info`)
- You need request/response patterns (use commands instead)
