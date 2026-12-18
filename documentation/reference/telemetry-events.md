<!--
SPDX-FileCopyrightText: 2025 James Harton

SPDX-License-Identifier: Apache-2.0
-->

# Telemetry Events Reference

BB emits `:telemetry` events for performance monitoring.

## Event Types

### Span Events

Span events use `:telemetry.span/3` which automatically emits:
- `[:prefix, :start]` - When operation begins
- `[:prefix, :stop]` - When operation completes successfully
- `[:prefix, :exception]` - When operation raises

An operation that returns an error rather than raising emits `:stop`, not
`:exception`. Each motion span below says what its `:stop` metadata carries on
failure.

Every event of a span carries the span's **Metadata**. The `:stop` event adds
the keys listed under **Stop Metadata**, and `:exception` adds `kind`, `reason`
and `stacktrace`.

### Single Events

Single events are emitted with `:telemetry.execute/3` rather than as a span,
such as the actuator, estimator and loop events.

## Motion Events

### `[:bb, :motion, :solve]`

IK solver execution.

**Start Measurements:**

| Key | Type | Description |
|-----|------|-------------|
| `system_time` | `integer` | System time at start |

**Stop Measurements:**

| Key | Type | Description |
|-----|------|-------------|
| `duration` | `native_time` | Execution duration |
| `monotonic_time` | `integer` | Monotonic time at completion |

**Metadata:**

| Key | Type | Description |
|-----|------|-------------|
| `robot` | `atom` | Robot module |
| `target_link` | `atom` | End-effector link |
| `solver` | `module` | IK solver module used |

**Stop Metadata (additional, on success):**

| Key | Type | Description |
|-----|------|-------------|
| `iterations` | `integer` | Solver iterations |
| `residual` | `float` | Final position error |
| `reached` | `boolean` | Whether target was reached |

**Stop Metadata (additional, on failure):**

| Key | Type | Description |
|-----|------|-------------|
| `error` | `module` | The returned error's struct module |

### `[:bb, :motion, :move_to]`

Full move operation (solve + send positions).

**Stop Measurements:**

| Key | Type | Description |
|-----|------|-------------|
| `duration` | `native_time` | Total operation duration |

**Metadata:**

| Key | Type | Description |
|-----|------|-------------|
| `robot` | `atom` | Robot module |
| `target_link` | `atom` | End-effector link |
| `solver` | `module` | IK solver module used |

**Stop Metadata (additional, on success):**

| Key | Type | Description |
|-----|------|-------------|
| `iterations` | `integer` | Solver iterations |
| `residual` | `float` | Final position error |
| `reached` | `boolean` | Whether target was reached |

**Stop Metadata (additional, on failure):**

| Key | Type | Description |
|-----|------|-------------|
| `error` | `module` | The returned error's struct module, whether solving or sending the positions failed |

### `[:bb, :motion, :send_positions]`

Sending positions to actuators.

**Stop Measurements:**

| Key | Type | Description |
|-----|------|-------------|
| `duration` | `native_time` | Send duration |

**Metadata:**

| Key | Type | Description |
|-----|------|-------------|
| `robot` | `atom` | Robot module |
| `joint_count` | `integer` | Number of joints updated |
| `delivery` | `atom` | `:pubsub` or `:direct` |

## Actuator Events

### `[:bb, :actuator, :rejected]`

Counter emitted by an actuator's server when the framework refuses a command before it reaches the driver: the payload is not one the actuator accepts, the robot is disarmed, or the command carries an arm epoch other than the current one. The refusal is also logged as a warning. This event, and that log line, are the only signals of a refusal for a command sent with `delivery: :broadcast`, and for one sent with `delivery: :direct` unless `reply_on_reject?: true` was given.

It is not emitted when the driver itself refuses a command by returning `{:reply, {:error, reason}, state}` from `handle_command/2`, nor when a driver accepts a command and fails to carry it out later. Those reach only whatever the driver reports.

**Measurements:**

| Key | Type | Description |
|-----|------|-------------|
| `count` | `integer` | Always `1` |

**Metadata:**

| Key | Type | Description |
|-----|------|-------------|
| `robot` | `atom` | Robot module |
| `actuator` | `atom` | The actuator's name (final atom in its path) |
| `transport` | `:call \| :cast \| :pubsub` | How the command reached the actuator, which is not named after the `:delivery` option that sent it (see below) |
| `payload_module` | `module` | The refused command payload's struct module |
| `reason` | `atom` | `:unsupported_command`, `:disarmed` or `:stale_epoch`. A robot that is disarmed reports `:disarmed`, never `:stale_epoch` |

`transport` maps to the `BB.Actuator` `:delivery` options like this:

| `transport` | `:delivery` |
|-------------|-------------|
| `:call` | `:pubsub` (the actuator is called, and the command published to everyone else) |
| `:cast` | `:direct` |
| `:pubsub` | `:broadcast`, or a command published to the actuator's topic by any other means |

A command that arrives over PubSub is only treated as one if the actuator accepts its payload, so `:unsupported_command` never appears with `transport: :pubsub`.

## Estimator Events

### `[:bb, :estimator, :input]`

Counter emitted each time a `BB.Estimator` server receives an input message from a source, before the node and age checks.

**Measurements:**

| Key | Type | Description |
|-----|------|-------------|
| `count` | `integer` | Always `1` |

**Metadata:**

| Key | Type | Description |
|-----|------|-------------|
| `robot` | `atom` | Robot module |
| `estimator` | `atom` | The estimator's name (final atom in its path) |
| `source_path` | `[atom]` | The input source path; delivery need not use PubSub |

### `[:bb, :estimator, :output]`

Counter emitted each time a `BB.Estimator` server publishes an output message (one per `{output_name, message}` returned from a callback).

**Measurements:**

| Key | Type | Description |
|-----|------|-------------|
| `count` | `integer` | Always `1` |

**Metadata:**

| Key | Type | Description |
|-----|------|-------------|
| `robot` | `atom` | Robot module |
| `estimator` | `atom` | The estimator's name |
| `output` | `atom` | Output name (`:out` for single-output estimators) |
| `payload_module` | `module` | The payload struct module |

### `[:bb, :estimator, :latency]`

Emitted for each output from `handle_input/2`. Records both callback execution time (`duration`, compared against `latency_budget`) and elapsed time from the driver message's capture timestamp to output emission (`input_to_output`). Outputs from other callbacks do not emit this event.

**Measurements:**

| Key | Type | Description |
|-----|------|-------------|
| `duration` | `integer` | Nanoseconds spent inside `handle_input/2` |
| `input_to_output` | `integer` | Nanoseconds from the driver message's `monotonic_time` to emission |

**Metadata:**

| Key | Type | Description |
|-----|------|-------------|
| `robot` | `atom` | Robot module |
| `estimator` | `atom` | The estimator's name |
| `output` | `atom` | The emitted output name |

### `[:bb, :estimator, :dropped]`

Counter emitted when an input is rejected at intake, or a dispatch is dropped instead of fired.

**Measurements:**

| Key | Type | Description |
|-----|------|-------------|
| `count` | `integer` | Always `1` |

**Metadata:**

| Key | Type | Description |
|-----|------|-------------|
| `robot` | `atom` | Robot module |
| `estimator` | `atom` | The estimator's name |
| `source_input` | `atom` | The rejected input alias (`:parent` for a sensor-nested estimator) |
| `reason` | `atom` | `:sync_miss` (an input missing, or timestamps separated by more than `sync_tolerance`), `:stale_input` (an envelope exceeds `max_input_age` at intake or fan-in), `:cross_node` (the envelope was stamped with another node), or `:rate_limited` (a driver input from a source that can't be paced arrived before the estimator's next `max_rate` slot; health is unaffected) |

### `[:bb, :estimator, :transition]`

Counter emitted on every health state transition. Fires whether or not an `on_*` command is configured — observability is independent of policy.

**Measurements:**

| Key | Type | Description |
|-----|------|-------------|
| `count` | `integer` | Always `1` |

**Metadata:**

| Key | Type | Description |
|-----|------|-------------|
| `robot` | `atom` | Robot module |
| `estimator` | `atom` | The estimator's name |
| `from` | `:healthy \| :degraded \| :lost` | Previous health state |
| `to` | `:healthy \| :degraded \| :lost` | New health state |
| `reason` | `atom` | `:latency_overrun`, `:stale_input`, `:sync_miss`, `:cross_node`, `:lost`, `:source_failed`, `:source_ended`, or `:recovered` |

## Loop Events

### `[:bb, :loop, :tick]`

Emitted by a `BB.Loop` on each tick or observation that has a valid time delta. Nothing is emitted when there is no interval to measure: on a loop's first tick, on the first tick after `BB.Loop.reset/1`, or for an observation whose timestamp doesn't advance.

**Measurements:**

| Key | Type | Description |
|-----|------|-------------|
| `dt` | `float` | Seconds since the previous tick |
| `skipped` | `integer` | Whole periods dropped because the loop fell behind (always `0` for an external clock) |
| `deadline_error` | `integer` | Nanoseconds the tick was late against its scheduled deadline (always `0` for an external clock) |

**Metadata:**

| Key | Type | Description |
|-----|------|-------------|
| `robot` | `atom` | Robot module |
| `path` | `[atom]` | Path of the component running the loop |
| `clock` | `{:rate, float} \| :external` | The loop's clock, with rates in hertz |
| `label` | `atom \| nil` | The `:label` given to `BB.Loop.new/2`, which tells apart loops that share a path; `nil` if unset |

## Parameter Events

### `[:bb, :parameter, :rejected]`

Counter emitted by a component's server when the component refuses a parameter value - its `handle_options/2` or `init/1` returned `{:error, reason}`, or the value failed its `options_schema/0`. A running component keeps the value it had. One refusing the values it is started with goes back to its parameters' declared defaults, or stops if it refuses those too. See "Refusing a value" in `BB.Parameter`.

**Measurements:**

| Key | Type | Description |
|-----|------|-------------|
| `count` | `integer` | Always `1` |

**Metadata:**

| Key | Type | Description |
|-----|------|-------------|
| `robot` | `atom` | Robot module |
| `path` | `[atom]` | The parameter whose value was refused |
| `component` | `[atom] \| module` | The refusing component's path, or its handler module for a command |
| `reason` | `term` | The reason the component gave |

## Diagnostic Events

> #### Deprecated {: .warning}
>
> `BB.Diagnostic` is deprecated and will be removed, along with this event.
> Report a component's health in a status message on its PubSub path instead.

### `[:bb, :diagnostic]`

Component health diagnostic.

**Measurements:** Empty (`%{}`)

**Metadata:** `BB.Diagnostic` struct

See `BB.Diagnostic` module for diagnostic event details.

## Subscribing to Events

### Single Event

```elixir
:telemetry.attach(
  "my-handler",
  [:bb, :motion, :solve, :stop],
  &MyApp.handle_solve_complete/4,
  nil
)
```

### Multiple Events

```elixir
:telemetry.attach_many(
  "my-perf-handler",
  [
    [:bb, :motion, :solve, :stop],
    [:bb, :motion, :move_to, :stop],
    [:bb, :actuator, :rejected]
  ],
  &MyApp.handle_perf_event/4,
  nil
)
```

## Handler Example

```elixir
defmodule MyApp.TelemetryHandler do
  require Logger

  def handle_event([:bb, :motion, :solve, :stop], measurements, %{error: error} = metadata, _config) do
    duration_ms = System.convert_time_unit(measurements.duration, :native, :millisecond)
    Logger.warning("IK solve for #{metadata.robot} failed after #{duration_ms}ms: #{inspect(error)}")
  end

  def handle_event([:bb, :motion, :solve, :stop], measurements, metadata, _config) do
    duration_ms = System.convert_time_unit(measurements.duration, :native, :millisecond)

    Logger.info(
      "IK solve for #{metadata.robot} completed in #{duration_ms}ms " <>
      "(#{metadata.iterations} iterations, residual: #{metadata.residual})"
    )
  end

  def handle_event([:bb, :motion, :solve, :exception], _measurements, metadata, _config) do
    Logger.error("IK solver #{inspect(metadata.solver)} raised #{inspect(metadata.reason)}")
  end
end
```

A solver that returns `{:error, _}` emits `:stop` with an `error` key, which
the first clause matches. The `:exception` clause runs only when the solver
raises, throws or exits; `:telemetry.span/3` adds `kind`, `reason` and
`stacktrace` to its metadata.

## Converting Duration

Durations are in native time units. Convert for display:

```elixir
# To milliseconds
duration_ms = System.convert_time_unit(duration, :native, :millisecond)

# To microseconds (for high-precision)
duration_us = System.convert_time_unit(duration, :native, :microsecond)
```

## Emitting Custom Events

Use `BB.Telemetry` helpers:

```elixir
# Span (start/stop automatically)
BB.Telemetry.span([:bb, :custom, :operation], %{robot: MyRobot.Robot}, fn ->
  result = do_work()
  {result, %{items_processed: 10}}
end)

# Single event
BB.Telemetry.emit([:bb, :custom, :event], %{count: 1}, %{robot: MyRobot.Robot})
```

## Metrics Collection

Example with `telemetry_metrics` and `telemetry_poller`:

```elixir
# In your application supervision tree
children = [
  {Telemetry.Metrics.ConsoleReporter, metrics: metrics()}
]

defp metrics do
  [
    Telemetry.Metrics.distribution(
      "bb.motion.solve.duration",
      event_name: [:bb, :motion, :solve, :stop],
      measurement: :duration,
      unit: {:native, :millisecond},
      tags: [:robot, :solver]
    ),
    Telemetry.Metrics.counter(
      "bb.actuator.rejected.count",
      event_name: [:bb, :actuator, :rejected],
      tags: [:robot, :actuator, :reason]
    )
  ]
end
```

## Event Naming Convention

BB follows the telemetry naming convention:

```
[:bb, :subsystem, :operation]
[:bb, :subsystem, :operation, :start]
[:bb, :subsystem, :operation, :stop]
[:bb, :subsystem, :operation, :exception]
```

Subsystems:
- `actuator` - Actuator command handling (`BB.Actuator`)
- `estimator` - State estimators (`BB.Estimator`)
- `loop` - Periodic loops (`BB.Loop`)
- `motion` - Motion planning and execution (`BB.Motion`)
- `parameter` - Runtime parameters (`BB.Parameter`)
- `diagnostic` - Health diagnostics (deprecated)
