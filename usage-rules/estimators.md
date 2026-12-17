<!--
SPDX-FileCopyrightText: 2026 James Harton

SPDX-License-Identifier: Apache-2.0
-->

# Estimators

An estimator consumes one or more input streams and publishes derived state:
an AHRS filter fusing an IMU's gyro and accelerometer into orientation, an EKF
fusing an IMU with wheel odometry, a detector finding markers in camera
frames. `use BB.Estimator`, implement `init/1` and `handle_input/2`, and
declare it in the DSL. The framework subscribes it to its inputs, routes its
outputs, supervises it and tracks its health. Never write a GenServer or
subscribe to its inputs yourself.

## Two DSL forms

Nested in a sensor, it consumes that sensor and publishes in the sensor's
frame, under the sensor's path:

```elixir
sensor :imu, MyImu do
  estimator :orientation, {BB.Estimator.Ahrs.Madgwick, beta: 0.1}
end
# publishes on [:sensor, ..., :imu, :orientation]
```

Nested in a link, it declares its inputs and publishes in the link's frame,
under `[:estimator | link_path ++ [name]]`. With more than one input, mark
exactly one `driver?: true`; its arrival triggers dispatch with the latest of
the others:

```elixir
link :base_link do
  estimator :pose, MyFusion do
    input :imu, [:sensor, :base_link, :imu, :orientation], driver?: true
    input :odom, [:sensor, :base_link, :wheels]
    sync_tolerance ~u(20 millisecond)
  end
end
```

`input` blocks inside a sensor-nested estimator are a compile error. So are an
`input` path that names no sensor or estimator, a dependency cycle, a
multi-input estimator without exactly one driver, and an `on_degraded`/`on_lost`/`on_recovered` that names
an undeclared command.

## The callback contract

```elixir
defmodule MyFilter do
  use BB.Estimator, options_schema: [gain: [type: :float, default: 0.1]]

  @impl BB.Estimator
  def init(opts), do: {:ok, %{gain: opts[:gain]}}

  @impl BB.Estimator
  def handle_input(%BB.Message{} = input, state) do
    {:ok, out} = MyPayload.new(input.frame_id, value: compute(input, state))
    {:reply, [out: out], state}
  end
end
```

- Return outputs as `{:reply, [{output_name, message}], state}`; `:out` is
  the single-output name. Never call `BB.PubSub.publish/3` from an estimator.
  `{:noreply, state}` or `{:reply, [], state}` emits nothing.
- A single-input estimator receives a `%BB.Message{}`; a multi-input one
  receives `%{input_name => %BB.Message{}}`.
- `:bb` and `:estimator_context` are injected into `init/1`'s options. Don't
  declare them in `options_schema`.
- To stamp an output with when its input was captured rather than when it
  was computed, pass the input's times to `BB.Message.new/4`.

## Where inputs come from

Inputs arrive through a `BB.Estimator.Source`. The default,
`BB.Estimator.Source.PubSub`, delivers every message published at the input's
path. A sensor whose readings don't go on PubSub names its own source with
`estimator_source/0`, and estimators nested inside it use that instead. Every
`bb_camera` camera does this, so an estimator nested in a camera receives
frame messages, one per completed `handle_input/2`, always the newest.

The server asks a source for its next input only after each dispatch
completes. An estimator slower than a demand-driven source skips inputs
rather than queueing them; one slower than PubSub accumulates a mailbox.

## Health

Each estimator is `:healthy`, `:degraded` or `:lost`, and fires the command
named by `on_degraded`, `on_lost` or `on_recovered` on each transition. The
DSL options:

- `max_input_age` — drop inputs older than this, measured from the
  envelope's `monotonic_time` (`:stale_input`).
- `latency_budget` — degrade when `handle_input/2` itself takes longer than
  this (`:latency_overrun`). It does not measure input age.
- `lost_after` — go `:lost` when no driver input arrives for this long
  (`:lost`).
- `recover_after` — consecutive good dispatches needed to return to
  `:healthy`. The input that ends `:lost` counts as the first.
- `sync_tolerance` — for multi-input estimators, drop a dispatch whose inputs
  are further apart than this (`:sync_miss`).

Inputs stamped with another node are refused (`:cross_node`), because
monotonic clocks are node-local. A source can report that what feeds it
failed (`:source_failed`, recovering when inputs resume) or has gone for
good (`:source_ended`). Use the reason in the command's metadata to decide
what to do; the framework takes no action of its own beyond the transition.

## Supervision

A sensor with nested estimators is supervised together with them: the sensor
first, then its estimators. A sensor crash restarts its estimators once the
new sensor is running, so they lose their state. An estimator crash restarts
only that estimator. The group's restart budget is the `sensor_max_restarts`
and `sensor_max_seconds` settings. Link-nested estimators are children of
their link.

See [Understanding Estimators](https://hexdocs.pm/bb/understanding-estimators.html),
the [State Estimation tutorial](https://hexdocs.pm/bb/13-state-estimation.html)
and [Configure Estimator Health](https://hexdocs.pm/bb/configure-estimator-health.html).
For testing an estimator, see `bb:testing`.
