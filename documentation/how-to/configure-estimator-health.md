<!--
SPDX-FileCopyrightText: 2026 James Harton

SPDX-License-Identifier: Apache-2.0
-->

# How to Configure Estimator Health

Wire an estimator's `latency_budget` / `lost_after` / `recover_after` timing constraints up to robot commands so the rest of the system reacts when estimation degrades. This guide is task-oriented — for the design rationale behind health-as-commands, see [Understanding Estimators](../topics/understanding-estimators.md).

## Prerequisites

- An estimator declared in your DSL (see [State Estimation](../tutorials/13-state-estimation.md)).
- Familiarity with the [Commands and State Machine](../tutorials/05-commands.md) tutorial.

## The state model

`BB.Estimator.Server` runs a small state machine for each estimator:

```
:healthy  ⇄  :degraded
   │            │
   └─→ :lost ←──┘
```

| Trigger | From → To | Notes |
|---|---|---|
| `handle_input/2` exceeds `latency_budget` | `:healthy → :degraded` | Reason `:latency_overrun` |
| An input envelope older than `max_input_age` | `:healthy → :degraded` | Reason `:stale_input`; the envelope is discarded |
| `sync_miss` on a multi-input dispatch | `:healthy → :degraded` | Reason `:sync_miss` |
| An input envelope stamped with another node | `:healthy → :degraded` | Reason `:cross_node`; the envelope is discarded |
| No input for `lost_after` | any → `:lost` | Reason `:lost`; reset by the driver input only |
| Source reports `{:failed, reason}` | any → `:lost` | Reason `:source_failed`; requests another input |
| Source reports `{:ended, reason}` | any → `:lost` | Reason `:source_ended`; stops requesting from the ended source |
| First in-budget dispatch after `:lost` | `:lost → :degraded` | Reason `:recovered`; that dispatch counts as the first towards `recover_after` |
| `recover_after` consecutive in-budget dispatches | `:degraded → :healthy` | Reason `:recovered`; hysteresis prevents flapping |

Transitions emit `[:bb, :estimator, :transition]` telemetry whether or not a command is configured.

## Step 1: Declare commands for the transitions you care about

Health policy is a robot-specific decision, so it lives in your `commands do … end` section. Each transition has its own command slot — wire only the ones you need.

```elixir
defmodule MyRobot.Robot do
  use BB

  commands do
    command :pose_degraded do
      handler MyRobot.Commands.SwitchToSlowMode
      allowed_states [:idle, :executing]
    end

    command :pose_lost do
      handler MyRobot.Commands.EmergencyStop
      allowed_states [:idle, :executing, :degraded]
    end

    command :pose_recovered do
      handler MyRobot.Commands.ResumeNormalOperation
      allowed_states [:degraded]
    end
  end

  # ... topology below ...
end
```

The command names are arbitrary — point them at handlers that encode your policy. `allowed_states` works exactly as it does for any other command; if a transition fires while the robot is in a state that disallows the command, the dispatch is rejected by the runtime but the estimator's internal state still moves.

## Step 2: Attach the timing constraints and commands to the estimator

Health options live on the `estimator` DSL entity. The same shape works for both sensor-nested and link-nested estimators:

```elixir
topology do
  link :base_link do
    sensor :imu, BB.Sensor.SomeImu, ... do
      estimator :orientation, {BB.Estimator.Ahrs.Madgwick, beta: 0.1} do
        latency_budget ~u(20 millisecond)
        lost_after ~u(500 millisecond)
        recover_after 10

        on_degraded :pose_degraded
        on_lost :pose_lost
        on_recovered :pose_recovered
      end
    end
  end
end
```

The verifier checks at compile time that each `on_*` name matches a declared command. A typo produces:

```
estimator :orientation at [:sensor, :base_link, :imu, :orientation]:
  on_degraded references unknown command :pose_degardd.
  Declare it under `commands do ... end` first.
```

## Step 3 (optional): Tune `recover_after` to suppress flapping

`recover_after` (default `1`) is the number of consecutive in-budget completions required before `:degraded → :healthy`. For an estimator that runs at 100 Hz:

```elixir
recover_after 10   # ~100 ms of clean operation before declaring recovery
```

Set it higher for jitter-prone inputs, lower for low-rate estimators that can't afford the recovery delay. A useful rule of thumb: pick a value that corresponds to a few times the natural timescale of whatever transient caused the degradation in the first place.

## Step 4: Use the metadata in your command handler

The configured command receives a structured args map:

```elixir
defmodule MyRobot.Commands.SwitchToSlowMode do
  use BB.Command

  @impl BB.Command
  def handle_command(%{estimator: name, reason: reason, source_path: path}, _ctx, state) do
    Logger.warning(
      "Estimator #{inspect(name)} degraded (reason=#{inspect(reason)}, source=#{inspect(path)})"
    )

    # ... slow down motion, switch control mode, etc. ...

    {:stop, :normal, %{state | result: {:ok, :slowed}}}
  end
end
```

The args shape is the same for all three transition commands:

| Key | Type | Description |
|---|---|---|
| `estimator` | `atom` | The estimator's name (final atom in its path) |
| `reason` | `atom` | `:latency_overrun`, `:stale_input`, `:sync_miss`, `:cross_node`, `:lost`, `:source_failed`, `:source_ended`, or `:recovered` |
| `source_path` | `[atom] \| nil` | The source path that triggered the transition (when relevant); delivery need not use PubSub |
| `previous_state` | `:healthy \| :degraded \| :lost` | State before the transition |
| `new_state` | `:healthy \| :degraded \| :lost` | State after the transition |

## Step 5 (optional): Observe transitions via telemetry

Even with no commands configured, every transition emits `[:bb, :estimator, :transition]`. Useful for logging and dashboards regardless of policy:

```elixir
:telemetry.attach(
  "estimator-transitions",
  [:bb, :estimator, :transition],
  fn _event, _measurements, meta, _config ->
    Logger.info(
      "Estimator #{inspect(meta.estimator)} on #{inspect(meta.robot)}: " <>
        "#{meta.from} → #{meta.to} (reason: #{meta.reason})"
    )
  end,
  nil
)
```

See the [Telemetry Events reference](../reference/telemetry-events.md#bb-estimator-transition) for the full event schema.

## Common patterns

### Block motion while perception is degraded

Define a `:degraded` operational state, transition into it from `on_degraded`, and gate motion commands on the state machine. The state-machine integration is what makes "perception status" a first-class thing rather than a custom global flag:

```elixir
states do
  state :degraded, doc: "Estimation degraded — slower / safer behaviour"
end

commands do
  command :pose_degraded do
    handler MyRobot.Commands.EnterDegradedState
    allowed_states [:idle, :executing]
  end

  command :move_to_target do
    handler MyRobot.Commands.MoveTo
    # Only allowed when perception is healthy
    allowed_states [:idle, :executing]
  end
end
```

`MyRobot.Commands.EnterDegradedState`'s `handle_command/3` returns `{:stop, :normal, %{state | result: {:ok, nil, next_state: :degraded}}}` to flip the robot into `:degraded`. Then `:move_to_target` becomes inadmissible until `on_recovered` flips it back.

### Detect `:lost` without acting on it

Wiring up just `on_lost` (no `on_degraded` or `on_recovered`) is fine — useful when degradation is recoverable in-place but a lost estimator is your "page someone" condition.

### No commands, telemetry only

Omit all three `on_*` slots. Transitions still happen internally and still fire telemetry, but no policy is enforced. Useful during early bring-up when you're observing how an estimator behaves but haven't decided yet what the failure response should be.

## Bound how old an input may be

`max_input_age` is the age budget for the envelopes themselves, measured from each message's `monotonic_time` to the moment it reaches the estimator. Anything older is discarded before `handle_input/2` runs, and the estimator degrades with reason `:stale_input`.

Declare it on the estimator to cover every input:

```elixir
estimator :pose, MyRobot.PoseFilter do
  max_input_age ~u(50 millisecond)
  on_degraded :pose_degraded
end
```

Sources with genuinely different rates want genuinely different budgets, so an individual `input` may override the estimator-level value. A 30 Hz camera estimator publishing detections and a 1 kHz force sensor feeding the same filter are not stale at the same age:

```elixir
estimator :grasp, MyRobot.GraspEstimator do
  max_input_age ~u(100 millisecond)

  input :detections, [:sensor, :head, :camera, :detector], driver?: true
  input :force,  [:sensor, :gripper, :force], max_input_age: ~u(5 millisecond)
end
```

Link-nested inputs use PubSub, so consume the camera estimator's results here, not its raw frames. Nest an estimator inside the camera sensor to consume frames.

Inputs with no budget of their own inherit the estimator's; if the estimator declares none either, that input is never rejected on age.

Retained non-driver envelopes are re-checked when the driver arrives, so an auxiliary stream that goes quiet eventually drops the dispatch rather than feeding `handle_input/2` an envelope that has aged out while it waited.

## Common gotchas

### `allowed_states` rejection is silent

If `on_lost: :emergency_stop` fires but the robot is in a state where `:emergency_stop` isn't admissible, the command system rejects the dispatch. The estimator's state still moves to `:lost` and `[:bb, :estimator, :transition]` still fires — but `:emergency_stop` doesn't run. Add the relevant states to the command's `allowed_states`, or wire up an intermediate command that's admissible in more states.

### `latency_budget` measures dispatch duration, not message age

`latency_budget` is the time spent inside `handle_input/2`. If the budget is set to `~u(20 millisecond)` and your algorithm takes 25 ms to complete, the transition fires regardless of whether the input arrived "on time". This is intentional — it's the algorithm's response time that matters for downstream consumers. Use `max_input_age` to bound message age; the two are independent.

### `lost_after` tracks the driver input only

For multi-input estimators the lost timer resets on driver arrivals that pass the node and age checks, not on every declared input. A non-driver stream that keeps publishing cannot hide a driver that has stopped, which is the failure the timer exists to catch. Single-input estimators are unaffected — their sole input *is* the driver.

### `lost_after` pauses while a rate-limited estimator waits

An estimator whose `max_rate/1` returns a rate holds back its request for the next input until the next slot. `lost_after` stops for that wait and restarts when the request goes out, so it measures silence from the source, never the estimator's own pacing. A `lost_after` shorter than the interval is fine.

### A remote envelope is treated as missing, not late

Monotonic clocks are node-local, so an envelope whose `node` is not this node cannot be compared against anything recorded here. Such envelopes are dropped at intake with reason `:cross_node` and are *not* retained. An input with no previous local envelope stays missing, so the next driver arrival drops with `:sync_miss` until a local envelope shows up. Any previously retained local envelope remains subject to freshness and sync checks. Publish across nodes by re-stamping on arrival, or run the estimator on the node that produces its inputs.

## See also

- [Understanding Estimators](../topics/understanding-estimators.md) — design discussion behind the command-as-policy choice.
- [State Estimation tutorial](../tutorials/13-state-estimation.md) — building the estimator itself.
- [Telemetry Events reference](../reference/telemetry-events.md) — exact event schemas.
