<!--
SPDX-FileCopyrightText: 2026 James Harton

SPDX-License-Identifier: Apache-2.0
-->

# PubSub and Sensors

BB routes messages hierarchically by **path** — the list of names locating a
component in the topology. Subscribe to a path to receive that node and
everything beneath it.

## Subscribing

```elixir
BB.PubSub.subscribe(MyRobot.Robot, [:sensor])            # all sensor messages
BB.PubSub.subscribe(MyRobot.Robot, [:sensor, :base_link]) # one subtree
BB.PubSub.subscribe(MyRobot.Robot, [])                    # everything
```

Messages arrive as a three-element tuple whose payload is a `%BB.Message{}`:

```elixir
def handle_info({:bb, path, %BB.Message{payload: payload}}, state) do
  # payload is e.g. %BB.Message.Sensor.Imu{}, %BB.Message.Sensor.JointState{}
  {:noreply, state}
end
```

`BB.Message` wraps every payload with a timestamp and frame id — carry the
whole struct, don't unwrap it early. (`BB.subscribe/3` and `BB.publish/3` are
shortcuts for the `BB.PubSub` functions.)

## Writing a sensor

`use BB.Sensor`, define `init/1` plus GenServer-style callbacks. BB injects
`:bb => %{robot: ..., path: ...}` into your options and supervises the process
for you — you never write a `child_spec`. Publish readings under
`[:sensor | path]`:

```elixir
def handle_info(:read, %{bb: %{robot: robot, path: path}} = state) do
  {:ok, message} = BB.Message.Sensor.Range.new(:range,
    range: read_hardware(), radiation_type: :ultrasound,
    field_of_view: 0.26, min_range: 0.02, max_range: 4.0
  )
  BB.PubSub.publish(robot, [:sensor | path], message)
  {:noreply, state}
end
```

Build a payload with its module's generated `new/2` — `Module.new(frame_id,
attrs)` validates against the payload schema and returns
`{:ok, %BB.Message{}}`. `Module.new!(frame_id, attrs)` is generated alongside it
and raises instead. The first argument is the frame id (an atom naming the
coordinate frame, conventionally the sensor's own name).

Physical quantities in a payload are SI — metres, radians, kelvin, volts —
never the hardware's native unit. Schemas carry no units, so subscribers assume
SI. Convert in the sensor (`BB.Robot.Units` has `to_kelvin/1`, `to_meters/1`
and friends), and name a field for what it measures (`temperature`), not for
its unit (`celsius`). Times are the exception: check the field's doc, as the
actuator messages use integer milliseconds.

For a reading captured before message construction, use `BB.Message.new/4`
with `:monotonic_time` and `:wall_time` in nanoseconds. Estimator input age and
input-to-output latency use the envelope's capture time.

Readings too large or fast for PubSub need a bounded delivery interface. A
sensor selects that interface for its nested estimators with the optional
`estimator_source/0` callback; `BB.Estimator.Source.PubSub` is the default.
Camera frames use the demand interface in `bb_camera` and are never published
by its hub. A `BB.Message` envelope does not imply PubSub delivery.

## Message naming

When choosing a payload type under `BB.Message.Sensor.*` / `.Actuator.*`, match
the existing convention rather than inventing a suffix:

- **`*State`** — a multi-field snapshot of an entity's current condition
  (`BatteryState`, `JointState`, `PowerState`).
- **A naked noun** — a single reading that *is* the sample (`Range`,
  `LaserScan`, `Imu`).
- **`VerbObject`** — an event or notification (`BeginMotion`).

See [Sensors and PubSub](https://hexdocs.pm/bb/03-sensors-and-pubsub.html) and
the [message-types reference](https://hexdocs.pm/bb/message-types.html).
