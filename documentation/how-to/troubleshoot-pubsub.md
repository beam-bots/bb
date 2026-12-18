<!--
SPDX-FileCopyrightText: 2025 James Harton

SPDX-License-Identifier: Apache-2.0
-->

# How to Troubleshoot PubSub

Diagnose and fix common issues with BB's publish-subscribe system.

## Prerequisites

- Understanding of BB PubSub (see [Understanding the PubSub System](../topics/pubsub-system.md))
- A running BB robot

## Common Symptoms

| Symptom | Likely Cause |
|---------|--------------|
| No messages received | Wrong path, not subscribed, publisher not running |
| Messages delayed | Slow subscriber, mailbox backlog |
| Duplicate messages | Multiple subscriptions, multiple publishers |
| Messages stop | Publisher crashed, unsubscribed |

## Diagnostic Tools

### See All Messages

Subscribe to the root path to see everything:

```elixir
BB.subscribe(MyRobot.Robot, [])

# Messages will print in IEx
# {:bb, [:sensor, :base_link, :shoulder, :shoulder_encoder], %BB.Message{...}}
# {:bb, [:state_machine], %BB.Message{...}}
```

### Count Messages by Path

```elixir
defmodule MessageCounter do
  use GenServer

  def start_link(robot) do
    GenServer.start_link(__MODULE__, robot, name: __MODULE__)
  end

  def init(robot) do
    BB.subscribe(robot, [])
    {:ok, %{counts: %{}, robot: robot}}
  end

  def get_counts, do: GenServer.call(__MODULE__, :get_counts)
  def reset, do: GenServer.cast(__MODULE__, :reset)

  def handle_call(:get_counts, _from, state) do
    {:reply, state.counts, state}
  end

  def handle_cast(:reset, state) do
    {:noreply, %{state | counts: %{}}}
  end

  def handle_info({:bb, path, _msg}, state) do
    key = Enum.take(path, 2) |> Enum.join(".")
    counts = Map.update(state.counts, key, 1, &(&1 + 1))
    {:noreply, %{state | counts: counts}}
  end
end

# Usage
MessageCounter.start_link(MyRobot.Robot)
Process.sleep(5000)
MessageCounter.get_counts()
# => %{"sensor.base_link" => 50, "state_machine" => 2}
```

### Use Event Stream Widget

In Livebook with bb_kino:

```elixir
BB.Kino.events(MyRobot.Robot)
```

Or with bb_liveview dashboard - the event stream component shows all messages.

## Issue: Messages Not Received

### Check 1: Is the Publisher Running?

```elixir
# List the robot's running sensors, actuators and controllers
BB.Process.components(MyRobot.Robot)
# => [{[:base_link, :shoulder, :shoulder_encoder], MyEncoder, #PID<0.456.0>}, ...]
```

A sensor publishes under `[:sensor | path]`, using the path listed here.

If the expected process isn't listed, check:
- Robot topology includes the sensor/actuator
- Process hasn't crashed (check logs)

### Check 2: Correct Path?

Paths are hierarchical and follow the topology: a sensor's path is every link
and joint above it, then its own name. Common mistakes:

```elixir
# WRONG - the sensor's name alone, or the joint's name alone
BB.subscribe(MyRobot.Robot, [:sensor, :shoulder_encoder])
BB.subscribe(MyRobot.Robot, [:sensor, :shoulder])

# RIGHT - the full path from the root link
BB.subscribe(MyRobot.Robot, [:sensor, :base_link, :shoulder, :shoulder_encoder])
```

To follow a joint's state, don't depend on any one publisher's path. The
joint's own sensor, the `BB.Sensor.OpenLoopPositionEstimator` added for its
actuator and a servo bus controller each publish `JointState` somewhere
different. Subscribe to every sensor's joint state and match the joint in
`joint_state.names`:

```elixir
BB.subscribe(MyRobot.Robot, [:sensor], message_types: [BB.Message.Sensor.JointState])
```

Check what path the publisher uses:

```elixir
# Subscribe to everything, look at actual paths
BB.subscribe(MyRobot.Robot, [])
```

### Check 3: Subscription Active?

Subscriptions are process-linked. If your process restarted, you need to resubscribe:

```elixir
# In GenServer init
def init(opts) do
  BB.subscribe(MyRobot.Robot, [:sensor])
  {:ok, %{}}
end

# Also resubscribe after reconnection in LiveView
def handle_info(:reconnected, socket) do
  BB.subscribe(socket.assigns.robot, [:sensor])
  {:noreply, socket}
end
```

### Check 4: Message Type Matches?

Ensure you're pattern matching correctly:

```elixir
# This won't match if payload is different type
def handle_info({:bb, [:sensor | _], %{payload: %JointState{}}}, state)

# This only matches robot-level sensors - a sensor in the topology has a longer path
def handle_info({:bb, [:sensor, _], %{payload: %JointState{}}}, state)

# More permissive
def handle_info({:bb, [:sensor | _], %{payload: payload}}, state) do
  IO.inspect(payload, label: "Received")
  {:noreply, state}
end
```

## Issue: Messages Delayed

### Check 1: Mailbox Size

```elixir
{:message_queue_len, len} = Process.info(self(), :message_queue_len)
IO.puts("Mailbox has #{len} messages")
```

If mailbox is growing:
- Process messages faster
- Add selective receive
- Consider sampling/throttling

### Check 2: Slow Handler

Profile your handler:

```elixir
def handle_info({:bb, path, msg}, state) do
  {time, result} = :timer.tc(fn -> process_message(msg, state) end)

  if time > 10_000 do  # > 10ms
    Logger.warning("Slow message processing: #{time}µs for #{inspect(path)}")
  end

  result
end
```

### Check 3: High-Frequency Publisher

If a sensor publishes too fast:

```elixir
# Throttle in subscriber
def handle_info({:bb, [:sensor | _], msg}, state) do
  now = System.monotonic_time(:millisecond)

  if now - state.last_processed > 50 do  # Max 20Hz
    process_message(msg)
    {:noreply, %{state | last_processed: now}}
  else
    {:noreply, state}  # Skip this message
  end
end
```

## Issue: Duplicate Messages

### Check 1: Multiple Subscriptions

```elixir
# BAD - subscribes twice
def init(opts) do
  BB.subscribe(MyRobot.Robot, [:sensor])
  BB.subscribe(MyRobot.Robot, [:sensor, :base_link, :shoulder, :shoulder_encoder])  # Also matches!
  {:ok, %{}}
end

# GOOD - subscribe to most specific path
def init(opts) do
  BB.subscribe(MyRobot.Robot, [:sensor, :base_link, :shoulder, :shoulder_encoder])
  {:ok, %{}}
end
```

### Check 2: Multiple Publishers

Check if multiple processes publish to the same path:

```elixir
# Find the components that publish beneath [:sensor, :base_link, :shoulder]
MyRobot.Robot
|> BB.Process.components()
|> Enum.filter(fn {path, _module, _pid} -> match?([:base_link, :shoulder | _], path) end)
```

A servo bus controller publishing a joint's state uses its own path,
`[:sensor, <controller name>, <joint name>]`, so it won't appear under the
joint here.

## Issue: Messages Stop

### Check 1: Publisher Crashed

```elixir
# Look the sensor up by its name
case BB.Process.whereis(MyRobot.Robot, :shoulder_encoder) do
  :undefined -> :not_running
  pid when is_pid(pid) -> :running
end
```

Check supervisor logs for crash reasons.

### Check 2: Unsubscribed

If your process called `BB.unsubscribe/2` or restarted without resubscribing.

### Check 3: Robot Stopped

```elixir
# Check if robot supervisor is running
case Process.whereis(MyRobot.Robot.Supervisor) do
  nil -> :stopped
  pid -> if Process.alive?(pid), do: :running, else: :stopping
end
```

## Debugging Techniques

### Add Logging

```elixir
def handle_info({:bb, path, msg}, state) do
  Logger.debug("Received: #{inspect(path)} - #{inspect(msg.payload.__struct__)}")
  # ... handle message
end
```

### Trace Publications

```elixir
# Wrap BB.publish temporarily
defmodule DebugPublish do
  def publish(robot, path, msg) do
    IO.puts("PUBLISH: #{inspect(path)}")
    BB.publish(robot, path, msg)
  end
end
```

### Check Registry State

```elixir
# All subscriptions for a robot
Registry.lookup(BB.PubSub.Registry, {MyRobot.Robot, []})
# => [{pid, path_prefix}, ...]
```

## Performance Tuning

### Reduce Message Volume

```elixir
# Only publish on significant change
defp maybe_publish(new_value, state) do
  if abs(new_value - state.last_published) > 0.01 do
    BB.publish(...)
    %{state | last_published: new_value}
  else
    state
  end
end
```

### Batch Messages

```elixir
# Collect readings, publish batch
def handle_info(:flush, state) do
  if length(state.buffer) > 0 do
    message = JointState.new!(:batch,
      names: Enum.map(state.buffer, & &1.name),
      positions: Enum.map(state.buffer, & &1.position)
    )
    BB.publish(state.robot, [:sensor, :batch], message)
  end

  schedule_flush()
  {:noreply, %{state | buffer: []}}
end
```

### Use Direct Delivery for Low Latency

For actuator commands where the publication and the round trip cost more than
knowing the outcome is worth:

```elixir
# Instead of publishing and waiting for the actuator to accept
:ok = BB.Actuator.set_position(MyRobot.Robot, :servo, position)

# Cast and move on — a refusal then only reaches the log and telemetry
:ok = BB.Actuator.set_position(MyRobot.Robot, :servo, position, delivery: :direct)

# Cast and move on, but still hear about a refusal
:ok =
  BB.Actuator.set_position(MyRobot.Robot, :servo, position,
    delivery: :direct,
    reply_on_reject?: true
  )
```

`delivery: :broadcast` sits between the two: it publishes the command for
observers but doesn't wait for the actuator, and is the default for
`set_velocity/4`, `set_effort/4`, `follow_trajectory/4`, `stop/3` and `hold/3`.
Like `:direct` it always returns `:ok`, so a refusal under either is invisible
unless you ask for `reply_on_reject?`. That covers the driver refusing the
command itself, such as a hardware write that failed, as well as the
framework's own checks.

## Quick Reference

| Problem | First Check | Solution |
|---------|-------------|----------|
| No messages | Path correct? | Subscribe to `[]`, check paths |
| Delayed | Mailbox size? | Profile handler, throttle |
| Duplicates | Multiple subs? | Use most specific path |
| Stopped | Process alive? | Check supervisor, logs |

## Related Documentation

- [Understanding the PubSub System](../topics/pubsub-system.md) - Architecture explanation
- [Sensors and PubSub](../tutorials/03-sensors-and-pubsub.md) - Tutorial
- [Reference: Message Types](../reference/message-types.md) - All message types
