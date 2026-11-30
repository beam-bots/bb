<!--
SPDX-FileCopyrightText: 2026 James Harton

SPDX-License-Identifier: Apache-2.0
-->

# Testing

Test a robot by starting it, with `start_supervised!(MyRobot.Robot)`, and
driving it through its public API. Declare test-only robots inside the test
module with `use BB`.

## Wait for events, never for time

Never write a test that relies on sleeps or timing: no `Process.sleep/1`, no
test double that "takes 300 ms", no `refute_receive msg, 100` standing in for
"it didn't happen". They pass on a quiet machine and fail under CI load.

Wait for the event that proves the thing happened:

- **PubSub**: `BB.subscribe/2`, then `assert_receive` the message.
- **Telemetry**: attach a handler that sends to the test process.
- **Process exits**: `Process.monitor/1`, then `assert_receive {:DOWN, ...}`.
- **To show something didn't happen**: push a synchronous call through the
  process first (`:sys.get_state/1` or any `GenServer.call/3`), then use
  `refute_received`, which checks the mailbox without waiting.
- **Periodic code**: drive a `BB.Loop` with `clock: :external` rather than a
  real rate.

`assert_receive`'s timeout is fine: it bounds an event that must arrive, not a
guess at how long something takes.

## Test doubles

`bb` ships doubles in `lib/bb/test`, so they're available in any package that
depends on it. Use them rather than writing your own:

| Double | Stands in for |
|---|---|
| `BB.Test.RecordingActuator` | An actuator that forwards each command to the test |
| `BB.Test.RecordingEstimator` | An estimator that forwards each input to the test |
| `BB.Test.MockActuator`, `MockController`, `MockBridge` | Components a fixture needs but the test isn't about |
| `BB.Test.FailingActuator` | An actuator whose `disarm/1` fails in a chosen way |
| `BB.Test.ParameterBridge` | Both ends of a parameter bridge |
| `BB.Test.MockSolver` | An IK solver returning what the test says |
| `BB.Test.ImmediateSuccessCommand`, `AsyncCommand`, `RejectingCommand`, `BadResultCommand` | Command handlers with fixed behaviour |
| `BB.Test.Commands` | Delivering hand-built actuator commands |

The recording doubles send to a pid registered before the robot starts:

```elixir
:persistent_term.put({BB.Test.RecordingEstimator, MyRobot}, self())
start_supervised!(MyRobot)
assert_receive {:received, :input, %BB.Message{}}
```

Pass `gated: true` to make one hold each input or command until the test
sends its process `:release`. That is how to test what happens while a
component is busy, or to make a timeout fire because the answer *cannot*
arrive rather than because it is late. Release everything you hold, or the
robot can't shut down.

To test a camera estimator, nest it in `BB.Camera.Synthetic` with
`clock: :external` and produce each frame with
`BB.Camera.Synthetic.capture_frame/2`.
