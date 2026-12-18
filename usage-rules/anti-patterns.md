<!--
SPDX-FileCopyrightText: 2026 James Harton

SPDX-License-Identifier: Apache-2.0
-->

# Anti-patterns

The mistakes assistants make most often with BB. Each has a correct form in the
matching sub-rule.

### Don't command a disarmed robot

A new robot is `:disarmed` and refuses motion. Arm it first through the command
system:

```elixir
{:ok, cmd} = MyRobot.Robot.arm()
{:ok, :armed, _} = BB.Command.await(cmd)
:ok = BB.Actuator.set_position(MyRobot.Robot, :servo, 0.5)
```

### Don't manipulate the safety system directly

```elixir
# Bad — skips the user's prearm checks
BB.Safety.arm(MyRobot.Robot)

# Good — the Arm command runs prearm checks
{:ok, cmd} = MyRobot.Robot.arm()
```

### Don't use bare numbers for physical quantities in the DSL

```elixir
# Bad — ambiguous units, and no effort/velocity
limit lower: -1.57, upper: 1.57

# Good
limit lower: ~u(-90 degree),
      upper: ~u(90 degree),
      effort: ~u(5 newton_meter),
      velocity: ~u(60 degree_per_second)
```

`effort` and `velocity` are required on every `limit`; `lower`, `upper` and
`acceleration` are optional. See `bb:dsl-topology`.

### Don't hand-roll supervision

```elixir
Supervisor.start_link([MyServo], strategy: :one_for_one)   # Bad
MyRobot.Robot.start_link()                                 # Good — BB builds the tree
```

### Don't pass the robot module where kinematics wants the struct

```elixir
# Bad — Kinematics operates on %BB.Robot{}, not the module
BB.Robot.Kinematics.link_position(MyRobot.Robot, positions, :tip)

# Good
BB.Robot.Kinematics.link_position(MyRobot.Robot.robot(), positions, :tip)
```

### Don't guess API names

Current, easily-confused signatures:

- Current joint configurations: `BB.Robot.Runtime.configurations/1` (not
  `positions/1` or `joint_positions/1` — a joint's configuration is a float only
  when it has one degree of freedom).
- Command callback is `handle_command/3` (goal, context, state) — not `/2`.
- IK goes through `BB.Motion.move_to/4` with required `:solver` and
  `:source_link` options; there is no default solver in core, and no default
  source link either — pass `BB.Robot.root_link(robot)` if you mean the whole
  tree.
- A rate-clocked `BB.Loop` ticks with `{:timeout, ref, :tick}`, not a bare
  `:tick`, and `BB.Loop.tick/2` takes that whole message. It returns `:ignore`
  for a tick that isn't the loop's own; keep the state you had:

  ```elixir
  def handle_info({:timeout, _ref, :tick} = message, state) do
    case BB.Loop.tick(state.loop, message) do
      {dt, skipped, loop} -> {:noreply, step(%{state | loop: loop}, dt, skipped)}
      :ignore -> {:noreply, state}
    end
  end
  ```

When unsure, `mix usage_rules.search_docs "<topic>" -p bb` rather than
inventing a function.
