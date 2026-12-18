<!--
SPDX-FileCopyrightText: 2026 James Harton

SPDX-License-Identifier: Apache-2.0
-->

# How to Upgrade BB

Move a project to a newer BB release, release by release. Each section lists
what changed in that release, what to look for in your project, and what to do
about it. Read every section between the version you're on and the one you're
moving to, before you run the upgraded robot on hardware.

## Run the upgrader first

```bash
mix igniter.upgrade bb
```

This updates the dependency and runs `mix bb.upgrade` with the versions you
are upgrading from and to. It changes no files: almost nothing in these
releases can be fixed by a machine without knowing what the robot is meant to
do. Instead it warns about each place in `config/`, `lib/` and `test/` that
needs a decision, with its file and line. A warning names a place to look,
not necessarily a bug.

Both tasks need `igniter` in your project's dependencies, such as
`{:igniter, "~> 0.6", only: [:dev, :test]}`. A project created with
`mix igniter.new` already has it. If you update `bb` some other way, fetch
the new version and run the task yourself with the versions you are moving
from and to:

```bash
mix bb.upgrade 0.38.1 0.39.0
```

The upgrader can only find what is written in source. Most of the changes
below are in behaviour, so read the sections even when it has nothing to say.

## Upgrading to 0.40.0

### A `param()` in a component's options must name a parameter

Nothing to look for: the compiler finds these.

A `param()` given as an option to a sensor, actuator, controller or estimator,
or to a command `handler`, wasn't checked when the robot compiled. One that
named a parameter the robot doesn't have crashed the component as it started,
with a `MatchError` on `{:error, :not_found}`. Under simulation a controller
isn't started by default, so a robot could pass its simulation tests and then
fail to start on hardware, and a command's handler only failed when the
command ran. It is now a compile error naming the option and the parameters
the robot does have, as a `param()` in the topology already was. Fix the path
it names.

The parameter has to be declared in the robot's `parameters` section. One a
component registers at runtime with `BB.Parameter.register/3` used to resolve
if that component started first, and is now a compile error too.

Only an option whose value is the `param()` itself is checked, because only
those are resolved when the component starts. One nested inside a list, map
or tuple is passed to the component unresolved, as before.

The check runs after every other transformer, so a `param()` in the options of
a component an extension adds is checked too. An extension that checks its own
references in a transformer reports a bad one first.

### `BB.Loop` ticks carry their timer

Look for: every module that runs a rate-clocked `BB.Loop`, and every test that
drives one's ticks. The upgrader warns about each `handle_info(:tick, ...)` in
a module that mentions `BB.Loop`, including one whose message is a variable
its guard compares with `:tick`, about each call handing `:tick` to one of
those modules' `handle_info/2`, and about each
`assert_receive`, `assert_received`, `refute_receive`, `refute_received` or
`receive` clause matching a bare `:tick` in a file that names one of them.
Packages built on BB that run a loop need releases for 0.40.0 too, so upgrade
them together with BB: `bb_camera`, `bb_ik_dls`, `bb_ik_fabrik`,
`bb_pid_controller`, `bb_sensor_bmi323`, `bb_sensor_ina219`,
`bb_servo_feetech` and `bb_servo_robotis`.

A rate-clocked loop used to tick with a bare `:tick`, the same message for
every loop. Two loops in one process couldn't tell their ticks apart, and a
tick still on its way when a loop was cancelled was taken as the loop's next
one, which restarted a stopped loop, or ran a second timer alongside the one
`arm/1` started.

Ticks are now `{:timeout, ref, :tick}`, from `:erlang.start_timer/4`, and
`BB.Loop.tick/1` is replaced by `BB.Loop.tick/2`, which takes that whole
message. For a tick from the loop's pending timer it returns
`{dt, skipped, loop}` as before. For any other it returns `:ignore`, records
nothing and schedules nothing: keep the state you had. Before:

```elixir
def handle_info(:tick, state) do
  {dt, skipped, loop} = BB.Loop.tick(state.loop)
  {:noreply, step(%{state | loop: loop}, dt, skipped)}
end
```

After:

```elixir
def handle_info({:timeout, _ref, :tick} = message, state) do
  case BB.Loop.tick(state.loop, message) do
    {dt, skipped, loop} -> {:noreply, step(%{state | loop: loop}, dt, skipped)}
    :ignore -> {:noreply, state}
  end
end
```

A clause that dropped ticks while the loop was stopped is no longer needed if
the component keeps the cancelled loop, which is what `cancel/1` returns:
`tick/2` ignores a late tick on it. `tick/2` only takes a `%BB.Loop{}`, so a
component that puts `nil` in its place, such as one with a
`handle_info(:tick, %{loop: nil} = state)` clause, either keeps that clause as
`handle_info({:timeout, _ref, :tick}, %{loop: nil} = state)` or keeps the
cancelled loop instead of `nil`. A component with two rate loops offers each
tick to each loop until one doesn't return `:ignore`; the `BB.Loop` module
docs show how.

`tick/2` ignores a tick on a loop that isn't armed, where `tick/1` used to
start a run on one, so arm a loop with `arm/1` before its first tick. That
includes tests: one that builds a loop with `new/2` and calls
`handle_info(:tick, state)` no longer reaches the tick handler. Arm the loop
and hand in its own tick instead, without waiting for its timer:

```elixir
loop = BB.Loop.arm(state.loop)
{:noreply, state} = MyController.handle_info({:timeout, loop.tick_ref, :tick}, %{state | loop: loop})
```

The tick re-arms the loop, so the timer the test pre-empted is ignored when it
fires.

A test that waited for the loop's own timer with `assert_receive :tick` or
`receive do :tick -> ... end` now times out, and a `refute_received :tick`
always passes. Match the tagged message with the loop's pending timer
instead, `assert_receive {:timeout, ^ref, :tick}` where `ref` is the
loop's `tick_ref`, or hand the owner its tick as above.

`arm/1` now raises `FunctionClauseError` on a loop that is already armed,
as `reset/1` does: `cancel/1` it first. Check every handler that arms a loop
and can run twice, such as one that starts capturing on request: it used to
leave a second timer running and now crashes. `cancel/1` drains only its own tick
from the mailbox, leaving any other loop's queued.

An externally-clocked loop is unchanged.

## Upgrading to 0.39.0

Several of these changes move a robot in the less safe direction if you do
nothing, so start at the top.

### Collision boxes are checked at their declared size

The upgrader warns about every collision `box`, and every collision `mesh`
whose `filename` is relative or isn't written out literally.

A collision `box`'s `x`, `y` and `z` are full side lengths, which is how the
DSL documents them, how the URDF exporter writes them and how `bb_liveview`
draws them. Collision checking used to read them as half-extents, so every box
was checked at twice its size along each axis. It now uses the declared size.

A robot that only stayed clear of itself or its surroundings because of the
doubled boxes will now get closer before a check trips. For each box:

- Check its dimensions against the part it encloses.
- If you halved them to make up for the old behaviour, double them.
- For a deliberate buffer, pass `margin:` to the collision checks rather than
  inflating the geometry.

Obstacles built with `BB.Collision.obstacle/3,4` still take half-extents, so
leave them as they are. Code that calls
`BB.Collision.BroadPhase.compute_aabb/2` itself with a `{:box, ...}` must now
pass full side lengths.

Collision meshes changed too:

- A mesh is checked as the axis-aligned box of its vertices in its own frame,
  scaled and turned with the link. It used to be its bounding sphere, which is
  looser for most meshes. A negative `scale` inverts the mesh through its
  origin, on all three axes; BB has no per-axis mirror. A `scale` of zero
  fails the compile.
- `mix bb.from_urdf` warns about a mesh whose URDF `scale` differs between
  axes, because it imports only the X value. It used to drop the others
  silently, so a mesh mirrored with a scale such as `1 -1 1` was imported
  unmirrored, with its collision bounds on the wrong side of the link. Check
  every mesh you imported from URDF with a mirroring scale.
- A mesh that can't be loaded, or whose geometry is malformed, raises
  `BB.Error.Invalid.CollisionMesh` from the collision check. It used to become
  a 1 m sphere without a word. Code that assumed collision checks never raise,
  such as an IK solve with `check_collisions: true`, now fails instead of
  moving, which is the intent. `BB.Collision.BroadPhase.compute_aabb/2`
  raises it too, and `BB.Collision.Mesh.load_bounds!/1` raises it instead
  of a `RuntimeError`.
- A relative `filename` resolves against the `priv` directory of the
  application that defines the robot module, not the working directory. Move
  mesh files under `priv/` and make the filename relative to it, or use an
  absolute path.
- A robot defined outside an OTP application (a Livebook or `bb_kino`
  notebook, `iex`, a script) can't use a relative filename at all. The check
  raises `CollisionMesh` with reason `{:no_application, module}`. Use absolute
  paths.
- A `package://` filename, as `mix bb.from_urdf` can import, can't be loaded
  and raises. Replace it with a path BB can read.

Capsule-against-box checks are now exact. Before, a long capsule passing
straight through a box could be reported clear. Capsule-against-capsule and
cylinder checks no longer misjudge short, nearly parallel segments, which
were treated as parallel and measured from the wrong point. Nothing needs
changing for either, but a robot may now find collisions it used to miss.

A `cylinder` is still checked as the capsule that encloses it, which is
longer than declared by its radius at each end.

### `Threshold` controllers and non-numeric readings

The upgrader lists every `BB.Controller.Threshold` and
`BB.Controller.PatternMatch` controller, and flags a literal `min` above a
literal `max`, a literal `field: nil` or `field: []`, and an `action:` written
as a literal, an alias or an anonymous function rather than a `command(...)`
or `handle_event(...)` call.

A `Threshold` used to compare any reading with `<` and `>`. In Elixir's term
order every atom, string, list and map sorts above every number, so a reading
of `:error`, `"timeout"`, or a `field` pointing at a list tripped every `max`
and never tripped a `min`. Now:

- A non-numeric reading runs the controller's action exactly as a trip would,
  cooldown included, then raises `BB.Error.Invalid.Reading`, naming the
  controller, the field and the value. The controller restarts. A
  `command(:disarm)` action has started disarming the robot before the
  controller goes down, in a task that carries on without it. The restarted
  controller has forgotten its last trigger, so its cooldown starts again:
  readings that keep arriving non-numeric run the action again after every
  restart, and repeated crashes escalate through its supervisor.
- A `nil` reading trips the controller unless it has `allow_nil?: true`. A
  failed read is `nil` in `bb_servo_feetech` 0.8.0 and `bb_servo_robotis`
  0.7.0 onwards, so an over-temperature threshold now trips on a failing
  sensor instead of staying silent. A message without the field at all is
  still ignored.
- A nested `field` whose path runs through anything other than a map or
  `nil`, such as `supply: :error` for `field: [:supply, :voltage]`, is a
  non-numeric reading and runs the action as above. It used to be ignored
  as a message without the field, so a failed read reported at the parent
  level silently disabled the limit.
- Publish `nil` for a failed read rather than an atom or a string. Point a
  `field` at a number. Use `message_types` to pick the payload when several
  share a path.

Threshold and PatternMatch now follow parameter changes. `min`, `max`,
`allow_nil?`, `field` and `cooldown_ms` can come from `param/1` and take
effect when the parameter changes; they used to look as if they had and do
nothing. `topic`, `message_types`, `match` and `action` are fixed when the
controller starts.

Some configurations no longer start:

- A Threshold whose `min` is above its `max` as it starts, whether written
  literally or held by a stored parameter. Correct the bounds.
- A Threshold with neither `min` nor `max`. It now stops with a
  `Spark.Options.ValidationError` rather than raising `ArgumentError`.
- A Threshold whose `field` is `nil` or an empty path, written literally or
  held by a stored parameter, which made the whole payload the reading and
  tripped on every message. It now stops with a
  `Spark.Options.ValidationError`.
- An `action` that isn't built with `command/1,2` or `handle_event/1`. It
  could never have run.

A stored value that stops a Threshold isn't put back to its default, as the
parameter section below describes for other components: the controller fails
on the same value every time it restarts, until the robot latches `:error`.
These controllers used to ignore parameter changes, so a stored band could
be inverted without anyone noticing. Check the stored `min`, `max` and
`field` values before upgrading. If one stops the controller, fix the
parameter, then recover with `BB.Safety.force_disarm/1`.

A parameter change that would leave `min` above `max`, or `field` `nil` or
empty, is refused, and the
controller keeps its old limits (see the parameter section below). Each
change is checked on its own, so widen a band before narrowing it: to move it
up, raise `max` before `min`; to move it down, lower `min` before `max`.

### DSL mistakes fail the compile

Nothing to look for: the compiler finds these.

Some DSL checks used to print a warning and compile the robot anyway. They now
stop the compile with the same message. A few were never checked at all, so a
robot that built without warnings can still fail here:

- an `initial_state` that isn't declared, or names the pre-disarm state;
- an `allowed_states` entry that isn't declared;
- a `BB.Command.SetState` target that isn't declared or is the pre-disarm
  state, a bare `BB.Command.SetState` handler with no `to:`, and one that
  gives `to:` more than once (never checked before);
- a command `category`, or a category in `cancel`, that isn't declared;
- a topology `param()` pointing at a parameter that doesn't exist, or a
  non-unit parameter used where a unit is expected, including in a joint's
  `acceleration` limit (never checked before);
- a `box`, `sphere`, `cylinder` or `capsule` with a negative dimension, in
  `collision` or `visual` geometry (never checked before);
- a `mesh` with `scale(0)` (never checked before);
- an invalid estimator: bad inputs, a `sync_tolerance` on a single-input
  estimator, a cycle, or an `on_degraded`, `on_lost` or `on_recovered` that
  names a command the robot doesn't have.

The last one mattered most: the estimator server discards the result of its
health commands, so a misspelt `on_lost` meant the health reaction silently
never ran. Fix the reference each error names.

### Robot-level sensors appear in `robot.sensors`

The upgrader warns about every `transmission` inside a sensor that isn't in a
`joint`.

- Sensors in the robot-level `sensors` section are now in `MyRobot.robot().sensors`,
  with `attached_to: :robot`. Code that treated "missing from
  `robot.sensors`" as "robot-level", or matches every `attached_to` value,
  needs a clause for `:robot`.
- A `transmission` on a robot-level sensor, or on a sensor attached to a link,
  fails the compile. It never had any effect. Remove it, or move the sensor
  into the joint whose motion it measures if the transmission was meant to
  apply.
- `BB.Robot.Builder.build_from_dsl/2` is now `build_from_dsl/3`, taking the
  robot-level sensors. There is no `/2` left, since it would reproduce the bug.

### Disarming and commands

The upgrader warns about every `cancel_timeout:` it can't show is in range,
every call to `BB.Command.cancel` or `BB.Robot.Runtime.cancel`, and every
command with `disarm true` whose handler isn't `BB.Command.Disarm`.

- **A disarm cancels every running command,** in every category, with
  `{:shutdown, :disarmed}`. It used to be refused while another command was
  running. The disarm command runs from any armed state, whatever its
  `allowed_states` and category limit say; `allowed_states` now only decides
  whether it runs on a disarmed robot. If it can't start at all,
  `BB.Safety.disarm/2` logs and disarms the hardware directly, skipping its
  pre-disarm work. It used to return the error with the robot still armed.
- **Reactive controllers disarm through `BB.Safety.disarm/1`.** A
  `command(:disarm)` action naming the disarm command no longer calls
  `MyRobot.disarm(args)`: it runs `BB.Safety.disarm/1` in a task, so the
  controller carries on, its `args` are ignored, and a trigger while an
  earlier one's disarm is still running is ignored.
- **Cancelled commands are killed if they don't stop in time.** A command
  stopped with `BB.Command.cancel/1`, or `cancel/2` by execution id, is
  killed after 3000 milliseconds; `cancel/2` with a pid takes its own
  timeout. A command stopped with `BB.Robot.Runtime.cancel/1`, dropped by a
  disarm, or dropped by another command's `cancel`, is killed after the
  robot's `:cancel_timeout`. These used to wait for as long as the command
  took. A killed command's `terminate/2` and `result/1`
  don't run, and awaiting callers get `{:error, {:command_failed, :killed}}`.
  Keep `terminate/2` fast, and don't rely on it for a safe stop that takes
  longer than that. `BB.Robot.Runtime.cancel/1` also no longer waits for the
  command to stop: it returns as soon as the stop is requested, and a command
  started straight after it can be refused while the cancelled one is still
  stopping. Wait for it first, with `BB.Command.await/2` or its final
  `BB.Command.Event`.
- **Pre-disarm state.** While a disarm command runs on an armed robot, the
  robot is in a pre-disarm state, `:preparing_to_disarm` unless the `states`
  section's `pre_disarm_state` renames it. Subscribers to `[:state_machine]`
  see `:idle → :preparing_to_disarm → :disarmed`. A command refused meanwhile
  gets `BB.Error.State.NotAllowed` with `current_state: :preparing_to_disarm`;
  it used to see `:executing`. A command that listed `:executing` used to be
  able to start during a disarm; now only commands that list the pre-disarm
  state can. A custom disarm command whose work runs other commands, such as
  `park`, must list the pre-disarm state in their `allowed_states`; `:*`
  doesn't include it. A robot that declares its own `:preparing_to_disarm`
  state must rename it or set `pre_disarm_state`.
- **Unfinished disarms.** A disarm command that ends with the robot still
  armed, whether cancelled, killed, crashed, timed out or reporting success
  without disarming, latches the robot in `:error`, and now runs every
  component's `disarm/1` callback as it does. Before, the robot was latched
  with its hardware left as it was. A robot that can't hold its pose
  unpowered will drop when a custom disarm command fails, so make its
  pre-disarm work dependable. `BB.Safety.disarm/2` waits for the disarm
  command's `timeout` plus 5 seconds, or 30 seconds if it has none, then
  kills it; it used to wait for ever. Give a custom disarm command a
  `timeout` that covers its pre-disarm work. In all these cases
  `BB.Safety.disarm/2` returns `{:error, {:disarm_command_failed, reason}}`,
  with `:not_disarmed` for one that reported success; that case used to
  return `:ok`. Recover with `BB.Safety.force_disarm/1`.
- **`:cancel_timeout`.** This robot start option, new in this release, bounds
  how long a command the runtime drops has to stop before it is killed. It
  must be an integer from 1 to 4000 milliseconds (default 3000); `:infinity`
  or anything larger raises `ArgumentError` as the robot starts. If you have
  been tracking `main`, check where you set it.
- **`:cancelled` events.** A command the runtime drops, because a disarm or
  another command's `cancel` replaced it, publishes a final `BB.Command.Event`
  with status `:cancelled` once its process has gone, with the exit reason in
  `data.reason`. It can arrive after the replacing command's `:started`. Code
  that matches every status needs a clause for it. A command stopped with
  `BB.Command.cancel/1,2` or `BB.Robot.Runtime.cancel/1` still ends with
  `:succeeded` or `:failed`.
- **Starts can be refused.** A command is refused with
  `{:error, :safety_state_changed}` if the robot is disarmed, re-armed or
  latched in `:error` between its request and its start. If that happens
  while the command's own `init/1` runs, the command has already started:
  `execute` returns its pid, `BB.Command.await/2` returns
  `{:error, :safety_state_changed}`, and `handle_command/3` never runs. A
  command waiting to start, behind a `cancel` or as pre-disarm work, is also
  refused with `BB.Error.State.Preempted` if a disarm arrives or another
  command cancels its category. Treat both as errors. The disarm command
  isn't refused this way: it starts over on whatever the robot is by then,
  and only returns `{:error, :safety_state_changed}` if the safety state
  changes on five attempts in a row, such as when its handler's own `init/1`
  changes it. `BB.Safety.disarm/2` then disarms directly; one you start
  yourself, such as with `MyRobot.disarm()`, only returns the error, so
  disarm through `BB.Safety.disarm/2`.
- **Pre-disarm work can start later.** It waits, for up to one
  `:cancel_timeout`, for the commands the disarm dropped to stop. A custom
  disarm command with a tight `timeout` may need more room. Do pre-disarm
  motion through such a command, not by driving actuators from the disarm
  handler, which nothing holds back.
- **Slots stay taken while dropped commands stop.**
  `BB.Robot.Runtime.category_availability/1` can briefly report more running
  than the limit allows, such as `{2, 1}`.

### Components can refuse a parameter change

The upgrader warns about calls to `BB.Server.ParamResolution.handle_change/4`
and to `BB.Transmission.Resolver.resolve_and_subscribe/3` and `handle_change`.
Nothing else in source shows this; review your drivers, your parameter
defaults and anything that watches parameters.

A component can now refuse a value it can't use and keep running on the one
it had:

- `handle_options/2` may return `{:error, reason}`, before touching the
  hardware. It used to stop the component, so check what yours already
  return it for: one returned for a hardware or bus failure, such as a
  failed register write, now refuses the value and keeps the component
  running, and from `init/1` it now resets the parameters to their defaults
  (see below). Return `{:stop, reason}` there instead.
- A new value that fails the component's `options_schema/0` is refused the
  same way. It used to stop the component. The schema is checked before
  `handle_options/2` is called, so a value it rejects never reaches
  `handle_options/2`. If you relied on that restart, move the check out of
  `options_schema/0` into `handle_options/2` and `init/1`, and return
  `{:stop, reason}` there.
- **Start-up changed without any code change.** A stored value that fails
  the component's `options_schema/0` as it starts used to stop the
  component. Now that parameter is put back to its declared default, the
  default is written to the store, and the component starts on it.
  `init/1` may also return `{:error, reason}` to refuse its stored values;
  then every parameter behind its options goes back to its default, and
  `init/1` is called once more. A parameter the robot's topology reads - one
  behind a joint's origin, axis, limits or dynamics, or a sensor's or
  actuator's transmission - is reported but never put back, whichever
  component refused it, including a controller, estimator, command or
  sensor taking it as an option. If no parameter could be put back, as when
  the stored value that fails the schema is one the topology reads, or the
  defaults are refused too, the component stops as before. This happens on
  every start, not only the robot's: a component its supervisor restarts,
  which can happen while the robot is armed, falls back in the same way.
- The server logs a warning, emits `[:bb, :parameter, :rejected]` telemetry,
  and the runtime publishes `BB.Parameter.Rejected` on
  `[:param_rejected | path]`, then puts the parameter back to the value the
  component kept. That revert is published on `[:param | path]` as a
  `BB.Parameter.Changed` with the new `source: :rejected`, and reaches every
  component and bridge taking the parameter, including those that had
  already applied the refused value. Code that matches every `source` needs
  a clause for it.
- `BB.Parameter.set/3` returns `:ok` once the value is stored, before any
  component has seen it. To know a value was refused, subscribe to
  `[:param_rejected]`.
- A change that leaves the value a component is running on as it was no
  longer reaches its `handle_options/2`, though it is still stored and
  published on `[:param | path]`. Code that re-set a parameter to its
  current value to push it to the hardware again must do that another way.
- If you wrote your own component server on `BB.Server.ParamResolution` or
  `BB.Transmission.Resolver`: `ParamResolution.handle_change/4` now takes and
  returns the kept parameter values rather than options (see `values/2` and
  `substitute/2`), `Resolver.resolve_and_subscribe/3` returns
  `{transmission, subscriptions, values}`, and `Resolver.handle_change/6` is
  now `handle_change/7`. Both return `:ignored` for a change that leaves the
  value as it was.

Never refuse a value that makes the hardware safer, such as a lower speed or
effort limit: refusing keeps the old, less safe value in force, and not only
in the component that refused. One component refusing a lower shared limit
puts the store and every other component sharing it back on the old, higher
one while the robot keeps running. That includes a limit an
`options_schema/0` rejects when it is lowered, which used to stop the
component and now needs no code change to be refused. Stop instead, and
don't constrain a limit in the schema in a way that rejects a safer value.

Going back to the defaults at start-up isn't local to the component. The
store holds one value per parameter, so every other component that takes a
parameter put back is changed to the default too, through its
`handle_options/2`, armed or not. And it can loosen a limit a component
takes as an option, though never one the topology reads, such as a joint's
`limit`: if an operator stored such a speed or effort limit below its
default, and the component's `init/1` refuses some other stored value, it
starts on the higher default, the store is changed to say so, and so is
every component sharing that limit. Check that every parameter which
limits the hardware has a conservative default.

### Smaller changes

- **Driver refusals reach `reply_on_reject?` callers.** A `delivery: :direct`
  caller with `reply_on_reject?: true` now gets
  `{:bb, :command_rejected, actuator, command_id, reason}` when the driver
  answers `handle_command/2` with `{:reply, {:error, reason}, ...}`, as well as
  when the framework refuses. `reason` is whatever the driver replied, so use
  `inspect/1` rather than `Exception.message/1` on it. The upgrader warns
  about every `{:bb, :command_rejected, ...}` tuple.
- **`new!/2` on message payloads.** Every `use BB.Message` payload gains
  `new!/2`, which raises where `new/2` returns an error. If a payload module
  defines its own `new!/2`, delete it: the generated one runs in its place,
  and yours is never called. The upgrader warns about every such module.
- **`BB.Loop`.** `reset/1` starts a fresh run after `cancel/1`, so the next
  `arm/1` doesn't report the idle gap as one long `dt`: use
  `cancel |> reset |> arm`. On a rate clock, `arm/1` now schedules the first
  tick a full period after it is called. Before, the schedule started when
  `new/2` ran, so a loop armed later got a shorter first interval and
  counted the whole periods in between as `skipped`. `tick/1` on a loop that
  was never armed now starts a run as `arm/1` would, with `deadline_error` 0,
  rather than measuring from `new/2`. `new/2` takes an optional `:label`,
  and `[:bb, :loop, :tick]` metadata always carries a `label` key, so a
  handler that matches the metadata map exactly needs updating.
- **`BB.Diagnostic` is deprecated.** It still works, and will be removed in a
  later release. Calls to it now produce deprecation warnings, which fail a
  `--warnings-as-errors` build. The `[:bb, :diagnostic]` telemetry event goes
  with it, and upgraded servo drivers have already stopped emitting it, so
  move handlers attached to that event over to status messages. Report live
  readings in status messages instead. Upgrade servo drivers that still call
  it before that release.
- **`BB.Robot.Units.to_kelvin/1`** is new. Message values are SI, so
  temperatures are in kelvin.
