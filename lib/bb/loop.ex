# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Loop do
  @moduledoc """
  Timing and health accounting for periodic components.

  Components that run a periodic loop - controllers, policy runners, hardware
  bus managers - each need the same three things: a tick that doesn't drift, a
  measured time delta to hand to whatever algorithm they're driving, and some
  way to tell an operator the loop isn't keeping up. `BB.Loop` is a struct you
  embed in your component's state that provides all three.

  It is deliberately *not* a behaviour or a process. Your component stays a
  plain `BB.Controller` (or `GenServer`, or whatever); the loop is a value it
  threads through its own callbacks.

  ## Clock sources

  A loop is clocked one of two ways, chosen at `new/2`:

  - `{:rate, hertz}` - the loop schedules its own ticks, each delivered to the
    owning process as `{:timeout, ref, :tick}`. Use this when output must be
    produced on a fixed cadence regardless of input.
  - `:external` - something else decides when to step, typically the arrival of
    a message. The loop does no scheduling and only does the delta and health
    accounting. Use this when a loop's natural clock is its input; a control
    loop fed by a sensor is almost always better clocked by that sensor than by
    an independent timer.

  ## Rate-clocked usage

      def init(opts) do
        bb = Keyword.fetch!(opts, :bb)
        loop = BB.Loop.new(bb, clock: {:rate, ~u(100 hertz)})
        {:ok, %{bb: bb, loop: BB.Loop.arm(loop)}}
      end

      def handle_info({:timeout, _ref, :tick} = message, state) do
        case BB.Loop.tick(state.loop, message) do
          {dt, skipped, loop} -> {:noreply, step(%{state | loop: loop}, dt, skipped)}
          :ignore -> {:noreply, state}
        end
      end

      def terminate(_reason, state) do
        BB.Loop.cancel(state.loop)
        :ok
      end

  `tick/2` re-arms the timer itself, so there is one call per tick rather than a
  `tick`/`schedule` pair.

  Hand `tick/2` the whole message. Each tick carries the reference of the timer
  that sent it, and `tick/2` returns `:ignore` for any tick that isn't from the
  loop's pending timer: one from another loop in the same process, or a stale
  one that was already on its way when the loop was cancelled. Ignore it and
  keep the state you had, which leaves the loop's own schedule untouched.

  ## More than one loop in a process

  Every rate-clocked loop's ticks look alike until `tick/2` compares their
  references, so offer each tick to each loop in turn:

      def handle_info({:timeout, _ref, :tick} = message, state) do
        with :ignore <- tick_capture(state, message),
             :ignore <- tick_publish(state, message) do
          {:noreply, state}
        end
      end

      defp tick_capture(state, message) do
        case BB.Loop.tick(state.capture_loop, message) do
          {dt, _skipped, loop} -> {:noreply, capture(%{state | capture_loop: loop}, dt)}
          :ignore -> :ignore
        end
      end

  `tick_publish/2` is the same for the other loop.

  ## Stopping a loop

  `tick/2` only takes a `%BB.Loop{}`. A component that stops its loop should
  keep the cancelled loop `cancel/1` returns, on which a late tick is ignored.
  One that puts `nil` in its place instead must handle the tick that can still
  arrive after `cancel/1` itself:

      def handle_info({:timeout, _ref, :tick}, %{loop: nil} = state), do: {:noreply, state}

  ## Driving ticks in tests

  A test needn't wait for a rate-clocked loop's timer. Arm the loop and hand
  its owner the tick its pending timer will send:

      loop = BB.Loop.arm(state.loop)
      {:noreply, state} = MyController.handle_info({:timeout, loop.tick_ref, :tick}, %{state | loop: loop})

  The tick re-arms the loop, so the timer the test pre-empted is ignored when
  it fires. A tick handed to a loop that isn't armed is ignored too, so arm it
  first.

  ## Externally-clocked usage

  Call `observe/2` with the monotonic timestamp of whatever triggered the step -
  for a `BB.Message`, its `:monotonic_time`, so that the delta reflects the
  sensor's own sampling interval rather than when the message was dequeued:

      def handle_info({:bb, _topic, %BB.Message{} = message}, state) do
        {dt, _skipped, loop} = BB.Loop.observe(state.loop, message.monotonic_time)
        {:noreply, step(%{state | loop: loop}, dt, 0)}
      end

  `arm/1` and `cancel/1` are no-ops on an externally-clocked loop, so components
  supporting both clocks don't need to branch on which they were given.

  ## Pausing and resuming

  A loop that stops and later starts again is starting a new run, and should
  say so with `reset/1` before it is armed again:

      loop = state.loop |> BB.Loop.cancel() |> BB.Loop.reset() |> BB.Loop.arm()

  Without the reset the loop carries on from the previous run: its first `dt`
  spans the whole time it was stopped, and a rate-clocked loop counts every
  period it sat idle as skipped. `reset/1` works the same on both clocks, so
  this is also the idiom for an externally-clocked loop whose input stops and
  restarts.

  ## The first delta, and deltas that don't advance

  `dt` is `nil` on a loop's first tick, because there is no previous tick to
  measure from, and likewise on the first tick after `reset/1`. It is also `nil`
  when an `observe/2` timestamp doesn't advance the clock, which is what a
  duplicate or reordered message looks like; the loop keeps its previous
  timestamp in that case so the *next* message still measures a correct
  interval.

  Both cases mean "there is no valid interval here". Match on it and skip the
  step - handing a `nil` or negative `dt` to an integrator or a derivative term
  is exactly the kind of thing this module exists to prevent:

      defp step(state, nil, _skipped), do: state
      defp step(state, dt, _skipped), do: # ... real work

  ## Missed deadlines

  A rate-clocked loop schedules against an absolute monotonic deadline that
  accumulates in nanoseconds, so a slow handler doesn't push the schedule later
  and rounding doesn't compound.

  When a handler overruns, whole missed periods are **skipped**, not queued.
  This is the important part: re-arming to a deadline that has already passed
  makes the timer fire immediately, and a loop that has fallen ten
  periods behind would otherwise deliver ten back-to-back ticks with a `dt` of
  effectively zero. For anything with an integral or derivative term that is far
  worse than missing the ticks outright.

  The number of periods dropped is returned from `tick/2` and reported as the
  `:skipped` telemetry measurement. It is the loop's overrun metric: a loop that
  is consistently skipping is configured faster than the machine can actually
  run it.

  ## Achievable rates

  `:erlang.start_timer/4` has millisecond resolution, so a period below 1ms
  cannot be represented and rates much above 1kHz will skip most of their
  periods. Well below that ceiling the BEAM's scheduling tail dominates: on a
  general-purpose kernel, tick latency has a floor of tens of milliseconds
  regardless of the period asked for, so a loop nominally at 500Hz may deliver
  half that. This is not a reason to avoid high rates, but it is a reason to
  watch `:skipped` rather than trust the configured rate.

  ## Telemetry

  Each tick with a valid `dt` emits `[:bb, :loop, :tick]`:

  - Measurements: `%{dt: float_seconds, skipped: integer, deadline_error: integer_ns}`
  - Metadata: `%{robot: module, path: [atom], clock: {:rate, float} | :external,
    label: atom | nil}`

  `:deadline_error` is how late the tick was against its scheduled deadline. It
  and `:skipped` are always `0` for externally-clocked loops, which have no
  deadline of their own. No event is emitted when `dt` is `nil`, since there is
  no interval to report.

  `:label` is whatever was given to `new/2`, or `nil`. Set it when a component
  runs more than one loop, or when several processes run loops under the same
  path, so that their events can be told apart.

  ## What this does not cover

  `BB.Loop` answers "is this loop meeting its own deadline?". It knows nothing
  about a component's inputs, so input freshness is not its job - a component
  that must stop acting on a stale sensor reading owns that timeout itself, and
  should report it separately, for example by publishing a status message or
  setting an alarm.
  """

  alias BB.Robot.Units

  @typedoc """
  How a loop is clocked. Normalised to `{:rate, float}` in hertz, or `:external`.
  """
  @type clock :: {:rate, float()} | :external

  @typedoc """
  A `%{robot: module, path: [atom]}` map, as injected into component options.
  """
  @type bb :: %{robot: module(), path: [atom()]}

  @type t :: %__MODULE__{
          bb: bb(),
          clock: clock(),
          period_ns: pos_integer() | nil,
          deadline_ns: integer() | nil,
          last_ns: integer() | nil,
          tick_ref: reference() | nil,
          label: atom() | nil,
          ticks: non_neg_integer(),
          skipped: non_neg_integer()
        }

  @enforce_keys [:bb, :clock]
  defstruct [
    :bb,
    :clock,
    :period_ns,
    :deadline_ns,
    :last_ns,
    :tick_ref,
    :label,
    ticks: 0,
    skipped: 0
  ]

  @tick_message :tick
  @ns_per_second 1_000_000_000
  @ns_per_millisecond 1_000_000

  @doc """
  Build a loop for a component.

  `bb` is the `%{robot: _, path: _}` map injected into component options.

  ## Options

  - `:clock` (required) - `{:rate, hertz}` or `:external`. A rate may be given
    as a `Localize.Unit` in any frequency unit (`~u(100 hertz)`) or as a plain
    positive number of hertz.
  - `:label` - an atom added to the loop's telemetry metadata, to tell apart
    loops that share a path. Defaults to `nil`.

  Building a loop does not start it; call `arm/1` once the component is ready to
  receive ticks.

  ## Examples

      BB.Loop.new(bb, clock: {:rate, ~u(100 hertz)})
      BB.Loop.new(bb, clock: {:rate, 100})
      BB.Loop.new(bb, clock: :external)

  Two loops in one component, distinguished in telemetry:

      BB.Loop.new(bb, clock: {:rate, ~u(30 hertz)}, label: :capture)
      BB.Loop.new(bb, clock: {:rate, ~u(1 hertz)}, label: :publish)

  Their ticks are told apart by `tick/2`, not by the label; see "More than one
  loop in a process" in the module docs.
  """
  @spec new(bb(), keyword()) :: t()
  def new(%{robot: _, path: _} = bb, opts) do
    clock = Keyword.fetch!(opts, :clock)

    %__MODULE__{
      bb: bb,
      clock: normalise_clock(clock),
      period_ns: period_ns(clock),
      label: label(Keyword.get(opts, :label))
    }
  end

  @doc """
  Schedule the loop's first tick, one period after this call on a new or reset
  loop.

  Call once from `init/1`, or later once the component is ready to receive
  ticks. Subsequent ticks are armed by `tick/2`. To resume a loop stopped with
  `cancel/1`, call `reset/1` before arming it again. A no-op on an
  externally-clocked loop.

  Only a loop with no tick pending can be armed; an armed rate-clocked loop
  raises `FunctionClauseError`. Arming it again would leave its first timer
  running where `cancel/1` can't reach it, so `cancel/1` it first.
  """
  @spec arm(t()) :: t()
  def arm(%__MODULE__{clock: :external} = loop), do: loop

  def arm(%__MODULE__{tick_ref: nil} = loop) do
    now = System.monotonic_time(:nanosecond)
    {loop, _skipped} = loop |> start_from(now) |> schedule(now)
    loop
  end

  @doc """
  Record a tick on a rate-clocked loop and schedule the next one.

  `message` is the `{:timeout, ref, :tick}` the process received. When `ref` is
  the loop's pending timer, returns `{dt, skipped, loop}` where `dt` is the
  seconds elapsed since the previous tick (`nil` on the first), and `skipped`
  is the number of whole periods dropped because the loop had fallen behind.

  Returns `:ignore` for any other tick: another loop's, or one delivered after
  this loop was cancelled, or to a loop that isn't armed. Keep the loop you
  had; nothing was recorded or scheduled.

  Call this at the top of your tick handler. The next deadline is absolute, so
  arming before doing the tick's work is correct - the work's duration doesn't
  move the schedule, and an overrun is reported by the following tick.
  """
  @spec tick(t(), {:timeout, reference(), :tick}) ::
          {float() | nil, non_neg_integer(), t()} | :ignore
  def tick(
        %__MODULE__{clock: {:rate, _}, tick_ref: tick_ref} = loop,
        {:timeout, tick_ref, @tick_message}
      )
      when is_reference(tick_ref) do
    now = System.monotonic_time(:nanosecond)
    dt = elapsed(loop.last_ns, now)
    deadline_error = now - loop.deadline_ns

    {loop, skipped} =
      schedule(%{loop | last_ns: now, ticks: loop.ticks + 1}, now)

    emit(loop, dt, skipped, deadline_error)
    {dt, skipped, loop}
  end

  def tick(%__MODULE__{}, {:timeout, ref, @tick_message}) when is_reference(ref), do: :ignore

  @doc """
  Record a step on an externally-clocked loop at the given monotonic timestamp.

  `at_ns` should be the monotonic nanosecond timestamp of whatever triggered the
  step - for a `BB.Message`, its `:monotonic_time` field.

  Returns `{dt, 0, loop}`. `dt` is `nil` for the first observation, and for any
  timestamp that doesn't advance past the previous one; see the module docs.
  """
  @spec observe(t(), integer()) :: {float() | nil, 0, t()}
  def observe(%__MODULE__{clock: :external, last_ns: nil} = loop, at_ns)
      when is_integer(at_ns) do
    {nil, 0, %{loop | last_ns: at_ns, ticks: loop.ticks + 1}}
  end

  def observe(%__MODULE__{clock: :external, last_ns: last_ns} = loop, at_ns)
      when is_integer(at_ns) and at_ns > last_ns do
    dt = (at_ns - last_ns) / @ns_per_second
    loop = %{loop | last_ns: at_ns, ticks: loop.ticks + 1}
    emit(loop, dt, 0, 0)
    {dt, 0, loop}
  end

  def observe(%__MODULE__{clock: :external} = loop, at_ns) when is_integer(at_ns) do
    {nil, 0, loop}
  end

  @doc """
  Cancel any pending tick.

  Call from `terminate/2`, and before replacing a running loop with one at a
  different rate. A no-op on an externally-clocked loop, or one that was never
  armed.

  If the timer had already fired, its tick is taken out of the mailbox too, and
  no other message is: another loop's ticks stay queued for their own loop. A
  tick can still be on its way when the timer is cancelled, so one may arrive
  later; `tick/2` returns `:ignore` for it, on this loop and on any loop it is
  armed or replaced by.

  To pause a loop and resume it later, follow with `reset/1` before the next
  `arm/1`.
  """
  @spec cancel(t()) :: t()
  def cancel(%__MODULE__{tick_ref: nil} = loop), do: loop

  def cancel(%__MODULE__{tick_ref: tick_ref} = loop) do
    if :erlang.cancel_timer(tick_ref) == false do
      receive do
        {:timeout, ^tick_ref, @tick_message} -> :ok
      after
        0 -> :ok
      end
    end

    %{loop | tick_ref: nil}
  end

  @doc """
  Start a new run, forgetting the timing of the previous one.

  Call between `cancel/1` and `arm/1` when resuming a stopped loop:

      loop |> BB.Loop.cancel() |> BB.Loop.reset() |> BB.Loop.arm()

  The first `dt` after a reset is `nil`, as on a new loop, so no interval is
  measured or emitted across the time the loop was stopped. A rate-clocked loop
  schedules its next deadline one period after it is armed, so the periods it
  sat idle aren't counted as skipped. `ticks` and `skipped` are lifetime totals
  and are kept.

  Only a loop with no tick pending can be reset; an armed rate-clocked loop
  raises `FunctionClauseError`. Its timer would still fire against the old
  schedule, so `cancel/1` it first.
  """
  @spec reset(t()) :: t()
  def reset(%__MODULE__{tick_ref: nil} = loop), do: %{loop | last_ns: nil, deadline_ns: nil}

  defp start_from(%__MODULE__{deadline_ns: nil} = loop, now), do: %{loop | deadline_ns: now}
  defp start_from(%__MODULE__{} = loop, _now), do: loop

  defp schedule(%__MODULE__{period_ns: period_ns} = loop, now) do
    {deadline_ns, skipped} = next_deadline(loop.deadline_ns + period_ns, now, period_ns, 0)

    loop = %{
      loop
      | deadline_ns: deadline_ns,
        skipped: loop.skipped + skipped,
        tick_ref: :erlang.start_timer(ceil_ms(deadline_ns), self(), @tick_message, abs: true)
    }

    {loop, skipped}
  end

  defp next_deadline(deadline_ns, now, period_ns, skipped) when deadline_ns <= now,
    do: next_deadline(deadline_ns + period_ns, now, period_ns, skipped + 1)

  defp next_deadline(deadline_ns, _now, _period_ns, skipped), do: {deadline_ns, skipped}

  defp elapsed(nil, _now), do: nil
  defp elapsed(last_ns, now), do: (now - last_ns) / @ns_per_second

  defp emit(_loop, nil, _skipped, _deadline_error), do: :ok

  defp emit(loop, dt, skipped, deadline_error) do
    :telemetry.execute(
      [:bb, :loop, :tick],
      %{dt: dt, skipped: skipped, deadline_error: deadline_error},
      %{robot: loop.bb.robot, path: loop.bb.path, clock: loop.clock, label: loop.label}
    )
  end

  defp label(label) when is_atom(label), do: label

  defp normalise_clock(:external), do: :external
  defp normalise_clock({:rate, rate}), do: {:rate, hertz(rate)}

  defp period_ns(:external), do: nil
  defp period_ns({:rate, rate}), do: round(@ns_per_second / hertz(rate))

  defp hertz(%Localize.Unit{} = rate) do
    rate
    |> Localize.Unit.convert!("hertz")
    |> Units.extract_float()
    |> hertz()
  end

  defp hertz(rate) when is_number(rate) and rate > 0, do: rate / 1

  # Erlang monotonic time is routinely a large negative integer, for which
  # `div/2` truncates towards zero rather than flooring - so the obvious
  # `div(ns + 999_999, 1_000_000)` rounds the wrong way for half the timeline.
  defp ceil_ms(ns), do: -Integer.floor_div(-ns, @ns_per_millisecond)
end
