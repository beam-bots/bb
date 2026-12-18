# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.LoopTest do
  use ExUnit.Case, async: true

  import BB.Unit

  alias BB.Loop

  @bb %{robot: BB.LoopTest.Robot, path: [:base_link, :test_loop]}

  # These tests drive real timers, so they are sensitive to scheduler load. The
  # period is kept well above the BEAM's scheduling tail and receive timeouts
  # well above that again, so that a loaded CI machine fails them only for real
  # regressions. Assertions are on structural properties (a period is either
  # ticked or skipped; a delta matches wall time) rather than on hitting the
  # nominal rate, which is not something the VM guarantees.
  @rate_hz 50
  @period_ms 20
  @receive_timeout 2_000

  defp rate_loop(hertz \\ @rate_hz), do: Loop.new(@bb, clock: {:rate, hertz})
  defp external_loop, do: Loop.new(@bb, clock: :external)

  defp attach_telemetry(context) do
    handler_id = "loop-test-#{inspect(context.test)}"
    test_pid = self()

    :telemetry.attach(
      handler_id,
      [:bb, :loop, :tick],
      fn event, measurements, metadata, _config ->
        send(test_pid, {:telemetry, event, measurements, metadata})
      end,
      nil
    )

    on_exit(fn -> :telemetry.detach(handler_id) end)
    :ok
  end

  describe "new/2" do
    test "accepts a rate as a unit" do
      loop = Loop.new(@bb, clock: {:rate, ~u(100 hertz)})

      assert loop.clock == {:rate, 100.0}
      assert loop.period_ns == 10_000_000
    end

    test "accepts a rate as a plain number of hertz" do
      assert Loop.new(@bb, clock: {:rate, 100}).clock == {:rate, 100.0}
      assert Loop.new(@bb, clock: {:rate, 2.5}).period_ns == 400_000_000
    end

    test "rejects a non-positive rate" do
      assert_raise FunctionClauseError, fn -> Loop.new(@bb, clock: {:rate, 0}) end
      assert_raise FunctionClauseError, fn -> Loop.new(@bb, clock: {:rate, -1}) end
    end

    test "rejects a bb map missing robot or path" do
      # Caught here rather than on the first tick, where the telemetry metadata
      # would otherwise be the first thing to notice. Built with Map.delete/2
      # so the type checker can't narrow it: a real `bb` comes out of
      # `Keyword.fetch!/2` at runtime, where it can't be checked statically.
      for key <- [:robot, :path] do
        bb = Map.delete(@bb, key)

        assert_raise FunctionClauseError, fn -> Loop.new(bb, clock: :external) end
      end
    end

    test "rejects a label that is not an atom" do
      assert_raise FunctionClauseError, fn ->
        Loop.new(@bb, clock: :external, label: "capture")
      end
    end

    test "an external clock has no period" do
      loop = external_loop()

      assert loop.clock == :external
      assert loop.period_ns == nil
    end

    test "does not schedule anything" do
      loop = rate_loop()

      assert loop.tick_ref == nil
      refute_received {:timeout, _ref, :tick}
    end
  end

  describe "arm/1" do
    test "schedules the first tick, tagged with its timer" do
      loop = Loop.arm(rate_loop())
      tick_ref = loop.tick_ref

      assert_receive {:timeout, ^tick_ref, :tick}, @receive_timeout
    end

    test "a delayed first arm schedules the first tick a full period after arming" do
      loop = fast_rate_loop()
      advance_clock_past(System.monotonic_time(:nanosecond) + 10 * loop.period_ns)

      armed_at = System.monotonic_time(:nanosecond)
      armed = Loop.arm(loop)
      Loop.cancel(armed)

      assert armed.deadline_ns >= armed_at + loop.period_ns
      assert armed.skipped == 0
    end

    test "refuses an armed loop" do
      loop = Loop.arm(rate_loop(1))

      assert_raise FunctionClauseError, fn -> Loop.arm(loop) end

      Loop.cancel(loop)
    end

    test "is a no-op for an external clock" do
      loop = external_loop()

      assert Loop.arm(loop) == loop
      assert loop.tick_ref == nil
      refute_received {:timeout, _ref, :tick}
    end
  end

  describe "tick/2" do
    test "has no delta on the first tick" do
      loop = Loop.arm(rate_loop())

      assert {nil, _skipped, _loop} = Loop.tick(loop, receive_tick(loop))
    end

    test "measures the delta between ticks" do
      loop = Loop.arm(rate_loop())
      {nil, _skipped, loop} = Loop.tick(loop, receive_tick(loop))

      # Compare against wall time rather than the nominal period: scheduling
      # latency is unbounded, but the reported deltas must add up to the real
      # interval. Measuring across several ticks keeps the endpoint error from
      # dominating the tolerance.
      before = System.monotonic_time(:nanosecond)

      {deltas, _loop} =
        Enum.map_reduce(1..5, loop, fn _, loop ->
          {dt, _skipped, loop} = Loop.tick(loop, receive_tick(loop))
          {dt, loop}
        end)

      measured = (System.monotonic_time(:nanosecond) - before) / 1_000_000_000

      assert_in_delta Enum.sum(deltas), measured, 0.02
    end

    test "re-arms the next tick" do
      loop = Loop.arm(rate_loop())
      {nil, _skipped, loop} = Loop.tick(loop, receive_tick(loop))

      receive_tick(loop)
    end

    test "counts ticks" do
      loop = Loop.arm(rate_loop())

      loop =
        Enum.reduce(1..3, loop, fn _, loop ->
          {_dt, _skipped, loop} = Loop.tick(loop, receive_tick(loop))
          loop
        end)

      assert loop.ticks == 3
    end

    test "ignores a tick from another timer and keeps its own schedule" do
      loop = Loop.arm(rate_loop(1))

      assert Loop.tick(loop, {:timeout, make_ref(), :tick}) == :ignore
      assert {nil, 0, loop} = Loop.tick(loop, fire(loop))
      assert loop.ticks == 1

      Loop.cancel(loop)
    end

    test "ignores the tick of a timer a test pre-empted" do
      armed = Loop.arm(rate_loop())
      preempted_tick = {:timeout, armed.tick_ref, :tick}

      assert {nil, _skipped, loop} = Loop.tick(armed, preempted_tick)
      assert receive_tick(armed) == preempted_tick
      assert Loop.tick(loop, preempted_tick) == :ignore

      Loop.cancel(loop)
    end

    test "two loops in one process each advance only on their own ticks" do
      capture = Loop.arm(rate_loop(1))
      publish = Loop.arm(rate_loop(1))
      capture_tick = fire(capture)
      publish_tick = fire(publish)

      assert Loop.tick(capture, publish_tick) == :ignore
      assert Loop.tick(publish, capture_tick) == :ignore

      assert {nil, 0, capture} = Loop.tick(capture, capture_tick)
      assert {nil, 0, publish} = Loop.tick(publish, publish_tick)
      assert capture.ticks == 1
      assert publish.ticks == 1

      Loop.cancel(capture)
      Loop.cancel(publish)
    end

    test "a cancelled loop ignores a late tick of its own" do
      armed = Loop.arm(rate_loop(1))
      late_tick = fire(armed)
      cancelled = Loop.cancel(armed)

      assert Loop.tick(cancelled, late_tick) == :ignore

      rearmed = cancelled |> Loop.reset() |> Loop.arm()

      assert Loop.tick(rearmed, late_tick) == :ignore
      assert rearmed.ticks == 0

      Loop.cancel(rearmed)
    end

    test "ignores a tick on a loop that was never armed" do
      assert Loop.tick(rate_loop(), {:timeout, make_ref(), :tick}) == :ignore
    end

    test "ignores a tick on an externally-clocked loop" do
      assert Loop.tick(external_loop(), {:timeout, make_ref(), :tick}) == :ignore
    end
  end

  describe "tick/2 when the handler overruns" do
    test "skips whole missed periods rather than queueing them" do
      loop = Loop.arm(rate_loop())
      {nil, _skipped, loop} = Loop.tick(loop, receive_tick(loop))

      loop = overrun(loop, 20)

      {dt, skipped, _loop} = Loop.tick(loop, receive_tick(loop))

      assert dt >= 0.02 * 20 * 0.9,
             "expected the measured delta to reflect the overrun, got #{dt}"

      assert skipped >= 10, "expected missed periods to be reported, got #{skipped}"
    end

    test "does not deliver a burst of catch-up ticks" do
      loop = Loop.arm(rate_loop())
      {nil, _skipped, loop} = Loop.tick(loop, receive_tick(loop))

      loop = overrun(loop, 20)

      {_dt, _skipped, loop} = Loop.tick(loop, receive_tick(loop))

      # The next five ticks span five real periods. A loop that caught up by
      # firing its missed deadlines would deliver them back-to-back, summing to
      # roughly nothing - which is the failure absolute deadlines alone do *not*
      # prevent, since a deadline already in the past fires immediately.
      #
      # The sum is asserted rather than each delta: one short interval is
      # legitimate, because skipping forward resynchronises to the deadline grid
      # and can land the next deadline just after the current tick. Load can
      # only push this total up, never down.
      {deltas, _loop} =
        Enum.map_reduce(1..5, loop, fn _, loop ->
          {dt, _skipped, loop} = Loop.tick(loop, receive_tick(loop))
          {dt, loop}
        end)

      assert Enum.sum(deltas) >= 4 * @period_ms / 1000,
             "expected five ticks to span five periods, got #{inspect(deltas)}"
    end

    test "accounts for every period as either a tick or a skip" do
      run_ms = 50 * @period_ms
      loop = Loop.arm(rate_loop())

      started = System.monotonic_time(:millisecond)
      loop = drain_until(loop, started + run_ms)
      elapsed = System.monotonic_time(:millisecond) - started

      # The deadline advances by exactly one period per tick-or-skip, so this
      # holds regardless of how badly the machine is keeping up. Only the
      # partial period either side of the run is unaccounted for.
      periods = elapsed / @period_ms
      accounted = loop.ticks + loop.skipped

      assert_in_delta accounted, periods, 3
    end
  end

  describe "observe/2" do
    test "has no delta on the first observation" do
      assert {nil, 0, loop} = Loop.observe(external_loop(), 1_000_000)
      assert loop.ticks == 1
    end

    test "measures the delta between observations" do
      {nil, 0, loop} = Loop.observe(external_loop(), 1_000_000)

      assert {dt, 0, _loop} = Loop.observe(loop, 3_000_000)
      assert dt == 0.002
    end

    test "never reports a skip" do
      {nil, 0, loop} = Loop.observe(external_loop(), 1_000_000)
      {_dt, skipped, _loop} = Loop.observe(loop, 100_000_000)

      assert skipped == 0
    end

    test "ignores a timestamp that does not advance" do
      {nil, 0, loop} = Loop.observe(external_loop(), 1_000_000)
      {_dt, 0, loop} = Loop.observe(loop, 2_000_000)

      assert {nil, 0, unchanged} = Loop.observe(loop, 2_000_000)
      assert unchanged == loop

      assert {nil, 0, unchanged} = Loop.observe(loop, 1_500_000)
      assert unchanged == loop
    end

    test "measures the next delta from the last advancing timestamp" do
      {nil, 0, loop} = Loop.observe(external_loop(), 1_000_000)
      {_dt, 0, loop} = Loop.observe(loop, 2_000_000)
      {nil, 0, loop} = Loop.observe(loop, 1_500_000)

      assert {dt, 0, _loop} = Loop.observe(loop, 3_000_000)
      assert dt == 0.001
    end

    test "does not schedule anything" do
      {nil, 0, loop} = Loop.observe(external_loop(), 1_000_000)
      {_dt, 0, loop} = Loop.observe(loop, 2_000_000)

      assert loop.tick_ref == nil
      refute_received {:timeout, _ref, :tick}
    end
  end

  describe "cancel/1" do
    test "cancels a pending tick" do
      loop = Loop.arm(rate_loop())

      assert %{tick_ref: nil} = Loop.cancel(loop)
      assert Process.read_timer(loop.tick_ref) == false
      refute_received {:timeout, _ref, :tick}
    end

    test "is a no-op on an unarmed loop" do
      loop = rate_loop()

      assert Loop.cancel(loop) == loop
    end

    test "discards a tick that had already been delivered" do
      loop = Loop.arm(rate_loop())
      send(self(), receive_tick(loop))

      # The timer has fired and its tick is sitting in the mailbox. Left there,
      # it would be handled after the loop had stopped.
      Loop.cancel(loop)

      refute_received {:timeout, _ref, :tick}
    end

    test "discards only its own tick" do
      cancelled = Loop.arm(rate_loop(1))
      running = Loop.arm(rate_loop(1))
      cancelled_tick = fire(cancelled)
      running_tick = fire(running)
      send(self(), running_tick)
      send(self(), cancelled_tick)

      Loop.cancel(cancelled)

      refute_received ^cancelled_tick
      assert_received ^running_tick
    end

    test "a re-armed loop does not tick immediately" do
      # A one-second period keeps the fresh deadline well clear of the mailbox
      # check, so only a stale tick could be waiting there.
      armed = Loop.arm(rate_loop(1))
      send(self(), fire(armed))

      rearmed =
        armed
        |> Loop.cancel()
        |> Loop.arm()

      refute_received {:timeout, _ref, :tick}
      assert is_integer(Process.read_timer(rearmed.tick_ref))

      Loop.cancel(rearmed)
    end

    test "is a no-op for an external clock" do
      loop = external_loop()

      assert Loop.cancel(loop) == loop
    end
  end

  describe "reset/1" do
    setup :attach_telemetry

    test "an externally-clocked loop measures nothing across the gap" do
      {nil, 0, loop} = Loop.observe(external_loop(), 1_000)
      loop = loop |> Loop.cancel() |> Loop.reset() |> Loop.arm()

      assert loop.last_ns == nil
      assert {nil, 0, loop} = Loop.observe(loop, 3_600_000_001_000)
      assert {dt, 0, _loop} = Loop.observe(loop, 3_600_002_001_000)
      assert dt == 0.002
    end

    test "an externally-clocked loop emits nothing for the gap" do
      {nil, 0, loop} = Loop.observe(external_loop(), 1_000)
      {_dt, 0, loop} = Loop.observe(loop, 2_000)
      assert_received {:telemetry, [:bb, :loop, :tick], _measurements, _metadata}

      loop = loop |> Loop.cancel() |> Loop.reset() |> Loop.arm()
      {nil, 0, _loop} = Loop.observe(loop, 3_600_000_001_000)

      # Telemetry handlers run in the calling process, so the mailbox is final
      # once observe/2 has returned.
      refute_received {:telemetry, [:bb, :loop, :tick], _measurements, _metadata}
    end

    test "a rate-clocked loop measures and skips nothing across the gap" do
      loop = Loop.arm(rate_loop())
      {nil, _skipped, loop} = Loop.tick(loop, receive_tick(loop))

      idle = loop |> Loop.cancel() |> overrun(180_000)
      skipped_before = idle.skipped

      resumed = idle |> Loop.reset() |> Loop.arm()

      assert resumed.last_ns == nil
      assert resumed.skipped == skipped_before
      assert resumed.deadline_ns > System.monotonic_time(:nanosecond)

      assert {nil, _skipped, _loop} = Loop.tick(resumed, receive_tick(resumed))
      refute_received {:telemetry, [:bb, :loop, :tick], _measurements, _metadata}
    end

    test "a delayed arm schedules the first tick a full period after arming" do
      loop = fast_rate_loop() |> Loop.arm() |> Loop.cancel() |> Loop.reset()
      skipped_before = loop.skipped
      advance_clock_past(System.monotonic_time(:nanosecond) + 10 * loop.period_ns)

      armed_at = System.monotonic_time(:nanosecond)
      armed = Loop.arm(loop)
      Loop.cancel(armed)

      assert armed.deadline_ns >= armed_at + loop.period_ns
      assert armed.skipped == skipped_before
    end

    test "keeps the lifetime totals" do
      {nil, 0, loop} = Loop.observe(external_loop(), 1_000)
      {_dt, 0, loop} = Loop.observe(loop, 2_000)
      loop = %{loop | skipped: 7}

      assert %{ticks: 2, skipped: 7} = Loop.reset(loop)
    end

    test "refuses an armed loop" do
      loop = Loop.arm(rate_loop(1))

      assert_raise FunctionClauseError, fn -> Loop.reset(loop) end

      Loop.cancel(loop)
    end
  end

  describe "telemetry" do
    setup :attach_telemetry

    test "emits a tick event with measurements and metadata" do
      loop = Loop.arm(rate_loop())
      {nil, _skipped, loop} = Loop.tick(loop, receive_tick(loop))
      {_dt, _skipped, _loop} = Loop.tick(loop, receive_tick(loop))

      assert_receive {:telemetry, [:bb, :loop, :tick], measurements, metadata}

      assert %{dt: dt, skipped: skipped, deadline_error: deadline_error} = measurements
      assert is_float(dt)
      assert is_integer(skipped)
      assert is_integer(deadline_error)

      assert metadata == %{
               robot: BB.LoopTest.Robot,
               path: [:base_link, :test_loop],
               clock: {:rate, @rate_hz / 1},
               label: nil
             }
    end

    test "does not emit when there is no interval to report" do
      loop = Loop.arm(rate_loop())
      {nil, _skipped, _loop} = Loop.tick(loop, receive_tick(loop))

      refute_received {:telemetry, [:bb, :loop, :tick], _measurements, _metadata}
    end

    test "does not emit for an ignored tick" do
      loop = Loop.arm(rate_loop(1))
      {nil, 0, loop} = Loop.tick(loop, fire(loop))

      assert Loop.tick(loop, {:timeout, make_ref(), :tick}) == :ignore
      refute_received {:telemetry, [:bb, :loop, :tick], _measurements, _metadata}

      Loop.cancel(loop)
    end

    test "emits for an externally-clocked loop" do
      {nil, 0, loop} = Loop.observe(external_loop(), 1_000_000)
      {_dt, 0, _loop} = Loop.observe(loop, 3_000_000)

      assert_receive {:telemetry, [:bb, :loop, :tick], measurements, metadata}

      assert measurements == %{dt: 0.002, skipped: 0, deadline_error: 0}
      assert metadata.clock == :external
    end

    test "includes the loop's label in the metadata" do
      loop = Loop.new(@bb, clock: :external, label: :capture)
      {nil, 0, loop} = Loop.observe(loop, 1_000_000)
      {_dt, 0, _loop} = Loop.observe(loop, 3_000_000)

      assert_receive {:telemetry, [:bb, :loop, :tick], _measurements, %{label: :capture}}
    end

    test "tells apart loops under the same path" do
      for label <- [:capture, :publish] do
        loop = Loop.new(@bb, clock: :external, label: label)
        {nil, 0, loop} = Loop.observe(loop, 1_000_000)
        {_dt, 0, _loop} = Loop.observe(loop, 3_000_000)
      end

      assert_receive {:telemetry, [:bb, :loop, :tick], _, %{path: path, label: :capture}}
      assert_receive {:telemetry, [:bb, :loop, :tick], _, %{path: ^path, label: :publish}}
    end
  end

  defp receive_tick(%Loop{tick_ref: tick_ref}) do
    assert_receive {:timeout, ^tick_ref, :tick} = message, @receive_timeout
    message
  end

  # Stands in for the loop's timer firing, so that a test can decide when, and
  # in what order, ticks arrive. The real timer is cancelled so that it can't
  # deliver a second copy.
  defp fire(%Loop{tick_ref: tick_ref}) do
    :erlang.cancel_timer(tick_ref)
    {:timeout, tick_ref, :tick}
  end

  # Stands in for a handler that spent `periods` periods working since its last
  # tick, without the test having to spend them too.
  defp overrun(loop, periods) do
    lag_ns = periods * loop.period_ns
    %{loop | last_ns: loop.last_ns - lag_ns, deadline_ns: loop.deadline_ns - lag_ns}
  end

  # A period far shorter than any scheduling latency, so that a delay of several
  # periods between two calls can be produced by watching the clock rather than
  # by sleeping.
  defp fast_rate_loop, do: rate_loop(1_000_000)

  defp advance_clock_past(ns) do
    if System.monotonic_time(:nanosecond) <= ns, do: advance_clock_past(ns)
  end

  defp drain_until(loop, until_ms) do
    if System.monotonic_time(:millisecond) >= until_ms do
      loop
    else
      receive do
        {:timeout, _ref, :tick} = message ->
          {_dt, _skipped, loop} = Loop.tick(loop, message)
          drain_until(loop, until_ms)
      after
        @receive_timeout -> loop
      end
    end
  end
end
