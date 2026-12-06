# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.EstimatorTest do
  use ExUnit.Case, async: false

  alias BB.Dsl.Estimator, as: EstimatorEntity
  alias BB.Dsl.Info
  alias BB.Dsl.Link
  alias BB.Math.{Quaternion, Vec3}
  alias BB.Message
  alias BB.Message.Sensor.Imu

  @an_hour_ns System.convert_time_unit(3600, :second, :nanosecond)

  describe "DSL - sensor-nested" do
    defmodule SensorNestedRobot do
      @moduledoc false
      use BB

      topology do
        link :base_link do
          sensor :imu, MySensor do
            estimator :orientation, EchoEstimator
          end
        end
      end
    end

    test "estimator parses as a child of its sensor" do
      [link] = Info.topology(SensorNestedRobot) |> Enum.filter(&is_struct(&1, Link))
      [sensor] = link.sensors
      [%EstimatorEntity{} = est] = sensor.estimators

      assert est.name == :orientation
      assert est.child_spec == EchoEstimator
      assert est.inputs == []
      assert est.outputs == []
    end
  end

  describe "DSL - link-nested" do
    defmodule LinkNestedRobot do
      @moduledoc false
      use BB

      topology do
        link :base_link do
          sensor :imu, MySensor
          sensor :odom, MySensor

          estimator :pose, MultiInputEstimator do
            input :imu, [:sensor, :base_link, :imu], driver?: true
            input :odom, [:sensor, :base_link, :odom]
            sync_tolerance(~u(20 millisecond))
          end
        end
      end
    end

    test "estimator parses as a child of its link with declared inputs" do
      [link] = Info.topology(LinkNestedRobot) |> Enum.filter(&is_struct(&1, Link))
      [%EstimatorEntity{} = est] = link.estimators

      assert est.name == :pose
      assert est.child_spec == MultiInputEstimator
      assert length(est.inputs) == 2

      [imu_input, odom_input] = est.inputs
      assert imu_input.name == :imu
      assert imu_input.driver?
      assert odom_input.name == :odom
      refute odom_input.driver?

      assert est.sync_tolerance != nil
    end
  end

  describe "Verifier - sensor-nested invariants" do
    test "DSL prevents declaring `input` blocks inside a sensor-nested estimator" do
      import ExUnit.CaptureIO

      capture_io(:stderr, fn ->
        assert_raise CompileError, fn ->
          Code.eval_string("""
          defmodule BB.EstimatorTest.BadSensorNested do
            use BB

            topology do
              link :base_link do
                sensor :imu, MySensor do
                  estimator :orientation, EchoEstimator do
                    input :foo, [:sensor, :base_link, :imu]
                  end
                end
              end
            end
          end
          """)
        end
      end)
    end
  end

  describe "Verifier - link-nested invariants" do
    test "rejects link-nested estimator without inputs" do
      errors =
        collect_verifier_errors(fn ->
          defmodule NoInputs do
            @moduledoc false
            use BB

            topology do
              link :base_link do
                estimator :orphan, EchoEstimator
              end
            end
          end
        end)

      assert_error_matches(errors, ~r/must declare at least one `input`/)
    end

    test "rejects link-nested estimator with multiple drivers" do
      errors =
        collect_verifier_errors(fn ->
          defmodule TwoDrivers do
            @moduledoc false
            use BB

            topology do
              link :base_link do
                sensor :imu, MySensor
                sensor :odom, MySensor

                estimator :pose, MultiInputEstimator do
                  input :imu, [:sensor, :base_link, :imu], driver?: true
                  input :odom, [:sensor, :base_link, :odom], driver?: true
                end
              end
            end
          end
        end)

      assert_error_matches(errors, ~r/multiple driver inputs/)
    end

    test "rejects link-nested multi-input estimator with no driver" do
      errors =
        collect_verifier_errors(fn ->
          defmodule NoDriver do
            @moduledoc false
            use BB

            topology do
              link :base_link do
                sensor :imu, MySensor
                sensor :odom, MySensor

                estimator :pose, MultiInputEstimator do
                  input :imu, [:sensor, :base_link, :imu]
                  input :odom, [:sensor, :base_link, :odom]
                end
              end
            end
          end
        end)

      assert_error_matches(errors, ~r/no driver/)
    end

    test "rejects input referencing an unknown path" do
      errors =
        collect_verifier_errors(fn ->
          defmodule UnknownInput do
            @moduledoc false
            use BB

            topology do
              link :base_link do
                estimator :pose, EchoEstimator do
                  input :imu, [:sensor, :base_link, :imu_does_not_exist]
                end
              end
            end
          end
        end)

      assert_error_matches(errors, ~r/unknown path/)
    end

    test "rejects sync_tolerance on single-input estimator" do
      errors =
        collect_verifier_errors(fn ->
          defmodule SyncOnSingle do
            @moduledoc false
            use BB

            topology do
              link :base_link do
                sensor :imu, MySensor

                estimator :pose, EchoEstimator do
                  input :imu, [:sensor, :base_link, :imu]
                  sync_tolerance(~u(20 millisecond))
                end
              end
            end
          end
        end)

      assert_error_matches(errors, ~r/single input but declares `sync_tolerance`/)
    end

    test "rejects estimator that consumes its own output (self-cycle)" do
      errors =
        collect_verifier_errors(fn ->
          defmodule SelfCycle do
            @moduledoc false
            use BB

            topology do
              link :base_link do
                estimator :loop, EchoEstimator do
                  input :me, [:estimator, :base_link, :loop]
                end
              end
            end
          end
        end)

      assert_error_matches(errors, ~r/self-cycle/)
    end
  end

  defp collect_verifier_errors(fun) do
    Process.put({Spark.Dsl, :test_collector}, self())
    fun.()

    receive do
      {Spark.Dsl, :verifier_errors, _module, errors} -> errors
    after
      100 -> []
    end
  after
    Process.delete({Spark.Dsl, :test_collector})
  end

  defp assert_error_matches(errors, regex) do
    assert Enum.any?(errors, fn
             %Spark.Error.DslError{message: msg} -> msg =~ regex
             %{message: msg} when is_binary(msg) -> msg =~ regex
             _ -> false
           end),
           "Expected an error matching #{inspect(regex)}, got: #{inspect(errors)}"
  end

  describe "Runtime - sensor-nested single-input dispatch" do
    defmodule EchoRobot do
      @moduledoc false
      use BB

      topology do
        link :base_link do
          sensor :imu, MySensor do
            estimator :orientation, EchoEstimator
          end
        end
      end
    end

    test "publishes its input back on the estimator's own path" do
      start_supervised!(EchoRobot)

      out_path = [:sensor, :base_link, :imu, :orientation]
      in_path = [:sensor, :base_link, :imu]

      {:ok, _} = BB.subscribe(EchoRobot, out_path)
      {:ok, msg} = build_imu_message()
      BB.publish(EchoRobot, in_path, msg)

      assert_receive {:bb, ^out_path, %Message{payload: %Imu{}}}, 500
    end

    test "latency telemetry reports nanoseconds on both measurements" do
      handler_id = "latency-#{:erlang.unique_integer([:positive])}"
      test_pid = self()

      :telemetry.attach(
        handler_id,
        [:bb, :estimator, :latency],
        fn _event, measurements, _meta, _ -> send(test_pid, {:latency, measurements}) end,
        nil
      )

      try do
        start_supervised!(EchoRobot)

        age_ns = 100_000_000
        {:ok, msg} = build_imu_message_with_offset(-age_ns)
        BB.publish(EchoRobot, [:sensor, :base_link, :imu], msg)

        assert_receive {:latency, %{duration: duration, input_to_output: input_to_output}}, 500

        assert duration >= 0
        assert duration < 1_000_000_000
        assert input_to_output >= age_ns
        assert input_to_output < age_ns + 1_000_000_000
      after
        :telemetry.detach(handler_id)
      end
    end

    test "drops a remote envelope and degrades instead of dispatching it" do
      handler_id = "cross-node-#{:erlang.unique_integer([:positive])}"
      test_pid = self()

      :telemetry.attach_many(
        handler_id,
        [[:bb, :estimator, :dropped], [:bb, :estimator, :transition]],
        fn event, _meas, metadata, _ -> send(test_pid, {List.last(event), metadata}) end,
        nil
      )

      try do
        start_supervised!(EchoRobot)

        out_path = [:sensor, :base_link, :imu, :orientation]
        {:ok, _} = BB.subscribe(EchoRobot, out_path)

        {:ok, msg} = build_imu_message()
        BB.publish(EchoRobot, [:sensor, :base_link, :imu], %{msg | node: :other@nowhere})

        assert_receive {:dropped, %{reason: :cross_node}}, 500
        assert_receive {:transition, %{to: :degraded, reason: :cross_node}}, 500
        await_estimator(EchoRobot, :orientation)
        refute_received {:bb, ^out_path, _}
      after
        :telemetry.detach(handler_id)
      end
    end
  end

  describe "Runtime - terminate/2 outputs" do
    defmodule FarewellRobot do
      @moduledoc false
      use BB

      topology do
        link :base_link do
          sensor :imu, MySensor do
            estimator :orientation, FarewellEstimator do
              output :out, path: [:farewell]
            end
          end
        end
      end
    end

    test "publishes what terminate/2 replies with on the output's declared path" do
      # Subscribing links this process to the robot's PubSub registry, which
      # exits with `:shutdown` when the robot stops.
      Process.flag(:trap_exit, true)

      start_supervised!(FarewellRobot)
      {:ok, _} = BB.subscribe(FarewellRobot, [:farewell])
      {:ok, msg} = build_imu_message()
      BB.publish(FarewellRobot, [:sensor, :base_link, :imu], msg)
      assert_receive {:bb, [:farewell], %Message{payload: %Imu{}}}

      stop_supervised!(FarewellRobot)

      assert_receive {:bb, [:farewell], %Message{payload: %Imu{}}}
    end
  end

  describe "Runtime - link-nested multi-input fan-in" do
    defmodule FanInRobot do
      @moduledoc false
      use BB

      sensors do
        sensor :imu, MySensor
        sensor :odom, MySensor
      end

      topology do
        link :base_link do
          estimator :pose, MultiInputEstimator do
            input :imu, [:sensor, :imu], driver?: true
            input :odom, [:sensor, :odom]
            sync_tolerance(~u(50 millisecond))
          end
        end
      end
    end

    setup do
      :persistent_term.put(:estimator_test_pid, self())
      on_exit(fn -> :persistent_term.erase(:estimator_test_pid) end)
      start_supervised!({FanInRobot, []})
      :ok
    end

    test "dispatches when both inputs are within sync_tolerance" do
      {:ok, odom_msg} = build_imu_message()
      BB.publish(FanInRobot, [:sensor, :odom], odom_msg)

      {:ok, imu_msg} = build_imu_message()
      BB.publish(FanInRobot, [:sensor, :imu], imu_msg)

      assert_receive {:multi_input, %{imu: %Message{}, odom: %Message{}}}, 500
    end

    test "drops dispatch when non-driver is older than sync_tolerance" do
      handler_id = "dropped-#{:erlang.unique_integer([:positive])}"
      test_pid = self()

      :telemetry.attach(
        handler_id,
        [:bb, :estimator, :dropped],
        fn _event, _meas, metadata, _ -> send(test_pid, {:dropped, metadata}) end,
        nil
      )

      try do
        {:ok, odom_msg} = build_imu_message_with_offset(-1_000_000_000)
        BB.publish(FanInRobot, [:sensor, :odom], odom_msg)

        {:ok, imu_msg} = build_imu_message()
        BB.publish(FanInRobot, [:sensor, :imu], imu_msg)

        assert_receive {:dropped, %{reason: :sync_miss}}, 500
        await_estimator(FanInRobot, :pose)
        refute_received {:multi_input, _}
      after
        :telemetry.detach(handler_id)
      end
    end

    test "a remote non-driver envelope leaves its alias missing" do
      handler_id = "cross-node-fan-in-#{:erlang.unique_integer([:positive])}"
      test_pid = self()

      :telemetry.attach(
        handler_id,
        [:bb, :estimator, :dropped],
        fn _event, _meas, metadata, _ -> send(test_pid, {:dropped, metadata}) end,
        nil
      )

      try do
        {:ok, odom_msg} = build_imu_message()
        BB.publish(FanInRobot, [:sensor, :odom], %{odom_msg | node: :other@nowhere})

        assert_receive {:dropped, %{source_input: :odom, reason: :cross_node}}, 500

        {:ok, imu_msg} = build_imu_message()
        BB.publish(FanInRobot, [:sensor, :imu], imu_msg)

        assert_receive {:dropped, %{source_input: :odom, reason: :sync_miss}}, 500
        await_estimator(FanInRobot, :pose)
        refute_received {:multi_input, _}
      after
        :telemetry.detach(handler_id)
      end
    end
  end

  describe "Runtime - max_input_age" do
    defmodule FreshnessRobot do
      @moduledoc false
      use BB

      topology do
        link :base_link do
          sensor :imu, MySensor do
            estimator :orientation, EchoEstimator do
              max_input_age(~u(50 millisecond))
            end
          end
        end
      end
    end

    defmodule PerInputFreshnessRobot do
      @moduledoc false
      use BB

      sensors do
        sensor :imu, MySensor
        sensor :odom, MySensor
      end

      topology do
        link :base_link do
          estimator :pose, MultiInputEstimator do
            max_input_age(~u(500 millisecond))
            input :imu, [:sensor, :imu], driver?: true
            input :odom, [:sensor, :odom], max_input_age: ~u(20 millisecond)
          end
        end
      end
    end

    setup do
      :persistent_term.put(:estimator_test_pid, self())
      on_exit(fn -> :persistent_term.erase(:estimator_test_pid) end)
      :ok
    end

    test "discards an envelope older than the estimator-level budget" do
      handler_id = "stale-#{:erlang.unique_integer([:positive])}"
      test_pid = self()

      :telemetry.attach_many(
        handler_id,
        [[:bb, :estimator, :dropped], [:bb, :estimator, :transition]],
        fn event, _meas, metadata, _ -> send(test_pid, {List.last(event), metadata}) end,
        nil
      )

      try do
        start_supervised!(FreshnessRobot)

        out_path = [:sensor, :base_link, :imu, :orientation]
        {:ok, _} = BB.subscribe(FreshnessRobot, out_path)

        {:ok, stale} = build_imu_message_with_offset(-200_000_000)
        BB.publish(FreshnessRobot, [:sensor, :base_link, :imu], stale)

        assert_receive {:dropped, %{reason: :stale_input}}, 500
        assert_receive {:transition, %{to: :degraded, reason: :stale_input}}, 500
        await_estimator(FreshnessRobot, :orientation)
        refute_received {:bb, ^out_path, _}

        {:ok, fresh} = build_imu_message()
        BB.publish(FreshnessRobot, [:sensor, :base_link, :imu], fresh)

        assert_receive {:bb, ^out_path, %Message{}}, 500
      after
        :telemetry.detach(handler_id)
      end
    end

    test "an input's own max_input_age overrides the estimator's" do
      handler_id = "stale-per-input-#{:erlang.unique_integer([:positive])}"
      test_pid = self()

      :telemetry.attach(
        handler_id,
        [:bb, :estimator, :dropped],
        fn _event, _meas, metadata, _ -> send(test_pid, {:dropped, metadata}) end,
        nil
      )

      try do
        start_supervised!({PerInputFreshnessRobot, []})

        {:ok, odom_msg} = build_imu_message_with_offset(-100_000_000)
        BB.publish(PerInputFreshnessRobot, [:sensor, :odom], odom_msg)

        assert_receive {:dropped, %{source_input: :odom, reason: :stale_input}}, 500

        {:ok, imu_msg} = build_imu_message_with_offset(-100_000_000)
        BB.publish(PerInputFreshnessRobot, [:sensor, :imu], imu_msg)

        await_estimator(PerInputFreshnessRobot, :pose)
        refute_received {:dropped, %{source_input: :imu, reason: :stale_input}}
      after
        :telemetry.detach(handler_id)
      end
    end

    test "a retained non-driver envelope that ages out drops the dispatch" do
      handler_id = "stale-snapshot-#{:erlang.unique_integer([:positive])}"
      test_pid = self()

      :telemetry.attach(
        handler_id,
        [:bb, :estimator, :dropped],
        fn _event, _meas, metadata, _ -> send(test_pid, {:dropped, metadata}) end,
        nil
      )

      try do
        start_supervised!({PerInputFreshnessRobot, []})

        {:ok, odom_msg} = build_imu_message()
        BB.publish(PerInputFreshnessRobot, [:sensor, :odom], odom_msg)

        PerInputFreshnessRobot
        |> BB.Process.whereis(:pose)
        |> :sys.replace_state(fn state ->
          update_in(state.last_messages.odom.monotonic_time, &(&1 - 40_000_000))
        end)

        refute_received {:dropped, %{source_input: :odom}}

        {:ok, imu_msg} = build_imu_message()
        BB.publish(PerInputFreshnessRobot, [:sensor, :imu], imu_msg)

        assert_receive {:dropped, %{source_input: :odom, reason: :stale_input}}, 500
        await_estimator(PerInputFreshnessRobot, :pose)
        refute_received {:multi_input, _}
      after
        :telemetry.detach(handler_id)
      end
    end
  end

  describe "Verifier - command name resolution" do
    test "rejects unknown command in on_degraded" do
      errors =
        collect_verifier_errors(fn ->
          defmodule UnknownCmd do
            @moduledoc false
            use BB

            topology do
              link :base_link do
                sensor :imu, MySensor do
                  estimator :orientation, EchoEstimator do
                    on_degraded(:no_such_command)
                  end
                end
              end
            end
          end
        end)

      assert_error_matches(errors, ~r/on_degraded references unknown command :no_such_command/)
    end

    test "accepts a command that has been declared" do
      defmodule KnownCmd do
        @moduledoc false
        use BB

        commands do
          command :go_slow do
            handler BB.Test.ImmediateSuccessCommand
            allowed_states [:idle]
          end
        end

        topology do
          link :base_link do
            sensor :imu, MySensor do
              estimator :orientation, EchoEstimator do
                on_degraded(:go_slow)
              end
            end
          end
        end
      end

      assert KnownCmd.robot()
    end
  end

  describe "Runtime - health transitions" do
    defmodule HealthRobot do
      @moduledoc false
      use BB

      commands do
        command :note_degraded do
          handler BB.Test.ImmediateSuccessCommand
          allowed_states [:idle]
        end

        command :note_recovered do
          handler BB.Test.ImmediateSuccessCommand
          allowed_states [:idle]
        end
      end

      topology do
        link :base_link do
          sensor :imu, MySensor do
            estimator :orientation, EchoEstimator do
              latency_budget(~u(10 millisecond))
              lost_after(~u(2 second))
              recover_after(2)
              on_degraded(:note_degraded)
              on_recovered(:note_recovered)
            end
          end
        end
      end
    end

    defmodule LostRobot do
      @moduledoc false
      use BB

      topology do
        link :base_link do
          sensor :imu, MySensor do
            estimator :orientation, EchoEstimator do
              lost_after(~u(50 millisecond))
            end
          end
        end
      end
    end

    defmodule SlowRecoveryRobot do
      @moduledoc false
      use BB

      topology do
        link :base_link do
          sensor :imu, MySensor do
            estimator :orientation, EchoEstimator do
              recover_after(2)
            end
          end
        end
      end
    end

    defmodule DriverLivenessRobot do
      @moduledoc false
      use BB

      sensors do
        sensor :imu, MySensor
        sensor :odom, MySensor
      end

      topology do
        link :base_link do
          estimator :pose, MultiInputEstimator do
            input :imu, [:sensor, :imu], driver?: true
            input :odom, [:sensor, :odom]
            lost_after(~u(3600 second))
          end
        end
      end
    end

    test "a live non-driver input does not keep a dead driver alive" do
      handler_id = "aux-lost-#{:erlang.unique_integer([:positive])}"
      test_pid = self()

      :telemetry.attach(
        handler_id,
        [:bb, :estimator, :transition],
        fn _event, _meas, metadata, _ -> send(test_pid, {:transition, metadata}) end,
        nil
      )

      try do
        start_supervised!({DriverLivenessRobot, []})
        pid = BB.Process.whereis(DriverLivenessRobot, :pose)
        %{lost_timer_ref: armed_ref} = :sys.get_state(pid)

        for _ <- 1..15 do
          {:ok, msg} = build_imu_message()
          BB.publish(DriverLivenessRobot, [:sensor, :odom], msg)
        end

        assert %{lost_timer_ref: ^armed_ref} = :sys.get_state(pid)
        assert is_integer(Process.read_timer(armed_ref))

        send(pid, :bb_estimator_lost_check)
        assert_receive {:transition, %{to: :lost, reason: :lost}}, 500
      after
        :telemetry.detach(handler_id)
      end
    end

    test "driver arrivals keep the lost timer alive" do
      handler_id = "driver-alive-#{:erlang.unique_integer([:positive])}"
      test_pid = self()

      :telemetry.attach(
        handler_id,
        [:bb, :estimator, :transition],
        fn _event, _meas, metadata, _ -> send(test_pid, {:transition, metadata}) end,
        nil
      )

      try do
        start_supervised!({DriverLivenessRobot, []})
        pid = BB.Process.whereis(DriverLivenessRobot, :pose)
        %{lost_timer_ref: initial_ref} = :sys.get_state(pid)

        for _ <- 1..15 do
          {:ok, msg} = build_imu_message()
          BB.publish(DriverLivenessRobot, [:sensor, :imu], msg)
        end

        %{lost_timer_ref: reset_ref} = :sys.get_state(pid)
        assert is_integer(Process.read_timer(reset_ref))
        refute reset_ref == initial_ref
        assert Process.read_timer(initial_ref) == false
        refute_received {:transition, %{to: :lost}}
      after
        :telemetry.detach(handler_id)
      end
    end

    test "transitions to :degraded when handle_input exceeds latency_budget" do
      handler_id = "transition-#{:erlang.unique_integer([:positive])}"
      test_pid = self()

      :telemetry.attach(
        handler_id,
        [:bb, :estimator, :transition],
        fn _event, _meas, metadata, _ -> send(test_pid, {:transition, metadata}) end,
        nil
      )

      try do
        start_supervised!({HealthRobot, []})
        force_every_dispatch_to_overrun(HealthRobot, :orientation)

        {:ok, msg} = build_imu_message()
        BB.publish(HealthRobot, [:sensor, :base_link, :imu], msg)

        assert_receive {:transition, %{from: :healthy, to: :degraded, reason: :latency_overrun}},
                       500
      after
        :telemetry.detach(handler_id)
      end
    end

    test "transitions to :lost when no input arrives within lost_after" do
      handler_id = "lost-#{:erlang.unique_integer([:positive])}"
      test_pid = self()

      :telemetry.attach(
        handler_id,
        [:bb, :estimator, :transition],
        fn _event, _meas, metadata, _ -> send(test_pid, {:transition, metadata}) end,
        nil
      )

      try do
        start_supervised!({LostRobot, []})

        assert_receive {:transition, %{to: :lost, reason: :lost}}, 500
      after
        :telemetry.detach(handler_id)
      end
    end

    test "recovers from :lost when no latency_budget is configured" do
      handler_id = "recover-no-budget-#{:erlang.unique_integer([:positive])}"
      test_pid = self()

      :telemetry.attach(
        handler_id,
        [:bb, :estimator, :transition],
        fn _event, _meas, metadata, _ -> send(test_pid, {:transition, metadata}) end,
        nil
      )

      try do
        start_supervised!({LostRobot, []})

        assert_receive {:transition, %{to: :lost, reason: :lost}}, 500

        LostRobot
        |> BB.Process.whereis(:orientation)
        |> :sys.replace_state(&%{&1 | lost_after_ns: @an_hour_ns})

        for _ <- 1..2 do
          {:ok, msg} = build_imu_message()
          BB.publish(LostRobot, [:sensor, :base_link, :imu], msg)
        end

        assert_receive {:transition, %{from: :lost, to: :degraded, reason: :recovered}}, 500
        assert_receive {:transition, %{from: :degraded, to: :healthy, reason: :recovered}}, 500
      after
        :telemetry.detach(handler_id)
      end
    end

    test "the input that ends :lost counts towards recover_after" do
      handler_id = "recover-count-#{:erlang.unique_integer([:positive])}"
      test_pid = self()

      :telemetry.attach(
        handler_id,
        [:bb, :estimator, :transition],
        fn _event, _meas, metadata, _ -> send(test_pid, {:transition, metadata}) end,
        nil
      )

      try do
        start_supervised!({SlowRecoveryRobot, []})
        estimator = BB.Process.whereis(SlowRecoveryRobot, :orientation)

        send(estimator, :bb_estimator_lost_check)

        for _ <- 1..2 do
          {:ok, msg} = build_imu_message()
          BB.publish(SlowRecoveryRobot, [:sensor, :base_link, :imu], msg)
        end

        :sys.get_state(estimator)

        assert_received {:transition, %{from: :healthy, to: :lost}}
        assert_received {:transition, %{from: :lost, to: :degraded, reason: :recovered}}
        assert_received {:transition, %{from: :degraded, to: :healthy, reason: :recovered}}
      after
        :telemetry.detach(handler_id)
      end
    end

    test "recovers to :healthy after recover_after consecutive in-budget completions" do
      handler_id = "recover-#{:erlang.unique_integer([:positive])}"
      test_pid = self()

      :telemetry.attach(
        handler_id,
        [:bb, :estimator, :transition],
        fn _event, _meas, metadata, _ -> send(test_pid, {:transition, metadata}) end,
        nil
      )

      try do
        start_supervised!({HealthRobot, []})
        force_every_dispatch_to_overrun(HealthRobot, :orientation)

        {:ok, msg} = build_imu_message()
        BB.publish(HealthRobot, [:sensor, :base_link, :imu], msg)

        assert_receive {:transition, %{to: :degraded}}, 500

        HealthRobot
        |> BB.Process.whereis(:orientation)
        |> :sys.replace_state(&%{&1 | latency_budget_ns: @an_hour_ns})

        for _ <- 1..3 do
          {:ok, m} = build_imu_message()
          BB.publish(HealthRobot, [:sensor, :base_link, :imu], m)
        end

        assert_receive {:transition, %{to: :healthy, reason: :recovered}}, 500
      after
        :telemetry.detach(handler_id)
      end
    end
  end

  defp await_estimator(robot, name) do
    :sys.get_state(BB.Process.whereis(robot, name))
  end

  # Handle-input duration is wall time, so the overrun is forced through the
  # budget rather than by a callback that is slow enough on a quiet machine.
  defp force_every_dispatch_to_overrun(robot, name) do
    pid = BB.Process.whereis(robot, name)
    assert %{latency_budget_ns: 10_000_000} = :sys.get_state(pid)
    :sys.replace_state(pid, &%{&1 | latency_budget_ns: -1})
  end

  defp build_imu_message do
    Imu.new(:test,
      orientation: Quaternion.identity(),
      angular_velocity: Vec3.zero(),
      linear_acceleration: Vec3.zero()
    )
  end

  defp build_imu_message_with_offset(offset_ns) do
    {:ok, msg} = build_imu_message()
    {:ok, %{msg | monotonic_time: msg.monotonic_time + offset_ns}}
  end
end
