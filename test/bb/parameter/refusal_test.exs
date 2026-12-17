# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Parameter.RefusalTest do
  @moduledoc """
  A component refusing a parameter value through `handle_options/2` keeps
  running on the value it had, and the runtime puts the parameter back.
  """
  use ExUnit.Case, async: false

  alias BB.Error.Invalid.Parameter.Rejected, as: RejectedError
  alias BB.Message
  alias BB.Parameter
  alias BB.Parameter.Changed
  alias BB.Parameter.Rejected
  alias BB.Robot.Runtime
  alias BB.Robot.State, as: RobotState
  alias BB.Server.ParamResolution

  @speed [:tuning, :speed]
  @gain [:tuning, :gain]

  defmodule Robot do
    @moduledoc false
    use BB

    parameters do
      group :tuning do
        param :speed, type: :integer, default: 1
        param :gain, type: :integer, default: 1
      end
    end

    commands do
      command :refusing do
        handler {BB.Test.Refusing.Command, speed: param([:tuning, :speed]), refuse: [17]}
        allowed_states [:disarmed]
      end
    end

    topology do
      link :base do
        sensor :refusing_sensor,
               {BB.Test.Refusing.Sensor,
                speed: param([:tuning, :speed]),
                gain: param([:tuning, :gain]),
                refuse: [13],
                stop_on: [99]} do
          estimator :refusing_estimator,
                    {BB.Test.Refusing.Estimator, speed: param([:tuning, :speed]), refuse: [16]}
        end

        sensor :accepting_sensor, {BB.Test.Refusing.Sensor, speed: param([:tuning, :speed])}

        joint :shoulder do
          type :revolute

          limit do
            effort(~u(10 newton_meter))
            velocity(~u(180 degree_per_second))
          end

          actuator :refusing_actuator,
                   {BB.Test.Refusing.Actuator, speed: param([:tuning, :speed]), refuse: [14]}

          link :arm
        end
      end
    end

    controllers do
      controller :refusing_controller,
                 {BB.Test.Refusing.Controller, speed: param([:tuning, :speed]), refuse: [15]}
    end
  end

  setup do
    start_supervised!(Robot)
    BB.subscribe(Robot, [:param])
    BB.subscribe(Robot, [:param_rejected])
    :ok
  end

  describe "a refusal" do
    for {name, value} <- [
          refusing_sensor: 13,
          refusing_actuator: 14,
          refusing_controller: 15,
          refusing_estimator: 16
        ] do
      test "keeps #{name} running on the value it had" do
        name = unquote(name)
        value = unquote(value)
        pid = BB.Process.whereis(Robot, name)
        ref = Process.monitor(pid)

        :ok = Parameter.set(Robot, @speed, value)

        assert_receive {:bb, [:param_rejected | @speed],
                        %Message{payload: %Rejected{value: ^value, component: component}}}

        assert List.last(component) == name

        assert_receive {:bb, [:param | @speed],
                        %Message{payload: %Changed{source: :rejected, new_value: 1}}}

        state = :sys.get_state(pid)
        refute_received {:DOWN, ^ref, _, _, _}
        assert state.user_state.speed == 1
        assert Keyword.fetch!(state.resolved_opts, :speed) == 1
        assert state.param_values[@speed] == 1
        assert Parameter.get(Robot, @speed) == {:ok, 1}
      end
    end

    test "keeps a command running on the value it had" do
      {:ok, pid} = Runtime.execute(Robot, :refusing, %{})
      ref = Process.monitor(pid)

      :ok = Parameter.set(Robot, @speed, 17)

      assert_receive {:bb, [:param_rejected | @speed],
                      %Message{payload: %Rejected{value: 17, component: BB.Test.Refusing.Command}}}

      assert_receive {:bb, [:param | @speed],
                      %Message{payload: %Changed{source: :rejected, new_value: 1}}}

      state = :sys.get_state(pid)
      refute_received {:DOWN, ^ref, _, _, _}
      assert state.user_state.speed == 1
      assert Parameter.get(Robot, @speed) == {:ok, 1}
    end

    test "carries the component's reason in a structured error" do
      :ok = Parameter.set(Robot, @speed, 13)

      assert_receive {:bb, [:param_rejected | @speed],
                      %Message{payload: %Rejected{error: %RejectedError{} = error}}}

      assert error.param_path == @speed
      assert error.value == 13
      assert error.component == [:base, :refusing_sensor]
      assert error.reason == :unsupported
    end

    test "emits telemetry" do
      test_pid = self()
      handler_id = {__MODULE__, make_ref()}

      :telemetry.attach(
        handler_id,
        [:bb, :parameter, :rejected],
        fn event, measurements, metadata, _ ->
          send(test_pid, {:telemetry, event, measurements, metadata})
        end,
        nil
      )

      on_exit(fn -> :telemetry.detach(handler_id) end)

      :ok = Parameter.set(Robot, @speed, 13)

      assert_receive {:telemetry, [:bb, :parameter, :rejected], %{count: 1},
                      %{
                        robot: Robot,
                        path: @speed,
                        component: [:base, :refusing_sensor],
                        reason: :unsupported
                      }}
    end

    test "gives every other component the value back" do
      refusing = BB.Process.whereis(Robot, :refusing_sensor)
      accepting = BB.Process.whereis(Robot, :accepting_sensor)

      # Held back until the other sensor has taken the value, which it would
      # otherwise never see if the revert landed first.
      :ok = :sys.suspend(refusing)
      :ok = Parameter.set(Robot, @speed, 13)
      assert :sys.get_state(accepting).user_state.speeds == [13, 1]
      :ok = :sys.resume(refusing)

      assert_receive {:bb, [:param | @speed],
                      %Message{payload: %Changed{source: :rejected, new_value: 1}}}

      assert :sys.get_state(accepting).user_state.speeds == [1, 13, 1]
    end

    test "doesn't take a refused value still in the store when another parameter changes" do
      robot_state = Runtime.get_robot_state(Robot)
      :ok = RobotState.set_parameter(robot_state, @speed, 13)
      :ok = RobotState.set_parameter(robot_state, @gain, 5)

      assert {:changed, %{@speed => 1, @gain => 5}} =
               ParamResolution.handle_change(
                 @gain,
                 %{@speed => :speed, @gain => :gain},
                 %{@speed => 1, @gain => 1},
                 robot_state
               )
    end

    test "doesn't hold back a change to another parameter made in the same batch" do
      pid = BB.Process.whereis(Robot, :refusing_sensor)

      :ok = Parameter.set_many(Robot, [{@speed, 13}, {@gain, 5}])

      assert_receive {:bb, [:param | @speed],
                      %Message{payload: %Changed{source: :rejected, new_value: 1}}}

      state = :sys.get_state(pid)
      assert state.user_state.speed == 1
      assert state.user_state.gain == 5
      assert Parameter.get(Robot, @gain) == {:ok, 5}
    end

    test "of a value put back is reported, not put back again" do
      :ok = Parameter.set(Robot, @speed, 13)

      assert_receive {:bb, [:param | @speed],
                      %Message{payload: %Changed{source: :rejected, new_value: 1}}}

      pid = BB.Process.whereis(Robot, :refusing_sensor)

      changed =
        Message.new!(Changed, :parameter,
          path: @speed,
          old_value: 1,
          new_value: 13,
          source: :rejected
        )

      robot_state = Runtime.get_robot_state(Robot)
      :ok = RobotState.set_parameter(robot_state, @speed, 13)
      BB.publish(Robot, [:param | @speed], changed)

      assert_receive {:bb, [:param_rejected | @speed], %Message{payload: %Rejected{value: 13}}}

      :sys.get_state(pid)
      :sys.get_state(Runtime.via(Robot))
      refute_received {:bb, [:param | @speed], %Message{payload: %Changed{new_value: 1}}}
      assert Parameter.get(Robot, @speed) == {:ok, 13}
    end
  end

  describe "a value that fails the component's options schema" do
    test "is refused rather than stopping the component" do
      pid = BB.Process.whereis(Robot, :refusing_sensor)
      ref = Process.monitor(pid)

      :ok = Parameter.set(Robot, @gain, -1)

      assert_receive {:bb, [:param_rejected | @gain],
                      %Message{
                        payload: %Rejected{
                          value: -1,
                          error: %RejectedError{reason: %Spark.Options.ValidationError{}}
                        }
                      }}

      assert_receive {:bb, [:param | @gain],
                      %Message{payload: %Changed{source: :rejected, new_value: 1}}}

      state = :sys.get_state(pid)
      refute_received {:DOWN, ^ref, _, _, _}
      assert state.user_state.gain == 1
      assert Keyword.fetch!(state.resolved_opts, :gain) == 1
    end
  end

  describe "{:stop, reason}" do
    test "still stops the component" do
      pid = BB.Process.whereis(Robot, :refusing_sensor)
      ref = Process.monitor(pid)

      :ok = Parameter.set(Robot, @speed, 99)

      assert_receive {:DOWN, ^ref, :process, ^pid, :reconfigure}
      :sys.get_state(Runtime.via(Robot))
      refute_received {:bb, [:param_rejected | _], _}
    end
  end
end
