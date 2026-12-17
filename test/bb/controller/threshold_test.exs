# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Controller.ThresholdTest.Reading do
  @moduledoc false
  defstruct [:temperature, :supply]

  use BB.Message,
    schema: [
      temperature: [type: {:or, [:float, nil]}, default: nil],
      supply: [type: :any, default: nil]
    ]
end

defmodule BB.Controller.ThresholdTest.OtherReading do
  @moduledoc false
  defstruct [:temperature]

  use BB.Message, schema: [temperature: [type: :float, required: true]]
end

defmodule BB.Controller.ThresholdTest.Unrelated do
  @moduledoc false
  defstruct [:count]

  use BB.Message, schema: [count: [type: :integer, required: true]]
end

defmodule BB.Controller.ThresholdTest.Notify do
  @moduledoc false

  def triggered(message, context) do
    pid = :persistent_term.get({__MODULE__, context.robot_module})
    send(pid, {:triggered, context.controller_name, message.payload})
  end
end

defmodule BB.Controller.ThresholdTest do
  use ExUnit.Case, async: true

  alias BB.Controller.Action
  alias BB.Controller.Threshold
  alias BB.Controller.ThresholdTest.{Notify, OtherReading, Reading, Unrelated}
  alias BB.Error.Invalid
  alias BB.StateMachine.Transition
  alias Spark.Options.ValidationError

  # Upper bounds on events that must happen. A crashing controller logs its
  # state on the way down, which can be slow on a loaded machine.
  @exit_timeout 5_000
  @disarm_timeout 5_000

  # `BB.Robot.Runtime.execute/3` uses `GenServer.call/2`'s default timeout.
  @runtime_call_timeout 5_000

  defmodule Robot do
    @moduledoc false
    use BB

    alias BB.Controller.ThresholdTest.{Notify, Reading}

    controllers do
      controller :hot,
                 {BB.Controller.Threshold,
                  topic: [:sensor, :hot],
                  field: :temperature,
                  max: 318.15,
                  cooldown_ms: 0,
                  action: handle_event(&Notify.triggered/2)}

      controller :cold,
                 {BB.Controller.Threshold,
                  topic: [:sensor, :cold],
                  field: :temperature,
                  min: 283.15,
                  cooldown_ms: 0,
                  action: handle_event(&Notify.triggered/2)}

      controller :lenient,
                 {BB.Controller.Threshold,
                  topic: [:sensor, :lenient],
                  field: :temperature,
                  max: 318.15,
                  allow_nil?: true,
                  cooldown_ms: 0,
                  action: handle_event(&Notify.triggered/2)}

      controller :band,
                 {BB.Controller.Threshold,
                  topic: [:sensor, :band],
                  field: :temperature,
                  min: 283.15,
                  max: 318.15,
                  cooldown_ms: 0,
                  action: handle_event(&Notify.triggered/2)}

      controller :lenient_supply,
                 {BB.Controller.Threshold,
                  topic: [:sensor, :lenient_supply],
                  field: [:supply, :voltage],
                  min: 11.0,
                  allow_nil?: true,
                  cooldown_ms: 0,
                  action: handle_event(&Notify.triggered/2)}

      controller :slow,
                 {BB.Controller.Threshold,
                  topic: [:sensor, :slow],
                  field: :temperature,
                  max: 318.15,
                  cooldown_ms: :timer.minutes(1),
                  action: handle_event(&Notify.triggered/2)}

      controller :slow_supply,
                 {BB.Controller.Threshold,
                  topic: [:sensor, :slow_supply],
                  field: :supply,
                  max: 13.0,
                  cooldown_ms: :timer.minutes(1),
                  action: handle_event(&Notify.triggered/2)}

      controller :typed,
                 {BB.Controller.Threshold,
                  topic: [:sensor, :typed],
                  message_types: [Reading],
                  field: :temperature,
                  max: 318.15,
                  cooldown_ms: 0,
                  action: handle_event(&Notify.triggered/2)}

      controller :supply,
                 {BB.Controller.Threshold,
                  topic: [:sensor, :supply],
                  field: [:supply, :voltage],
                  min: 11.0,
                  cooldown_ms: 0,
                  action: handle_event(&Notify.triggered/2)}

      controller :whole_supply,
                 {BB.Controller.Threshold,
                  topic: [:sensor, :whole_supply],
                  field: :supply,
                  max: 13.0,
                  cooldown_ms: 0,
                  action: handle_event(&Notify.triggered/2)}

      controller :exact,
                 {BB.Controller.Threshold,
                  topic: [:sensor, :exact],
                  field: [:supply, :voltage],
                  min: 12.0,
                  max: 12.0,
                  cooldown_ms: 0,
                  action: handle_event(&Notify.triggered/2)}
    end

    topology do
      link :base do
      end
    end
  end

  defmodule ParamRobot do
    @moduledoc false
    use BB

    alias BB.Controller.ThresholdTest.Notify

    parameters do
      group :limits do
        param :min, type: :float, default: 11.0
        param :max, type: :float, default: 13.0
        param :allow_nil?, type: :boolean, default: false
        param :cooldown_ms, type: :integer, default: :timer.minutes(1)
        param :field, type: :atom, default: :temperature
      end
    end

    controllers do
      controller :param_band,
                 {BB.Controller.Threshold,
                  topic: [:sensor, :param_band],
                  field: [:supply, :voltage],
                  min: param([:limits, :min]),
                  max: param([:limits, :max]),
                  allow_nil?: param([:limits, :allow_nil?]),
                  cooldown_ms: 0,
                  action: handle_event(&Notify.triggered/2)}

      controller :param_slow,
                 {BB.Controller.Threshold,
                  topic: [:sensor, :param_slow],
                  field: [:supply, :voltage],
                  max: 13.0,
                  cooldown_ms: param([:limits, :cooldown_ms]),
                  action: handle_event(&Notify.triggered/2)}

      controller :param_field,
                 {BB.Controller.Threshold,
                  topic: [:sensor, :param_field],
                  field: param([:limits, :field]),
                  max: 13.0,
                  cooldown_ms: 0,
                  action: handle_event(&Notify.triggered/2)}
    end

    topology do
      link :base do
      end
    end
  end

  defmodule DisarmRobot do
    @moduledoc false
    use BB
    import BB.Unit

    commands do
      command :arm do
        handler BB.Command.Arm
        allowed_states [:disarmed]
      end

      command :disarm do
        handler BB.Command.Disarm
        allowed_states [:idle]
      end
    end

    controllers do
      controller :over_current,
                 {BB.Controller.Threshold,
                  topic: [:sensor, :over_current],
                  field: [:supply, :current],
                  max: 1.21,
                  action: command(:disarm)}
    end

    topology do
      link :base do
        joint :j1 do
          type :revolute
          actuator :servo, BB.Test.MockActuator

          limit do
            effort(~u(10 newton_meter))
            velocity(~u(100 degree_per_second))
          end

          link :child
        end
      end
    end
  end

  describe "init/1 validation" do
    test "stops when neither min nor max is provided" do
      assert {:stop, %ValidationError{key: :min, value: nil} = error} =
               Threshold.init(init_opts([]))

      assert Exception.message(error) =~ "at least one of :min or :max"
    end

    test "stops when min is above max" do
      assert {:stop, %ValidationError{key: :min, value: 300.0} = error} =
               Threshold.init(init_opts(min: 300.0, max: 200.0))

      assert Exception.message(error) =~ "above :max"
    end

    test "stops when field is nil or an empty path" do
      for field <- [nil, []] do
        assert {:stop, %ValidationError{key: :field, value: ^field} = error} =
                 Threshold.init(Keyword.put(init_opts(max: 200.0), :field, field))

        assert Exception.message(error) =~ "non-empty path"
      end
    end

    test "rejects an action that is neither a command nor a callback" do
      opts = Keyword.put(init_opts(max: 200.0), :action, :disarm)

      assert {:error, %ValidationError{key: :action}} =
               Spark.Options.validate(opts, Threshold.options_schema())
    end
  end

  describe "a zero-width band" do
    setup :start_robot

    test "starts, and trips on any reading but its one value" do
      publish(:exact, %Reading{supply: %{voltage: 12.5}})
      assert_receive {:triggered, :exact, %Reading{supply: %{voltage: 12.5}}}

      publish(:exact, %Reading{supply: %{voltage: 12.0}})
      refute_triggered(:exact)
    end
  end

  describe "bounds" do
    setup :start_robot

    test "triggers when the reading exceeds max" do
      publish(:hot, %Reading{temperature: 320.0})
      assert_receive {:triggered, :hot, %Reading{temperature: 320.0}}
    end

    test "does not trigger when the reading is within max" do
      publish(:hot, %Reading{temperature: 300.0})
      refute_triggered(:hot)
    end

    test "triggers when the reading falls below min" do
      publish(:cold, %Reading{temperature: 280.0})
      assert_receive {:triggered, :cold, %Reading{temperature: 280.0}}
    end

    test "does not trigger when the reading is within min" do
      publish(:cold, %Reading{temperature: 300.0})
      refute_triggered(:cold)
    end

    test "triggers outside either bound of a band, and not inside it" do
      publish(:band, %Reading{temperature: 280.0})
      assert_receive {:triggered, :band, %Reading{temperature: 280.0}}

      publish(:band, %Reading{temperature: 320.0})
      assert_receive {:triggered, :band, %Reading{temperature: 320.0}}

      publish(:band, %Reading{temperature: 300.0})
      refute_triggered(:band)
    end

    test "reads a nested field" do
      publish(:supply, %Reading{supply: %{voltage: 10.5}})
      assert_receive {:triggered, :supply, %Reading{supply: %{voltage: 10.5}}}

      publish(:supply, %Reading{supply: %{voltage: 12.0}})
      refute_triggered(:supply)
    end
  end

  describe "a non-numeric reading" do
    setup :start_robot

    test "trips a min threshold, then crashes it" do
      error = assert_trips_then_crashes_on(:supply, %Reading{supply: %{voltage: :error}})

      assert %Invalid.Reading{controller: :supply, field: [:supply, :voltage], value: :error} =
               error

      assert Exception.message(error) =~ ":supply"
      assert Exception.message(error) =~ ":error"
    end

    test "trips a max threshold, then crashes it" do
      assert %Invalid.Reading{value: "timeout"} =
               assert_trips_then_crashes_on(:whole_supply, %Reading{supply: "timeout"})
    end

    test "trips and crashes when the field holds a list" do
      assert %Invalid.Reading{value: [12.0]} =
               assert_trips_then_crashes_on(:whole_supply, %Reading{supply: [12.0]})
    end

    test "trips and crashes when the field holds a map" do
      assert %Invalid.Reading{controller: :whole_supply, field: :supply, value: %{voltage: 12.0}} =
               assert_trips_then_crashes_on(:whole_supply, %Reading{supply: %{voltage: 12.0}})
    end

    test "trips and crashes when a nested path runs through an atom" do
      assert %Invalid.Reading{field: [:supply, :voltage], value: :error} =
               assert_trips_then_crashes_on(:supply, %Reading{supply: :error})
    end

    test "trips and crashes when a nested path runs through a number" do
      assert %Invalid.Reading{field: [:supply, :voltage], value: 99.0} =
               assert_trips_then_crashes_on(:supply, %Reading{supply: 99.0})
    end

    test "trips and crashes with allow_nil?: true, which only covers nil" do
      assert %Invalid.Reading{value: :error} =
               assert_trips_then_crashes_on(:lenient_supply, %Reading{supply: %{voltage: :error}})
    end

    test "does not fire the action again inside the cooldown" do
      publish(:slow_supply, %Reading{supply: 14.0})
      assert_receive {:triggered, :slow_supply, %Reading{supply: 14.0}}

      pid = BB.Process.whereis(Robot, :slow_supply)
      ref = Process.monitor(pid)
      publish(:slow_supply, %Reading{supply: :error})

      assert_receive {:DOWN, ^ref, :process, ^pid,
                      {%Invalid.Reading{controller: :slow_supply, value: :error}, _stacktrace}},
                     @exit_timeout

      refute_received {:triggered, :slow_supply, _}
    end

    test "an integer reading is compared as a number" do
      publish(:supply, %Reading{supply: %{voltage: 10}})
      assert_receive {:triggered, :supply, %Reading{supply: %{voltage: 10}}}

      publish(:supply, %Reading{supply: %{voltage: 12}})
      refute_triggered(:supply)
    end
  end

  describe "an armed robot wired to disarm" do
    setup do
      start_supervised!(DisarmRobot)
      :ok = BB.Safety.arm(DisarmRobot)
      :ok
    end

    test "disarms on a non-numeric reading, then the controller crashes and is restarted" do
      BB.subscribe(DisarmRobot, [:state_machine])
      controller = BB.Process.whereis(DisarmRobot, :over_current)
      controllers = BB.Process.whereis(DisarmRobot, BB.ControllerSupervisor)
      ref = Process.monitor(controller)
      :erlang.trace(controllers, true, [:receive])

      publish(DisarmRobot, :over_current, %Reading{supply: %{current: :error}})

      assert_receive {:DOWN, ^ref, :process, ^controller,
                      {%Invalid.Reading{controller: :over_current, value: :error}, _stacktrace}},
                     @exit_timeout

      assert_receive {:bb, [:state_machine], %BB.Message{payload: %Transition{to: :disarmed}}},
                     @disarm_timeout

      assert BB.Safety.state(DisarmRobot) == :disarmed

      assert_receive {:trace, ^controllers, :receive, {:EXIT, ^controller, _reason}},
                     @exit_timeout

      :sys.get_state(controllers)
      restarted = BB.Process.whereis(DisarmRobot, :over_current)
      assert is_pid(restarted) and restarted != controller
    end

    # While the safety controller is suspended the disarm can't finish, so the
    # robot only disarms if the disarm outlives the controller that started it.
    test "carries on disarming after a non-numeric reading has crashed the controller" do
      BB.subscribe(DisarmRobot, [:state_machine])
      safety = BB.Process.whereis(DisarmRobot, BB.Safety.Controller)
      controller = BB.Process.whereis(DisarmRobot, :over_current)
      ref = Process.monitor(controller)
      :sys.suspend(safety)

      publish(DisarmRobot, :over_current, %Reading{supply: %{current: :error}})

      assert_receive {:DOWN, ^ref, :process, ^controller, {%Invalid.Reading{}, _stacktrace}},
                     @exit_timeout

      :sys.resume(safety)

      assert_receive {:bb, [:state_machine], %BB.Message{payload: %Transition{to: :disarmed}}},
                     @disarm_timeout
    end

    # The disarm only falls back to the safety controller once the call to the
    # runtime has timed out.
    test "disarms while the runtime is unresponsive" do
      BB.subscribe(DisarmRobot, [:state_machine])
      runtime = BB.Process.whereis(DisarmRobot, BB.Robot.Runtime)
      :sys.suspend(runtime)

      publish(DisarmRobot, :over_current, %Reading{supply: %{current: 5.0}})

      assert_receive {:bb, [:state_machine], %BB.Message{payload: %Transition{to: :disarmed}}},
                     @runtime_call_timeout + @disarm_timeout

      :sys.resume(runtime)
    end
  end

  describe "a nil reading" do
    setup :start_robot

    test "triggers by default, because the reading could not be got" do
      publish(:hot, %Reading{temperature: nil})
      assert_receive {:triggered, :hot, %Reading{temperature: nil}}
    end

    test "triggers by default when a parent of a nested field is nil" do
      publish(:supply, %Reading{supply: nil})
      assert_receive {:triggered, :supply, %Reading{supply: nil}}
    end

    test "is ignored with allow_nil?: true" do
      publish(:lenient, %Reading{temperature: nil})
      refute_triggered(:lenient)
    end

    test "is ignored with allow_nil?: true when a parent of a nested field is nil" do
      publish(:lenient_supply, %Reading{supply: nil})
      refute_triggered(:lenient_supply)
    end

    test "allow_nil?: true still trips on a reading out of range" do
      publish(:lenient, %Reading{temperature: 320.0})
      assert_receive {:triggered, :lenient, %Reading{temperature: 320.0}}
    end

    test "triggers once per cooldown while readings keep arriving nil" do
      publish(:slow, %Reading{temperature: nil})
      assert_receive {:triggered, :slow, %Reading{temperature: nil}}

      publish(:slow, %Reading{temperature: nil})
      refute_triggered(:slow)

      :sys.replace_state(BB.Process.whereis(Robot, :slow), fn server ->
        put_in(
          server.user_state.last_triggered,
          server.user_state.last_triggered - :timer.minutes(1)
        )
      end)

      publish(:slow, %Reading{temperature: nil})
      assert_receive {:triggered, :slow, %Reading{temperature: nil}}
    end
  end

  describe "a message without the field" do
    setup :start_robot

    test "is ignored, because it is a different kind of message" do
      publish(:hot, %Unrelated{count: 3})
      refute_triggered(:hot)
    end

    test "is ignored when a nested field is missing" do
      publish(:supply, %Reading{supply: %{current: 1.0}})
      refute_triggered(:supply)
    end
  end

  describe "message_types" do
    setup :start_robot

    test "only receives the listed payload types" do
      publish(:typed, %OtherReading{temperature: 400.0})
      refute_triggered(:typed)

      publish(:typed, %Reading{temperature: 400.0})
      assert_receive {:triggered, :typed, %Reading{temperature: 400.0}}
    end
  end

  describe "parameter-backed options" do
    setup :start_param_robot

    test "follow a change to max" do
      publish(ParamRobot, :param_band, %Reading{supply: %{voltage: 12.5}})
      refute_triggered(ParamRobot, :param_band)

      set_param(:param_band, :max, 12.0)

      publish(ParamRobot, :param_band, %Reading{supply: %{voltage: 12.5}})
      assert_receive {:triggered, :param_band, %Reading{supply: %{voltage: 12.5}}}

      set_param(:param_band, :max, 14.0)

      publish(ParamRobot, :param_band, %Reading{supply: %{voltage: 13.5}})
      refute_triggered(ParamRobot, :param_band)
    end

    test "follow a change to min" do
      set_param(:param_band, :min, 12.0)

      publish(ParamRobot, :param_band, %Reading{supply: %{voltage: 11.5}})
      assert_receive {:triggered, :param_band, %Reading{supply: %{voltage: 11.5}}}
    end

    test "follow a change to allow_nil?" do
      publish(ParamRobot, :param_band, %Reading{supply: %{voltage: nil}})
      assert_receive {:triggered, :param_band, %Reading{supply: %{voltage: nil}}}

      set_param(:param_band, :allow_nil?, true)

      publish(ParamRobot, :param_band, %Reading{supply: %{voltage: nil}})
      refute_triggered(ParamRobot, :param_band)
    end

    test "follow a change to cooldown_ms" do
      publish(ParamRobot, :param_slow, %Reading{supply: %{voltage: 14.0}})
      assert_receive {:triggered, :param_slow, %Reading{supply: %{voltage: 14.0}}}

      publish(ParamRobot, :param_slow, %Reading{supply: %{voltage: 14.0}})
      refute_triggered(ParamRobot, :param_slow)

      set_param(:param_slow, :cooldown_ms, 0)

      publish(ParamRobot, :param_slow, %Reading{supply: %{voltage: 14.0}})
      assert_receive {:triggered, :param_slow, %Reading{supply: %{voltage: 14.0}}}
    end

    test "follow a change to field" do
      publish(ParamRobot, :param_field, %Reading{temperature: 12.0, supply: 14.0})
      refute_triggered(ParamRobot, :param_field)

      set_param(:param_field, :field, :supply)

      publish(ParamRobot, :param_field, %Reading{temperature: 12.0, supply: 14.0})
      assert_receive {:triggered, :param_field, %Reading{supply: 14.0}}
    end

    test "refuse raising min above max, keeping the band they had" do
      pid = BB.Process.whereis(ParamRobot, :param_band)
      BB.subscribe(ParamRobot, [:param_rejected, :limits, :min])
      BB.subscribe(ParamRobot, [:param, :limits, :min])

      :ok = BB.Parameter.set(ParamRobot, [:limits, :min], 14.0)

      assert_receive {:bb, _,
                      %BB.Message{
                        payload: %BB.Parameter.Rejected{
                          value: 14.0,
                          error: %Invalid.Parameter.Rejected{
                            reason: %ValidationError{key: :min, value: 14.0}
                          }
                        }
                      }}

      assert_receive {:bb, _,
                      %BB.Message{
                        payload: %BB.Parameter.Changed{new_value: 11.0, source: :rejected}
                      }}

      assert BB.Parameter.get(ParamRobot, [:limits, :min]) == {:ok, 11.0}
      assert BB.Process.whereis(ParamRobot, :param_band) == pid

      publish(ParamRobot, :param_band, %Reading{supply: %{voltage: 12.0}})
      refute_triggered(ParamRobot, :param_band)

      publish(ParamRobot, :param_band, %Reading{supply: %{voltage: 10.5}})
      assert_receive {:triggered, :param_band, %Reading{supply: %{voltage: 10.5}}}
    end
  end

  defp init_opts(bounds) do
    [
      bb: %{robot: Robot, path: [:test]},
      topic: [:sensor, :test],
      field: :value,
      allow_nil?: false,
      action: Action.command(:disarm),
      cooldown_ms: 1000
    ] ++ bounds
  end

  defp start_param_robot(_context) do
    :persistent_term.put({Notify, ParamRobot}, self())
    on_exit(fn -> :persistent_term.erase({Notify, ParamRobot}) end)
    start_supervised!(ParamRobot)
    :ok
  end

  defp set_param(controller, name, value) do
    :ok = BB.Parameter.set(ParamRobot, [:limits, name], value)
    :sys.get_state(BB.Process.whereis(ParamRobot, controller))
  end

  defp start_robot(_context) do
    :persistent_term.put({Notify, Robot}, self())
    on_exit(fn -> :persistent_term.erase({Notify, Robot}) end)
    start_supervised!(Robot)
    :ok
  end

  defp publish(robot \\ Robot, controller, payload) do
    message =
      BB.Message.new!(payload.__struct__, controller, Map.to_list(Map.from_struct(payload)))

    BB.publish(robot, [:sensor, controller], message)
  end

  defp assert_trips_then_crashes_on(controller, payload) do
    pid = BB.Process.whereis(Robot, controller)
    ref = Process.monitor(pid)

    publish(controller, payload)

    assert_receive {:DOWN, ^ref, :process, ^pid, {%Invalid.Reading{} = error, _stacktrace}},
                   @exit_timeout

    assert_received {:triggered, ^controller, _}
    error
  end

  defp refute_triggered(robot \\ Robot, controller) do
    :sys.get_state(BB.Process.whereis(robot, controller))
    refute_received {:triggered, ^controller, _}
  end
end
