# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Parameter.StartRefusalTest do
  @moduledoc """
  A component refusing the parameter values it is started with falls back on
  the parameters' declared defaults, once.
  """
  use ExUnit.Case, async: false

  import BB.Unit

  alias BB.Message
  alias BB.Parameter
  alias BB.Parameter.Changed
  alias BB.Parameter.Rejected
  alias BB.Robot.Runtime
  alias BB.Server.ParamResolution
  alias Spark.Options.ValidationError

  @speed [:tuning, :speed]
  @gain [:tuning, :gain]
  @undefaulted [:tuning, :undefaulted]
  @velocity [:tuning, :velocity]

  defmodule Robot do
    @moduledoc false
    use BB

    parameters do
      group :tuning do
        param :speed, type: :integer, default: 1
        param :gain, type: :integer, default: 1
        param :undefaulted, type: :integer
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
                speed: param([:tuning, :speed]), gain: param([:tuning, :gain]), refuse: [13]} do
          estimator :refusing_estimator,
                    {BB.Test.Refusing.Estimator, speed: param([:tuning, :speed]), refuse: [16]}
        end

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

  defmodule TransmissionRobot do
    @moduledoc false
    use BB

    alias BB.Parameter.StartRefusalTest

    parameters do
      group :tx do
        param :sensor_speed, type: :integer, default: 1
        param :sensor_reduction, type: :float, default: 50.0
        param :actuator_speed, type: :integer, default: 1
        param :actuator_reduction, type: :float, default: 50.0
      end
    end

    topology do
      link :base do
        joint :shoulder do
          type :revolute

          limit do
            effort(~u(10 newton_meter))
            velocity(~u(180 degree_per_second))
          end

          sensor :encoder,
                 {BB.Test.Refusing.Sensor,
                  speed: param([:tx, :sensor_speed]),
                  refuse_profile: &StartRefusalTest.large_reduction?/1} do
            transmission do
              reduction(param([:tx, :sensor_reduction]))
            end
          end

          actuator :motor,
                   {BB.Test.Refusing.Actuator,
                    speed: param([:tx, :actuator_speed]),
                    refuse_profile: &StartRefusalTest.large_reduction?/1} do
            transmission do
              reduction(param([:tx, :actuator_reduction]))
            end
          end

          link :arm
        end
      end
    end
  end

  defmodule SharedTransmissionRobot do
    @moduledoc false
    use BB

    parameters do
      group :shared do
        param :sensor_speed, type: :integer, default: 1
        param :imu_speed, type: :integer, default: 1
        param :tuner_speed, type: :integer, default: 1
        param :reduction, type: :float, default: 50.0
      end
    end

    topology do
      link :base do
        sensor :imu,
               {BB.Test.Refusing.Sensor,
                speed: param([:shared, :imu_speed]),
                reduction: param([:shared, :reduction]),
                refuse: [13],
                stop_on: [13]}

        joint :shoulder do
          type :revolute

          limit do
            effort(~u(10 newton_meter))
            velocity(~u(180 degree_per_second))
          end

          sensor :encoder,
                 {BB.Test.Refusing.Sensor,
                  speed: param([:shared, :sensor_speed]), refuse: [13], stop_on: [13]} do
            transmission do
              reduction(param([:shared, :reduction]))
            end
          end

          actuator :motor, {BB.Test.Refusing.Actuator, speed: 1} do
            transmission do
              reduction(param([:shared, :reduction]))
            end
          end

          link :arm
        end
      end
    end

    controllers do
      controller :tuner,
                 {BB.Test.Refusing.Controller,
                  speed: param([:shared, :tuner_speed]),
                  reduction: param([:shared, :reduction]),
                  refuse: [13],
                  stop_on: [13]}
    end
  end

  defmodule ParameterOnlyRobot do
    @moduledoc false
    use BB

    parameters do
      group :tuning do
        param :speed, type: :integer, default: 1
        param :gain, type: :integer, default: 1
        param :undefaulted, type: :integer

        param :velocity,
          type: {:unit, :degree_per_second},
          default: ~u(180 degree_per_second)
      end
    end

    topology do
      link :base do
        joint :shoulder do
          type :revolute

          limit do
            effort(~u(10 newton_meter))
            velocity(param([:tuning, :velocity]))
          end

          link :arm
        end
      end
    end
  end

  setup do
    test_pid = self()
    handler_id = {__MODULE__, make_ref()}

    :telemetry.attach(
      handler_id,
      [:bb, :parameter, :rejected],
      fn _event, _measurements, metadata, _ -> send(test_pid, {:rejected, metadata}) end,
      nil
    )

    on_exit(fn -> :telemetry.detach(handler_id) end)
  end

  describe "a component refusing its start-up values" do
    for {name, value} <- [
          refusing_sensor: 13,
          refusing_actuator: 14,
          refusing_controller: 15,
          refusing_estimator: 16
        ] do
      test "starts #{name} on the declared defaults" do
        name = unquote(name)
        value = unquote(value)

        start_supervised!({Robot, params: [tuning: [speed: value]]})

        assert_receive {:rejected, %{path: @speed, component: component, reason: :unsupported}}
        assert List.last(component) == name

        state = :sys.get_state(BB.Process.whereis(Robot, name))
        assert state.user_state.speed == 1
        assert state.user_state.speeds == [1]
        assert Parameter.get(Robot, @speed) == {:ok, 1}
      end
    end

    test "subscribes an actuator started on the defaults to its commands once" do
      start_supervised!({Robot, params: [tuning: [speed: 14]]})

      assert_receive {:rejected, %{component: [_, _, :refusing_actuator]}}

      pid = BB.Process.whereis(Robot, :refusing_actuator)
      state = :sys.get_state(pid)

      assert [{^pid, _message_types}] = BB.PubSub.subscribers(Robot, state.command_topic)
    end

    test "starts a command on the declared defaults" do
      start_supervised!(Robot)
      BB.subscribe(Robot, [:param_rejected])
      BB.subscribe(Robot, [:param | @speed])
      :ok = Parameter.set(Robot, @speed, 17)

      {:ok, pid} = Runtime.execute(Robot, :refusing, %{})

      assert_receive {:bb, _,
                      %Message{payload: %Rejected{value: 17, component: BB.Test.Refusing.Command}}}

      assert_receive {:bb, _, %Message{payload: %Changed{source: :rejected, new_value: 1}}}

      state = :sys.get_state(pid)
      assert state.user_state.speed == 1
      assert Parameter.get(Robot, @speed) == {:ok, 1}
    end

    test "starts on the declared defaults when a value fails its options schema" do
      start_supervised!({Robot, params: [tuning: [gain: -1]]})

      assert_receive {:rejected,
                      %{
                        path: @gain,
                        component: [:base, :refusing_sensor],
                        reason: %Spark.Options.ValidationError{}
                      }}

      state = :sys.get_state(BB.Process.whereis(Robot, :refusing_sensor))
      assert state.user_state.gain == 1
      assert Parameter.get(Robot, @gain) == {:ok, 1}
    end
  end

  describe "a sensor or actuator refusing its start-up transmission" do
    for {name, speed, reduction} <- [
          {:encoder, [:tx, :sensor_speed], [:tx, :sensor_reduction]},
          {:motor, [:tx, :actuator_speed], [:tx, :actuator_reduction]}
        ] do
      test "reports #{name}'s transmission parameters and stops without putting them back" do
        speed = unquote(speed)
        reduction = unquote(reduction)
        [_group, speed_key] = speed
        [_group, reduction_key] = reduction

        assert {:error, _reason} =
                 start_supervised(
                   {TransmissionRobot, params: [tx: [{speed_key, 7}, {reduction_key, 100.0}]]}
                 )

        assert_receive {:rejected, %{path: ^reduction, component: component}}
        assert List.last(component) == unquote(name)
        assert_receive {:rejected, %{path: ^speed}}
        assert_receive {:rejected, %{path: ^reduction, component: ^component}}
      end
    end
  end

  describe "a sensor restarted while armed refusing an option" do
    setup do
      start_supervised!({SharedTransmissionRobot, params: [shared: [reduction: 100.0]]})
      :ok = BB.Safety.arm(SharedTransmissionRobot)
      BB.subscribe(SharedTransmissionRobot, [:param])
      BB.subscribe(SharedTransmissionRobot, [:param_rejected])
      :ok
    end

    test "leaves the transmission it shares with the actuator alone" do
      reduction = [:shared, :reduction]
      speed = [:shared, :sensor_speed]
      encoder = BB.Process.whereis(SharedTransmissionRobot, :encoder)
      ref = Process.monitor(encoder)

      :ok = Parameter.set(SharedTransmissionRobot, speed, 13)

      assert_receive {:DOWN, ^ref, :process, ^encoder, :reconfigure}, 1_000

      assert_receive {:bb, [:param_rejected | ^reduction],
                      %Message{payload: %Rejected{value: 100.0}}},
                     1_000

      assert_receive {:bb, [:param | ^speed],
                      %Message{payload: %Changed{new_value: 1, source: :rejected}}},
                     1_000

      :sys.get_state(Runtime.via(SharedTransmissionRobot))
      refute_received {:bb, [:param | ^reduction], _}

      assert BB.Safety.state(SharedTransmissionRobot) == :armed
      assert Parameter.get(SharedTransmissionRobot, reduction) == {:ok, 100.0}

      for name <- [:encoder, :motor] do
        state = :sys.get_state(BB.Process.whereis(SharedTransmissionRobot, name))
        assert state.transmission.reduction == 100.0
      end
    end
  end

  describe "a component off the joint restarted while armed refusing an option" do
    setup do
      start_supervised!({SharedTransmissionRobot, params: [shared: [reduction: 100.0]]})
      :ok = BB.Safety.arm(SharedTransmissionRobot)
      BB.subscribe(SharedTransmissionRobot, [:param])
      BB.subscribe(SharedTransmissionRobot, [:param_rejected])
      :ok
    end

    for {name, speed} <- [imu: [:shared, :imu_speed], tuner: [:shared, :tuner_speed]] do
      test "leaves the joint transmission #{name} takes as an option alone" do
        name = unquote(name)
        speed = unquote(speed)
        reduction = [:shared, :reduction]
        pid = BB.Process.whereis(SharedTransmissionRobot, name)
        ref = Process.monitor(pid)

        :ok = Parameter.set(SharedTransmissionRobot, speed, 13)

        assert_receive {:DOWN, ^ref, :process, ^pid, :reconfigure}, 1_000

        assert_receive {:bb, [:param_rejected | ^reduction],
                        %Message{payload: %Rejected{value: 100.0}}},
                       1_000

        assert_receive {:bb, [:param | ^speed],
                        %Message{payload: %Changed{new_value: 1, source: :rejected}}},
                       1_000

        :sys.get_state(Runtime.via(SharedTransmissionRobot))
        refute_received {:bb, [:param | ^reduction], _}

        assert BB.Safety.state(SharedTransmissionRobot) == :armed
        assert Parameter.get(SharedTransmissionRobot, reduction) == {:ok, 100.0}

        for attachment <- [:encoder, :motor] do
          state = :sys.get_state(BB.Process.whereis(SharedTransmissionRobot, attachment))
          assert state.transmission.reduction == 100.0
        end

        state = :sys.get_state(BB.Process.whereis(SharedTransmissionRobot, name))
        assert state.user_state.speed == 1
      end
    end
  end

  describe "ParamResolution.init_with_fallback/5" do
    setup do
      start_supervised!(ParameterOnlyRobot)
      BB.subscribe(ParameterOnlyRobot, [:param_rejected])
      BB.subscribe(ParameterOnlyRobot, [:param])
      :ok
    end

    test "starts once when the values are taken" do
      values = %{@speed => 1}

      assert {:ok, :started} = start(values, fn _values -> {:ok, :started} end)

      assert_received {:attempt, ^values}
      refute_received {:attempt, _}
      refute_received {:rejected, _}
    end

    test "reports every value, puts back those with another default and starts on the defaults" do
      :ok = Parameter.set(ParameterOnlyRobot, @speed, 13)
      :ok = Parameter.set(ParameterOnlyRobot, @undefaulted, 7)
      values = %{@speed => 13, @gain => 1, @undefaulted => 7}

      assert {:ok, :started} =
               start(values, fn
                 %{@speed => 13} -> {:error, :unsupported}
                 _defaults -> {:ok, :started}
               end)

      assert_received {:attempt, ^values}
      assert_received {:attempt, %{@speed => 1, @gain => 1, @undefaulted => 7}}

      for {path, value} <- values do
        assert_receive {:bb, [:param_rejected | ^path],
                        %Message{payload: %Rejected{value: ^value}}}
      end

      assert_receive {:bb, [:param | @speed],
                      %Message{payload: %Changed{old_value: 13, new_value: 1, source: :rejected}}}

      assert Parameter.get(ParameterOnlyRobot, @speed) == {:ok, 1}
      assert Parameter.get(ParameterOnlyRobot, @undefaulted) == {:ok, 7}
      refute_received {:bb, [:param | @gain], %Message{payload: %Changed{source: :rejected}}}

      refute_received {:bb, [:param | @undefaulted],
                       %Message{payload: %Changed{source: :rejected}}}
    end

    test "stops when the defaults are refused too" do
      :ok = Parameter.set(ParameterOnlyRobot, @speed, 13)

      assert {:stop, :still_unsupported} =
               start(%{@speed => 13}, fn
                 %{@speed => 13} -> {:error, :unsupported}
                 _defaults -> {:error, :still_unsupported}
               end)

      assert_receive {:rejected, %{path: @speed, reason: :unsupported}}
      assert_receive {:rejected, %{path: @speed, reason: :still_unsupported}}

      assert_receive {:bb, [:param_rejected | @speed],
                      %Message{payload: %Rejected{value: 1, error: %{reason: :still_unsupported}}}}

      assert Parameter.get(ParameterOnlyRobot, @speed) == {:ok, 1}
    end

    test "reports a value the topology reads but never puts it back" do
      velocity = ~u(90 degree_per_second)
      :ok = Parameter.set(ParameterOnlyRobot, @speed, 13)
      :ok = Parameter.set(ParameterOnlyRobot, @velocity, velocity)
      values = %{@speed => 13, @velocity => velocity}

      assert {:ok, :started} =
               start(values, fn
                 %{@speed => 13} -> {:error, :unsupported}
                 _defaults -> {:ok, :started}
               end)

      assert_received {:attempt, ^values}
      assert_received {:attempt, %{@speed => 1, @velocity => ^velocity}}

      assert_receive {:bb, [:param_rejected | @velocity],
                      %Message{payload: %Rejected{value: ^velocity}}}

      assert_receive {:bb, [:param | @speed],
                      %Message{payload: %Changed{new_value: 1, source: :rejected}}}

      :sys.get_state(Runtime.via(ParameterOnlyRobot))

      refute_received {:bb, [:param | @velocity], %Message{payload: %Changed{source: :rejected}}}

      assert Parameter.get(ParameterOnlyRobot, @velocity) == {:ok, velocity}
    end

    test "stops without trying again when only values the topology reads have another default" do
      velocity = ~u(90 degree_per_second)
      :ok = Parameter.set(ParameterOnlyRobot, @velocity, velocity)
      values = %{@speed => 1, @velocity => velocity}

      assert {:stop, :unsupported} = start(values, fn _values -> {:error, :unsupported} end)

      assert_received {:attempt, ^values}
      refute_received {:attempt, _}
      assert_receive {:rejected, %{path: @velocity}}
      :sys.get_state(Runtime.via(ParameterOnlyRobot))
      assert Parameter.get(ParameterOnlyRobot, @velocity) == {:ok, velocity}
    end

    test "stops without trying again when no value has another default" do
      values = %{@speed => 1, @undefaulted => nil}

      assert {:stop, :unsupported} = start(values, fn _values -> {:error, :unsupported} end)

      assert_received {:attempt, ^values}
      refute_received {:attempt, _}
      assert_receive {:rejected, %{path: @speed}}
      assert_receive {:rejected, %{path: @undefaulted}}
    end

    test "puts back only the parameter behind an option that fails the schema" do
      :ok = Parameter.set(ParameterOnlyRobot, @speed, 13)
      :ok = Parameter.set(ParameterOnlyRobot, @gain, 5)
      values = %{@speed => 13, @gain => 5}

      assert {:ok, :started} =
               start(values, fn
                 %{@speed => 13} -> {:error, invalid(:speed)}
                 _defaults -> {:ok, :started}
               end)

      assert_received {:attempt, ^values}
      assert_received {:attempt, %{@speed => 1, @gain => 5}}

      assert_receive {:bb, [:param | @speed],
                      %Message{payload: %Changed{new_value: 1, source: :rejected}}}

      assert_received {:bb, [:param_rejected | @speed], %Message{payload: %Rejected{value: 13}}}
      refute_received {:bb, [:param_rejected | @gain], _}
      assert Parameter.get(ParameterOnlyRobot, @gain) == {:ok, 5}
    end

    test "takes a nested option's failure as its top-level option's" do
      :ok = Parameter.set(ParameterOnlyRobot, @speed, 13)

      assert {:ok, :started} =
               start(%{@speed => 13, @gain => 1}, fn
                 %{@speed => 13} -> {:error, invalid(:inner, [:speed])}
                 _defaults -> {:ok, :started}
               end)

      assert_receive {:bb, [:param_rejected | @speed], %Message{payload: %Rejected{value: 13}}}
      assert Parameter.get(ParameterOnlyRobot, @speed) == {:ok, 1}
    end

    test "stops on an option no parameter sets, leaving every parameter alone" do
      :ok = Parameter.set(ParameterOnlyRobot, @speed, 13)
      error = invalid(:static)

      assert {:stop, ^error} = start(%{@speed => 13}, fn _values -> {:error, error} end)

      assert_received {:attempt, _}
      refute_received {:attempt, _}
      refute_received {:rejected, _}
      assert Parameter.get(ParameterOnlyRobot, @speed) == {:ok, 13}
    end

    test "stops with the reason when the component takes no parameters" do
      assert {:stop, :unsupported} = start(%{}, fn _values -> {:error, :unsupported} end)
      refute_received {:rejected, _}
    end
  end

  # The joint's velocity limit is half a turn a second, which the transmission
  # multiplies by its reduction.
  def large_reduction?(%BB.Sensor.SensorProfile{transmission: %{reduction: reduction}}),
    do: reduction > 75

  def large_reduction?(%BB.Actuator.MotorProfile{motor_velocity_limit: limit}),
    do: limit > 75 * :math.pi()

  # Each parameter sets the option named after the last element of its path.
  defp start(values, attempt) do
    test_pid = self()
    subscriptions = Map.new(values, fn {path, _value} -> {path, List.last(path)} end)

    ParamResolution.init_with_fallback(
      ParameterOnlyRobot,
      [:base, :fake],
      subscriptions,
      values,
      fn values ->
        send(test_pid, {:attempt, values})
        attempt.(values)
      end
    )
  end

  defp invalid(key, keys_path \\ []) do
    %ValidationError{key: key, keys_path: keys_path, message: "invalid #{inspect(key)}"}
  end
end
