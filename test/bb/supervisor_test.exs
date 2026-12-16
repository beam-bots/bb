# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.SupervisorTest do
  use ExUnit.Case, async: true
  import ExUnit.CaptureLog
  alias BB.Process, as: BBProcess
  alias BB.StateMachine.Transition

  defmodule TestSensor do
    @moduledoc """
    Test sensor GenServer for supervisor tests.
    """
    use BB.Sensor, options_schema: [frequency: [type: :pos_integer, required: false]]

    @impl BB.Sensor
    def init(opts) do
      {:ok, opts}
    end

    @impl BB.Sensor
    def handle_call(:get_state, _from, state) do
      {:reply, state, state}
    end
  end

  defmodule TestActuator do
    @moduledoc """
    Test actuator GenServer for supervisor tests.
    """
    use BB.Actuator, options_schema: [pwm_pin: [type: :pos_integer, required: false]]

    @impl BB.Actuator
    def disarm(_opts), do: :ok

    @impl BB.Actuator
    def capabilities(_opts), do: [:position_feedback]

    @impl BB.Actuator
    def init(opts) do
      {:ok, opts}
    end

    @impl BB.Actuator
    def handle_command(_message, state), do: {:noreply, state}

    @impl BB.Actuator
    def handle_call(:get_state, _from, state) do
      {:reply, state, state}
    end
  end

  describe "basic robot supervision" do
    defmodule BasicRobot do
      @moduledoc false
      use BB

      topology do
        link :base_link do
        end
      end
    end

    test "robot module has start_link/1" do
      assert function_exported?(BasicRobot, :start_link, 1)
    end

    test "robot module has child_spec/1" do
      assert function_exported?(BasicRobot, :child_spec, 1)
    end

    test "child_spec returns valid supervisor spec" do
      spec = BasicRobot.child_spec([])
      assert spec.id == BasicRobot
      assert spec.type == :supervisor
      assert {BasicRobot, :start_link, [[]]} = spec.start
    end

    test "can start the robot" do
      pid = start_supervised!(BasicRobot)
      assert is_pid(pid)
      assert Process.alive?(pid)
    end
  end

  describe "robot with sensors at all levels" do
    defmodule SensorRobot do
      @moduledoc false
      use BB

      sensors do
        sensor :camera, BB.SupervisorTest.TestSensor
      end

      topology do
        link :base_link do
          sensor :imu, {BB.SupervisorTest.TestSensor, frequency: 100}

          joint :shoulder do
            type :revolute

            sensor :encoder, BB.SupervisorTest.TestSensor

            limit do
              effort(~u(10 newton_meter))
              velocity(~u(100 degree_per_second))
            end

            link :arm do
            end
          end
        end
      end
    end

    test "sensors are registered by name" do
      start_supervised!(SensorRobot)

      camera_pid = BBProcess.whereis(SensorRobot, :camera)
      assert is_pid(camera_pid)

      imu_pid = BBProcess.whereis(SensorRobot, :imu)
      assert is_pid(imu_pid)

      encoder_pid = BBProcess.whereis(SensorRobot, :encoder)
      assert is_pid(encoder_pid)
    end

    test "sensor receives bb context in init" do
      start_supervised!(SensorRobot)

      imu_pid = BBProcess.whereis(SensorRobot, :imu)
      state = GenServer.call(imu_pid, :get_state)

      assert state[:frequency] == 100
      assert state[:bb] == %{robot: SensorRobot, path: [:base_link, :imu]}
    end
  end

  describe "start order" do
    defmodule ControllerLookupSensor do
      @moduledoc false
      use BB.Sensor

      @impl BB.Sensor
      def init(opts) do
        {:ok, %{controller: BBProcess.whereis(opts[:bb].robot, :pca9685)}}
      end

      @impl BB.Sensor
      def handle_call(:get_state, _from, state) do
        {:reply, state, state}
      end
    end

    defmodule ControllerDependentRobot do
      @moduledoc false
      use BB

      controllers do
        controller :pca9685, BB.Test.MockController
      end

      sensors do
        sensor :camera, BB.SupervisorTest.ControllerLookupSensor
      end

      topology do
        link :base_link do
        end
      end
    end

    test "robot-level controllers are running before robot-level sensors start" do
      start_supervised!(ControllerDependentRobot)

      controller_pid = BBProcess.whereis(ControllerDependentRobot, :pca9685)
      camera_pid = BBProcess.whereis(ControllerDependentRobot, :camera)

      assert %{controller: ^controller_pid} = GenServer.call(camera_pid, :get_state)
    end
  end

  describe "robot with actuators" do
    defmodule ActuatorRobot do
      @moduledoc false
      use BB

      topology do
        link :base_link do
          joint :shoulder do
            type :revolute

            actuator :motor, {BB.SupervisorTest.TestActuator, pwm_pin: 12}
            actuator :brake, BB.SupervisorTest.TestActuator

            limit do
              effort(~u(10 newton_meter))
              velocity(~u(100 degree_per_second))
            end

            link :arm do
            end
          end
        end
      end
    end

    test "actuators are registered by name" do
      start_supervised!(ActuatorRobot)

      motor_pid = BBProcess.whereis(ActuatorRobot, :motor)
      assert is_pid(motor_pid)

      brake_pid = BBProcess.whereis(ActuatorRobot, :brake)
      assert is_pid(brake_pid)
    end

    test "actuator receives bb context and user options in init" do
      start_supervised!(ActuatorRobot)

      motor_pid = BBProcess.whereis(ActuatorRobot, :motor)
      state = GenServer.call(motor_pid, :get_state)

      assert state[:pwm_pin] == 12
      assert state[:bb] == %{robot: ActuatorRobot, path: [:base_link, :shoulder, :motor]}
    end
  end

  describe "nested robot topology" do
    defmodule NestedRobot do
      @moduledoc false
      use BB

      topology do
        link :base do
          joint :shoulder do
            type :revolute
            actuator :shoulder_motor, BB.SupervisorTest.TestActuator

            limit do
              effort(~u(10 newton_meter))
              velocity(~u(100 degree_per_second))
            end

            link :upper_arm do
              joint :elbow do
                type :revolute
                actuator :elbow_motor, BB.SupervisorTest.TestActuator

                limit do
                  effort(~u(5 newton_meter))
                  velocity(~u(90 degree_per_second))
                end

                link :forearm do
                  joint :wrist do
                    type :revolute
                    actuator :wrist_motor, BB.SupervisorTest.TestActuator

                    limit do
                      effort(~u(2 newton_meter))
                      velocity(~u(120 degree_per_second))
                    end

                    link :hand do
                    end
                  end
                end
              end
            end
          end
        end
      end
    end

    test "deeply nested actuators are registered by name" do
      start_supervised!(NestedRobot)

      shoulder_pid = BBProcess.whereis(NestedRobot, :shoulder_motor)
      assert is_pid(shoulder_pid)

      elbow_pid = BBProcess.whereis(NestedRobot, :elbow_motor)
      assert is_pid(elbow_pid)

      wrist_pid = BBProcess.whereis(NestedRobot, :wrist_motor)
      assert is_pid(wrist_pid)
    end
  end

  describe "via tuple" do
    test "via/2 returns correct via tuple" do
      via = BBProcess.via(SomeRobot, :motor)

      assert {:via, Registry, {SomeRobot.Registry, :motor}} = via
    end
  end

  describe "process lookup" do
    defmodule LookupRobot do
      @moduledoc false
      use BB

      topology do
        link :base do
          sensor :test_sensor, BB.SupervisorTest.TestSensor
        end
      end
    end

    test "whereis returns pid for existing process" do
      start_supervised!(LookupRobot)

      sensor_pid = BBProcess.whereis(LookupRobot, :test_sensor)
      assert is_pid(sensor_pid)
    end

    test "whereis returns :undefined for non-existent name" do
      start_supervised!(LookupRobot)

      result = BBProcess.whereis(LookupRobot, :nonexistent)
      assert result == :undefined
    end
  end

  describe "topology giving up" do
    defmodule GivingUpRobot do
      @moduledoc false
      use BB

      settings do
        # Give up the first time a hardware subtree fails, so the test does not
        # have to flap one to exhaust a budget.
        topology_max_restarts 0
      end

      topology do
        link :base_link do
        end
      end
    end

    setup do
      root = start_supervised!(GivingUpRobot)
      BB.PubSub.subscribe(GivingUpRobot, [:state_machine])
      topology = BBProcess.whereis(GivingUpRobot, BB.TopologySupervisor)
      topology_ref = Process.monitor(topology)

      Supervisor.which_children(topology)
      |> Enum.find_value(fn {_id, pid, _type, _mods} -> if is_pid(pid), do: pid end)
      |> Process.exit(:kill)

      assert_receive {:DOWN, ^topology_ref, :process, ^topology, _reason}, 1_000

      %{root: root}
    end

    test "the hardware subtree stays down rather than restarting into the same failure", %{
      root: root
    } do
      assert {BB.TopologySupervisor, :undefined, :supervisor, _modules} =
               root
               |> Supervisor.which_children()
               |> List.keyfind(BB.TopologySupervisor, 0)

      assert Process.alive?(root)
    end

    test "the root survives, so the robot is still there to say it faulted", %{root: root} do
      assert_receive {:bb, [:state_machine], %BB.Message{payload: %Transition{to: :error}}},
                     1_000

      assert Process.alive?(root)
      assert BB.Safety.state(GivingUpRobot) == :error
    end

    test "the child spec is kept, so acknowledging the fault can start it again" do
      assert {:ok, child} = Supervisor.restart_child(GivingUpRobot, BB.TopologySupervisor)
      assert BBProcess.whereis(GivingUpRobot, BB.TopologySupervisor) == child
    end
  end

  describe "cancel timeout" do
    defmodule CancellingRobot do
      @moduledoc false
      use BB

      topology do
        link :base_link do
        end
      end
    end

    test "can be as long as #{BB.Command.max_cancel_timeout()} milliseconds" do
      start_supervised!({CancellingRobot, cancel_timeout: BB.Command.max_cancel_timeout()})
    end

    for timeout <- [:infinity, 5_000, BB.Command.max_cancel_timeout() + 1, 0] do
      test "can't be #{inspect(timeout)}" do
        capture_log(fn ->
          assert {:error,
                  {{:shutdown,
                    {:failed_to_start_child, BB.Robot.Runtime,
                     {%ArgumentError{message: message}, _stacktrace}}}, _child}} =
                   start_supervised({CancellingRobot, cancel_timeout: unquote(timeout)})

          assert message =~ "at most #{BB.Command.max_cancel_timeout()} milliseconds"
        end)
      end
    end
  end
end
