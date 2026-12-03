# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Safety.DisarmRegistrationTest do
  @moduledoc """
  Arming is refused while a running component implements `disarm/1` but has
  not registered it, because nothing else would ever call it.
  """
  use ExUnit.Case, async: true

  alias BB.Error.Safety.DisarmNotRegistered

  defmodule UnregisteredActuator do
    @moduledoc false
    use BB.Actuator, options_schema: []

    @impl BB.Actuator
    def disarm(_opts), do: :ok

    @impl BB.Actuator
    def capabilities(_opts), do: [:position_feedback]

    @impl BB.Actuator
    def init(_opts), do: {:ok, %{}}

    @impl BB.Actuator
    def handle_command(_message, state), do: {:noreply, state}
  end

  # Registers from `handle_continue/2`, which waits until the test sends it
  # `:release`, so the test decides when registration happens.
  defmodule ContinuingActuator do
    @moduledoc false
    use BB.Actuator, options_schema: []

    @impl BB.Actuator
    def disarm(_opts), do: :ok

    @impl BB.Actuator
    def capabilities(_opts), do: [:position_feedback]

    @impl BB.Actuator
    def init(opts) do
      bb = Keyword.fetch!(opts, :bb)
      {:ok, %{bb: bb}, {:continue, :register}}
    end

    @impl BB.Actuator
    def handle_continue(:register, state) do
      send(:persistent_term.get({__MODULE__, state.bb.robot}), {:continuing, self()})

      receive do
        :release -> :ok
      end

      BB.Safety.register(__MODULE__, robot: state.bb.robot, path: state.bb.path)
      {:noreply, state}
    end

    @impl BB.Actuator
    def handle_command(_message, state), do: {:noreply, state}
  end

  defmodule UnregisteredSensor do
    @moduledoc false
    use BB.Sensor

    @impl BB.Sensor
    def disarm(_opts), do: :ok

    @impl BB.Sensor
    def init(_opts), do: {:ok, %{}}
  end

  defmodule UnregisteredController do
    @moduledoc false
    use BB.Controller

    @impl BB.Controller
    def disarm(_opts), do: :ok

    @impl BB.Controller
    def init(_opts), do: {:ok, %{}}
  end

  defmodule PassiveSensor do
    @moduledoc false
    use BB.Sensor

    @impl BB.Sensor
    def init(_opts), do: {:ok, %{}}
  end

  defmodule PassiveController do
    @moduledoc false
    use BB.Controller

    @impl BB.Controller
    def init(_opts), do: {:ok, %{}}
  end

  defmodule UnregisteredActuatorRobot do
    @moduledoc false
    use BB
    import BB.Unit

    topology do
      link :base do
        joint :joint1 do
          type :revolute
          actuator :motor, UnregisteredActuator

          limit do
            effort(~u(10 newton_meter))
            velocity(~u(100 degree_per_second))
          end

          link :child
        end
      end
    end
  end

  defmodule ArmCommandRobot do
    @moduledoc false
    use BB
    import BB.Unit

    commands do
      command :arm do
        handler BB.Command.Arm
        allowed_states [:disarmed]
      end
    end

    topology do
      link :base do
        joint :joint1 do
          type :revolute
          actuator :motor, UnregisteredActuator

          limit do
            effort(~u(10 newton_meter))
            velocity(~u(100 degree_per_second))
          end

          link :child
        end
      end
    end
  end

  defmodule ContinuingActuatorRobot do
    @moduledoc false
    use BB
    import BB.Unit

    topology do
      link :base do
        joint :joint1 do
          type :revolute
          actuator :motor, ContinuingActuator

          limit do
            effort(~u(10 newton_meter))
            velocity(~u(100 degree_per_second))
          end

          link :child
        end
      end
    end
  end

  defmodule UnregisteredSensorRobot do
    @moduledoc false
    use BB

    sensors do
      sensor :lidar, UnregisteredSensor
    end

    topology do
      link :base
    end
  end

  defmodule UnregisteredControllerRobot do
    @moduledoc false
    use BB

    controllers do
      controller :bus, UnregisteredController
    end

    topology do
      link :base
    end
  end

  defmodule PassiveComponentsRobot do
    @moduledoc false
    use BB

    sensors do
      sensor :thermometer, PassiveSensor
    end

    controllers do
      controller :logger, PassiveController
    end

    topology do
      link :base
    end
  end

  defmodule OmittedInSimulationRobot do
    @moduledoc false
    use BB

    controllers do
      controller :bus, UnregisteredController, simulation: :omit
    end

    topology do
      link :base
    end
  end

  defmodule MockedInSimulationRobot do
    @moduledoc false
    use BB

    controllers do
      controller :bus, UnregisteredController, simulation: :mock
    end

    topology do
      link :base
    end
  end

  defmodule StartedInSimulationRobot do
    @moduledoc false
    use BB

    controllers do
      controller :bus, UnregisteredController, simulation: :start
    end

    topology do
      link :base
    end
  end

  @motor [:base, :joint1, :motor]

  describe "a component that implements disarm/1 without registering it" do
    test "an actuator stops the robot arming, naming it" do
      start_supervised!(UnregisteredActuatorRobot)

      assert {:error,
              %DisarmNotRegistered{
                robot: UnregisteredActuatorRobot,
                components: [{@motor, UnregisteredActuator}]
              } = error} = BB.Safety.arm(UnregisteredActuatorRobot)

      assert Exception.message(error) =~ "base.joint1.motor"
      assert Exception.message(error) =~ inspect(UnregisteredActuator)
      assert_stays_disarmed(UnregisteredActuatorRobot)
    end

    test "the robot's arm command is refused too" do
      start_supervised!(ArmCommandRobot)

      {:ok, command} = ArmCommandRobot.arm()

      assert {:error, %DisarmNotRegistered{components: [{@motor, UnregisteredActuator}]}} =
               BB.Command.await(command)

      assert {:error, %DisarmNotRegistered{}} = BB.Safety.arm(ArmCommandRobot)
      assert_stays_disarmed(ArmCommandRobot)
    end

    test "a sensor stops the robot arming" do
      start_supervised!(UnregisteredSensorRobot)

      assert {:error, %DisarmNotRegistered{components: [{[:lidar], UnregisteredSensor}]}} =
               BB.Safety.arm(UnregisteredSensorRobot)

      assert_stays_disarmed(UnregisteredSensorRobot)
    end

    test "a controller stops the robot arming" do
      start_supervised!(UnregisteredControllerRobot)

      assert {:error, %DisarmNotRegistered{components: [{[:bus], UnregisteredController}]}} =
               BB.Safety.arm(UnregisteredControllerRobot)

      assert_stays_disarmed(UnregisteredControllerRobot)
    end
  end

  describe "components that are not checked" do
    test "sensors and controllers without disarm/1 need not register" do
      start_supervised!(PassiveComponentsRobot)

      assert :ok = BB.Safety.arm(PassiveComponentsRobot)
    end

    test "a controller left out of a simulation" do
      start_supervised!({OmittedInSimulationRobot, simulation: :kinematic})

      assert :ok = BB.Safety.arm(OmittedInSimulationRobot)
    end

    test "a controller replaced by BB.Sim.Controller in a simulation" do
      start_supervised!({MockedInSimulationRobot, simulation: :kinematic})

      assert :ok = BB.Safety.arm(MockedInSimulationRobot)
    end
  end

  describe "simulation" do
    test "the simulated actuator registers in place of one that doesn't" do
      start_supervised!({UnregisteredActuatorRobot, simulation: :kinematic})

      assert :ok = BB.Safety.arm(UnregisteredActuatorRobot)
    end

    test "a controller started in a simulation is checked like any other" do
      start_supervised!({StartedInSimulationRobot, simulation: :kinematic})

      assert {:error, %DisarmNotRegistered{components: [{[:bus], UnregisteredController}]}} =
               BB.Safety.arm(StartedInSimulationRobot)
    end
  end

  describe "a component that registers from handle_continue/2" do
    setup do
      :persistent_term.put({ContinuingActuator, ContinuingActuatorRobot}, self())
      on_exit(fn -> :persistent_term.erase({ContinuingActuator, ContinuingActuatorRobot}) end)
    end

    test "is waited for rather than refused when arming straight after starting" do
      start_supervised!(ContinuingActuatorRobot)
      assert_receive {:continuing, actuator}

      # Told when the arm reaches the actuator, so the test knows the arm
      # began while the actuator had still not registered.
      :erlang.trace(actuator, true, [:receive])
      arm = Task.async(fn -> BB.Safety.arm(ContinuingActuatorRobot) end)
      assert_receive {:trace, ^actuator, :receive, {:system, _from, :get_state}}

      send(actuator, :release)

      assert :ok = Task.await(arm)
      assert BB.Safety.armed?(ContinuingActuatorRobot)
    end
  end

  defp assert_stays_disarmed(robot) do
    assert BB.Safety.state(robot) == :disarmed
    assert BB.Safety.epoch(robot) == :error
  end
end
