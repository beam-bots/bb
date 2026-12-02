# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Safety.DisarmFailurePathsTest do
  @moduledoc """
  Disarm callbacks have to run when things have already gone wrong: after the
  component that registered them has crashed, after the topology supervisor
  has given up, and when the robot stops.

  Runs synchronously because it shares the global `BB.Safety.Controller`.
  """
  use ExUnit.Case, async: false

  alias BB.StateMachine.Transition

  defmodule ReportingActuator do
    @moduledoc """
    Registers with the safety system with its own pid as an `:incarnation`
    option, so a test can tell which registration a `disarm/1` ran with.

    It reports to the test process stored under `{__MODULE__, robot}` in
    `:persistent_term`:

    - `{:actuator_init, path, pid}` when it starts. With `hold_init: true` in
      that entry it then waits for `:proceed` before registering, so a test can
      hold a restart open between the crash and the re-registration.
    - `{:disarmed, path, incarnation}` from `disarm/1`.
    """
    use BB.Actuator

    @impl BB.Actuator
    def capabilities(_opts), do: [:position_feedback]

    @impl BB.Actuator
    def disarm(opts) do
      %{test: test} = :persistent_term.get({__MODULE__, opts[:robot]})
      send(test, {:disarmed, opts[:path], opts[:incarnation]})
      :ok
    end

    @impl BB.Actuator
    def init(opts) do
      bb = Keyword.fetch!(opts, :bb)
      %{test: test} = config = :persistent_term.get({__MODULE__, bb.robot})

      send(test, {:actuator_init, bb.path, self()})

      if config[:hold_init] do
        receive do
          :proceed -> :ok
        end
      end

      BB.Safety.register(__MODULE__,
        robot: bb.robot,
        path: bb.path,
        opts: [robot: bb.robot, path: bb.path, incarnation: self()]
      )

      {:ok, %{}}
    end

    @impl BB.Actuator
    def handle_command(_message, state), do: {:noreply, state}
  end

  defmodule TwoActuatorRobot do
    @moduledoc false
    use BB
    import BB.Unit

    settings do
      topology_max_restarts 0
    end

    topology do
      link :base do
        joint :shoulder do
          type :revolute
          actuator :shoulder_servo, BB.Safety.DisarmFailurePathsTest.ReportingActuator

          limit do
            effort(~u(10 newton_meter))
            velocity(~u(100 degree_per_second))
          end

          link :upper_arm do
            joint :elbow do
              type :revolute
              actuator :elbow_servo, BB.Safety.DisarmFailurePathsTest.ReportingActuator

              limit do
                effort(~u(10 newton_meter))
                velocity(~u(100 degree_per_second))
              end

              link :forearm
            end
          end
        end
      end
    end
  end

  @shoulder [:base, :shoulder, :shoulder_servo]
  @elbow [:base, :shoulder, :upper_arm, :elbow, :elbow_servo]

  describe "a handler that has crashed" do
    setup do
      start_robot(TwoActuatorRobot)
    end

    test "is still disarmed while its replacement has not registered yet", %{shoulder: first} do
      :ok = BB.Safety.arm(TwoActuatorRobot)
      hold_init(TwoActuatorRobot)

      Process.exit(first, :kill)
      assert_receive {:actuator_init, @shoulder, second}

      # The controller has handled the dead handler's :DOWN before the disarm.
      :sys.get_state(BB.Safety.Controller)

      result = BB.Safety.disarm(TwoActuatorRobot)
      send(second, :proceed)

      assert result == :ok
      assert_receive {:disarmed, @shoulder, ^first}
      assert_receive {:disarmed, @elbow, _elbow}
    end

    test "is disarmed exactly once, with its replacement's options, after it restarts",
         %{shoulder: first} do
      :ok = BB.Safety.arm(TwoActuatorRobot)

      Process.exit(first, :kill)
      assert_receive {:actuator_init, @shoulder, second}
      :sys.get_state(second)
      :sys.get_state(BB.Safety.Controller)

      assert :ok = BB.Safety.disarm(TwoActuatorRobot)

      assert_receive {:disarmed, @shoulder, ^second}
      refute_received {:disarmed, @shoulder, _}
    end
  end

  describe "the topology supervisor giving up" do
    setup do
      start_robot(TwoActuatorRobot)
    end

    test "disarms every handler it took down with it", %{shoulder: shoulder, elbow: elbow} do
      :ok = BB.Safety.arm(TwoActuatorRobot)
      BB.PubSub.subscribe(TwoActuatorRobot, [:state_machine])

      exhaust_topology(TwoActuatorRobot)

      assert_receive {:bb, [:state_machine],
                      %BB.Message{payload: %Transition{from: :armed, to: :error}}}

      assert_receive {:disarmed, @shoulder, ^shoulder}
      assert_receive {:disarmed, @elbow, ^elbow}
    end
  end

  describe "the robot stopping while armed" do
    setup do
      start_robot(TwoActuatorRobot)
    end

    test "disarms every handler", %{shoulder: shoulder, elbow: elbow} do
      :ok = BB.Safety.arm(TwoActuatorRobot)

      stop_supervised!(TwoActuatorRobot)

      assert_receive {:disarmed, @shoulder, ^shoulder}
      assert_receive {:disarmed, @elbow, ^elbow}
    end
  end

  defp start_robot(robot) do
    :persistent_term.put({ReportingActuator, robot}, %{test: self(), hold_init: false})
    start_supervised!(robot)

    assert_receive {:actuator_init, @shoulder, shoulder}
    assert_receive {:actuator_init, @elbow, elbow}
    %{shoulder: shoulder, elbow: elbow}
  end

  defp hold_init(robot) do
    :persistent_term.put({ReportingActuator, robot}, %{test: self(), hold_init: true})
  end

  # Kills a direct child of the topology supervisor. With
  # `topology_max_restarts 0` that is enough for it to give up, shutting down
  # every remaining child - and so every registered handler - before it exits.
  defp exhaust_topology(robot) do
    topology = BB.Process.whereis(robot, BB.TopologySupervisor)
    topology_ref = Process.monitor(topology)

    topology
    |> Supervisor.which_children()
    |> Enum.find_value(fn {id, pid, _type, _mods} -> id == BB.ControllerSupervisor && pid end)
    |> Process.exit(:kill)

    assert_receive {:DOWN, ^topology_ref, :process, ^topology, :shutdown}
  end
end
