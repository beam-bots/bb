# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Safety.DisarmFailurePathsTest do
  @moduledoc """
  Disarm callbacks have to run when things have already gone wrong: after the
  component that registered them has crashed, after the topology supervisor
  has given up, and when a callback fails in a way that takes its own process
  down with it.

  Runs synchronously because its test doubles report through `:persistent_term`.
  """
  use ExUnit.Case, async: false

  alias BB.StateMachine.Transition

  defmodule PortThatWontOpen do
    @moduledoc false
    use GenServer

    @impl GenServer
    def init(_opts), do: {:stop, :enoent}
  end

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

    With `disarm: :start_link_fails`, `disarm/1` instead does what a driver
    reopening its serial port does when the port has gone: `start_link`s a
    process whose `init/1` fails, which kills the caller through the link even
    though the error is also returned.
    """
    use BB.Actuator,
      options_schema: [disarm: [type: {:in, [:report, :start_link_fails]}, default: :report]]

    @impl BB.Actuator
    def capabilities(_opts), do: [:position_feedback]

    @impl BB.Actuator
    def disarm(opts) do
      case opts[:disarm] do
        :start_link_fails ->
          with {:ok, _port} <- GenServer.start_link(PortThatWontOpen, []), do: :ok

        :report ->
          %{test: test} = :persistent_term.get({__MODULE__, opts[:robot]})
          send(test, {:disarmed, opts[:path], opts[:incarnation]})
          :ok
      end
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
        opts: [robot: bb.robot, path: bb.path, incarnation: self(), disarm: opts[:disarm]]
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

  defmodule BusFailureRobot do
    @moduledoc false
    use BB
    import BB.Unit

    topology do
      link :base do
        joint :shoulder do
          type :revolute

          actuator :bus,
                   {BB.Safety.DisarmFailurePathsTest.ReportingActuator, disarm: :start_link_fails}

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
  @bus [:base, :shoulder, :bus]

  # An upper bound on a robot's supervisor stopping or restarting its
  # children, which must happen but runs a disarm on the way and can be slow
  # on a loaded machine.
  @supervision_timeout 5_000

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
      :sys.get_state(safety_controller(TwoActuatorRobot))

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
      :sys.get_state(safety_controller(TwoActuatorRobot))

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

    test "disarms each handler exactly once and ends disarmed, not in error" do
      # The PubSub registry links to its subscribers, and is stopped with the robot.
      Process.flag(:trap_exit, true)
      :ok = BB.Safety.arm(TwoActuatorRobot)
      BB.PubSub.subscribe(TwoActuatorRobot, [:state_machine])

      stop_supervised!(TwoActuatorRobot)

      assert_receive {:bb, [:state_machine],
                      %BB.Message{payload: %Transition{from: :armed, to: :disarming}}}

      assert_receive {:bb, [:state_machine],
                      %BB.Message{payload: %Transition{from: :disarming, to: :disarmed}}}

      assert_receive {:disarmed, @shoulder, _shoulder}
      assert_receive {:disarmed, @elbow, _elbow}

      refute_received {:disarmed, _path, _incarnation}
      refute_received {:bb, [:state_machine], %BB.Message{payload: %Transition{to: :error}}}
    end
  end

  describe "a process the hardware depends on crashing" do
    setup do
      start_robot(TwoActuatorRobot)
    end

    test "disarms every handler before the hardware is restarted, and leaves the robot disarmed",
         %{shoulder: shoulder, elbow: elbow} do
      :ok = BB.Safety.arm(TwoActuatorRobot)
      BB.PubSub.subscribe(TwoActuatorRobot, [:state_machine])

      TwoActuatorRobot
      |> BB.Process.whereis(BB.Robot.Runtime)
      |> Process.exit(:kill)

      assert_receive {:disarmed, @shoulder, ^shoulder}, @supervision_timeout
      assert_receive {:disarmed, @elbow, ^elbow}, @supervision_timeout
      assert_receive {:actuator_init, @shoulder, _restarted_shoulder}, @supervision_timeout
      assert_receive {:actuator_init, @elbow, _restarted_elbow}, @supervision_timeout

      assert BB.Safety.state(TwoActuatorRobot) == :disarmed
      refute_received {:bb, [:state_machine], %BB.Message{payload: %Transition{to: :error}}}
      assert :ok = BB.Safety.arm(TwoActuatorRobot)
    end
  end

  describe "the robot's supervisor being killed" do
    setup do
      start_robot(TwoActuatorRobot, @shoulder, restart: :temporary)
    end

    test "disarms every handler as the safety controller terminates",
         %{shoulder: shoulder, elbow: elbow} do
      :ok = BB.Safety.arm(TwoActuatorRobot)
      root = Process.whereis(TwoActuatorRobot)

      # Every child of the root, so the test does not end while one is still
      # shutting down under a name the next test's robot needs.
      child_refs =
        for {_id, pid, _type, _modules} <- Supervisor.which_children(root), is_pid(pid) do
          Process.monitor(pid)
        end

      Process.exit(root, :kill)

      assert_receive {:disarmed, @shoulder, ^shoulder}, @supervision_timeout
      assert_receive {:disarmed, @elbow, ^elbow}, @supervision_timeout

      for ref <- child_refs do
        assert_receive {:DOWN, ^ref, :process, _pid, _reason}, @supervision_timeout
      end
    end
  end

  describe "the safety controller crashing" do
    setup do
      start_robot(TwoActuatorRobot)
    end

    test "disarms every handler on its way down, and the robot comes back disarmed",
         %{shoulder: shoulder, elbow: elbow} do
      :ok = BB.Safety.arm(TwoActuatorRobot)

      # No clause handles this cast, so the controller raises.
      TwoActuatorRobot
      |> safety_controller()
      |> GenServer.cast(:not_a_request)

      assert_receive {:disarmed, @shoulder, ^shoulder}, @supervision_timeout
      assert_receive {:disarmed, @elbow, ^elbow}, @supervision_timeout

      assert_restarted_disarmed(TwoActuatorRobot, shoulder, elbow)
    end

    test "when killed outright, still stops the hardware and brings the robot back disarmed",
         %{shoulder: shoulder, elbow: elbow} do
      :ok = BB.Safety.arm(TwoActuatorRobot)

      TwoActuatorRobot
      |> safety_controller()
      |> Process.exit(:kill)

      assert_restarted_disarmed(TwoActuatorRobot, shoulder, elbow)
    end
  end

  describe "a disarm callback killed by a linked process" do
    setup do
      start_robot(BusFailureRobot, @bus)
    end

    test "is reported as a failure without taking down the safety controller" do
      controller = safety_controller(BusFailureRobot)
      controller_ref = Process.monitor(controller)
      :ok = BB.Safety.arm(BusFailureRobot)

      assert {:error, {:disarm_failed, failures}} = BB.Safety.disarm(BusFailureRobot)

      assert failures == [{@bus, {:exit, :enoent}}]
      assert BB.Safety.state(BusFailureRobot) == :error
      assert_receive {:disarmed, @elbow, _elbow}

      :sys.get_state(controller)
      refute_received {:DOWN, ^controller_ref, :process, ^controller, _reason}
      assert safety_controller(BusFailureRobot) == controller
    end
  end

  defp start_robot(robot, shoulder_path \\ @shoulder, child_spec_overrides \\ []) do
    :persistent_term.put({ReportingActuator, robot}, %{test: self(), hold_init: false})
    start_supervised!(Supervisor.child_spec(robot, child_spec_overrides))

    assert_receive {:actuator_init, ^shoulder_path, shoulder}
    assert_receive {:actuator_init, @elbow, elbow}
    %{shoulder: shoulder, elbow: elbow}
  end

  defp safety_controller(robot), do: BB.Process.whereis(robot, BB.Safety.Controller)

  # The robot's supervisor stops everything started after the controller and
  # starts it again under a new one, which knows nothing of the old arming.
  defp assert_restarted_disarmed(robot, shoulder, elbow) do
    shoulder_ref = Process.monitor(shoulder)
    elbow_ref = Process.monitor(elbow)

    assert_receive {:DOWN, ^shoulder_ref, :process, ^shoulder, _reason}, @supervision_timeout
    assert_receive {:DOWN, ^elbow_ref, :process, ^elbow, _reason}, @supervision_timeout
    assert_receive {:actuator_init, @shoulder, _restarted_shoulder}, @supervision_timeout
    assert_receive {:actuator_init, @elbow, _restarted_elbow}, @supervision_timeout

    assert BB.Safety.state(robot) == :disarmed
    assert :ok = BB.Safety.arm(robot)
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
