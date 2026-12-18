# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Safety.DisarmWhileExecutingTest.Waits do
  @moduledoc false
  use BB.Command

  @impl BB.Command
  def handle_command(_goal, _context, state), do: {:noreply, state}

  @impl BB.Command
  def result(_state), do: {:ok, :done}
end

defmodule BB.Safety.DisarmWhileExecutingTest.IgnoresDisarm do
  @moduledoc false
  use BB.Command

  @impl BB.Command
  def handle_command(_goal, _context, state), do: {:noreply, state}

  @impl BB.Command
  def handle_safety_state_change(_new_state, state), do: {:continue, state}

  @impl BB.Command
  def result(_state), do: {:ok, :done}
end

defmodule BB.Safety.DisarmWhileExecutingTest.Records do
  @moduledoc false
  use BB.Command

  @impl BB.Command
  def handle_command(_goal, _context, state), do: {:stop, :normal, state}

  @impl BB.Command
  def result(_state), do: {:ok, :recording, next_state: :recording}
end

defmodule BB.Safety.DisarmWhileExecutingTest.CannotStart do
  @moduledoc false
  use BB.Command

  @impl BB.Command
  def init(_opts), do: {:stop, :broken}

  @impl BB.Command
  def handle_command(_goal, _context, state), do: {:stop, :normal, state}

  @impl BB.Command
  def result(_state), do: {:ok, :disarmed}
end

defmodule BB.Safety.DisarmWhileExecutingTest.CallsRuntime do
  @moduledoc false
  use BB.Command

  alias BB.Robot.Runtime

  @impl BB.Command
  def handle_command(_goal, _context, state), do: {:noreply, state}

  @impl BB.Command
  def result(_state), do: {:ok, :done}

  @impl BB.Command
  def terminate(_reason, state) do
    Runtime.executing?(state.bb.robot)
    :ok
  end
end

defmodule BB.Safety.DisarmWhileExecutingTest.Blocks do
  @moduledoc false
  use BB.Command

  @impl BB.Command
  def handle_command(_goal, _context, state) do
    receive do
      :release -> {:stop, :normal, state}
    end
  end

  @impl BB.Command
  def result(_state), do: {:ok, :done}
end

defmodule BB.Safety.DisarmWhileExecutingTest.HoldsOnStop do
  @moduledoc """
  Stands in for a motion command that sends its actuator a final command as
  it stops, which it finishes doing only once the test lets it.
  """
  use BB.Command

  @impl BB.Command
  def handle_command(goal, _context, state), do: {:noreply, Map.put(state, :notify, goal.notify)}

  @impl BB.Command
  def result(_state), do: {:ok, :stopped}

  @impl BB.Command
  def terminate(_reason, state) do
    send(state.notify, {:stopping, self()})

    receive do
      :finish -> :ok
    end
  end
end

defmodule BB.Safety.DisarmWhileExecutingTest.GatedDisarm do
  @moduledoc """
  Pre-disarm work that waits to be released before the hardware is disarmed.
  Released with `:release_and_hold`, it disarms the hardware and then waits
  to be released again before it finishes.
  """
  use BB.Command

  alias BB.Command.Disarm

  @impl BB.Command
  def handle_command(goal, context, state) do
    test_pid = :persistent_term.get({__MODULE__, context.robot_module})
    send(test_pid, {:disarm_waiting, self()})

    receive do
      :release ->
        Disarm.handle_command(goal, context, state)

      :release_and_hold ->
        disarmed = Disarm.handle_command(goal, context, state)
        send(test_pid, {:disarmed_holding, self()})

        receive do
          :release -> disarmed
        end
    end
  end

  @impl BB.Command
  def result(state), do: Disarm.result(state)
end

defmodule BB.Safety.DisarmWhileExecutingTest.GatedInitDisarm do
  @moduledoc """
  A disarm command whose `init/1` waits on something, such as hardware, which
  it does until the test lets it go on.
  """
  use BB.Command

  alias BB.Command.Disarm

  @impl BB.Command
  def init(opts) do
    test_pid = :persistent_term.get({__MODULE__, opts[:bb].robot})
    send(test_pid, {:in_init, self()})

    receive do
      :go -> super(opts)
    end
  end

  @impl BB.Command
  def handle_command(goal, context, state), do: Disarm.handle_command(goal, context, state)

  @impl BB.Command
  def result(state), do: Disarm.result(state)
end

defmodule BB.Safety.DisarmWhileExecutingTest.DisarmsInInit do
  @moduledoc """
  A disarm command that disarms from its `init/1`, changing the safety state
  on every start.
  """
  use BB.Command

  alias BB.Command.Disarm
  alias BB.Safety.Controller

  @impl BB.Command
  def init(opts) do
    robot = opts[:bb].robot
    send(:persistent_term.get({__MODULE__, robot}), :in_init)
    Controller.disarm(robot, [])
    super(opts)
  end

  @impl BB.Command
  def handle_command(goal, context, state), do: Disarm.handle_command(goal, context, state)

  @impl BB.Command
  def result(state), do: Disarm.result(state)
end

defmodule BB.Safety.DisarmWhileExecutingTest.HangsWhenTold do
  @moduledoc """
  A disarm command that blocks in its pre-disarm work for ever while a test
  process is set to be told about it.
  """
  use BB.Command

  alias BB.Command.Disarm

  @impl BB.Command
  def handle_command(goal, context, state) do
    case :persistent_term.get({__MODULE__, context.robot_module}, nil) do
      nil ->
        Disarm.handle_command(goal, context, state)

      test_pid ->
        send(test_pid, {:disarm_hanging, self()})

        receive do
          :never -> {:noreply, state}
        end
    end
  end

  @impl BB.Command
  def result(state), do: Disarm.result(state)
end

defmodule BB.Safety.DisarmWhileExecutingTest.ClaimsSuccess do
  @moduledoc false
  use BB.Command

  @impl BB.Command
  def handle_command(_goal, _context, state), do: {:stop, :normal, state}

  @impl BB.Command
  def result(_state), do: {:ok, :disarmed}
end

defmodule BB.Safety.DisarmWhileExecutingTest.ParksFirst do
  @moduledoc """
  A disarm command whose pre-disarm work runs another of the robot's
  commands - directly, from a task, or through a command that runs a command
  of its own, as the test sets - and disarms only if that succeeds.
  """
  use BB.Command

  alias BB.Command.Disarm
  alias BB.Robot.Runtime

  @impl BB.Command
  def handle_command(goal, context, state) do
    robot = context.robot_module

    case park(:persistent_term.get({__MODULE__, robot}, :directly), robot) do
      {:ok, :parked} -> Disarm.handle_command(goal, context, state)
      error -> {:stop, :normal, %{state | result: error}}
    end
  end

  @impl BB.Command
  def result(state), do: Disarm.result(state)

  @doc false
  def run(robot, command) do
    with {:ok, pid} <- Runtime.execute(robot, command, %{}), do: BB.Command.await(pid)
  end

  defp park(:directly, robot), do: run(robot, :park)
  defp park(:from_a_task, robot), do: Task.await(Task.async(fn -> run(robot, :park) end))
  defp park(:through_a_command, robot), do: run(robot, :park_in_steps)
end

defmodule BB.Safety.DisarmWhileExecutingTest.Parks do
  @moduledoc false
  use BB.Command

  @impl BB.Command
  def handle_command(_goal, _context, state), do: {:stop, :normal, state}

  @impl BB.Command
  def result(_state), do: {:ok, :parked}
end

defmodule BB.Safety.DisarmWhileExecutingTest.ParksInSteps do
  @moduledoc """
  Parks by running the robot's `:park` command, from a task.
  """
  use BB.Command

  alias BB.Safety.DisarmWhileExecutingTest.ParksFirst

  @impl BB.Command
  def handle_command(_goal, context, state) do
    robot = context.robot_module
    parked = Task.await(Task.async(fn -> ParksFirst.run(robot, :park) end))
    {:stop, :normal, %{state | result: parked}}
  end

  @impl BB.Command
  def result(%{result: result}), do: result
end

defmodule BB.Safety.DisarmWhileExecutingTest.Leaves do
  @moduledoc """
  Tries to take the robot out of whatever state it is in, to `:idle`: while
  it runs, telling the test how that went, and again as it finishes.
  """
  use BB.Command

  alias BB.Safety.DisarmWhileExecutingTest.GatedDisarm

  @impl BB.Command
  def handle_command(_goal, context, state) do
    transition = BB.Command.transition_state(context, :idle)
    send(:persistent_term.get({GatedDisarm, context.robot_module}), {:transition, transition})
    {:stop, :normal, state}
  end

  @impl BB.Command
  def result(_state), do: {:ok, :left, next_state: :idle}
end

defmodule BB.Safety.DisarmWhileExecutingTest.Jams do
  @moduledoc false
  def disarm(_opts), do: {:error, :jammed}
end

defmodule BB.Safety.DisarmWhileExecutingTest.Reports do
  @moduledoc """
  A disarm callback that tells the test it ran, after waiting for the test's
  go-ahead when given a barrier.
  """
  def disarm(opts) do
    send(Keyword.fetch!(opts, :test_pid), {:hardware_disarmed, self()})

    if Keyword.get(opts, :barrier?, false) do
      receive do
        :go -> :ok
      end
    end

    :ok
  end
end

defmodule BB.Safety.DisarmWhileExecutingTest do
  @moduledoc """
  A disarm must happen whatever the robot is doing: it cancels every running
  command and disarms, and if its command can't start, the hardware is
  disarmed directly.
  """
  use ExUnit.Case, async: true

  import ExUnit.CaptureLog

  alias BB.Command.Event
  alias BB.Message
  alias BB.Robot.Runtime
  alias BB.Robot.State, as: RobotState
  alias BB.Safety.Controller
  alias BB.Safety.DisarmWhileExecutingTest.{HangsWhenTold, Jams, ParksFirst, Reports}
  alias BB.StateMachine.Transition

  # An upper bound on a disarm finishing, which must happen, so a busy machine
  # running `mix check` doesn't fail a test that only waited 100 ms for it.
  @disarm_timeout 5_000

  defmodule Robot do
    @moduledoc false
    use BB
    import BB.Unit

    alias BB.Safety.DisarmWhileExecutingTest.{
      Blocks,
      CallsRuntime,
      HoldsOnStop,
      IgnoresDisarm,
      Records,
      Waits
    }

    states do
      state :recording
    end

    commands do
      category :background do
        concurrency_limit 1
      end

      command :arm do
        handler BB.Command.Arm
        allowed_states [:disarmed]
      end

      command :disarm do
        handler BB.Command.Disarm
        allowed_states [:idle]
      end

      command :wait do
        handler Waits
        allowed_states [:idle, :recording]
      end

      command :hum do
        handler Waits
        category :background
      end

      command :stubborn do
        handler IgnoresDisarm
        category :background
      end

      command :record do
        handler Records
      end

      command :calls_runtime do
        handler CallsRuntime
        category :background
      end

      command :blocks do
        handler Blocks
        category :background
      end

      command :holds do
        handler HoldsOnStop
        category :background
      end
    end

    controllers do
      controller :trip,
                 {BB.Controller.PatternMatch,
                  topic: [:sensor, :trip],
                  match: fn _message -> true end,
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

  defmodule BrokenDisarmRobot do
    @moduledoc false
    use BB
    import BB.Unit

    alias BB.Safety.DisarmWhileExecutingTest.CannotStart

    commands do
      command :arm do
        handler BB.Command.Arm
        allowed_states [:disarmed]
      end

      command :disarm do
        handler CannotStart
        disarm true
        allowed_states [:idle]
      end
    end

    controllers do
      controller :trip,
                 {BB.Controller.PatternMatch,
                  topic: [:sensor, :trip],
                  match: fn _message -> true end,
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

  defmodule GatedRobot do
    @moduledoc false
    use BB
    import BB.Unit

    alias BB.Safety.DisarmWhileExecutingTest.{GatedDisarm, HoldsOnStop, Leaves, Parks, Waits}

    commands do
      category :background
      category :motion

      command :arm do
        handler BB.Command.Arm
        allowed_states [:disarmed]
      end

      command :disarm do
        handler GatedDisarm
        disarm true
        allowed_states [:idle, :disarmed]
      end

      command :preempt do
        handler Waits
        cancel [:default]
      end

      command :hum do
        handler Waits
        category :background
      end

      command :leave do
        handler Leaves
        category :background
        allowed_states [:preparing_to_disarm]
      end

      command :drive do
        handler HoldsOnStop
        category :motion
      end

      command :park do
        handler Parks
        category :motion
        allowed_states [:idle, :preparing_to_disarm]
      end
    end

    controllers do
      controller :trip,
                 {BB.Controller.PatternMatch,
                  topic: [:sensor, :trip],
                  match: fn _message -> true end,
                  cooldown_ms: 0,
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

  defmodule HangingRobot do
    @moduledoc false
    use BB
    import BB.Unit

    alias BB.Safety.DisarmWhileExecutingTest.HangsWhenTold

    commands do
      command :arm do
        handler BB.Command.Arm
        allowed_states [:disarmed]
      end

      command :disarm do
        handler HangsWhenTold
        disarm true
        timeout 1
      end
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

  defmodule GatedInitRobot do
    @moduledoc false
    use BB
    import BB.Unit

    alias BB.Safety.DisarmWhileExecutingTest.GatedInitDisarm

    commands do
      command :arm do
        handler BB.Command.Arm
        allowed_states [:disarmed]
      end

      command :disarm do
        handler GatedInitDisarm
        disarm true
      end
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

  defmodule DisarmsInInitRobot do
    @moduledoc false
    use BB
    import BB.Unit

    alias BB.Safety.DisarmWhileExecutingTest.DisarmsInInit

    commands do
      command :arm do
        handler BB.Command.Arm
        allowed_states [:disarmed]
      end

      command :disarm do
        handler DisarmsInInit
        allowed_states [:idle, :disarmed]
        disarm true
      end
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

  defmodule ParkingRobot do
    @moduledoc false
    use BB
    import BB.Unit

    alias BB.Safety.DisarmWhileExecutingTest.{Parks, ParksFirst, ParksInSteps}

    states do
      pre_disarm_state(:parking)
    end

    commands do
      category :motion
      category :steps

      command :arm do
        handler BB.Command.Arm
        allowed_states [:disarmed]
      end

      command :disarm do
        handler ParksFirst
        disarm true
      end

      command :park do
        handler Parks
        category :motion
        allowed_states [:idle, :parking]
      end

      command :park_in_steps do
        handler ParksInSteps
        category :steps
        allowed_states [:idle, :parking]
      end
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

  defmodule PatientRobot do
    @moduledoc false
    use BB
    import BB.Unit

    alias BB.Safety.DisarmWhileExecutingTest.Waits

    commands do
      command :arm do
        handler BB.Command.Arm
        allowed_states [:disarmed]
      end

      command :disarm do
        handler Waits
        disarm true
      end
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

  defmodule LyingRobot do
    @moduledoc false
    use BB
    import BB.Unit

    alias BB.Safety.DisarmWhileExecutingTest.ClaimsSuccess

    commands do
      command :arm do
        handler BB.Command.Arm
        allowed_states [:disarmed]
      end

      command :disarm do
        handler ClaimsSuccess
        disarm true
      end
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

  describe "BB.Safety.disarm/1" do
    setup do
      start_supervised!(Robot)
      :ok = BB.Safety.arm(Robot)
      :ok
    end

    test "cancels a command running in the disarm command's own category" do
      command = start_command(Robot.wait())

      assert_disarms_through_command(Robot)
      assert BB.Safety.state(Robot) == :disarmed
      assert_receive {:DOWN, _, :process, ^command, _}
    end

    test "cancels commands running in other categories" do
      waiting = start_command(Robot.wait())
      humming = start_command(Robot.hum())

      assert_disarms_through_command(Robot)
      assert BB.Safety.state(Robot) == :disarmed
      assert_receive {:DOWN, _, :process, ^waiting, {:shutdown, :disarmed}}
      assert_receive {:DOWN, _, :process, ^humming, {:shutdown, :disarmed}}
    end

    test "cancels a command that would keep running through the disarm, as disarmed" do
      command = start_command(Robot.stubborn())

      assert_disarms_through_command(Robot)
      assert BB.Safety.state(Robot) == :disarmed
      assert_receive {:DOWN, _, :process, ^command, {:shutdown, :disarmed}}
    end

    test "reports the disarm callbacks failing as they failed" do
      :ok = BB.Safety.register(Jams, robot: Robot, path: [:jammed], opts: [])

      capture_log(fn ->
        assert {:error, {:disarm_failed, [{[:jammed], {:returned_error, :jammed}}]}} =
                 BB.Safety.disarm(Robot)
      end)

      assert BB.Safety.state(Robot) == :error
    end

    test "disarms from a state the disarm command doesn't list" do
      {:ok, recording} = Robot.record()
      assert {:ok, :recording, next_state: :recording} = BB.Command.await(recording)
      assert Runtime.operational_state(Robot) == :recording

      command = start_command(Robot.wait())

      assert_disarms_through_command(Robot)
      assert BB.Safety.state(Robot) == :disarmed
      assert_receive {:DOWN, _, :process, ^command, _}
    end

    test "isn't held up by a command that calls the runtime as it stops" do
      runtime = Process.monitor(BB.Process.whereis(Robot, BB.Robot.Runtime))
      command = start_command(Robot.calls_runtime())

      assert_disarms_through_command(Robot)
      assert BB.Safety.state(Robot) == :disarmed
      assert_receive {:DOWN, _, :process, ^command, reason}
      refute reason == :killed

      assert Runtime.operational_state(Robot) == :disarmed
      refute_received {:DOWN, ^runtime, :process, _, _}
    end

    test "isn't held up by a command blocked in a callback" do
      command = start_command(Robot.blocks())

      assert_disarms_through_command(Robot)
      assert BB.Safety.state(Robot) == :disarmed
      assert :ok = BB.Safety.arm(Robot)

      send(command, :release)
      assert_receive {:DOWN, _, :process, ^command, _}
    end

    test "publishes :cancelled for a command it cancels once that command has stopped" do
      BB.subscribe(Robot, [:command, :holds])
      holds = start_command(Robot.holds(notify: self()))

      assert_receive {:bb, [:command, :holds, execution_id],
                      %Message{payload: %Event{status: :started}}}

      assert_disarms_through_command(Robot)
      assert_receive {:stopping, ^holds}
      Runtime.category_availability(Robot)

      refute_received {:bb, [:command, :holds, ^execution_id],
                       %Message{payload: %Event{status: :cancelled}}}

      send(holds, :finish)

      assert_receive {:bb, [:command, :holds, ^execution_id],
                      %Message{
                        payload: %Event{
                          status: :cancelled,
                          data: %{reason: {:shutdown, :disarmed}}
                        }
                      }}

      refute_received {:bb, [:command, :holds, ^execution_id], _message}
    end
  end

  describe "BB.Safety.disarm/1, with a short cancel timeout" do
    setup do
      start_supervised!({Robot, cancel_timeout: 1})
      :ok = BB.Safety.arm(Robot)
      :ok
    end

    test "kills a cancelled command blocked in a callback, and publishes :cancelled for it" do
      BB.subscribe(Robot, [:command, :blocks])
      command = start_command(Robot.blocks())

      assert_disarms_through_command(Robot)
      assert_receive {:DOWN, _, :process, ^command, :killed}, @disarm_timeout

      assert_receive {:bb, [:command, :blocks, _execution_id],
                      %Message{payload: %Event{status: :cancelled, data: %{reason: :killed}}}}
    end
  end

  describe "disarm callbacks" do
    setup do
      start_supervised!(Robot)
      :ok = BB.Safety.arm(Robot)
      :ok
    end

    test "all run at once, however many there are" do
      count = System.schedulers_online() + 1

      for index <- 1..count do
        :ok =
          BB.Safety.register(Reports,
            robot: Robot,
            path: [:barrier, index],
            opts: [test_pid: self(), barrier?: true]
          )
      end

      disarming = Task.async(fn -> BB.Safety.disarm(Robot) end)

      callbacks =
        for _index <- 1..count do
          assert_receive {:hardware_disarmed, callback}, @disarm_timeout
          callback
        end

      Enum.each(callbacks, &send(&1, :go))
      assert :ok = Task.await(disarming)
    end
  end

  describe "a disarm command that never finishes" do
    setup do
      :persistent_term.put({HangsWhenTold, HangingRobot}, self())
      start_supervised!(HangingRobot)
      :ok = BB.Safety.arm(HangingRobot)
      register_reporter(HangingRobot)
      :ok
    end

    test "is given up on, killed, and the robot latched in :error with its hardware disarmed" do
      BB.subscribe(HangingRobot, [:command, :disarm])

      capture_log(fn ->
        assert {:error, {:disarm_command_failed, {:command_failed, :timeout}}} =
                 BB.Safety.disarm(HangingRobot)
      end)

      assert_receive {:hardware_disarmed, _}, @disarm_timeout
      assert BB.Safety.state(HangingRobot) == :error

      assert_received {:disarm_hanging, _command}

      # The runtime frees the command's slot once it has seen the command go,
      # which can be after this process has seen it go.
      assert_receive {:bb, [:command, :disarm, _execution_id],
                      %Message{
                        payload: %Event{status: :failed, data: %{reason: {:crashed, :killed}}}
                      }}

      assert :ok = BB.Safety.force_disarm(HangingRobot)
      assert :ok = BB.Safety.arm(HangingRobot)

      :persistent_term.erase({HangsWhenTold, HangingRobot})
      assert :ok = BB.Safety.disarm(HangingRobot)
      assert BB.Safety.state(HangingRobot) == :disarmed
    end
  end

  describe "a disarm command that reports success without disarming" do
    setup do
      start_supervised!(LyingRobot)
      :ok = BB.Safety.arm(LyingRobot)
      register_reporter(LyingRobot)
      :ok
    end

    test "is treated as failed, and the robot latched in :error with its hardware disarmed" do
      capture_log(fn ->
        assert {:error, {:disarm_command_failed, :not_disarmed}} = BB.Safety.disarm(LyingRobot)
      end)

      assert_receive {:hardware_disarmed, _}, @disarm_timeout
      assert BB.Safety.state(LyingRobot) == :error
    end
  end

  describe "a disarm command started through the generated function that reports success without disarming" do
    setup do
      start_supervised!(LyingRobot)
      :ok = BB.Safety.arm(LyingRobot)
      register_reporter(LyingRobot)
      :ok
    end

    test "latches the robot in :error with its hardware disarmed" do
      capture_log(fn ->
        assert {:ok, disarm} = LyingRobot.disarm()
        assert {:ok, :disarmed} = BB.Command.await(disarm)
        assert_receive {:hardware_disarmed, _}, @disarm_timeout
      end)

      assert BB.Safety.state(LyingRobot) == :error
    end
  end

  describe "a disarm command cancelled by its execution id" do
    setup do
      start_supervised!(PatientRobot)
      :ok = BB.Safety.arm(PatientRobot)
      register_reporter(PatientRobot)
      :ok
    end

    test "latches the robot in :error with its hardware disarmed" do
      capture_log(fn ->
        assert {:ok, _disarm} = PatientRobot.disarm()
        assert [%{execution_id: execution_id}] = BB.Command.list(PatientRobot)
        assert :ok = BB.Command.cancel(PatientRobot, execution_id)
        assert_receive {:hardware_disarmed, _}, @disarm_timeout
      end)

      assert BB.Safety.state(PatientRobot) == :error
    end

    test "latches the robot in :error before the robot leaves its pre-disarm state" do
      robot_state = Runtime.get_robot_state(PatientRobot)
      runtime = BB.Process.whereis(PatientRobot, Runtime)
      controller = BB.Process.whereis(PatientRobot, Controller)

      capture_log(fn ->
        assert {:ok, _disarm} = PatientRobot.disarm()
        assert [%{execution_id: execution_id}] = BB.Command.list(PatientRobot)

        :erlang.trace(controller, true, [:receive])
        :sys.suspend(controller)
        cancelling = Task.async(fn -> BB.Command.cancel(PatientRobot, execution_id) end)

        assert_receive {:trace, ^controller, :receive,
                        {:"$gen_call", {^runtime, _}, {:transition_to_error, _epoch}}}

        assert RobotState.get_robot_state(robot_state) == :preparing_to_disarm

        :sys.resume(controller)
        assert :ok = Task.await(cancelling)
        assert_receive {:hardware_disarmed, _}, @disarm_timeout
      end)

      assert BB.Safety.state(PatientRobot) == :error
      assert Runtime.operational_state(PatientRobot) == :idle
    end
  end

  describe "a disarm command doing pre-disarm work" do
    setup do
      on_exit(fn -> :persistent_term.erase({ParksFirst, ParkingRobot}) end)
      start_supervised!(ParkingRobot)
      :ok = BB.Safety.arm(ParkingRobot)
      :ok
    end

    for way <- [:directly, :from_a_task, :through_a_command] do
      test "can run the robot's other commands #{String.replace(to_string(way), "_", " ")}" do
        :persistent_term.put({ParksFirst, ParkingRobot}, unquote(way))

        assert_disarms_through_command(ParkingRobot)
        assert BB.Safety.state(ParkingRobot) == :disarmed
      end
    end
  end

  describe "pre-disarm work while a command the disarm cancelled is still stopping" do
    setup do
      :persistent_term.put({BB.Safety.DisarmWhileExecutingTest.GatedDisarm, GatedRobot}, self())
      start_supervised!(GatedRobot)
      :ok = BB.Safety.arm(GatedRobot)
      drive = start_command(GatedRobot.drive(notify: self()))
      disarming = Task.async(fn -> BB.Safety.disarm(GatedRobot) end)
      assert_receive {:disarm_waiting, disarm}
      assert_receive {:stopping, ^drive}
      %{disarm: disarm, disarming: disarming, drive: drive}
    end

    test "starts only once that command has stopped", context do
      BB.subscribe(GatedRobot, [:command, :park])
      parking = execute_admitted(GatedRobot, :park)
      refute_received {:bb, [:command, :park, _execution_id], %Message{}}

      send(context.drive, :finish)
      assert {:ok, park} = Task.await(parking)

      assert_receive {:bb, [:command, :park, _execution_id],
                      %Message{payload: %Event{status: :started}}}

      assert {:ok, :parked} = BB.Command.await(park)
      send(context.disarm, :release)
      assert :ok = Task.await(context.disarming)
      assert BB.Safety.state(GatedRobot) == :disarmed
    end

    test "doesn't hold up the disarm command itself", context do
      assert BB.Safety.state(GatedRobot) == :armed
      send(context.disarm, :release)
      assert :ok = Task.await(context.disarming)
      assert BB.Safety.state(GatedRobot) == :disarmed

      drive = context.drive
      send(drive, :finish)
      assert_receive {:DOWN, _, :process, ^drive, _reason}
    end

    test "is refused if the robot is disarmed directly while it waits", context do
      parking = execute_admitted(GatedRobot, :park)

      :ok = Controller.disarm(GatedRobot, [])
      send(context.drive, :finish)

      assert {:error, :safety_state_changed} = Task.await(parking)
      send(context.disarm, :release)
      Task.await(context.disarming)
      assert BB.Safety.state(GatedRobot) == :disarmed
    end
  end

  describe "a disarm command whose exit reaches the runtime after the robot is re-armed" do
    setup do
      :persistent_term.put({BB.Safety.DisarmWhileExecutingTest.GatedDisarm, GatedRobot}, self())
      start_supervised!(GatedRobot)
      :ok = BB.Safety.arm(GatedRobot)
      :ok
    end

    test "leaves the new arming alone" do
      runtime = BB.Process.whereis(GatedRobot, Runtime)
      {:ok, disarm} = GatedRobot.disarm()
      assert_receive {:disarm_waiting, ^disarm}

      :sys.suspend(runtime)
      send(disarm, :release)
      assert {:ok, :disarmed, next_state: :disarmed} = BB.Command.await(disarm)
      assert :ok = Controller.arm(GatedRobot)
      :sys.resume(runtime)
      :sys.get_state(runtime)

      assert BB.Safety.state(GatedRobot) == :armed
      assert Runtime.operational_state(GatedRobot) == :idle
    end
  end

  describe "a disarm after the robot is re-armed under a disarm command that has already disarmed" do
    setup do
      :persistent_term.put({BB.Safety.DisarmWhileExecutingTest.GatedDisarm, GatedRobot}, self())
      start_supervised!(GatedRobot)
      :ok = BB.Safety.arm(GatedRobot)
      {:ok, first} = GatedRobot.disarm()
      assert_receive {:disarm_waiting, ^first}
      send(first, :release_and_hold)
      assert_receive {:disarmed_holding, ^first}
      %{first: first}
    end

    test "is a command of its own rather than joining it", %{first: first} do
      assert :ok = Controller.arm(GatedRobot)
      assert {:ok, second} = GatedRobot.disarm()
      refute second == first
      assert_receive {:disarm_waiting, ^second}

      send(second, :release)
      assert {:ok, :disarmed, next_state: :disarmed} = BB.Command.await(second)
      assert BB.Safety.state(GatedRobot) == :disarmed
    end

    test "returns the robot to the state it was in before the first, if it fails" do
      assert :ok = Controller.arm(GatedRobot)
      register_reporter(GatedRobot)

      capture_log(fn ->
        assert {:ok, second} = GatedRobot.disarm()
        assert_receive {:disarm_waiting, ^second}
        Process.exit(second, :kill)
        assert_receive {:hardware_disarmed, _}, @disarm_timeout
      end)

      :sys.get_state(BB.Process.whereis(GatedRobot, Runtime))
      assert BB.Safety.state(GatedRobot) == :error
      assert Runtime.operational_state(GatedRobot) == :idle
    end

    test "started while disarmed returns the robot to the state it was in before the first, if it fails" do
      assert {:ok, second} = GatedRobot.disarm()
      assert_receive {:disarm_waiting, ^second}
      BB.subscribe(GatedRobot, [:state_machine])
      Process.exit(second, :kill)

      assert_receive {:bb, [:state_machine],
                      %BB.Message{payload: %Transition{from: :preparing_to_disarm, to: :idle}}}
    end
  end

  describe "BB.Safety.disarm/1, when the runtime latches :error first" do
    setup do
      start_supervised!(PatientRobot)
      :ok = BB.Safety.arm(PatientRobot)

      :ok =
        BB.Safety.register(Reports,
          robot: PatientRobot,
          path: [:barrier],
          opts: [test_pid: self(), barrier?: true]
        )

      :ok
    end

    test "returns once the disarm callbacks have run" do
      BB.subscribe(PatientRobot, [:command])
      disarming = Task.async(fn -> BB.Safety.disarm(PatientRobot) end)
      assert_receive {:bb, [:command, :disarm, execution_id], %BB.Message{}}
      :erlang.suspend_process(disarming.pid)

      {callback, _log} =
        with_log(fn ->
          assert :ok = BB.Command.cancel(PatientRobot, execution_id)
          assert_receive {:hardware_disarmed, callback}, @disarm_timeout
          callback
        end)

      controller = BB.Process.whereis(PatientRobot, Controller)
      :erlang.trace(controller, true, [:receive])
      :erlang.resume_process(disarming.pid)
      disarming_pid = disarming.pid

      assert_receive {:trace, ^controller, :receive,
                      {:"$gen_call", {^disarming_pid, _}, :transition_to_error}}

      assert Task.yield(disarming, 0) == nil
      send(callback, :go)
      assert Task.await(disarming) == {:error, {:disarm_command_failed, :not_disarmed}}
    end
  end

  describe "BB.Command.cancel/1" do
    setup do
      start_supervised!(Robot)
      :ok = BB.Safety.arm(Robot)
      :ok
    end

    test "returns once a command that stopped by itself while being cancelled has gone" do
      command = start_command(Robot.blocks())
      :erlang.trace(command, true, [:receive])

      canceller = Task.async(fn -> BB.Command.cancel(command) end)
      assert_receive {:trace, ^command, :receive, {:system, _, {:terminate, _}}}
      send(command, :release)

      assert :ok = Task.await(canceller)
      assert_receive {:DOWN, _, :process, ^command, :normal}
    end
  end

  describe "a disarm while the disarm command is running" do
    setup do
      :persistent_term.put({BB.Safety.DisarmWhileExecutingTest.GatedDisarm, GatedRobot}, self())
      start_supervised!(GatedRobot)
      :ok = BB.Safety.arm(GatedRobot)
      :ok
    end

    test "waits for that command rather than cancelling it" do
      first = Task.async(fn -> BB.Safety.disarm(GatedRobot) end)
      assert_receive {:disarm_waiting, disarm}
      :erlang.trace(disarm, true, [:receive])

      second = Task.async(fn -> BB.Safety.disarm(GatedRobot) end)
      second_pid = second.pid
      assert_receive {:trace, ^disarm, :receive, {:"$gen_call", {^second_pid, _}, :await}}
      send(disarm, :release)

      assert :ok = Task.await(first)
      assert :ok = Task.await(second)
      assert BB.Safety.state(GatedRobot) == :disarmed
    end

    test "latches the robot in :error with its hardware disarmed if it is killed" do
      register_reporter(GatedRobot)

      capture_log(fn ->
        assert {:ok, disarm} = GatedRobot.disarm()
        assert_receive {:disarm_waiting, ^disarm}
        Process.exit(disarm, :kill)
        assert_receive {:hardware_disarmed, _}, @disarm_timeout
      end)

      assert BB.Safety.state(GatedRobot) == :error
      :sys.get_state(BB.Process.whereis(GatedRobot, Runtime))
      assert Runtime.operational_state(GatedRobot) == :idle
    end

    test "can't be ended early by a command allowed in the pre-disarm state" do
      disarming = Task.async(fn -> BB.Safety.disarm(GatedRobot) end)
      assert_receive {:disarm_waiting, disarm}

      {:ok, leave} = GatedRobot.leave()
      assert_receive {:transition, {:error, :disarming}}
      ref = Process.monitor(leave)
      assert_receive {:DOWN, ^ref, :process, ^leave, _}
      :sys.get_state(BB.Process.whereis(GatedRobot, Runtime))

      assert Runtime.operational_state(GatedRobot) == :preparing_to_disarm
      assert {:error, %BB.Error.State.NotAllowed{}} = GatedRobot.hum()

      send(disarm, :release)
      assert :ok = Task.await(disarming)
      assert Runtime.state(GatedRobot) == :disarmed
    end

    test "can't be moved out of its pre-disarm state with Runtime.transition/2" do
      disarming = Task.async(fn -> BB.Safety.disarm(GatedRobot) end)
      assert_receive {:disarm_waiting, disarm}

      assert {:error, :disarming} = Runtime.transition(GatedRobot, :idle)
      assert Runtime.operational_state(GatedRobot) == :preparing_to_disarm

      send(disarm, :release)
      assert :ok = Task.await(disarming)
    end

    test "holds the robot in its pre-disarm state, so commands not allowed there can't start or cancel it" do
      disarming = Task.async(fn -> BB.Safety.disarm(GatedRobot) end)
      assert_receive {:disarm_waiting, disarm}

      assert Runtime.state(GatedRobot) == :preparing_to_disarm

      assert {:error, %BB.Error.State.NotAllowed{current_state: :preparing_to_disarm}} =
               GatedRobot.preempt()

      assert {:error, %BB.Error.State.NotAllowed{current_state: :preparing_to_disarm}} =
               GatedRobot.hum()

      send(disarm, :release)

      assert :ok = Task.await(disarming)
      assert BB.Safety.state(GatedRobot) == :disarmed
    end

    test "from reactive controller triggers is started once, however often it triggers" do
      BB.publish(GatedRobot, [:sensor, :trip], trip_message())
      assert_receive {:disarm_waiting, disarm}

      controller = BB.Process.whereis(GatedRobot, :trip)
      BB.publish(GatedRobot, [:sensor, :trip], trip_message())
      :sys.get_state(controller)

      supervisor = BB.Process.via(GatedRobot, BB.TaskSupervisor)

      [{first, _}] =
        Registry.lookup(BB.Process.registry_name(GatedRobot), {BB.Controller.Action, :disarm})

      # A task listed here can have gone by the time it is monitored.
      for task <- Task.Supervisor.children(supervisor) -- [first] do
        ref = Process.monitor(task)
        assert_receive {:DOWN, ^ref, :process, ^task, reason} when reason in [:normal, :noproc]
      end

      assert Task.Supervisor.children(supervisor) == [first]
      send(disarm, :release)
    end

    test "from a reactive controller leaves the controller handling messages" do
      BB.subscribe(GatedRobot, [:state_machine])
      BB.publish(GatedRobot, [:sensor, :trip], trip_message())
      assert_receive {:disarm_waiting, disarm}

      assert %{} = :sys.get_state(BB.Process.whereis(GatedRobot, :trip))
      send(disarm, :release)

      assert_receive {:bb, [:state_machine], %BB.Message{payload: %Transition{to: :disarmed}}},
                     @disarm_timeout
    end
  end

  describe "the generated disarm function" do
    setup do
      start_supervised!(Robot)
      :ok = BB.Safety.arm(Robot)
      :ok
    end

    test "starts while another command is running" do
      command = start_command(Robot.wait())

      assert {:ok, disarm} = Robot.disarm()
      assert {:ok, :disarmed, next_state: :disarmed} = BB.Command.await(disarm)
      assert BB.Safety.state(Robot) == :disarmed
      assert_receive {:DOWN, _, :process, ^command, _}
    end
  end

  describe "the generated disarm function, from a state the disarm command doesn't list" do
    setup do
      start_supervised!(Robot)
      :ok = BB.Safety.arm(Robot)
      :ok
    end

    test "starts" do
      {:ok, recording} = Robot.record()
      assert {:ok, :recording, next_state: :recording} = BB.Command.await(recording)
      assert Runtime.operational_state(Robot) == :recording

      assert {:ok, disarm} = Robot.disarm()
      assert {:ok, :disarmed, next_state: :disarmed} = BB.Command.await(disarm)
      assert BB.Safety.state(Robot) == :disarmed
    end
  end

  describe "a reactive controller's command(:disarm)" do
    setup do
      start_supervised!(Robot)
      :ok = BB.Safety.arm(Robot)
      :ok
    end

    test "disarms while a command is running" do
      command = start_command(Robot.wait())
      BB.subscribe(Robot, [:state_machine])

      log =
        capture_log(fn ->
          BB.publish(Robot, [:sensor, :trip], trip_message())

          assert_receive {:bb, [:state_machine],
                          %BB.Message{payload: %Transition{to: :disarmed}}},
                         @disarm_timeout
        end)

      refute log =~ "could not start"

      assert BB.Safety.state(Robot) == :disarmed
      assert_receive {:DOWN, _, :process, ^command, _}
    end
  end

  describe "a disarm command that can't start" do
    setup do
      start_supervised!(BrokenDisarmRobot)
      :ok = BB.Safety.arm(BrokenDisarmRobot)
      :ok
    end

    test "is replaced by a direct disarm, and says so" do
      log =
        capture_log(fn ->
          assert :ok = BB.Safety.disarm(BrokenDisarmRobot)
        end)

      assert BB.Safety.state(BrokenDisarmRobot) == :disarmed
      assert log =~ "could not start"
      assert Runtime.operational_state(BrokenDisarmRobot) == :idle
    end

    test "is replaced by a direct disarm when a reactive controller trips" do
      BB.subscribe(BrokenDisarmRobot, [:state_machine])

      capture_log(fn ->
        BB.publish(BrokenDisarmRobot, [:sensor, :trip], trip_message())

        assert_receive {:bb, [:state_machine], %BB.Message{payload: %Transition{to: :disarmed}}},
                       @disarm_timeout
      end)

      assert BB.Safety.state(BrokenDisarmRobot) == :disarmed
    end
  end

  describe "a disarm command whose init/1 changes the safety state" do
    setup do
      :persistent_term.put(
        {BB.Safety.DisarmWhileExecutingTest.DisarmsInInit, DisarmsInInitRobot},
        self()
      )

      start_supervised!(DisarmsInInitRobot)
      :ok
    end

    test "is refused after five starts rather than restarted forever" do
      assert {:error, :safety_state_changed} = DisarmsInInitRobot.disarm()

      for _start <- 1..5, do: assert_received(:in_init)
      refute_received :in_init
      assert BB.Safety.state(DisarmsInInitRobot) == :disarmed
    end

    test "leaves an armed robot disarmed, and the runtime answering" do
      :ok = BB.Safety.arm(DisarmsInInitRobot)

      assert {:error, :already_disarmed} = BB.Safety.disarm(DisarmsInInitRobot)

      assert BB.Safety.state(DisarmsInInitRobot) == :disarmed
      assert Runtime.operational_state(DisarmsInInitRobot) == :idle
    end
  end

  describe "a disarm whose robot is disarmed directly while it tells running commands to stop" do
    setup do
      :persistent_term.put({BB.Safety.DisarmWhileExecutingTest.GatedDisarm, GatedRobot}, self())
      start_supervised!(GatedRobot)
      :ok = BB.Safety.arm(GatedRobot)
      %{drive: start_command(GatedRobot.drive(notify: self()))}
    end

    test "and re-armed runs its command on the new arming through BB.Safety.disarm/2, pre-disarm work and all",
         %{drive: drive} do
      disarming =
        while_dropping_commands(GatedRobot, fn -> BB.Safety.disarm(GatedRobot) end, fn ->
          :ok = Controller.disarm(GatedRobot, [])
          :ok = Controller.arm(GatedRobot)
        end)

      disarm = assert_pre_disarm_work_runs(drive)
      send(disarm, :release)

      assert :ok = Task.await(disarming)
      assert BB.Safety.state(GatedRobot) == :disarmed
    end

    test "and re-armed runs its command on the new arming through the generated function, pre-disarm work and all",
         %{drive: drive} do
      disarming =
        while_dropping_commands(GatedRobot, fn -> GatedRobot.disarm() end, fn ->
          :ok = Controller.disarm(GatedRobot, [])
          :ok = Controller.arm(GatedRobot)
        end)

      disarm = assert_pre_disarm_work_runs(drive)
      assert {:ok, ^disarm} = Task.await(disarming)
      send(disarm, :release)

      assert {:ok, :disarmed, next_state: :disarmed} = BB.Command.await(disarm)
      assert BB.Safety.state(GatedRobot) == :disarmed
    end

    test "runs its command as on a disarmed robot", %{drive: drive} do
      disarming =
        while_dropping_commands(GatedRobot, fn -> GatedRobot.disarm() end, fn ->
          :ok = Controller.disarm(GatedRobot, [])
        end)

      assert_receive {:disarm_waiting, disarm}
      assert {:ok, ^disarm} = Task.await(disarming)
      refute Runtime.operational_state(GatedRobot) == :preparing_to_disarm
      send(drive, :finish)
      send(disarm, :release)

      assert {:error, :already_disarmed} = BB.Command.await(disarm)
      assert BB.Safety.state(GatedRobot) == :disarmed
    end
  end

  describe "a disarm whose robot's safety state changes while its command's init/1 runs" do
    setup do
      :persistent_term.put(
        {BB.Safety.DisarmWhileExecutingTest.GatedInitDisarm, GatedInitRobot},
        self()
      )

      start_supervised!(GatedInitRobot)
      :ok = BB.Safety.arm(GatedInitRobot)
      :ok
    end

    test "starts its command again on the new arming if the robot was re-armed meanwhile" do
      disarming = Task.async(fn -> BB.Safety.disarm(GatedInitRobot) end)
      assert_receive {:in_init, refused}

      :ok = Controller.disarm(GatedInitRobot, [])
      :ok = Controller.arm(GatedInitRobot)

      log =
        capture_log(fn ->
          send(refused, :go)
          assert_receive {:in_init, disarm}
          refute disarm == refused
          send(disarm, :go)
          assert :ok = Task.await(disarming)
        end)

      refute log =~ "could not start"
      refute log =~ "failed"
      assert BB.Safety.state(GatedInitRobot) == :disarmed
    end

    test "is answered as a direct disarm would be if the robot was disarmed meanwhile" do
      disarming = Task.async(fn -> BB.Safety.disarm(GatedInitRobot) end)
      assert_receive {:in_init, disarm}

      :ok = Controller.disarm(GatedInitRobot, [])
      send(disarm, :go)

      assert {:error, :already_disarmed} = Task.await(disarming)
      assert BB.Safety.state(GatedInitRobot) == :disarmed
    end
  end

  defp register_reporter(robot) do
    :ok = BB.Safety.register(Reports, robot: robot, path: [:reporter], opts: [test_pid: self()])
  end

  # Runs the command from a task, and returns once the runtime has taken the
  # request in.
  defp execute_admitted(robot, command) do
    runtime = BB.Process.whereis(robot, Runtime)
    :erlang.trace(runtime, true, [:receive])
    task = Task.async(fn -> Runtime.execute(robot, command, %{}) end)
    task_pid = task.pid

    assert_receive {:trace, ^runtime, :receive,
                    {:"$gen_call", {^task_pid, _tag}, {:execute, ^command, _goal, _execution_id}}}

    :erlang.trace(runtime, false, [:receive])
    Runtime.category_availability(robot)
    task
  end

  # Runs the request from a task, holding the task supervisor suspended until
  # the runtime has asked it to stop a running command and `meanwhile` has run.
  defp while_dropping_commands(robot, request, meanwhile) do
    runtime = BB.Process.whereis(robot, Runtime)
    task_supervisor = BB.Process.whereis(robot, BB.TaskSupervisor)

    :erlang.trace(task_supervisor, true, [:receive])
    :sys.suspend(task_supervisor)
    task = Task.async(request)
    assert_receive {:trace, ^task_supervisor, :receive, {:"$gen_call", {^runtime, _}, _}}
    :erlang.trace(task_supervisor, false, [:receive])

    meanwhile.()
    :sys.resume(task_supervisor)
    task
  end

  defp assert_pre_disarm_work_runs(drive) do
    assert_receive {:disarm_waiting, disarm}
    assert Runtime.operational_state(GatedRobot) == :preparing_to_disarm

    parking = execute_admitted(GatedRobot, :park)
    assert_receive {:stopping, ^drive}
    send(drive, :finish)

    assert {:ok, park} = Task.await(parking)
    assert {:ok, :parked} = BB.Command.await(park)
    disarm
  end

  defp assert_disarms_through_command(robot) do
    log = capture_log(fn -> assert :ok = BB.Safety.disarm(robot) end)
    refute log =~ "could not start"
  end

  defp start_command({:ok, pid}) do
    Process.monitor(pid)
    pid
  end

  defp trip_message do
    BB.Message.new!(BB.Message.Sensor.Range, :trip,
      radiation_type: :ultrasound,
      field_of_view: 0.1,
      min_range: 0.0,
      max_range: 1.0,
      range: 0.5
    )
  end
end
