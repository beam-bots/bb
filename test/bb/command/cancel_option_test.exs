# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Command.CancelOptionTest.HoldsOnStop do
  @moduledoc """
  Stands in for a motion command that sends its actuator a final hold as it
  stops, which it does only once the test lets it. It reports the commands
  running at that moment.
  """
  use BB.Command

  @impl BB.Command
  def handle_command(_goal, _context, state), do: {:noreply, state}

  @impl BB.Command
  def result(_state), do: {:ok, :stopped}

  @impl BB.Command
  def terminate(_reason, state) do
    running = Enum.map(BB.Command.list(state.bb.robot), & &1.name)
    send(:persistent_term.get(BB.Command.CancelOptionTest), {:stopping, self(), running})

    receive do
      :finish -> :ok
    end
  end
end

defmodule BB.Command.CancelOptionTest.CallsRuntime do
  @moduledoc false
  use BB.Command

  alias BB.Robot.Runtime

  @impl BB.Command
  def handle_command(_goal, _context, state), do: {:noreply, state}

  @impl BB.Command
  def result(_state), do: {:ok, :stopped}

  @impl BB.Command
  def terminate(_reason, state) do
    Runtime.executing?(state.bb.robot)
    :ok
  end
end

defmodule BB.Command.CancelOptionTest.ReportsStart do
  @moduledoc false
  use BB.Command

  @impl BB.Command
  def handle_command(_goal, _context, state) do
    send(:persistent_term.get(BB.Command.CancelOptionTest), {:started, self()})
    {:noreply, state}
  end

  @impl BB.Command
  def result(_state), do: {:ok, :done}
end

defmodule BB.Command.CancelOptionTest.GatedInit do
  @moduledoc """
  Stands in for a command whose `init/1` waits on something, such as
  hardware, which it does until the test lets it go on.
  """
  use BB.Command

  @impl BB.Command
  def init(opts) do
    send(:persistent_term.get(BB.Command.CancelOptionTest), {:in_init, self()})

    receive do
      :go -> super(opts)
    end
  end

  @impl BB.Command
  def handle_command(_goal, _context, state) do
    send(:persistent_term.get(BB.Command.CancelOptionTest), {:started, self()})
    {:noreply, state}
  end

  @impl BB.Command
  def result(_state), do: {:ok, :done}
end

defmodule BB.Command.CancelOptionTest.Blocks do
  @moduledoc false
  use BB.Command

  @impl BB.Command
  def handle_command(_goal, _context, state) do
    send(:persistent_term.get(BB.Command.CancelOptionTest), {:blocking, self()})

    receive do
      :release -> {:stop, :normal, state}
    end
  end

  @impl BB.Command
  def result(_state), do: {:ok, :done}
end

defmodule BB.Command.CancelOptionTest do
  @moduledoc """
  A command with `cancel` starts only once the commands it cancels have
  stopped, which they do together, and the runtime kills any that take longer
  than its `:cancel_timeout`. The runtime goes on answering while it waits.
  """
  use ExUnit.Case, async: false

  import ExUnit.CaptureLog

  alias BB.Command.Event
  alias BB.Error.Category.Full, as: CategoryFull
  alias BB.Error.State.{NotAllowed, Preempted}
  alias BB.Message
  alias BB.Robot.Runtime
  alias BB.Safety.Controller

  defmodule Robot do
    @moduledoc false
    use BB
    import BB.Unit

    alias BB.Command.CancelOptionTest.{Blocks, CallsRuntime, GatedInit, HoldsOnStop, ReportsStart}

    commands do
      category :motion do
        concurrency_limit 2
      end

      category :calibration

      command :arm do
        handler BB.Command.Arm
        allowed_states [:disarmed]
        cancel [:calibration]
      end

      command :disarm do
        handler BB.Command.Disarm
      end

      command :calibrate do
        handler HoldsOnStop
        category :calibration
        allowed_states [:disarmed]
      end

      command :moving do
        handler HoldsOnStop
      end

      command :calls_runtime do
        handler CallsRuntime
      end

      command :blocked do
        handler Blocks
      end

      command :reports_start do
        handler ReportsStart
      end

      command :reports_start_disarmed do
        handler ReportsStart
        allowed_states [:disarmed]
      end

      command :gated_init do
        handler GatedInit
      end

      command :gated_init_disarmed do
        handler GatedInit
        allowed_states [:disarmed]
      end

      command :redirect do
        handler ReportsStart
        cancel [:default]
      end

      command :moving_together do
        handler HoldsOnStop
        category :motion
      end

      command :redirect_motion do
        handler ReportsStart
        cancel [:motion]
      end

      command :redirect_within_motion do
        handler ReportsStart
        category :motion
        cancel [:motion]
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

  setup do
    :persistent_term.put(__MODULE__, self())
    :ok
  end

  describe "a command that cancels others" do
    setup do
      start_robot()
    end

    test "starts only once the command it cancels has stopped, and the runtime answers meanwhile" do
      {:ok, _moving} = Robot.moving()
      redirecting = Task.async(fn -> Robot.redirect() end)
      assert_receive {:stopping, moving, running}
      refute :redirect in running

      assert %{default: {2, 1}} = Runtime.category_availability(Robot)
      refute Runtime.executing?(Robot)
      refute Runtime.executing?(Robot, :default)
      refute_received {:started, _redirect}
      send(moving, :finish)

      assert {:ok, redirect} = Task.await(redirecting)
      assert_receive {:started, ^redirect}
      assert %{default: {1, 1}} = Runtime.category_availability(Robot)
    end

    test "starts once a cancelled command that calls the runtime as it stops has stopped" do
      {:ok, calls_runtime} = Robot.calls_runtime()
      ref = Process.monitor(calls_runtime)

      assert {:ok, redirect} = Robot.redirect()
      assert_receive {:DOWN, ^ref, :process, ^calls_runtime, {:shutdown, :cancelled}}
      assert_receive {:started, ^redirect}
    end

    test "is refused in favour of a disarm requested while it waits" do
      {:ok, moving} = Robot.moving()
      redirecting = Task.async(fn -> Robot.redirect() end)
      assert_receive {:stopping, ^moving, _running}

      log = capture_log(fn -> assert :ok = BB.Safety.disarm(Robot) end)
      refute log =~ "could not start"

      assert {:error, %Preempted{preempted_operation: :redirect, preempting_operation: :disarm}} =
               Task.await(redirecting)

      assert BB.Safety.state(Robot) == :disarmed
      send(moving, :finish)
    end

    test "is refused in favour of another command that cancels its category while it waits" do
      {:ok, moving} = Robot.moving()
      first = Task.async(fn -> Robot.redirect() end)
      assert_receive {:stopping, ^moving, _running}

      second = Task.async(fn -> Robot.redirect() end)

      assert {:error, %Preempted{preempted_operation: :redirect, preempting_operation: :redirect}} =
               Task.await(first)

      refute_received {:started, _redirect}
      send(moving, :finish)

      assert {:ok, redirect} = Task.await(second)
      assert_receive {:started, ^redirect}
    end

    test "leaves a command waiting to start in a category it doesn't cancel alone" do
      runtime = BB.Process.whereis(Robot, Runtime)
      {:ok, moving_together} = Robot.moving_together()
      redirecting = Task.async(fn -> Robot.redirect_motion() end)
      assert_receive {:stopping, ^moving_together, _running}

      :erlang.trace(runtime, true, [:receive])
      within_motion = Task.async(fn -> Robot.redirect_within_motion() end)
      within_motion_pid = within_motion.pid

      assert_receive {:trace, ^runtime, :receive,
                      {:"$gen_call", {^within_motion_pid, _tag},
                       {:execute, :redirect_within_motion, _goal, _execution_id}}}

      :erlang.trace(runtime, false, [:receive])
      assert %{default: {1, 1}, motion: {2, 2}} = Runtime.category_availability(Robot)
      send(moving_together, :finish)

      assert {:ok, redirect} = Task.await(redirecting)
      assert {:ok, redirect_within_motion} = Task.await(within_motion)
      assert_receive {:started, ^redirect}
      assert_receive {:started, ^redirect_within_motion}
    end

    test "keeps the slots of the commands it cancels taken while they stop" do
      {:ok, first} = Robot.moving_together()
      {:ok, second} = Robot.moving_together()
      redirecting = Task.async(fn -> Robot.redirect_motion() end)
      assert_receive {:stopping, ^first, _running}
      assert_receive {:stopping, ^second, _running}

      assert {:error, %CategoryFull{category: :motion, limit: 2}} = Robot.moving_together()

      send(first, :finish)
      send(second, :finish)
      assert {:ok, _redirect} = Task.await(redirecting)
    end

    test "isn't started if its caller has gone by the time it could start" do
      BB.subscribe(Robot, [:command, :moving])
      {:ok, moving} = Robot.moving()
      caller = spawn(fn -> Robot.redirect() end)
      caller_ref = Process.monitor(caller)
      assert_receive {:stopping, ^moving, _running}

      Process.exit(caller, :kill)
      assert_receive {:DOWN, ^caller_ref, :process, ^caller, :killed}
      send(moving, :finish)

      assert_receive {:bb, [:command, :moving, _execution_id],
                      %Message{payload: %Event{status: :cancelled}}}

      assert %{default: {0, 1}} = Runtime.category_availability(Robot)
      assert BB.Command.list(Robot) == []
      refute_received {:started, _redirect}
    end

    test "stops every command it cancels together" do
      {:ok, first} = Robot.moving_together()
      {:ok, second} = Robot.moving_together()
      redirecting = Task.async(fn -> Robot.redirect_motion() end)

      assert_receive {:stopping, ^first, _running}
      assert_receive {:stopping, ^second, _running}
      send(first, :finish)
      send(second, :finish)

      assert {:ok, redirect} = Task.await(redirecting)
      assert_receive {:started, ^redirect}
    end

    test "publishes :cancelled for the command it cancels once that command has stopped" do
      BB.subscribe(Robot, [:command, :moving])
      {:ok, moving} = Robot.moving()

      assert_receive {:bb, [:command, :moving, execution_id],
                      %Message{payload: %Event{status: :started}}}

      redirecting = Task.async(fn -> Robot.redirect() end)
      assert_receive {:stopping, ^moving, _running}
      send(moving, :finish)
      assert {:ok, _redirect} = Task.await(redirecting)

      assert_receive {:bb, [:command, :moving, ^execution_id],
                      %Message{
                        payload: %Event{
                          status: :cancelled,
                          data: %{reason: {:shutdown, :cancelled}}
                        }
                      }}
    end

    test "is refused if the robot is disarmed while it waits" do
      {:ok, _moving} = Robot.moving()
      redirecting = Task.async(fn -> Robot.redirect() end)
      assert_receive {:stopping, moving, _running}

      :ok = Controller.disarm(Robot, [])
      send(moving, :finish)

      assert {:error, :safety_state_changed} = Task.await(redirecting)
      assert BB.Command.list(Robot) == []
    end

    test "is refused if the robot is disarmed and re-armed while it waits" do
      {:ok, _moving} = Robot.moving()
      redirecting = Task.async(fn -> Robot.redirect() end)
      assert_receive {:stopping, moving, _running}

      :ok = Controller.disarm(Robot, [])
      :ok = Controller.arm(Robot)
      :sys.get_state(BB.Process.whereis(Robot, Runtime))
      assert Runtime.operational_state(Robot) == :idle
      send(moving, :finish)

      assert {:error, :safety_state_changed} = Task.await(redirecting)
      assert BB.Command.list(Robot) == []
    end

    test "is refused if the robot is disarmed and re-armed while it tells the commands it cancels to stop" do
      {:ok, moving} = Robot.moving()
      redirecting = suspend_stop(fn -> Robot.redirect() end)

      :ok = Controller.disarm(Robot, [])
      :ok = Controller.arm(Robot)
      assert_receive {:stopping, ^moving, _running}
      send(moving, :finish)
      resume_stop(redirecting)

      assert {:error, :safety_state_changed} = Task.await(redirecting.task)
      refute_received {:started, _redirect}
      assert BB.Command.list(Robot) == []
    end

    test "gives up the slot of a command still stopping when a disarm drops it" do
      BB.subscribe(Robot, [:command, :moving])
      {:ok, stopping} = Robot.moving()

      assert_receive {:bb, [:command, :moving, stopping_id],
                      %Message{payload: %Event{status: :started}}}

      redirecting = Task.async(fn -> Robot.redirect() end)
      assert_receive {:stopping, ^stopping, _running}

      :ok = BB.Safety.disarm(Robot)
      assert {:error, %Preempted{}} = Task.await(redirecting)
      :ok = BB.Safety.arm(Robot)

      {:ok, moving} = Robot.moving()
      send(stopping, :finish)

      assert_receive {:bb, [:command, :moving, ^stopping_id],
                      %Message{payload: %Event{status: :cancelled}}}

      assert {:error, %CategoryFull{category: :default, limit: 1}} = Robot.moving()

      :ok = BB.Safety.disarm(Robot)
      assert_receive {:stopping, ^moving, _running}
      send(moving, :finish)
    end
  end

  describe "a command" do
    setup do
      start_robot()
    end

    test "is refused if the robot is disarmed and re-armed while it starts" do
      starting = suspend_start(fn -> Robot.reports_start() end)

      :ok = Controller.disarm(Robot, [])
      :ok = Controller.arm(Robot)
      resume_start(starting)

      assert {:error, :safety_state_changed} = Task.await(starting.task)
      assert BB.Command.list(Robot) == []
      refute_received {:started, _reports_start}
    end

    test "doesn't run if the robot is disarmed and re-armed while its own init/1 runs" do
      starting = Task.async(fn -> Robot.gated_init() end)
      assert_receive {:in_init, gated}

      :ok = Controller.disarm(Robot, [])
      :ok = Controller.arm(Robot)
      send(gated, :go)

      assert {:ok, ^gated} = Task.await(starting)
      assert {:error, :safety_state_changed} = BB.Command.await(gated)
      refute_received {:started, ^gated}
    end

    test "allowed while disarmed is refused if the robot is latched in :error while it starts" do
      :ok = Controller.disarm(Robot, [])
      starting = suspend_start(fn -> Robot.reports_start_disarmed() end)

      :ok = Controller.arm(Robot)
      {:ok, epoch} = BB.Safety.epoch(Robot)
      Controller.transition_to_error(Robot, epoch)
      assert BB.Safety.state(Robot) == :error
      resume_start(starting)

      assert {:error, :safety_state_changed} = Task.await(starting.task)
      assert BB.Command.list(Robot) == []
      refute_received {:started, _reports_start}
    end

    test "allowed while disarmed is refused if the robot is armed and disarmed again while it starts" do
      :ok = Controller.disarm(Robot, [])
      starting = suspend_start(fn -> Robot.reports_start_disarmed() end)

      :ok = Controller.arm(Robot)
      :ok = Controller.disarm(Robot, [])
      resume_start(starting)

      assert {:error, :safety_state_changed} = Task.await(starting.task)
      assert BB.Command.list(Robot) == []
      refute_received {:started, _reports_start}
    end

    test "allowed while disarmed is refused if the robot is armed, latched in :error and force-disarmed while it starts" do
      :ok = Controller.disarm(Robot, [])
      starting = suspend_start(fn -> Robot.reports_start_disarmed() end)

      arm_latch_and_force_disarm()
      resume_start(starting)

      assert {:error, :safety_state_changed} = Task.await(starting.task)
      assert BB.Command.list(Robot) == []
      refute_received {:started, _reports_start}
    end

    test "to arm doesn't re-arm a robot that was armed, latched in :error and force-disarmed while it started" do
      :ok = Controller.disarm(Robot, [])
      starting = suspend_start(fn -> Robot.arm() end)

      arm_latch_and_force_disarm()
      resume_start(starting)

      assert {:error, :safety_state_changed} = Task.await(starting.task)
      assert BB.Safety.state(Robot) == :disarmed
    end

    test "allowed while disarmed doesn't run if the robot is armed and disarmed again while its own init/1 runs" do
      :ok = Controller.disarm(Robot, [])
      starting = Task.async(fn -> Robot.gated_init_disarmed() end)
      assert_receive {:in_init, gated}

      :ok = Controller.arm(Robot)
      :ok = Controller.disarm(Robot, [])
      send(gated, :go)

      assert {:ok, ^gated} = Task.await(starting)
      assert {:error, :safety_state_changed} = BB.Command.await(gated)
      refute_received {:started, ^gated}
    end
  end

  describe "a disarm command that drops running commands" do
    setup do
      start_robot()
    end

    test "disarms the robot if it is disarmed directly and re-armed while it tells them to stop" do
      {:ok, moving} = Robot.moving()
      disarming = suspend_stop(fn -> Robot.disarm() end)

      :ok = Controller.disarm(Robot, [])
      :ok = Controller.arm(Robot)
      assert_receive {:stopping, ^moving, _running}
      send(moving, :finish)
      resume_stop(disarming)

      assert {:ok, disarm} = Task.await(disarming.task)
      assert {:ok, :disarmed, next_state: :disarmed} = BB.Command.await(disarm)
      assert BB.Safety.state(Robot) == :disarmed
    end

    test "is refused as on a disarmed robot if the robot is disarmed directly while it tells them to stop" do
      {:ok, moving} = Robot.moving()
      disarming = suspend_stop(fn -> Robot.disarm() end)

      :ok = Controller.disarm(Robot, [])
      assert_receive {:stopping, ^moving, _running}
      send(moving, :finish)
      resume_stop(disarming)

      assert {:error, %NotAllowed{current_state: :disarmed}} = Task.await(disarming.task)
      assert BB.Safety.state(Robot) == :disarmed
      assert BB.Command.list(Robot) == []
    end
  end

  describe "a disarm command" do
    setup do
      start_robot()
    end

    test "disarms the robot if it is disarmed directly and re-armed while it starts" do
      starting = suspend_start(fn -> Robot.disarm() end)

      :ok = Controller.disarm(Robot, [])
      :ok = Controller.arm(Robot)
      resume_start(starting)

      assert {:ok, disarm} = Task.await(starting.task)
      assert {:ok, :disarmed, next_state: :disarmed} = BB.Command.await(disarm)
      assert BB.Safety.state(Robot) == :disarmed
    end

    test "is refused as on a disarmed robot, and leaves its pre-disarm state, if the robot is disarmed directly while it starts" do
      starting = suspend_start(fn -> Robot.disarm() end)

      :ok = Controller.disarm(Robot, [])
      resume_start(starting)

      assert {:error, %NotAllowed{current_state: :disarmed}} = Task.await(starting.task)
      :ok = Controller.arm(Robot)
      assert Runtime.operational_state(Robot) == :idle
    end
  end

  describe "an arm command waiting for the commands it cancels to stop" do
    setup do
      start_supervised!(Robot)
      :ok
    end

    test "is refused in favour of a disarm requested while it waits" do
      {:ok, calibrate} = Robot.calibrate()
      arming = Task.async(fn -> BB.Safety.arm(Robot) end)
      assert_receive {:stopping, ^calibrate, _running}

      assert {:error, :already_disarmed} = BB.Safety.disarm(Robot)
      send(calibrate, :finish)

      assert {:error, %Preempted{preempted_operation: :arm, preempting_operation: :disarm}} =
               Task.await(arming)

      assert BB.Safety.state(Robot) == :disarmed
    end

    test "is refused if the robot is disarmed directly while it waits" do
      {:ok, calibrate} = Robot.calibrate()
      arming = Task.async(fn -> BB.Safety.arm(Robot) end)
      assert_receive {:stopping, ^calibrate, _running}

      assert {:error, :already_disarmed} = Controller.disarm(Robot, [])
      send(calibrate, :finish)

      assert {:error, :safety_state_changed} = Task.await(arming)
      assert BB.Safety.state(Robot) == :disarmed
    end
  end

  describe "a command that cancels others, with a short cancel timeout" do
    setup do
      start_robot(cancel_timeout: 1)
    end

    test "starts once a cancelled command blocked in a callback has been killed" do
      BB.subscribe(Robot, [:command, :blocked])
      {:ok, blocked} = Robot.blocked()
      ref = Process.monitor(blocked)
      assert_receive {:blocking, ^blocked}

      assert {:ok, redirect} = Robot.redirect()
      assert_receive {:DOWN, ^ref, :process, ^blocked, :killed}
      assert_receive {:started, ^redirect}

      assert_receive {:bb, [:command, :blocked, _execution_id],
                      %Message{payload: %Event{status: :cancelled, data: %{reason: :killed}}}}
    end
  end

  # Runs the command from a task, and returns once the runtime has asked the
  # command supervisor, which it holds suspended, to start it.
  defp suspend_start(request) do
    runtime = BB.Process.whereis(Robot, Runtime)
    command_supervisor = BB.Process.whereis(Robot, BB.CommandSupervisor)

    :erlang.trace(command_supervisor, true, [:receive])
    :sys.suspend(command_supervisor)
    task = Task.async(request)
    assert_receive {:trace, ^command_supervisor, :receive, {:"$gen_call", {^runtime, _}, _}}
    :erlang.trace(command_supervisor, false, [:receive])

    %{task: task, command_supervisor: command_supervisor}
  end

  defp resume_start(%{command_supervisor: command_supervisor}),
    do: :sys.resume(command_supervisor)

  # Runs the command from a task, and returns once the runtime has asked the
  # task supervisor, which it holds suspended, to stop a running command.
  defp suspend_stop(request) do
    runtime = BB.Process.whereis(Robot, Runtime)
    task_supervisor = BB.Process.whereis(Robot, BB.TaskSupervisor)

    :erlang.trace(task_supervisor, true, [:receive])
    :sys.suspend(task_supervisor)
    task = Task.async(request)
    assert_receive {:trace, ^task_supervisor, :receive, {:"$gen_call", {^runtime, _}, _}}
    :erlang.trace(task_supervisor, false, [:receive])

    %{task: task, task_supervisor: task_supervisor}
  end

  defp resume_stop(%{task_supervisor: task_supervisor}), do: :sys.resume(task_supervisor)

  defp arm_latch_and_force_disarm do
    :ok = Controller.arm(Robot)
    {:ok, epoch} = BB.Safety.epoch(Robot)
    :ok = Controller.transition_to_error(Robot, epoch)
    :ok = Controller.force_disarm(Robot)
  end

  defp start_robot(opts \\ []) do
    start_supervised!({Robot, opts})
    :ok = BB.Safety.arm(Robot)
    :ok
  end
end
