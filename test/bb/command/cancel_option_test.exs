# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Command.CancelOptionTest.HoldsOnStop do
  @moduledoc """
  Stands in for a motion command that sends its actuator a final hold as it
  stops, which it does only once the test lets it.
  """
  use BB.Command

  @impl BB.Command
  def handle_command(_goal, _context, state), do: {:noreply, state}

  @impl BB.Command
  def result(_state), do: {:ok, :stopped}

  @impl BB.Command
  def terminate(_reason, _state) do
    send(:persistent_term.get(BB.Command.CancelOptionTest), {:stopping, self()})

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
  stopped, without the runtime blocking while they do.
  """
  use ExUnit.Case, async: false

  import ExUnit.CaptureLog

  alias BB.Error.State.Preempted
  alias BB.Robot.Runtime

  defmodule Robot do
    @moduledoc false
    use BB
    import BB.Unit

    alias BB.Command.CancelOptionTest.{Blocks, CallsRuntime, HoldsOnStop, ReportsStart}

    commands do
      command :arm do
        handler BB.Command.Arm
        allowed_states [:disarmed]
      end

      command :disarm do
        handler BB.Command.Disarm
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

      command :redirect do
        handler ReportsStart
        cancel [:default]
      end

      command :also_redirect do
        handler ReportsStart
        cancel [:default]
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

    test "starts only once the command it cancels has stopped" do
      {:ok, _moving} = Robot.moving()
      redirecting = Task.async(fn -> Robot.redirect() end)
      assert_receive {:stopping, moving}

      :sys.get_state(BB.Process.whereis(Robot, Runtime))
      refute Enum.any?(Runtime.executing_commands(Robot), &(&1.name == :redirect))

      send(moving, :finish)
      assert {:ok, redirect} = Task.await(redirecting)
      assert_receive {:started, ^redirect}
    end

    test "answers a command that calls the runtime as it stops" do
      {:ok, calls_runtime} = Robot.calls_runtime()
      ref = Process.monitor(calls_runtime)

      assert {:ok, redirect} = Robot.redirect()
      assert_receive {:started, ^redirect}

      assert_receive {:DOWN, ^ref, :process, ^calls_runtime, reason}
      refute reason == :killed
    end

    test "turns away a command waiting to start when another cancels it" do
      {:ok, _blocked} = Robot.blocked()
      assert_receive {:blocking, blocked}

      redirecting = start_waiting(fn -> Robot.redirect() end)
      also_redirecting = start_waiting(fn -> Robot.also_redirect() end)

      assert {:error,
              %Preempted{preempted_operation: :redirect, preempting_operation: :also_redirect}} =
               Task.await(redirecting)

      send(blocked, :release)
      assert {:ok, also_redirect} = Task.await(also_redirecting)
      assert_receive {:started, ^also_redirect}
    end

    test "is turned away by a disarm, which doesn't wait" do
      {:ok, _blocked} = Robot.blocked()
      assert_receive {:blocking, blocked}

      redirecting = start_waiting(fn -> Robot.redirect() end)

      log = capture_log(fn -> assert :ok = BB.Safety.disarm(Robot) end)
      refute log =~ "could not start"

      assert {:error, %Preempted{preempted_operation: :redirect, preempting_operation: :disarm}} =
               Task.await(redirecting)

      assert BB.Safety.state(Robot) == :disarmed
      send(blocked, :release)
    end
  end

  describe "a command that cancels one blocked in a callback" do
    setup do
      start_robot(cancel_timeout: :infinity)
    end

    test "leaves the runtime answering while it waits" do
      {:ok, _blocked} = Robot.blocked()
      assert_receive {:blocking, blocked}

      redirecting = start_waiting(fn -> Robot.redirect() end)

      assert is_boolean(Runtime.executing?(Robot))
      refute_received {:started, _}

      send(blocked, :release)
      assert {:ok, redirect} = Task.await(redirecting)
      assert_receive {:started, ^redirect}
    end
  end

  describe "a command that cancels one blocked in a callback, with a short cancel timeout" do
    setup do
      start_robot(cancel_timeout: 1)
    end

    test "starts once the blocked command has been killed" do
      {:ok, blocked} = Robot.blocked()
      ref = Process.monitor(blocked)
      assert_receive {:blocking, ^blocked}

      assert {:ok, redirect} = Robot.redirect()
      assert_receive {:DOWN, ^ref, :process, ^blocked, :killed}
      assert_receive {:started, ^redirect}
    end
  end

  defp start_robot(opts \\ []) do
    start_supervised!({Robot, opts})
    :ok = BB.Safety.arm(Robot)
    :ok
  end

  # Starts the call in a task and returns once the runtime has received it.
  defp start_waiting(call) do
    runtime = BB.Process.whereis(Robot, Runtime)
    :erlang.trace(runtime, true, [:receive])
    task = Task.async(call)
    task_pid = task.pid

    assert_receive {:trace, ^runtime, :receive,
                    {:"$gen_call", {^task_pid, _}, {:execute, _, _, _}}}

    :erlang.trace(runtime, false, [:receive])
    task
  end
end
