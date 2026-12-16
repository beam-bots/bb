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
  than its `:cancel_timeout`.
  """
  use ExUnit.Case, async: false

  alias BB.Command.Event
  alias BB.Message
  alias BB.Robot.Runtime
  alias BB.Safety.Controller

  defmodule Robot do
    @moduledoc false
    use BB
    import BB.Unit

    alias BB.Command.CancelOptionTest.{Blocks, CallsRuntime, HoldsOnStop, ReportsStart}

    commands do
      category :motion do
        concurrency_limit 2
      end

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

      command :moving_together do
        handler HoldsOnStop
        category :motion
      end

      command :redirect_motion do
        handler ReportsStart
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

    test "starts only once the command it cancels has stopped" do
      {:ok, _moving} = Robot.moving()
      redirecting = Task.async(fn -> Robot.redirect() end)
      assert_receive {:stopping, moving, running}
      refute :redirect in running

      assert runtime_stopping_a_command?()
      send(moving, :finish)

      assert {:ok, redirect} = Task.await(redirecting)
      assert_receive {:started, ^redirect}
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

    test "starts once a cancelled command that calls the runtime as it stops has been killed" do
      {:ok, calls_runtime} = Robot.calls_runtime()
      ref = Process.monitor(calls_runtime)

      assert {:ok, redirect} = Robot.redirect()
      assert_receive {:DOWN, ^ref, :process, ^calls_runtime, :killed}
      assert_receive {:started, ^redirect}
    end
  end

  defp runtime_stopping_a_command? do
    {:current_stacktrace, stacktrace} =
      Robot |> BB.Process.whereis(Runtime) |> Process.info(:current_stacktrace)

    Enum.any?(stacktrace, &match?({Task, :await_many, _arity, _location}, &1))
  end

  defp start_robot(opts \\ []) do
    start_supervised!({Robot, opts})
    :ok = BB.Safety.arm(Robot)
    :ok
  end
end
