# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Robot.RuntimeTest do
  use ExUnit.Case, async: true
  alias BB.Error.State.NotAllowed, as: StateError
  alias BB.Robot.Runtime
  alias BB.StateMachine.Transition

  defmodule TestRobot do
    @moduledoc false
    use BB

    topology do
      link :base_link do
      end
    end
  end

  defmodule RobotWithCommands do
    @moduledoc false
    use BB

    commands do
      command :immediate do
        handler BB.Test.ImmediateSuccessCommand
        allowed_states [:idle]
      end

      command :async_cmd do
        handler BB.Test.AsyncCommand
        allowed_states [:idle]
      end

      command :rejecting do
        handler BB.Test.RejectingCommand
        allowed_states [:idle]
      end

      command :preemptable do
        handler BB.Test.AsyncCommand
        allowed_states [:idle]
        cancel [:default]
      end
    end

    topology do
      link :base_link do
      end
    end
  end

  defmodule RobotWithCategories do
    @moduledoc false
    use BB

    commands do
      command :immediate do
        handler BB.Test.ImmediateSuccessCommand
        allowed_states [:idle]
        category :immediate
      end

      category :immediate do
        concurrency_limit 1
      end

      category :motion do
        concurrency_limit 1
      end
    end

    topology do
      link :base_link do
      end
    end
  end

  describe "state machine lifecycle" do
    test "robot starts in disarmed state by default" do
      start_supervised!(TestRobot)

      assert Runtime.state(TestRobot) == :disarmed
      assert BB.Safety.armed?(TestRobot) == false
    end

    test "can arm robot via BB.Safety" do
      start_supervised!(TestRobot)

      assert :ok = BB.Safety.arm(TestRobot)
      assert BB.Safety.armed?(TestRobot) == true
      assert Runtime.state(TestRobot) == :idle
    end

    test "can transition to executing state when armed" do
      start_supervised!(TestRobot)

      :ok = BB.Safety.arm(TestRobot)
      {:ok, :executing} = Runtime.transition(TestRobot, :executing)
      assert Runtime.state(TestRobot) == :executing
    end

    test "can disarm robot via BB.Safety" do
      start_supervised!(TestRobot)

      :ok = BB.Safety.arm(TestRobot)
      assert Runtime.state(TestRobot) == :idle
      :ok = BB.Safety.disarm(TestRobot)
      assert Runtime.state(TestRobot) == :disarmed
      assert BB.Safety.armed?(TestRobot) == false
    end
  end

  describe "check_allowed/2" do
    test "returns :ok when current state is in allowed list" do
      start_supervised!(TestRobot)

      assert :ok = Runtime.check_allowed(TestRobot, [:disarmed, :idle])
    end

    test "returns error when current state is not in allowed list" do
      start_supervised!(TestRobot)

      assert {:error, %StateError{}} =
               Runtime.check_allowed(TestRobot, [:idle, :executing])
    end

    test "error contains current state and allowed states" do
      start_supervised!(TestRobot)

      {:error, error} = Runtime.check_allowed(TestRobot, [:idle, :executing])

      assert error.current_state == :disarmed
      assert error.allowed_states == [:idle, :executing]
    end
  end

  describe "state transition with idle state" do
    test "check_allowed works when armed" do
      start_supervised!(TestRobot)

      :ok = BB.Safety.arm(TestRobot)

      assert :ok = Runtime.check_allowed(TestRobot, [:idle])
      assert {:error, _} = Runtime.check_allowed(TestRobot, [:disarmed])
    end
  end

  describe "pubsub integration" do
    test "publishes state transitions to pubsub" do
      start_supervised!(TestRobot)

      BB.PubSub.subscribe(TestRobot, [:state_machine])

      :ok = BB.Safety.arm(TestRobot)

      assert_receive {:bb, [:state_machine],
                      %BB.Message{payload: %Transition{from: :disarmed, to: :armed}}}
    end

    test "does not publish when state doesn't change" do
      start_supervised!(TestRobot)

      :ok = BB.Safety.arm(TestRobot)

      BB.PubSub.subscribe(TestRobot, [:state_machine])

      # Already in :idle state, transitioning to :idle should not publish
      {:ok, :idle} = Runtime.transition(TestRobot, :idle)

      refute_received {:bb, [:state_machine], _}
    end
  end

  describe "robot state access" do
    test "can get the robot struct" do
      start_supervised!(TestRobot)

      robot = Runtime.get_robot(TestRobot)
      assert robot.name == TestRobot
    end

    test "can get the robot state (ETS)" do
      start_supervised!(TestRobot)

      robot_state = Runtime.get_robot_state(TestRobot)
      assert %BB.Robot.State{} = robot_state
    end
  end

  describe "command execution" do
    test "rejects command when not in allowed state" do
      start_supervised!(RobotWithCommands)

      # Errors for commands that can't start are returned directly
      assert {:error, %StateError{current_state: :disarmed}} =
               Runtime.execute(RobotWithCommands, :immediate, %{})
    end

    test "executes command that succeeds immediately" do
      start_supervised!(RobotWithCommands)

      :ok = BB.Safety.arm(RobotWithCommands)

      {:ok, cmd} = Runtime.execute(RobotWithCommands, :immediate, %{})
      assert {:ok, :done} = BB.Command.await(cmd)
    end

    test "rejects unknown commands" do
      start_supervised!(RobotWithCommands)

      :ok = BB.Safety.arm(RobotWithCommands)

      # Unknown commands return error directly
      assert {:error, {:unknown_command, :nonexistent}} =
               Runtime.execute(RobotWithCommands, :nonexistent, %{})
    end

    test "rejects a category name as an unknown command" do
      start_supervised!(RobotWithCategories)

      :ok = BB.Safety.arm(RobotWithCategories)

      assert {:error, {:unknown_command, :motion}} =
               Runtime.execute(RobotWithCategories, :motion, %{})
    end

    test "executes a command that shares its name with a category" do
      start_supervised!(RobotWithCategories)

      :ok = BB.Safety.arm(RobotWithCategories)

      {:ok, cmd} = Runtime.execute(RobotWithCategories, :immediate, %{})
      assert {:ok, :done} = BB.Command.await(cmd)
    end

    test "handler can return error" do
      start_supervised!(RobotWithCommands)

      :ok = BB.Safety.arm(RobotWithCommands)

      {:ok, cmd} = Runtime.execute(RobotWithCommands, :rejecting, %{})
      assert {:error, :not_allowed} = BB.Command.await(cmd)
    end

    test "async command transitions state to executing" do
      start_supervised!(RobotWithCommands)

      :ok = BB.Safety.arm(RobotWithCommands)

      {:ok, cmd} = Runtime.execute(RobotWithCommands, :async_cmd, %{notify: self()})

      assert_receive {:executing, ^cmd}, 500
      assert Runtime.state(RobotWithCommands) == :executing

      send(cmd, :complete)
    end

    test "async command transitions back to idle on completion" do
      start_supervised!(RobotWithCommands)

      :ok = BB.Safety.arm(RobotWithCommands)

      {:ok, cmd} = Runtime.execute(RobotWithCommands, :async_cmd, %{notify: self()})
      assert_receive {:executing, ^cmd}, 500
      BB.PubSub.subscribe(RobotWithCommands, [:state_machine])

      send(cmd, :complete)
      assert {:ok, :completed} = BB.Command.await(cmd)

      assert_receive {:bb, [:state_machine],
                      %BB.Message{payload: %Transition{from: :executing, to: :idle}}},
                     500

      assert Runtime.state(RobotWithCommands) == :idle
    end

    test "command can preempt executing command" do
      start_supervised!(RobotWithCommands)

      :ok = BB.Safety.arm(RobotWithCommands)

      {:ok, cmd1} = Runtime.execute(RobotWithCommands, :async_cmd, %{notify: self()})
      ref = Process.monitor(cmd1)
      assert_receive {:executing, ^cmd1}, 500
      assert Runtime.state(RobotWithCommands) == :executing

      # Start a preemptable command - it should cancel the first command
      {:ok, cmd2} = Runtime.execute(RobotWithCommands, :preemptable, %{notify: self()})
      assert_receive {:executing, ^cmd2}, 500

      # Wait for cmd1 to fully terminate (ensures result is in cache)
      assert_receive {:DOWN, ^ref, :process, ^cmd1, _reason}, 500

      # First command returns cancelled error
      assert {:error, :cancelled} = BB.Command.await(cmd1)

      # Second command should complete after we tell it to
      send(cmd2, :complete)
      assert {:ok, :completed} = BB.Command.await(cmd2)
    end

    test "non-preemptable command rejected when category full" do
      start_supervised!(RobotWithCommands)

      :ok = BB.Safety.arm(RobotWithCommands)

      {:ok, cmd} = Runtime.execute(RobotWithCommands, :async_cmd, %{notify: self()})
      assert_receive {:executing, ^cmd}, 500

      # Errors for rejected commands are returned directly
      # Category :default is at capacity (1/1) and :immediate doesn't have cancel option
      assert {:error, %BB.Error.Category.Full{category: :default, limit: 1, current: 1}} =
               Runtime.execute(RobotWithCommands, :immediate, %{})

      send(cmd, :complete)
    end
  end

  describe "addressing a running command by execution id" do
    test "executing_commands/1 reports the execution id used in PubSub paths" do
      start_supervised!(RobotWithCommands)

      :ok = BB.Safety.arm(RobotWithCommands)
      {:ok, _} = BB.PubSub.subscribe(RobotWithCommands, [:command])

      {:ok, cmd} = Runtime.execute(RobotWithCommands, :async_cmd, %{notify: self()})
      assert_receive {:executing, ^cmd}, 500
      assert_receive {:bb, [:command, :async_cmd, published_id], _}, 500

      [info] = Runtime.executing_commands(RobotWithCommands)

      assert info.execution_id == published_id
      assert info.name == :async_cmd
      assert info.pid == cmd
      assert info.category == :default
      assert %DateTime{} = info.started_at

      send(cmd, :complete)
    end

    test "whereis/2 finds the command, and forgets it once it exits" do
      start_supervised!(RobotWithCommands)

      :ok = BB.Safety.arm(RobotWithCommands)

      {:ok, cmd} = Runtime.execute(RobotWithCommands, :async_cmd, %{notify: self()})
      assert_receive {:executing, ^cmd}, 500

      [%{execution_id: execution_id}] = Runtime.executing_commands(RobotWithCommands)
      assert BB.Command.whereis(RobotWithCommands, execution_id) == cmd

      ref = Process.monitor(cmd)
      send(cmd, :complete)
      assert_receive {:DOWN, ^ref, :process, ^cmd, _}, 500

      assert BB.Command.whereis(RobotWithCommands, execution_id) == :undefined
      assert Runtime.executing_commands(RobotWithCommands) == []
    end

    test "a process which did not start the command can cancel it" do
      start_supervised!(RobotWithCommands)

      :ok = BB.Safety.arm(RobotWithCommands)

      # Start the command from a process that then goes away, so the only
      # handle on it is what the registry knows.
      test_pid = self()

      starter =
        spawn(fn ->
          {:ok, cmd} = Runtime.execute(RobotWithCommands, :async_cmd, %{notify: test_pid})
          send(test_pid, {:started, cmd})
        end)

      assert_receive {:started, cmd}, 500
      assert_receive {:executing, ^cmd}, 500
      refute Process.alive?(starter)

      [%{execution_id: execution_id}] = Runtime.executing_commands(RobotWithCommands)
      ref = Process.monitor(cmd)

      assert :ok = BB.Command.cancel(RobotWithCommands, execution_id)

      assert_receive {:DOWN, ^ref, :process, ^cmd, {:shutdown, :cancelled}}, 500
      assert {:error, :cancelled} = BB.Command.await(cmd)
      assert Runtime.state(RobotWithCommands) == :idle
    end

    test "cancelling an unknown execution id returns an error" do
      start_supervised!(RobotWithCommands)

      assert {:error, :not_found} = BB.Command.cancel(RobotWithCommands, make_ref())
      assert {:error, :not_found} = BB.Command.cancel(RobotWithCommands, "#Reference<0.0.0.0>")
    end

    test "an execution id survives a round trip through its encoded form" do
      start_supervised!(RobotWithCommands)

      :ok = BB.Safety.arm(RobotWithCommands)

      {:ok, cmd} = Runtime.execute(RobotWithCommands, :async_cmd, %{notify: self()})
      assert_receive {:executing, ^cmd}, 500

      [%{execution_id: execution_id}] = Runtime.executing_commands(RobotWithCommands)
      encoded = BB.Command.encode_execution_id(execution_id)

      assert is_binary(encoded)
      assert BB.Command.fetch_execution_id(RobotWithCommands, encoded) == {:ok, execution_id}
      assert BB.Command.whereis(RobotWithCommands, encoded) == cmd

      ref = Process.monitor(cmd)
      assert :ok = BB.Command.cancel(RobotWithCommands, encoded)
      assert_receive {:DOWN, ^ref, :process, ^cmd, {:shutdown, :cancelled}}, 500

      assert BB.Command.fetch_execution_id(RobotWithCommands, encoded) == :error
    end
  end

  describe "command cancellation" do
    test "cancel returns error when nothing executing" do
      start_supervised!(RobotWithCommands)

      assert {:error, :no_execution} = Runtime.cancel(RobotWithCommands)
    end

    test "cancel terminates running command" do
      start_supervised!(RobotWithCommands)

      :ok = BB.Safety.arm(RobotWithCommands)

      {:ok, cmd} = Runtime.execute(RobotWithCommands, :async_cmd, %{notify: self()})
      ref = Process.monitor(cmd)
      assert_receive {:executing, ^cmd}, 500

      assert :ok = Runtime.cancel(RobotWithCommands)

      # Cancellation is a graceful shutdown, not a crash, so the process exits
      # with `{:shutdown, :cancelled}` (which OTP does not log as an error report).
      assert_receive {:DOWN, ^ref, :process, ^cmd, {:shutdown, :cancelled}}, 500

      # Task returns cancelled error
      assert {:error, :cancelled} = BB.Command.await(cmd)

      # State transitions to idle synchronously on cancel
      assert Runtime.state(RobotWithCommands) == :idle
    end
  end

  describe "generated command functions" do
    test "robot module has generated command functions" do
      assert function_exported?(RobotWithCommands, :immediate, 0)
      assert function_exported?(RobotWithCommands, :immediate, 1)
      assert function_exported?(RobotWithCommands, :async_cmd, 0)
      assert function_exported?(RobotWithCommands, :async_cmd, 1)
    end

    test "generated functions execute commands and return tasks" do
      start_supervised!(RobotWithCommands)

      :ok = BB.Safety.arm(RobotWithCommands)

      {:ok, cmd} = RobotWithCommands.immediate()
      assert {:ok, :done} = BB.Command.await(cmd)
    end

    test "generated functions pass goals to handler" do
      start_supervised!(RobotWithCommands)

      :ok = BB.Safety.arm(RobotWithCommands)

      {:ok, cmd} = RobotWithCommands.async_cmd(notify: self())
      assert_receive {:executing, ^cmd}, 500
      send(cmd, :complete)
      assert {:ok, :completed} = BB.Command.await(cmd)
    end
  end

  describe "command events" do
    alias BB.Command.Event

    test "broadcasts command started event" do
      start_supervised!(RobotWithCommands)

      :ok = BB.Safety.arm(RobotWithCommands)

      BB.PubSub.subscribe(RobotWithCommands, [:command, :immediate])
      {:ok, cmd} = Runtime.execute(RobotWithCommands, :immediate, %{})

      assert_receive {:bb, [:command, :immediate, _ref],
                      %BB.Message{payload: %Event{status: :started}}}

      BB.Command.await(cmd)
    end

    test "broadcasts command succeeded event" do
      start_supervised!(RobotWithCommands)

      :ok = BB.Safety.arm(RobotWithCommands)

      BB.PubSub.subscribe(RobotWithCommands, [:command, :immediate])
      {:ok, cmd} = Runtime.execute(RobotWithCommands, :immediate, %{})
      BB.Command.await(cmd)

      assert_receive {:bb, [:command, :immediate, _ref],
                      %BB.Message{
                        payload: %Event{status: :succeeded, data: %{result: :done}}
                      }}
    end

    test "broadcasts command failed event" do
      start_supervised!(RobotWithCommands)

      :ok = BB.Safety.arm(RobotWithCommands)

      BB.PubSub.subscribe(RobotWithCommands, [:command, :rejecting])
      {:ok, cmd} = Runtime.execute(RobotWithCommands, :rejecting, %{})
      BB.Command.await(cmd)

      assert_receive {:bb, [:command, :rejecting, _ref],
                      %BB.Message{
                        payload: %Event{status: :failed, data: %{reason: :not_allowed}}
                      }}
    end
  end

  describe "coerce_goal/2" do
    alias BB.Dsl.Command.Argument

    test "passes through values that are already the declared type" do
      args = [%Argument{name: :ee_link, type: :atom}, %Argument{name: :radius, type: :float}]
      goal = %{ee_link: :gripper, radius: 0.5}

      assert Runtime.coerce_goal(goal, args) == goal
    end

    test "coerces string atoms via to_existing_atom" do
      _ = :pre_existing_atom
      args = [%Argument{name: :name, type: :atom}]

      assert Runtime.coerce_goal(%{name: "pre_existing_atom"}, args) == %{
               name: :pre_existing_atom
             }
    end

    test "leaves unknown atom strings alone rather than blowing up" do
      args = [%Argument{name: :name, type: :atom}]
      goal = %{name: "this_definitely_does_not_exist_as_an_atom_anywhere"}

      assert Runtime.coerce_goal(goal, args) == goal
    end

    test "parses integer and float strings from form submissions" do
      args = [
        %Argument{name: :points, type: :integer},
        %Argument{name: :radius, type: :float}
      ]

      assert Runtime.coerce_goal(%{points: "16", radius: "0.03"}, args) ==
               %{points: 16, radius: 0.03}
    end

    test "leaves unparseable numeric strings alone" do
      args = [%Argument{name: :n, type: :integer}]
      goal = %{n: "not a number"}

      assert Runtime.coerce_goal(goal, args) == goal
    end

    test "coerces boolean strings" do
      args = [%Argument{name: :flag, type: :boolean}]

      assert Runtime.coerce_goal(%{flag: "true"}, args) == %{flag: true}
      assert Runtime.coerce_goal(%{flag: "false"}, args) == %{flag: false}
    end

    test "coerces {:in, …} enum values to atom and validates membership" do
      args = [%Argument{name: :plane, type: {:in, [:xy, :xz, :yz]}}]

      assert Runtime.coerce_goal(%{plane: "xz"}, args) == %{plane: :xz}
      # A value outside the enum is passed through unchanged
      assert Runtime.coerce_goal(%{plane: "diagonal"}, args) == %{plane: "diagonal"}
    end

    test "fills declared defaults when keys are missing" do
      args = [
        %Argument{name: :radius, type: :float, default: 0.03},
        %Argument{name: :no_default, type: :integer}
      ]

      assert Runtime.coerce_goal(%{}, args) == %{radius: 0.03}
    end

    test "leaves keys that aren't declared in arguments alone" do
      args = [%Argument{name: :declared, type: :integer}]

      assert Runtime.coerce_goal(%{declared: "5", undeclared: "hello"}, args) ==
               %{declared: 5, undeclared: "hello"}
    end
  end
end
