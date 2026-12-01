# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Command.MoveToTest do
  use ExUnit.Case, async: true

  alias BB.Command.Context
  alias BB.Command.MoveTo
  alias BB.Error.Invalid.Command, as: InvalidCommand
  alias BB.Error.Kinematics.Unreachable
  alias BB.Math.Transform
  alias BB.Math.Vec3
  alias BB.Message.Geometry.Point3D
  alias BB.Robot.State, as: RobotState
  alias BB.Test.MockSolver

  defmodule MoveToTestRobot do
    @moduledoc false
    use BB
    import BB.Unit

    topology do
      link :base_link do
        joint :shoulder_joint do
          type(:revolute)

          axis do
          end

          limit do
            lower(~u(-90 degree))
            upper(~u(90 degree))
            effort(~u(10 newton_meter))
            velocity(~u(90 degree_per_second))
          end

          actuator :shoulder_servo, BB.Test.MockActuator

          link :upper_arm do
            joint :tip_joint do
              type(:fixed)

              origin do
                x(~u(0.3 meter))
              end

              link(:tip)
            end
          end
        end
      end
    end
  end

  defmodule ReportsTargetSolver do
    @moduledoc false
    @behaviour BB.IK.Solver

    # Each multi-target solve runs in its own task, so this reports the target
    # it was given to the process that started the task.
    def solve(_robot, _state, _source_link, target_link, target, _opts) do
      [caller | _] = Process.get(:"$callers")
      send(caller, {:solved, target_link, target})
      {:ok, %{}, %{iterations: 1, residual: 0.0, reached: true}}
    end
  end

  # Helper to call handle_command/3 and extract result
  defp call_command(goal, context) do
    {:stop, :normal, state} = MoveTo.handle_command(goal, context, %{result: nil})
    MoveTo.result(state)
  end

  defp context do
    robot = MoveToTestRobot.robot()
    {:ok, robot_state} = RobotState.new(robot)

    %Context{
      robot_module: MoveToTestRobot,
      robot: robot,
      robot_state: robot_state,
      execution_id: make_ref()
    }
  end

  describe "handle_command/3" do
    test "returns error when target is missing in single-target mode" do
      robot = MoveToTestRobot.robot()
      {:ok, robot_state} = RobotState.new(robot)

      context = %Context{
        robot_module: MoveToTestRobot,
        robot: robot,
        robot_state: robot_state,
        execution_id: make_ref()
      }

      goal = %{target: {0.3, 0.0, 0.0}, solver: MockSolver}

      assert {:error, %InvalidCommand{argument: :target_link, reason: "required"}} =
               call_command(goal, context)
    end

    test "returns error when solver is missing in single-target mode" do
      robot = MoveToTestRobot.robot()
      {:ok, robot_state} = RobotState.new(robot)

      context = %Context{
        robot_module: MoveToTestRobot,
        robot: robot,
        robot_state: robot_state,
        execution_id: make_ref()
      }

      goal = %{target: Vec3.new(0.3, 0.0, 0.0), target_link: :tip}

      assert {:error, %InvalidCommand{argument: :solver, reason: "required"}} =
               call_command(goal, context)
    end

    # A command reports a missing `:source_link` as an invalid argument rather
    # than letting a `KeyError` escape from inside BB.Motion.
    test "returns error when source_link is missing in single-target mode" do
      robot = MoveToTestRobot.robot()
      {:ok, robot_state} = RobotState.new(robot)

      context = %Context{
        robot_module: MoveToTestRobot,
        robot: robot,
        robot_state: robot_state,
        execution_id: make_ref()
      }

      goal = %{target: Vec3.new(0.3, 0.0, 0.0), target_link: :tip, solver: MockSolver}

      assert {:error, %InvalidCommand{argument: :source_link, reason: "required"}} =
               call_command(goal, context)
    end

    test "returns error when source_link is missing in multi-target mode" do
      robot = MoveToTestRobot.robot()
      {:ok, robot_state} = RobotState.new(robot)

      context = %Context{
        robot_module: MoveToTestRobot,
        robot: robot,
        robot_state: robot_state,
        execution_id: make_ref()
      }

      goal = %{targets: %{tip: Vec3.new(0.3, 0.0, 0.0)}, solver: MockSolver}

      assert {:error, %InvalidCommand{argument: :source_link, reason: "required"}} =
               call_command(goal, context)
    end

    test "returns ok with metadata on success" do
      start_supervised!(MoveToTestRobot)
      :ok = BB.Safety.arm(MoveToTestRobot)

      robot = MoveToTestRobot.robot()
      {:ok, robot_state} = RobotState.new(robot)

      MockSolver.set_result(
        {:ok, %{shoulder_joint: 0.5},
         %{
           iterations: 10,
           residual: 0.001,
           reached: true
         }}
      )

      context = %Context{
        robot_module: MoveToTestRobot,
        robot: robot,
        robot_state: robot_state,
        execution_id: make_ref()
      }

      goal = %{
        target: Vec3.new(0.3, 0.0, 0.0),
        target_link: :tip,
        source_link: :base_link,
        solver: MockSolver
      }

      {:ok, meta} = call_command(goal, context)

      assert meta.reached == true
      assert meta.iterations == 10
    end

    test "returns error on solver failure" do
      start_supervised!(MoveToTestRobot)
      :ok = BB.Safety.arm(MoveToTestRobot)

      robot = MoveToTestRobot.robot()
      {:ok, robot_state} = RobotState.new(robot)

      MockSolver.set_result(
        {:error, MockSolver.unreachable_error(:tip, iterations: 50, residual: 0.5)}
      )

      context = %Context{
        robot_module: MoveToTestRobot,
        robot: robot,
        robot_state: robot_state,
        execution_id: make_ref()
      }

      goal = %{
        target: Vec3.new(10.0, 0.0, 0.0),
        target_link: :tip,
        source_link: :base_link,
        solver: MockSolver
      }

      {:error, %Unreachable{} = error} = call_command(goal, context)

      assert error.iterations == 50
      assert error.residual == 0.5
    end

    test "passes solver options through" do
      start_supervised!(MoveToTestRobot)
      :ok = BB.Safety.arm(MoveToTestRobot)

      robot = MoveToTestRobot.robot()
      {:ok, robot_state} = RobotState.new(robot)

      MockSolver.set_result({:ok, %{}, %{iterations: 1, residual: 0.0, reached: true}})

      context = %Context{
        robot_module: MoveToTestRobot,
        robot: robot,
        robot_state: robot_state,
        execution_id: make_ref()
      }

      goal = %{
        target: Vec3.new(0.3, 0.0, 0.0),
        target_link: :tip,
        source_link: :base_link,
        solver: MockSolver,
        max_iterations: 100,
        tolerance: 0.01,
        respect_limits: false
      }

      {:ok, _meta} = call_command(goal, context)

      {_robot, _state, _source, _link, _target, opts} = MockSolver.last_call()
      assert opts[:max_iterations] == 100
      assert opts[:tolerance] == 0.01
      assert opts[:respect_limits] == false
    end

    test "handles multi-target mode" do
      start_supervised!(MoveToTestRobot)
      :ok = BB.Safety.arm(MoveToTestRobot)

      robot = MoveToTestRobot.robot()
      {:ok, robot_state} = RobotState.new(robot)

      MockSolver.set_result(
        {:ok, %{shoulder_joint: 0.5}, %{iterations: 10, residual: 0.001, reached: true}}
      )

      context = %Context{
        robot_module: MoveToTestRobot,
        robot: robot,
        robot_state: robot_state,
        execution_id: make_ref()
      }

      goal = %{
        targets: %{tip: {0.3, 0.0, 0.0}},
        source_link: :base_link,
        solver: MockSolver
      }

      {:ok, results} = call_command(goal, context)

      assert Map.has_key?(results, :tip)
      assert {:ok, _positions, _meta} = results[:tip]
    end

    test "passes every target form BB.Motion accepts to the solver in single-target mode" do
      context = context()
      position = Vec3.new(0.3, 0.0, 0.1)
      pointing_down = {:axis, Vec3.new(0.0, 0.0, -1.0)}

      for target <- [position, {position, pointing_down}, Transform.translation(position)] do
        goal = %{target: target, target_link: :tip, source_link: :base_link, solver: MockSolver}

        assert {:ok, _meta} = call_command(goal, context)
        assert {_robot, _state, :base_link, :tip, ^target, _opts} = MockSolver.last_call()
      end
    end

    test "converts a Point3D target to a Vec3, with or without an orientation" do
      context = context()
      position = Vec3.new(0.3, 0.0, 0.1)
      point = %Point3D{vec: position}
      pointing_down = {:axis, Vec3.new(0.0, 0.0, -1.0)}

      for {target, expected} <- [
            {point, position},
            {{point, pointing_down}, {position, pointing_down}}
          ] do
        goal = %{target: target, target_link: :tip, source_link: :base_link, solver: MockSolver}

        assert {:ok, _meta} = call_command(goal, context)
        assert {_robot, _state, :base_link, :tip, ^expected, _opts} = MockSolver.last_call()
      end
    end

    test "normalises every target the same way in multi-target mode" do
      position = Vec3.new(0.3, 0.0, 0.1)
      pointing_down = {:axis, Vec3.new(0.0, 0.0, -1.0)}
      transform = Transform.translation(Vec3.new(0.2, 0.0, 0.0))

      goal = %{
        targets: %{tip: {%Point3D{vec: position}, pointing_down}, upper_arm: transform},
        source_link: :base_link,
        solver: ReportsTargetSolver
      }

      assert {:ok, _results} = call_command(goal, context())

      assert_received {:solved, :tip, {^position, ^pointing_down}}
      assert_received {:solved, :upper_arm, ^transform}
    end

    test "returns error when targets missing solver" do
      robot = MoveToTestRobot.robot()
      {:ok, robot_state} = RobotState.new(robot)

      context = %Context{
        robot_module: MoveToTestRobot,
        robot: robot,
        robot_state: robot_state,
        execution_id: make_ref()
      }

      goal = %{targets: %{tip: {0.3, 0.0, 0.0}}}

      assert {:error, %InvalidCommand{argument: :solver, reason: "required"}} =
               call_command(goal, context)
    end

    test "returns error when neither target nor targets provided" do
      robot = MoveToTestRobot.robot()
      {:ok, robot_state} = RobotState.new(robot)

      context = %Context{
        robot_module: MoveToTestRobot,
        robot: robot,
        robot_state: robot_state,
        execution_id: make_ref()
      }

      goal = %{solver: MockSolver}

      assert {:error,
              %InvalidCommand{
                argument: :target_or_targets,
                reason: "required: must specify either :target or :targets"
              }} =
               call_command(goal, context)
    end
  end
end
