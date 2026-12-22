# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.MotionTest do
  use ExUnit.Case, async: true

  import ExUnit.CaptureLog

  alias BB.Command.Context
  alias BB.Error.Hardware.DeviceError
  alias BB.Error.Kinematics.MultiFailed
  alias BB.Error.Kinematics.Unreachable
  alias BB.Error.State.ActuatorNotRunning
  alias BB.Error.State.CommandPending
  alias BB.Error.State.NotArmed
  alias BB.Motion
  alias BB.Robot.State, as: RobotState
  alias BB.Test.MockSolver

  defmodule CrashingActuator do
    @moduledoc false
    use BB.Actuator, options_schema: []

    @impl BB.Actuator
    def disarm(_opts), do: :ok

    @impl BB.Actuator
    def capabilities(_opts), do: [:position_feedback]

    @impl BB.Actuator
    def init(opts) do
      bb = Keyword.fetch!(opts, :bb)
      BB.Safety.register(__MODULE__, robot: bb.robot, path: bb.path)
      {:ok, %{}}
    end

    @impl BB.Actuator
    def handle_command(_message, _state), do: raise("servo bus fault")
  end

  defmodule RefusingActuator do
    @moduledoc false
    use BB.Actuator, options_schema: []

    alias BB.Error.Hardware.DeviceError

    @impl BB.Actuator
    def disarm(_opts), do: :ok

    @impl BB.Actuator
    def capabilities(_opts), do: [:position_feedback]

    @impl BB.Actuator
    def init(opts) do
      bb = Keyword.fetch!(opts, :bb)
      BB.Safety.register(__MODULE__, robot: bb.robot, path: bb.path)
      {:ok, %{}}
    end

    @impl BB.Actuator
    def handle_command(_message, state),
      do: {:reply, {:error, DeviceError.exception(device: :servo, error_code: 3)}, state}
  end

  defmodule RefusingMotionRobot do
    @moduledoc false
    use BB

    topology do
      link :base_link do
        joint :refusing_joint do
          type(:revolute)

          limit do
            effort(~u(10 newton_meter))
            velocity(~u(90 degree_per_second))
          end

          actuator :refusing_servo, BB.MotionTest.RefusingActuator
          link(:refusing_arm)
        end
      end
    end
  end

  defmodule SlowMotionRobot do
    @moduledoc false
    use BB

    topology do
      link :base_link do
        joint :slow_joint do
          type(:revolute)

          limit do
            effort(~u(10 newton_meter))
            velocity(~u(90 degree_per_second))
          end

          actuator :slow_servo, {BB.Test.RecordingActuator, gated: true}
          link(:slow_arm)
        end

        joint :steady_joint do
          type(:revolute)

          limit do
            effort(~u(10 newton_meter))
            velocity(~u(90 degree_per_second))
          end

          actuator :steady_servo, BB.Test.MockActuator
          link(:steady_arm)
        end
      end
    end
  end

  defmodule CrashingMotionRobot do
    @moduledoc false
    use BB

    topology do
      link :base_link do
        joint :crashing_joint do
          type(:revolute)

          limit do
            effort(~u(10 newton_meter))
            velocity(~u(90 degree_per_second))
          end

          actuator :crashing_servo, BB.MotionTest.CrashingActuator
          link(:crashing_arm)
        end

        joint :steady_joint do
          type(:revolute)

          limit do
            effort(~u(10 newton_meter))
            velocity(~u(90 degree_per_second))
          end

          actuator :steady_servo, BB.Test.MockActuator
          link(:steady_arm)
        end
      end
    end
  end

  defmodule IgnoredActuator do
    @moduledoc false
    use BB.Actuator, options_schema: []

    @impl BB.Actuator
    def disarm(_opts), do: :ok

    @impl BB.Actuator
    def capabilities(_opts), do: [:position_feedback]

    @impl BB.Actuator
    def init(_opts), do: :ignore

    @impl BB.Actuator
    def handle_command(_message, state), do: {:noreply, state}
  end

  defmodule LateAndMissingMotionRobot do
    @moduledoc false
    use BB

    topology do
      link :base_link do
        joint :late_joint do
          type(:revolute)

          limit do
            effort(~u(10 newton_meter))
            velocity(~u(90 degree_per_second))
          end

          actuator :late_servo, {BB.Test.RecordingActuator, gated: true}
          link(:late_arm)
        end

        joint :missing_joint do
          type(:revolute)

          limit do
            effort(~u(10 newton_meter))
            velocity(~u(90 degree_per_second))
          end

          actuator :missing_servo, BB.MotionTest.IgnoredActuator
          link(:missing_arm)
        end
      end
    end
  end

  defmodule MotionTestRobot do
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
            joint :elbow_joint do
              type(:revolute)

              origin do
                x(~u(0.3 meter))
              end

              axis do
              end

              limit do
                lower(~u(-90 degree))
                upper(~u(90 degree))
                effort(~u(5 newton_meter))
                velocity(~u(90 degree_per_second))
              end

              actuator :elbow_servo, BB.Test.MockActuator

              link :forearm do
                joint :tip_joint do
                  type(:fixed)

                  origin do
                    x(~u(0.2 meter))
                  end

                  link(:tip)
                end
              end
            end
          end
        end
      end
    end
  end

  defmodule TwoLeggedRobot do
    @moduledoc false
    use BB

    topology do
      link :body do
        joint :left_hip do
          type(:revolute)

          limit do
            effort(~u(10 newton_meter))
            velocity(~u(90 degree_per_second))
          end

          actuator :left_hip_servo, BB.Test.MockActuator
          link(:left_foot)
        end

        joint :right_hip do
          type(:revolute)

          limit do
            effort(~u(10 newton_meter))
            velocity(~u(90 degree_per_second))
          end

          actuator :right_hip_servo, BB.Test.MockActuator
          link(:right_foot)
        end
      end
    end
  end

  defmodule SolvesWholeRobot do
    @moduledoc false
    @behaviour BB.IK.Solver

    # Answers the way the real solvers do: a configuration for every joint in
    # the robot, with the joints outside the chain left where they are. Each
    # chain's joints are set to the target's x coordinate.
    def solve(robot, robot_state, source_link, target_link, {x, _y, _z}, _opts) do
      {:ok, chain} = BB.Robot.path_between(robot, source_link, target_link)

      configurations =
        robot_state
        |> RobotState.get_all_configurations()
        |> Map.new(fn {joint, current} ->
          if joint in chain, do: {joint, x}, else: {joint, current}
        end)

      {:ok, configurations, %{iterations: 1, residual: 0.0, reached: true}}
    end
  end

  describe "solve_only/4" do
    test "calls solver with correct arguments" do
      robot = MotionTestRobot.robot()
      {:ok, robot_state} = RobotState.new(robot)
      target = {0.3, 0.2, 0.1}

      MockSolver.set_result(
        {:ok, %{shoulder_joint: 0.5, elbow_joint: 0.3},
         %{
           iterations: 10,
           residual: 0.001,
           reached: true
         }}
      )

      context = %Context{
        robot_module: MotionTestRobot,
        robot: robot,
        robot_state: robot_state,
        execution_id: make_ref()
      }

      {:ok, positions, meta} =
        Motion.solve_only(context, :tip, target, source_link: :base_link, solver: MockSolver)

      assert positions == %{shoulder_joint: 0.5, elbow_joint: 0.3}
      assert meta.iterations == 10
      assert meta.residual == 0.001
      assert meta.reached == true

      {called_robot, _called_state, called_source, called_link, called_target, _opts} =
        MockSolver.last_call()

      assert called_robot == robot
      assert called_source == :base_link
      assert called_link == :tip
      assert called_target == target
    end

    # No default anywhere: the root is right for a fixed-base arm and silently
    # wrong for a robot whose base floats, so a missing `:source_link` must be
    # loud rather than quietly producing the contaminated chain.
    test "requires :source_link with no default" do
      robot = MotionTestRobot.robot()
      {:ok, robot_state} = RobotState.new(robot)

      context = %Context{
        robot_module: MotionTestRobot,
        robot: robot,
        robot_state: robot_state,
        execution_id: make_ref()
      }

      assert_raise KeyError, fn ->
        Motion.solve_only(context, :tip, {0.3, 0.2, 0.1}, solver: MockSolver)
      end

      assert_raise KeyError, fn ->
        Motion.move_to(context, :tip, {0.3, 0.2, 0.1}, solver: MockSolver)
      end

      assert_raise KeyError, fn ->
        Motion.solve_only_multi(context, %{tip: {0.3, 0.2, 0.1}}, solver: MockSolver)
      end

      assert_raise KeyError, fn ->
        Motion.move_to_multi(context, %{tip: {0.3, 0.2, 0.1}}, solver: MockSolver)
      end
    end

    test "does not pass :source_link on to the solver as an option" do
      robot = MotionTestRobot.robot()
      {:ok, robot_state} = RobotState.new(robot)

      context = %Context{
        robot_module: MotionTestRobot,
        robot: robot,
        robot_state: robot_state,
        execution_id: make_ref()
      }

      {:ok, _positions, _meta} =
        Motion.solve_only(context, :tip, {0.3, 0.2, 0.1},
          source_link: :base_link,
          solver: MockSolver
        )

      {_robot, _state, _source, _link, _target, opts} = MockSolver.last_call()

      refute Keyword.has_key?(opts, :source_link)
      refute Keyword.has_key?(opts, :solver)
    end

    test "passes solver options through" do
      robot = MotionTestRobot.robot()
      {:ok, robot_state} = RobotState.new(robot)

      MockSolver.set_result({:ok, %{}, %{iterations: 1, residual: 0.0, reached: true}})

      context = %Context{
        robot_module: MotionTestRobot,
        robot: robot,
        robot_state: robot_state,
        execution_id: make_ref()
      }

      Motion.solve_only(context, :tip, {0.3, 0.2, 0.1},
        source_link: :base_link,
        solver: MockSolver,
        max_iterations: 100,
        tolerance: 0.01,
        respect_limits: false
      )

      {_robot, _state, _source, _link, _target, opts} = MockSolver.last_call()
      assert opts[:max_iterations] == 100
      assert opts[:tolerance] == 0.01
      assert opts[:respect_limits] == false
    end

    test "returns solver error" do
      robot = MotionTestRobot.robot()
      {:ok, robot_state} = RobotState.new(robot)

      MockSolver.set_result(
        {:error, MockSolver.unreachable_error(:tip, iterations: 50, residual: 0.5)}
      )

      context = %Context{
        robot_module: MotionTestRobot,
        robot: robot,
        robot_state: robot_state,
        execution_id: make_ref()
      }

      {:error, %Unreachable{} = error} =
        Motion.solve_only(context, :tip, {10.0, 0.0, 0.0},
          source_link: :base_link,
          solver: MockSolver
        )

      assert error.iterations == 50
      assert error.residual == 0.5
    end
  end

  describe "move_to/4" do
    test "commands the joints without writing the commanded positions into state" do
      start_supervised!(MotionTestRobot)
      :ok = BB.Safety.arm(MotionTestRobot)

      robot = MotionTestRobot.robot()
      {:ok, robot_state} = RobotState.new(robot)

      MockSolver.set_result(
        {:ok, %{shoulder_joint: 0.5, elbow_joint: 0.3},
         %{
           iterations: 10,
           residual: 0.001,
           reached: true
         }}
      )

      context = %Context{
        robot_module: MotionTestRobot,
        robot: robot,
        robot_state: robot_state,
        execution_id: make_ref()
      }

      {:ok, meta} =
        Motion.move_to(context, :tip, {0.3, 0.2, 0.1},
          source_link: :base_link,
          solver: MockSolver
        )

      assert meta.reached == true

      # Where the joint ends up is a sensor's to report; a commanded position
      # isn't a measured one.
      assert RobotState.get_configuration(robot_state, :shoulder_joint) == {:ok, 0.0}
      assert RobotState.get_configuration(robot_state, :elbow_joint) == {:ok, 0.0}
    end

    test "passes the actuator hints on rather than dropping them with the solver's" do
      start_supervised!(MotionTestRobot)
      :ok = BB.Safety.arm(MotionTestRobot)
      BB.subscribe(MotionTestRobot, [:actuator])

      robot = MotionTestRobot.robot()
      {:ok, robot_state} = RobotState.new(robot)

      MockSolver.set_result(
        {:ok, %{shoulder_joint: 0.5}, %{iterations: 10, residual: 0.001, reached: true}}
      )

      context = %Context{
        robot_module: MotionTestRobot,
        robot: robot,
        robot_state: robot_state,
        execution_id: make_ref()
      }

      {:ok, _meta} =
        Motion.move_to(context, :tip, {0.3, 0.2, 0.1},
          source_link: :base_link,
          solver: MockSolver,
          velocity: 0.25,
          duration: 400
        )

      assert_receive {:bb, _path, %{payload: %{velocity: 0.25, duration: 400}}}, 500
    end

    test "returns an actuator's refusal rather than the solver's metadata" do
      start_supervised!(MotionTestRobot)

      robot = MotionTestRobot.robot()
      {:ok, robot_state} = RobotState.new(robot)

      MockSolver.set_result(
        {:ok, %{shoulder_joint: 0.5}, %{iterations: 10, residual: 0.001, reached: true}}
      )

      context = %Context{
        robot_module: MotionTestRobot,
        robot: robot,
        robot_state: robot_state,
        execution_id: make_ref()
      }

      assert {:error, %NotArmed{}} =
               Motion.move_to(context, :tip, {0.3, 0.2, 0.1},
                 source_link: :base_link,
                 solver: MockSolver
               )
    end

    test "does not update state on error" do
      robot = MotionTestRobot.robot()
      {:ok, robot_state} = RobotState.new(robot)

      RobotState.set_configuration(robot_state, :shoulder_joint, 1.0)
      RobotState.set_configuration(robot_state, :elbow_joint, 1.0)

      MockSolver.set_result(
        {:error, MockSolver.unreachable_error(:tip, iterations: 50, residual: 0.5)}
      )

      context = %Context{
        robot_module: MotionTestRobot,
        robot: robot,
        robot_state: robot_state,
        execution_id: make_ref()
      }

      {:error, %Unreachable{}} =
        Motion.move_to(context, :tip, {10.0, 0.0, 0.0},
          source_link: :base_link,
          solver: MockSolver
        )

      assert RobotState.get_configuration(robot_state, :shoulder_joint) == {:ok, 1.0}
      assert RobotState.get_configuration(robot_state, :elbow_joint) == {:ok, 1.0}
    end
  end

  describe "send_positions/3" do
    test "leaves robot state to the sensors" do
      start_supervised!(MotionTestRobot)
      :ok = BB.Safety.arm(MotionTestRobot)
      BB.subscribe(MotionTestRobot, [:actuator])

      robot = MotionTestRobot.robot()
      {:ok, robot_state} = RobotState.new(robot)

      context = %Context{
        robot_module: MotionTestRobot,
        robot: robot,
        robot_state: robot_state,
        execution_id: make_ref()
      }

      positions = %{shoulder_joint: 0.7, elbow_joint: 0.4}
      :ok = Motion.send_positions(context, positions)

      assert_receive {:bb, _path, %{payload: %{position: 0.7}}}, 500

      assert RobotState.get_configuration(robot_state, :shoulder_joint) == {:ok, 0.0}
      assert RobotState.get_configuration(robot_state, :elbow_joint) == {:ok, 0.0}
    end

    test "passes the actuator hints on to the actuators" do
      start_supervised!(MotionTestRobot)
      :ok = BB.Safety.arm(MotionTestRobot)
      BB.subscribe(MotionTestRobot, [:actuator])

      robot = MotionTestRobot.robot()
      {:ok, robot_state} = RobotState.new(robot)

      context = %Context{
        robot_module: MotionTestRobot,
        robot: robot,
        robot_state: robot_state,
        execution_id: make_ref()
      }

      :ok =
        Motion.send_positions(context, %{shoulder_joint: 0.7},
          velocity: 0.25,
          duration: 400
        )

      assert_receive {:bb, _path, %{payload: %{velocity: 0.25, duration: 400}}}, 500
    end

    test "returns an actuator's refusal rather than reporting success" do
      start_supervised!(MotionTestRobot)

      robot = MotionTestRobot.robot()
      {:ok, robot_state} = RobotState.new(robot)

      context = %Context{
        robot_module: MotionTestRobot,
        robot: robot,
        robot_state: robot_state,
        execution_id: make_ref()
      }

      assert {:error, %NotArmed{}} =
               Motion.send_positions(context, %{shoulder_joint: 0.7, elbow_joint: 0.4})
    end

    test "returns a late actuator as a value rather than exiting the caller" do
      start_supervised!(SlowMotionRobot)
      :ok = BB.Safety.arm(SlowMotionRobot)

      assert {:error, %CommandPending{actuator: :slow_servo}} =
               Motion.send_positions(SlowMotionRobot, %{slow_joint: 0.7, steady_joint: 0.4},
                 timeout: 50
               )

      release(SlowMotionRobot, :slow_servo)
    end

    test "reports a missing actuator ahead of a late one, whichever was commanded first" do
      start_supervised!(LateAndMissingMotionRobot)
      :ok = BB.Safety.arm(LateAndMissingMotionRobot)

      assert {:error, %ActuatorNotRunning{actuator: :missing_servo}} =
               Motion.send_positions(
                 LateAndMissingMotionRobot,
                 %{late_joint: 0.7, missing_joint: 0.4},
                 timeout: 50
               )

      release(LateAndMissingMotionRobot, :late_servo)
    end

    test "passes reply_on_reject? on, so a driver's refusal reaches a :direct caller" do
      start_supervised!(RefusingMotionRobot)
      :ok = BB.Safety.arm(RefusingMotionRobot)
      command_id = make_ref()

      assert :ok =
               Motion.send_positions(RefusingMotionRobot, %{refusing_joint: 0.7},
                 delivery: :direct,
                 command_id: command_id,
                 reply_on_reject?: true
               )

      assert_receive {:bb, :command_rejected, :refusing_servo, ^command_id, %DeviceError{}},
                     500
    end

    test "an actuator crashing mid-command exits the caller in a way it can catch" do
      start_supervised!(CrashingMotionRobot)
      :ok = BB.Safety.arm(CrashingMotionRobot)

      capture_log(fn ->
        assert {{%RuntimeError{}, _stacktrace}, {GenServer, :call, _}} =
                 catch_exit(
                   Motion.send_positions(CrashingMotionRobot, %{
                     crashing_joint: 0.7,
                     steady_joint: 0.4
                   })
                 )
      end)

      assert {:messages, []} = Process.info(self(), :messages)
    end
  end

  describe "telemetry" do
    setup do
      robot = MotionTestRobot.robot()
      {:ok, robot_state} = RobotState.new(robot)
      handler_id = {__MODULE__, make_ref()}
      test_pid = self()

      :telemetry.attach_many(
        handler_id,
        [
          [:bb, :motion, :solve, :stop],
          [:bb, :motion, :move_to, :stop],
          [:bb, :motion, :send_positions, :stop]
        ],
        fn event, _measurements, metadata, _config ->
          send(test_pid, {:telemetry, event, metadata})
        end,
        nil
      )

      on_exit(fn -> :telemetry.detach(handler_id) end)

      context = %Context{
        robot_module: MotionTestRobot,
        robot: robot,
        robot_state: robot_state,
        execution_id: make_ref()
      }

      %{context: context}
    end

    test "a solve's stop metadata keeps its start metadata on success", %{context: context} do
      MockSolver.set_result({:ok, %{}, %{iterations: 3, residual: 0.0, reached: true}})

      {:ok, _positions, _meta} =
        Motion.solve_only(context, :tip, {0.3, 0.2, 0.1},
          source_link: :base_link,
          solver: MockSolver
        )

      assert_receive {:telemetry, [:bb, :motion, :solve, :stop],
                      %{
                        robot: MotionTestRobot,
                        target_link: :tip,
                        solver: MockSolver,
                        iterations: 3,
                        reached: true
                      }}
    end

    test "a solve's stop metadata keeps its start metadata on failure", %{context: context} do
      MockSolver.set_result({:error, MockSolver.unreachable_error(:tip)})

      {:error, %Unreachable{}} =
        Motion.solve_only(context, :tip, {10.0, 0.0, 0.0},
          source_link: :base_link,
          solver: MockSolver
        )

      assert_receive {:telemetry, [:bb, :motion, :solve, :stop],
                      %{
                        robot: MotionTestRobot,
                        target_link: :tip,
                        solver: MockSolver,
                        error: Unreachable
                      }}
    end

    test "a move's stop metadata keeps its start metadata on failure", %{context: context} do
      MockSolver.set_result({:error, MockSolver.unreachable_error(:tip)})

      {:error, %Unreachable{}} =
        Motion.move_to(context, :tip, {10.0, 0.0, 0.0},
          source_link: :base_link,
          solver: MockSolver
        )

      assert_receive {:telemetry, [:bb, :motion, :move_to, :stop],
                      %{
                        robot: MotionTestRobot,
                        target_link: :tip,
                        solver: MockSolver,
                        error: Unreachable
                      }}
    end

    test "a send's stop metadata keeps its start metadata", %{context: context} do
      start_supervised!(MotionTestRobot)
      :ok = BB.Safety.arm(MotionTestRobot)

      :ok = Motion.send_positions(context, %{shoulder_joint: 0.7})

      assert_receive {:telemetry, [:bb, :motion, :send_positions, :stop],
                      %{robot: MotionTestRobot, joint_count: 1, delivery: :pubsub}}
    end
  end

  describe "with runtime" do
    test "accepts robot module and fetches robot/state from runtime" do
      start_supervised!(MotionTestRobot)

      MockSolver.set_result(
        {:ok, %{shoulder_joint: 0.5, elbow_joint: 0.3},
         %{
           iterations: 10,
           residual: 0.001,
           reached: true
         }}
      )

      {:ok, _positions, meta} =
        Motion.solve_only(MotionTestRobot, :tip, {0.3, 0.2, 0.1},
          source_link: :base_link,
          solver: MockSolver
        )

      assert meta.reached == true

      {called_robot, _state, _source, _link, _target, _opts} = MockSolver.last_call()
      assert called_robot.name == MotionTestRobot
    end
  end

  describe "solve_only_multi/3" do
    test "solves multiple targets" do
      robot = MotionTestRobot.robot()
      {:ok, robot_state} = RobotState.new(robot)

      MockSolver.set_result(
        {:ok, %{shoulder_joint: 0.5}, %{iterations: 10, residual: 0.001, reached: true}}
      )

      context = %Context{
        robot_module: MotionTestRobot,
        robot: robot,
        robot_state: robot_state,
        execution_id: make_ref()
      }

      targets = %{tip: {0.3, 0.2, 0.1}, upper_arm: {0.2, 0.1, 0.0}}

      {:ok, results} =
        Motion.solve_only_multi(context, targets, source_link: :base_link, solver: MockSolver)

      assert Map.has_key?(results, :tip)
      assert Map.has_key?(results, :upper_arm)
      assert {:ok, _positions, _meta} = results[:tip]
    end

    test "returns error on first failure" do
      robot = MotionTestRobot.robot()
      {:ok, robot_state} = RobotState.new(robot)

      context = %Context{
        robot_module: MotionTestRobot,
        robot: robot,
        robot_state: robot_state,
        execution_id: make_ref()
      }

      targets = %{tip: {0.3, 0.2, 0.1}, upper_arm: {10.0, 0.0, 0.0}}

      defmodule FailOnSecondSolver do
        @behaviour BB.IK.Solver

        alias BB.Error.Kinematics.Unreachable

        def solve(_robot, _state, _source_link, target_link, _target, _opts) do
          if target_link == :upper_arm do
            {:error,
             %Unreachable{
               target_link: :upper_arm,
               iterations: 50,
               residual: 0.5,
               reason: "Target beyond workspace"
             }}
          else
            {:ok, %{shoulder_joint: 0.5}, %{iterations: 10, residual: 0.001, reached: true}}
          end
        end
      end

      {:error, %MultiFailed{failed_link: :upper_arm, error: %Unreachable{}} = failure} =
        Motion.solve_only_multi(context, targets,
          source_link: :base_link,
          solver: FailOnSecondSolver
        )

      assert {:error, %Unreachable{}} = failure.partial_results[:upper_arm]
    end
  end

  describe "move_to_multi/3" do
    test "moves to multiple targets" do
      start_supervised!(MotionTestRobot)
      :ok = BB.Safety.arm(MotionTestRobot)

      robot = MotionTestRobot.robot()
      {:ok, robot_state} = RobotState.new(robot)

      MockSolver.set_result(
        {:ok, %{shoulder_joint: 0.5, elbow_joint: 0.3},
         %{iterations: 10, residual: 0.001, reached: true}}
      )

      context = %Context{
        robot_module: MotionTestRobot,
        robot: robot,
        robot_state: robot_state,
        execution_id: make_ref()
      }

      targets = %{tip: {0.3, 0.2, 0.1}}

      {:ok, results} =
        Motion.move_to_multi(context, targets, source_link: :base_link, solver: MockSolver)

      assert {:ok, _positions, meta} = results[:tip]
      assert meta.reached == true
    end

    test "reports an actuator's refusal unwrapped, since no target failed" do
      start_supervised!(MotionTestRobot)

      robot = MotionTestRobot.robot()
      {:ok, robot_state} = RobotState.new(robot)

      # Each target is solved in its own task, which doesn't inherit the process
      # dictionary `MockSolver` keeps its answer in, so this one carries its own.
      defmodule SolvesShoulder do
        @behaviour BB.IK.Solver

        def solve(_robot, _state, _source_link, _target_link, _target, _opts) do
          {:ok, %{shoulder_joint: 0.5}, %{iterations: 10, residual: 0.001, reached: true}}
        end
      end

      context = %Context{
        robot_module: MotionTestRobot,
        robot: robot,
        robot_state: robot_state,
        execution_id: make_ref()
      }

      assert {:error, %NotArmed{}} =
               Motion.move_to_multi(context, %{tip: {0.3, 0.2, 0.1}},
                 source_link: :base_link,
                 solver: SolvesShoulder
               )
    end

    test "commands each limb with its own solution, not another limb's unchanged joints" do
      start_supervised!(TwoLeggedRobot)
      :ok = BB.Safety.arm(TwoLeggedRobot)
      BB.subscribe(TwoLeggedRobot, [:actuator])

      robot = TwoLeggedRobot.robot()
      {:ok, left_path} = BB.Robot.actuator_path(robot, :left_hip_servo)
      {:ok, right_path} = BB.Robot.actuator_path(robot, :right_hip_servo)
      left_topic = [:actuator | left_path]
      right_topic = [:actuator | right_path]

      targets = %{left_foot: {0.3, 0.0, 0.0}, right_foot: {-0.4, 0.0, 0.0}}

      {:ok, _results} =
        Motion.move_to_multi(TwoLeggedRobot, targets,
          source_link: :body,
          solver: SolvesWholeRobot
        )

      assert_receive {:bb, ^left_topic, %{payload: %{position: left_position}}}
      assert_receive {:bb, ^right_topic, %{payload: %{position: right_position}}}
      assert left_position == 0.3
      assert right_position == -0.4
    end
  end

  defp release(robot_module, actuator),
    do: send(BB.Process.whereis(robot_module, actuator), :release)
end
