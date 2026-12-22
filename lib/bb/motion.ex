# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Motion do
  @moduledoc """
  High-level motion primitives that bridge IK solving and actuator commands.

  This module provides functions for moving robot end-effectors to target
  positions using pluggable IK solvers. It handles the full workflow:
  solving IK and sending the resulting positions to actuators.

  ## Usage

  Single-target functions:
  - `move_to/4` - Solve IK for one target and send the actuator commands
  - `solve_only/4` - Solve IK without sending commands (for planning/validation)

  Multi-target functions (for coordinated motion like gait):
  - `move_to_multi/3` - Solve IK for multiple targets simultaneously
  - `solve_only_multi/3` - Solve multiple targets without sending commands

  Utility:
  - `send_positions/3` - Send pre-computed positions to actuators (bypasses IK)

  ## Context Sources

  Functions accept either:
  - A robot module (uses Runtime to get robot and state)
  - A `BB.Command.Context` struct (uses context fields directly)

  The second form is useful when implementing custom commands that need
  to perform IK-based motion.

  ## Examples

      alias BB.Math.Vec3

      # Single target
      target = Vec3.new(0.3, 0.2, 0.1)

      case BB.Motion.move_to(MyRobot, :gripper, target,
             source_link: :base_link, solver: BB.IK.FABRIK) do
        {:ok, meta} -> IO.puts("Solved in \#{meta.iterations} iterations")
        {:error, %{class: :kinematics} = error} -> IO.puts("Failed: \#{Exception.message(error)}")
      end

      # Multiple targets (for gait, coordinated motion)
      targets = %{left_foot: Vec3.new(0.1, 0.0, 0.0), right_foot: Vec3.new(-0.1, 0.0, 0.0)}
      case BB.Motion.move_to_multi(MyRobot, targets,
             source_link: :body, solver: BB.IK.FABRIK) do
        {:ok, results} -> IO.puts("All targets solved")
        {:error, error} -> IO.puts("Failed: \#{Exception.message(error)}")
      end

      # In a custom command handler (`use BB.Command`)
      def handle_command(%{target: target}, context, state) do
        result =
          case BB.Motion.move_to(context, :gripper, target,
                 source_link: :base_link, solver: BB.IK.FABRIK) do
            {:ok, meta} -> {:ok, %{residual: meta.residual}}
            {:error, error} -> {:error, error}
          end

        {:stop, :normal, %{state | result: result}}
      end

      # Just solve without moving (for validation)
      case BB.Motion.solve_only(MyRobot, :gripper, target,
             source_link: :base_link, solver: BB.IK.FABRIK) do
        {:ok, positions, meta} -> IO.inspect(positions, label: "Would set")
        {:error, %BB.Error.Kinematics.Unreachable{}} -> IO.puts("Cannot reach target")
      end

      # Send pre-computed positions
      positions = %{shoulder: 0.5, elbow: 1.2}
      :ok = BB.Motion.send_positions(MyRobot, positions, delivery: :direct)
  """

  alias BB.Actuator
  alias BB.Command.Context
  alias BB.Error.Kinematics.MultiFailed
  alias BB.Error.Severity
  alias BB.IK.Solver
  alias BB.Robot.Runtime

  @type target :: Solver.target()
  @type positions :: Solver.positions()
  @type meta :: Solver.meta()
  @type kinematics_error :: Solver.kinematics_error()
  @type robot_or_context :: module() | Context.t()
  @type delivery :: Actuator.delivery()
  @type targets :: %{atom() => target()}
  @type multi_results ::
          %{atom() => {:ok, positions(), meta()} | {:error, kinematics_error()}}

  @typedoc """
  Why a motion stopped: either the solver couldn't reach the target, or an
  actuator didn't take the command it was sent. It refused it, it didn't answer
  within `:timeout` (`BB.Error.State.CommandPending`, a `:warning` - the command
  is still queued and will most likely be applied late), or it wasn't running
  (`BB.Error.State.ActuatorNotRunning`).
  """
  @type motion_error :: kinematics_error() | BB.Error.t()

  @type motion_result :: {:ok, meta()} | {:error, motion_error()}
  @type solve_result :: {:ok, positions(), meta()} | {:error, kinematics_error()}
  @type multi_motion_result :: {:ok, multi_results()} | {:error, motion_error()}
  @type multi_solve_result :: {:ok, multi_results()} | {:error, MultiFailed.t()}

  @doc """
  Move an end-effector to a target position.

  Solves inverse kinematics for the given target and sends position commands
  to all actuators controlling the affected joints.

  Where the joints actually end up is reported by their sensors, so this does
  not write the solved positions into `BB.Robot.State` - a commanded position
  is not a measured one. A joint whose actuator has no position feedback wants
  a `BB.Sensor.OpenLoopPositionEstimator`.

  ## Options

  Required:
  - `:solver` - Module implementing `BB.IK.Solver` behaviour
  - `:source_link` - The link the chain starts at. No default: the root is right
    for a fixed-base arm and silently wrong for a robot whose base floats, so
    pass `BB.Robot.root_link(robot)` when you do mean the whole tree

  Optional:
  - `:delivery` - How to send actuator commands. `:pubsub` (default) publishes
    each command and waits for the actuator to accept it, reporting the first
    actuator error; `:broadcast` publishes each command and waits for nothing;
    `:direct` casts to each actuator and waits for nothing. Under the latter
    two a refusal is reported only through `:reply_on_reject?`, so both
    always return `:ok`
  - `:reply_on_reject?` - Under `:direct`, have each actuator send
    `{:bb, :command_rejected, actuator_name, command_id, error}` to the calling
    process when it, or its driver, refuses. Raises under any other delivery
  - `:velocity` - Velocity hint (passed to actuators)
  - `:duration` - Duration hint in milliseconds (passed to actuators)
  - `:command_id` - Correlation ID for feedback tracking (passed to actuators)
  - `:timeout` - How long to wait for each actuator to accept its command, in
    milliseconds (default 5000). Used only under `:pubsub`; neither of the
    others waits. An actuator that doesn't answer in time is reported as
    `BB.Error.State.CommandPending`, which is not a rollback: its command is
    still queued and will most likely be applied late
  - `:max_iterations` - Maximum solver iterations (passed to solver)
  - `:tolerance` - Convergence tolerance in metres (passed to solver)
  - `:respect_limits` - Whether to clamp to joint limits (passed to solver)

  ## Returns

  - `{:ok, meta}` - Successfully moved; meta contains solver info (iterations, residual, etc.)
  - `{:error, error}` - Failed; either a struct from `BB.Error.Kinematics` if
    the target couldn't be solved, or an actuator error if one didn't take the
    command it was sent (see `t:motion_error/0`)

  ## Examples

      BB.Motion.move_to(MyRobot, :gripper, BB.Math.Vec3.new(0.3, 0.2, 0.1),
        source_link: :base_link,
        solver: BB.IK.FABRIK
      )

      BB.Motion.move_to(context, :gripper, target,
        source_link: :base_link,
        solver: BB.IK.FABRIK,
        delivery: :direct,
        max_iterations: 100
      )
  """
  @spec move_to(robot_or_context(), atom(), target(), keyword()) :: motion_result()
  def move_to(robot_or_context, target_link, target, opts) do
    solver = Keyword.fetch!(opts, :solver)
    source_link = Keyword.fetch!(opts, :source_link)
    delivery = Keyword.get(opts, :delivery, :pubsub)
    solver_opts = extract_solver_opts(opts)
    actuator_opts = extract_actuator_opts(opts)

    {robot_module, robot, robot_state} = extract_context(robot_or_context)
    span_meta = %{robot: robot.name, target_link: target_link, solver: solver}

    :telemetry.span(
      [:bb, :motion, :move_to],
      span_meta,
      fn ->
        with {:ok, positions, meta} <-
               solver.solve(robot, robot_state, source_link, target_link, target, solver_opts),
             :ok <-
               send_positions_to_actuators(
                 robot_module,
                 robot,
                 positions,
                 delivery,
                 actuator_opts
               ) do
          extra_meta = %{
            iterations: meta.iterations,
            residual: meta.residual,
            reached: meta.reached
          }

          {{:ok, meta}, Map.merge(span_meta, extra_meta)}
        else
          {:error, error} -> {{:error, error}, Map.put(span_meta, :error, error.__struct__)}
        end
      end
    )
  end

  @doc """
  Solve IK without moving the robot.

  Useful for:
  - Validating that a target is reachable before committing
  - Planning multi-step motions
  - Visualising solutions before execution

  ## Options

  Same as `move_to/4` except `:delivery` is not used.

  ## Returns

  - `{:ok, positions, meta}` - Successfully solved; positions is a joint name → value map
  - `{:error, error}` - Failed to solve; error is a struct from `BB.Error.Kinematics`

  ## Examples

      # Check if target is reachable
      case BB.Motion.solve_only(MyRobot, :gripper, target,
             source_link: :base_link, solver: BB.IK.FABRIK) do
        {:ok, _positions, %{reached: true}} -> :reachable
        {:error, _} -> :unreachable
      end
  """
  @spec solve_only(robot_or_context(), atom(), target(), keyword()) :: solve_result()
  def solve_only(robot_or_context, target_link, target, opts) do
    solver = Keyword.fetch!(opts, :solver)
    source_link = Keyword.fetch!(opts, :source_link)
    solver_opts = extract_solver_opts(opts)

    {_robot_module, robot, robot_state} = extract_context(robot_or_context)
    span_meta = %{robot: robot.name, target_link: target_link, solver: solver}

    :telemetry.span(
      [:bb, :motion, :solve],
      span_meta,
      fn ->
        case solver.solve(robot, robot_state, source_link, target_link, target, solver_opts) do
          {:ok, _positions, meta} = result ->
            extra_meta = %{
              iterations: meta.iterations,
              residual: meta.residual,
              reached: meta.reached
            }

            {result, Map.merge(span_meta, extra_meta)}

          {:error, error} = result ->
            {result, Map.put(span_meta, :error, error.__struct__)}
        end
      end
    )
  end

  @doc """
  Move multiple end-effectors to target positions simultaneously.

  Useful for coordinated motion like walking gaits where multiple limbs
  must move together. Each target is solved independently and all actuator
  commands are sent together.

  Each target commands only the joints in its own chain, from `:source_link`
  down to the target link, so a solver's answer for joints elsewhere in the
  robot is ignored. Where two chains share a joint below `:source_link`, that
  joint is sent one target's solution and which one is unspecified, so choose
  targets whose chains don't overlap.

  If any target fails to solve, the operation stops and returns an error
  with information about which target failed. Targets solved before the
  failure are included in the results.

  ## Options

  Required:
  - `:solver` - Module implementing `BB.IK.Solver` behaviour
  - `:source_link` - The link the chain starts at. No default: the root is right
    for a fixed-base arm and silently wrong for a robot whose base floats, so
    pass `BB.Robot.root_link(robot)` when you do mean the whole tree

  Optional:
  - `:delivery` - How to send actuator commands. `:pubsub` (default) publishes
    each command and waits for the actuator to accept it, reporting the first
    actuator error; `:broadcast` publishes each command and waits for nothing;
    `:direct` casts to each actuator and waits for nothing. Under the latter
    two a refusal is reported only through `:reply_on_reject?`, so both
    always return `:ok`
  - `:reply_on_reject?` - Under `:direct`, have each actuator send
    `{:bb, :command_rejected, actuator_name, command_id, error}` to the calling
    process when it, or its driver, refuses. Raises under any other delivery
  - `:velocity` - Velocity hint (passed to actuators)
  - `:duration` - Duration hint in milliseconds (passed to actuators)
  - `:command_id` - Correlation ID for feedback tracking (passed to actuators)
  - `:timeout` - How long to wait for each actuator to accept its command, in
    milliseconds (default 5000). Used only under `:pubsub`; neither of the
    others waits. An actuator that doesn't answer in time is reported as
    `BB.Error.State.CommandPending`, which is not a rollback: its command is
    still queued and will most likely be applied late
  - `:max_iterations` - Maximum solver iterations (passed to solver)
  - `:tolerance` - Convergence tolerance in metres (passed to solver)
  - `:respect_limits` - Whether to clamp to joint limits (passed to solver)

  ## Returns

  - `{:ok, results}` - All targets solved; results is a map of link → `{:ok, positions, meta}`
  - `{:error, %BB.Error.Kinematics.MultiFailed{}}` - A target failed to solve.
    The error names the link that failed, carries the underlying kinematics
    error, and keeps the results of the targets solved before it
  - `{:error, error}` - Every target solved, but an actuator didn't take the
    command it was sent (see `t:motion_error/0`). That failure isn't kinematic,
    so it arrives as the actuator error itself rather than wrapped in
    `MultiFailed`

  ## Examples

      targets = %{
        left_foot: BB.Math.Vec3.new(0.1, 0.0, 0.0),
        right_foot: BB.Math.Vec3.new(-0.1, 0.0, 0.0)
      }

      case BB.Motion.move_to_multi(MyRobot, targets,
             source_link: :body, solver: BB.IK.FABRIK) do
        {:ok, results} ->
          IO.puts("All targets reached")

        {:error, %MultiFailed{failed_link: link} = error} ->
          IO.puts("Failed to reach \#{link}: \#{Exception.message(error)}")

        {:error, error} ->
          IO.puts("An actuator didn't take its command: \#{Exception.message(error)}")
      end
  """
  @spec move_to_multi(robot_or_context(), targets(), keyword()) :: multi_motion_result()
  def move_to_multi(robot_or_context, targets, opts) do
    with {:ok, results} <- solve_only_multi(robot_or_context, targets, opts) do
      delivery = Keyword.get(opts, :delivery, :pubsub)
      actuator_opts = extract_actuator_opts(opts)
      source_link = Keyword.fetch!(opts, :source_link)
      {robot_module, robot, _robot_state} = extract_context(robot_or_context)

      all_positions = merge_chain_positions(robot, source_link, results)

      case send_positions_to_actuators(
             robot_module,
             robot,
             all_positions,
             delivery,
             actuator_opts
           ) do
        :ok ->
          {:ok, results}

        # Not wrapped in `MultiFailed`: every target solved, and the command
        # failed on the way out, so nothing about this failure is kinematic.
        {:error, error} ->
          {:error, error}
      end
    end
  end

  @doc """
  Solve IK for multiple targets without moving the robot.

  Useful for validating that a set of coordinated targets are all reachable
  before committing to motion.

  ## Options

  Same as `move_to_multi/3` except `:delivery` is not used.

  ## Returns

  - `{:ok, results}` - All targets solved; results is a map of link → `{:ok, positions, meta}`
  - `{:error, %BB.Error.Kinematics.MultiFailed{}}` - A target failed. The error
    names the link that failed, carries the underlying kinematics error, and
    keeps the results of the targets solved before it

  ## Examples

      targets = %{
        left_foot: BB.Math.Vec3.new(0.1, 0.0, 0.0),
        right_foot: BB.Math.Vec3.new(-0.1, 0.0, 0.0)
      }

      case BB.Motion.solve_only_multi(MyRobot, targets,
             source_link: :body, solver: BB.IK.FABRIK) do
        {:ok, results} ->
          Enum.each(results, fn {link, {:ok, _positions, meta}} ->
            IO.puts("\#{link}: residual=\#{meta.residual}")
          end)

        {:error, %MultiFailed{failed_link: link} = error} ->
          IO.puts("\#{link} is unreachable: \#{Exception.message(error)}")
      end
  """
  @spec solve_only_multi(robot_or_context(), targets(), keyword()) :: multi_solve_result()
  def solve_only_multi(robot_or_context, targets, opts) do
    solver = Keyword.fetch!(opts, :solver)
    source_link = Keyword.fetch!(opts, :source_link)
    solver_opts = extract_solver_opts(opts)

    {_robot_module, robot, robot_state} = extract_context(robot_or_context)

    targets
    |> Task.async_stream(fn {target_link, target} ->
      {target_link,
       solver.solve(robot, robot_state, source_link, target_link, target, solver_opts)}
    end)
    |> Enum.reduce_while({:ok, %{}}, fn
      {:ok, {link, {:ok, _, _} = result}}, {:ok, results} ->
        {:cont, {:ok, Map.put(results, link, result)}}

      {:ok, {link, {:error, error} = result}}, {:ok, results} ->
        {:halt,
         {:error,
          MultiFailed.exception(
            failed_link: link,
            error: error,
            partial_results: Map.put(results, link, result)
          )}}
    end)
  end

  # Solvers may answer for every joint in the robot, leaving those outside the
  # chain at their current values. Merging those would let one limb's
  # unchanged joints overwrite another limb's solution.
  defp merge_chain_positions(robot, source_link, results) do
    Enum.reduce(results, %{}, fn {target_link, {:ok, positions, _meta}}, acc ->
      {:ok, chain} = BB.Robot.path_between(robot, source_link, target_link)
      Map.merge(acc, Map.take(positions, chain))
    end)
  end

  @doc """
  Send pre-computed joint positions to actuators.

  Bypasses IK solving entirely - useful when you've already computed
  positions through other means (e.g., trajectory planning, manual input).

  Sends commands to all actuators controlling the specified joints. As with
  `move_to/4`, the robot's own state is left to its sensors.

  ## Options

  - `:delivery` - How to send actuator commands. `:pubsub` (default) publishes
    each command and waits for the actuator to accept it, reporting the first
    actuator error; `:broadcast` publishes each command and waits for nothing;
    `:direct` casts to each actuator and waits for nothing. Under the latter
    two a refusal is reported only through `:reply_on_reject?`, so both
    always return `:ok`
  - `:reply_on_reject?` - Under `:direct`, have each actuator send
    `{:bb, :command_rejected, actuator_name, command_id, error}` to the calling
    process when it, or its driver, refuses. Raises under any other delivery
  - `:velocity` - Velocity hint for actuators (rad/s or m/s)
  - `:duration` - Duration hint for actuators (milliseconds)
  - `:command_id` - Correlation ID for feedback tracking
  - `:timeout` - How long to wait for each actuator to accept its command, in
    milliseconds (default 5000). Used only under `:pubsub`; neither of the
    others waits. An actuator that doesn't answer in time is reported as
    `BB.Error.State.CommandPending`, which is not a rollback: its command is
    still queued and will most likely be applied late

  ## Returns

  - `:ok` - Every actuator accepted its command
  - `{:error, error}` - One refused, didn't answer within `:timeout`, or isn't
    running; the rest were still sent. See `BB.Actuator.set_position/4`. When
    several did, a refusal or a missing actuator is reported ahead of a late one,
    since a late command will most likely still be applied

  An actuator that crashes while handling its command exits the caller, as it
  would from `BB.Actuator.set_position/4` itself. The exit can be caught, and
  arrives only once every other joint has answered.

  ## Examples

      positions = %{shoulder: 0.5, elbow: 1.2, wrist: 0.3}
      :ok = BB.Motion.send_positions(MyRobot, positions)

      # With direct delivery for lower latency
      :ok = BB.Motion.send_positions(MyRobot, positions, delivery: :direct)
  """
  @spec send_positions(robot_or_context(), positions(), keyword()) ::
          :ok | {:error, motion_error()}
  def send_positions(robot_or_context, positions, opts \\ []) do
    delivery = Keyword.get(opts, :delivery, :pubsub)
    actuator_opts = extract_actuator_opts(opts)

    {robot_module, robot, _robot_state} = extract_context(robot_or_context)

    span_meta = %{robot: robot.name, joint_count: map_size(positions), delivery: delivery}

    :telemetry.span(
      [:bb, :motion, :send_positions],
      span_meta,
      fn ->
        result =
          send_positions_to_actuators(robot_module, robot, positions, delivery, actuator_opts)

        {result, span_meta}
      end
    )
  end

  defp extract_context(%Context{} = context) do
    {context.robot_module, context.robot, context.robot_state}
  end

  defp extract_context(robot_module) when is_atom(robot_module) do
    robot = Runtime.get_robot(robot_module)
    robot_state = Runtime.get_robot_state(robot_module)
    {robot_module, robot, robot_state}
  end

  @actuator_opts [:delivery, :reply_on_reject?, :velocity, :duration, :command_id, :timeout]

  defp extract_solver_opts(opts) do
    opts
    |> Keyword.drop([:solver, :source_link | @actuator_opts])
    |> Keyword.reject(fn {_k, v} -> is_nil(v) end)
  end

  defp extract_actuator_opts(opts) do
    opts
    |> Keyword.take(@actuator_opts)
    |> Keyword.reject(fn {_k, v} -> is_nil(v) end)
  end

  defp send_positions_to_actuators(robot_module, robot, positions, delivery, opts) do
    positions
    |> Enum.flat_map(&actuators_for_joint(robot, &1))
    |> send_to_actuators(robot_module, delivery, opts)
  end

  defp actuators_for_joint(robot, {joint_name, position}) do
    case Map.get(robot.joints, joint_name) do
      nil -> []
      joint -> Enum.map(joint.actuators, &{&1, position})
    end
  end

  # The joints of one motion are meant to move together, so they are commanded
  # together: waiting on each in turn would cost a round trip per joint, and
  # nothing downstream is ordered by the order they were sent in.
  #
  # The tasks are not linked to the caller: a linked task's crash would kill it
  # outside any `try`. Every joint is waited for before a crash is passed on, so
  # it reaches the caller as it would from a single `Actuator.set_position/4`,
  # and no late reply is left behind in the caller's mailbox.
  defp send_to_actuators(commands, robot_module, :pubsub, opts) do
    task_supervisor = BB.Process.via(robot_module, BB.TaskSupervisor)

    commands
    |> Enum.map(fn {actuator_name, position} ->
      Task.Supervisor.async_nolink(task_supervisor, fn ->
        Actuator.set_position(robot_module, actuator_name, position, opts)
      end)
    end)
    |> Task.yield_many(timeout: :infinity)
    |> Enum.map(&task_result/1)
    |> most_serious_error()
  end

  # Neither of these waits for an actuator, so there is no result to collect and
  # no reason to spend a task per joint on gathering one.
  defp send_to_actuators(commands, robot_module, delivery, opts)
       when delivery in [:broadcast, :direct] do
    Enum.each(commands, fn {actuator_name, position} ->
      Actuator.set_position(robot_module, actuator_name, position, opts)
    end)
  end

  defp task_result({_task, {:ok, result}}), do: result

  defp task_result({_task, {:exit, {exception, stacktrace}}}) when is_exception(exception),
    do: reraise(exception, stacktrace)

  defp task_result({_task, {:exit, reason}}), do: exit(reason)

  defp most_serious_error(results) do
    errors = for {:error, error} <- results, do: error

    case Enum.split_with(errors, &warning?/1) do
      {[], []} -> :ok
      {_warnings, [error | _]} -> {:error, error}
      {[warning | _], []} -> {:error, warning}
    end
  end

  # A driver may refuse with an error of its own that doesn't implement the
  # severity protocol, and that is a refusal, not a warning.
  defp warning?(error),
    do: Severity.impl_for(error) != nil and Severity.severity(error) == :warning
end
