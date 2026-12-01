# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Command.MoveTo do
  @moduledoc """
  Standard command handler for moving end-effectors to target positions.

  This command uses inverse kinematics to compute joint angles and sends
  position commands to all actuators controlling the affected joints.

  Supports both single-target and multi-target modes for coordinated motion.

  ## Goal Parameters

  ### Single Target Mode

  Required:
  - `target` - The target, as any `t:BB.IK.Solver.target/0` (for example a
    `BB.Math.Vec3` position in metres) or a `BB.Message.Geometry.Point3D`
  - `target_link` - Name of the link to move (end-effector)
  - `source_link` - Name of the link the chain starts at
  - `solver` - Module implementing `BB.IK.Solver` behaviour

  ### Multi-Target Mode

  Required:
  - `targets` - Map of link names to targets, each a `t:BB.IK.Solver.target/0`
    (for example `%{left_foot: BB.Math.Vec3.new(0.1, 0.0, 0.0)}`)
  - `source_link` - Name of the link the chain starts at
  - `solver` - Module implementing `BB.IK.Solver` behaviour

  ### Optional (both modes)

  - `max_iterations` - Maximum solver iterations (default: 50)
  - `tolerance` - Convergence tolerance in metres (default: 1.0e-4)
  - `respect_limits` - Whether to clamp to joint limits (default: true)
  - `delivery` - Actuator command delivery: `:pubsub` (default) waits for each
    actuator to accept its command; `:broadcast` publishes without waiting;
    `:direct` casts without waiting. Neither of the latter two can report a
    refusal, so under both the command succeeds whether the joints moved or not
  - `velocity` - Velocity hint for actuators (rad/s or m/s)
  - `duration` - Duration hint for actuators (milliseconds)
  - `timeout` - How long to wait for each actuator to accept its command, in
    milliseconds (default: 5000). Used only under `delivery: :pubsub`

  ## Usage

  ### Single Target

      alias BB.Math.Vec3

      {:ok, cmd} = MyRobot.move_to(%{
        target: Vec3.new(0.3, 0.2, 0.1),
        target_link: :gripper,
        source_link: :base_link,
        solver: BB.IK.FABRIK
      })
      {:ok, meta} = BB.Command.await(cmd)

  ### Multiple Targets (for gait, coordinated motion)

      {:ok, cmd} = MyRobot.move_to(%{
        targets: %{
          left_foot: Vec3.new(0.1, 0.0, 0.0),
          right_foot: Vec3.new(-0.1, 0.0, 0.0)
        },
        source_link: :body,
        solver: BB.IK.FABRIK
      })
      {:ok, results} = BB.Command.await(cmd)

  ## Return Value

  ### Single Target

  On success, returns metadata from the IK solver:

      %{
        iterations: 8,
        residual: 6.9e-5,
        orientation_residual: nil,
        reached: true
      }

  `reached: false` means the solver stopped short of the target, by `residual`
  metres, and the joints were still sent its best effort.

  ### Multiple Targets

  On success, returns a map of link → result:

      %{
        left_foot: {:ok, %{left_hip: 0.34, left_knee: -1.32, ...}, %{iterations: 8, ...}},
        right_foot: {:ok, %{right_hip: 0.98, right_knee: -1.32, ...}, %{iterations: 10, ...}}
      }

  """
  use BB.Command

  alias BB.Error.Invalid.Command, as: InvalidCommand
  alias BB.Message.Geometry.Point3D
  alias BB.Motion

  @impl BB.Command
  def handle_command(goal, context, state) when is_map_key(goal, :targets) do
    result = handle_multi_target(goal, context)
    {:stop, :normal, %{state | result: result}}
  end

  def handle_command(goal, context, state) when is_map_key(goal, :target) do
    result = handle_single_target(goal, context)
    {:stop, :normal, %{state | result: result}}
  end

  def handle_command(_goal, _context, state) do
    error =
      InvalidCommand.exception(
        command: __MODULE__,
        argument: :target_or_targets,
        reason: "required: must specify either :target or :targets"
      )

    {:stop, :normal, %{state | result: {:error, error}}}
  end

  @impl BB.Command
  def result(%{result: result}), do: result

  defp handle_single_target(goal, context) do
    with {:ok, target} <- fetch_required(goal, :target),
         {:ok, target_link} <- fetch_required(goal, :target_link),
         {:ok, solver} <- fetch_required(goal, :solver),
         {:ok, source_link} <- fetch_required(goal, :source_link) do
      opts = build_opts(goal, source_link, solver)
      target = normalize_target(target)

      Motion.move_to(context, target_link, target, opts)
    end
  end

  defp handle_multi_target(goal, context) do
    with {:ok, targets} <- fetch_required(goal, :targets),
         {:ok, solver} <- fetch_required(goal, :solver),
         {:ok, source_link} <- fetch_required(goal, :source_link) do
      opts = build_opts(goal, source_link, solver)
      targets = Map.new(targets, fn {link, target} -> {link, normalize_target(target)} end)

      Motion.move_to_multi(context, targets, opts)
    end
  end

  defp fetch_required(goal, key) do
    case Map.fetch(goal, key) do
      {:ok, value} ->
        {:ok, value}

      :error ->
        {:error, InvalidCommand.exception(command: __MODULE__, argument: key, reason: "required")}
    end
  end

  defp build_opts(goal, source_link, solver) do
    [
      solver: solver,
      source_link: source_link,
      max_iterations: Map.get(goal, :max_iterations),
      tolerance: Map.get(goal, :tolerance),
      respect_limits: Map.get(goal, :respect_limits),
      delivery: Map.get(goal, :delivery),
      velocity: Map.get(goal, :velocity),
      duration: Map.get(goal, :duration),
      timeout: Map.get(goal, :timeout)
    ]
    |> Keyword.reject(fn {_k, v} -> is_nil(v) end)
  end

  # A `Point3D` payload is accepted as a position; every other target form goes
  # to `BB.Motion` as given.
  defp normalize_target(%Point3D{} = point), do: Point3D.to_vec3(point)

  defp normalize_target({%Point3D{} = point, orientation}),
    do: {Point3D.to_vec3(point), orientation}

  defp normalize_target(target), do: target
end
