# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Motion.Tracker do
  @moduledoc """
  Behaviour for continuous position tracking with IK.

  Trackers maintain an ongoing IK solution loop, continuously solving for
  updated targets and sending actuator commands. This is useful for:

  - Following a moving target (visual tracking)
  - Smooth trajectory interpolation
  - Real-time position control from external sources

  ## Implementing a Tracker

  A tracker is a process, so every callback but `c:start_link/1` takes the
  tracker as a `t:GenServer.server/0` - a pid or a registered name. A tracker
  typically:

  1. Runs a periodic solve loop at a configurable rate (see `BB.Loop`)
  2. Accepts target updates via `c:update_target/2`
  3. Sends actuator commands on each successful solve
  4. Reports status including tracking error and solve statistics

  `BB.IK.FABRIK.Tracker` (in `bb_ik_fabrik`) and `BB.IK.DLS.Tracker` (in
  `bb_ik_dls`) are the reference implementations.

  ## Usage Pattern

      alias BB.Math.Vec3

      # Start tracking
      {:ok, tracker} =
        BB.IK.FABRIK.Tracker.start_link(
          robot: MyRobot,
          target_link: :gripper,
          source_link: :base_link,
          initial_target: Vec3.new(0.3, 0.2, 0.1),
          update_rate: 30
        )

      # Update target from vision callback
      :ok = BB.IK.FABRIK.Tracker.update_target(tracker, Vec3.new(0.35, 0.25, 0.15))

      # Check status
      %{residual: residual, tracking: true} = BB.IK.FABRIK.Tracker.status(tracker)

      # Stop and get final positions
      {:ok, positions} = BB.IK.FABRIK.Tracker.stop(tracker, [])
  """

  @type target :: BB.IK.Solver.target()
  @type positions :: BB.IK.Solver.positions()

  @type status :: %{
          tracking: boolean(),
          target: target() | nil,
          residual: float() | nil,
          iterations: non_neg_integer(),
          update_rate: pos_integer(),
          last_update: DateTime.t() | nil
        }

  @doc """
  Start a tracker process.

  ## Options

  Required:
  - `:robot` - Robot module
  - `:target_link` - Name of the link to track
  - `:source_link` - The link the chain starts at. No default, for the same
    reason `c:BB.IK.Solver.solve/6` has none
  - `:initial_target` - Starting target

  Optional:
  - `:update_rate` - Solve frequency in Hz (default: 20)
  - `:delivery` - Actuator command delivery mode (default: `:direct`)
  - `:timeout` - How long to wait for each actuator under `delivery: :pubsub`,
    in milliseconds
  - `:max_iterations` - Maximum solver iterations per update
  - `:tolerance` - Convergence tolerance in metres
  - `:respect_limits` - Whether to clamp to joint limits
  - `:name` - Name to register the tracker process under

  A tracker may accept options specific to its solver as well.
  """
  @callback start_link(opts :: keyword()) :: GenServer.on_start()

  @doc """
  Update the current target.

  Returns once the tracker holds the new target, which its next solve aims
  for.
  """
  @callback update_target(tracker :: GenServer.server(), target :: target()) :: :ok

  @doc """
  Get current tracking status.

  ## Returns

  Status map containing:
  - `tracking` - Whether actively tracking
  - `target` - Current target
  - `residual` - Distance from end-effector to target after the last solve
  - `iterations` - Solver iterations on the last solve
  - `update_rate` - Solve frequency in Hz
  - `last_update` - Timestamp of the last successful solve
  """
  @callback status(tracker :: GenServer.server()) :: status()

  @doc """
  Stop tracking, ending the tracker process.

  ## Options

  - `:hold` - Whether to send hold commands to actuators (default: false)

  ## Returns

  `{:ok, positions}` - the joint positions the last solve arrived at, or an
  empty map if no solve succeeded.
  """
  @callback stop(tracker :: GenServer.server(), opts :: keyword()) :: {:ok, positions()}
end
