# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Supervisor do
  @moduledoc """
  Root supervisor for a BB robot.

  Builds a supervision tree that mirrors the robot topology for fault isolation.
  A crash in an actuator at the end of a limb only affects that limb's subtree.

  ## Supervision Tree Structure

  ```
  BB.Supervisor (root, :rest_for_one)
  ├── Registry (named {MyRobot, :registry})
  ├── PubSub Registry (named {MyRobot, :pubsub})
  ├── BB.Safety.Controller (the robot's safety state and disarm callbacks)
  ├── Task.Supervisor (for general async tasks)
  ├── DynamicSupervisor (for command GenServers, temporary restart)
  ├── Runtime (robot state, state machine, command execution)
  ├── BB.BridgeSupervisor (:one_for_one)
  │   └── MavlinkBridge, PhoenixBridge...
  ├── BB.TopologySupervisor (:one_for_one)
  │   ├── BB.ControllerSupervisor (:one_for_one)
  │   │   └── Controller1, Controller2...
  │   ├── BB.SensorSupervisor (:one_for_one)
  │   │   └── RobotSensor1, RobotSensor2...
  │   └── BB.LinkSupervisor(:base_link, :one_for_one)
  │       ├── LinkSensor (link sensors)
  │       ├── BB.SensorEstimatorSupervisor(:imu, :rest_for_one)
  │       │   ├── ImuSensor (a sensor with nested estimators)
  │       │   └── estimators (:one_for_one)
  │       │       └── ImuEstimator
  │       └── BB.JointSupervisor(:shoulder, :one_for_one)
  │           ├── JointSensor
  │           ├── JointActuator
  │           └── BB.LinkSupervisor(:arm, :one_for_one)
  │               └── ...
  └── BB.Safety.DisarmOnStop (disarms the robot before the topology stops)
  ```

  Each subsystem supervisor (sensors, controllers, bridges) has its own restart
  budget, so a flapping process in one won't exhaust the root supervisor's
  budget and bring down the entire robot. The topology supervisor groups all
  hardware-facing subtrees so they share a restart budget; when that budget is
  exhausted the safety controller force-disarms the robot.

  ## The safety controller outlives the hardware

  Each robot has its own `BB.Safety.Controller`, started straight after the
  registries it needs and before everything else. Children stop in reverse
  order, so it is the last of the robot's processes to stop: everything that
  could drive hardware has gone before it does, and it disarms on its way out
  if nothing has yet.

  The root is `:rest_for_one` so that no hardware runs beside a controller that
  does not know about it. If the controller dies, everything started after it -
  commands, runtime, bridges and the whole topology - is stopped and started
  again under a new controller, `:disarmed`. The same goes for each process the
  hardware depends on: if the runtime fails, say, the hardware is disarmed and
  restarted rather than left running beside a runtime that has forgotten it.

  `BB.Safety.DisarmOnStop` is the last child, so it is the first one stopped,
  whether the robot is stopping or the root is restarting everything after a
  failed child. It has the controller disarm while the topology is still
  running, and tells it that the topology is about to stop, so that stopping
  is not mistaken for the hardware failing.

  ## Losing the hardware is not a reason to keep trying

  The topology supervisor is `:transient`, so exhausting its budget stops it for
  good rather than starting another round. Hardware that has gone away — a servo
  bus losing power, a cable pulled — does not come back because a supervisor
  asked a second time, and retrying only spends the root's budget until the root
  dies too. Losing the root is worse than losing the topology: it takes the
  registries, the runtime and the robot's `BB.Safety.Controller` with it, and
  with them any record that the robot faulted at all.

  Stopping instead leaves the root standing, so the safety controller keeps
  running and the `:error` it latches on the way down survives to be read.
  The arm is gone; the robot still knows it had one. Recovery is deliberate: once
  the operator has checked the hardware, `BB.Safety.force_disarm/1` acknowledges
  the fault and starts the topology supervisor again, which also re-arms the
  monitor for next time. If the hardware is still missing and the topology cannot
  start, the robot goes back to `:error` and `force_disarm/1` returns the reason.
  Until the topology is running again the robot cannot be armed —
  `BB.Safety.arm/1` returns `{:error, :topology_not_running}`.
  """

  alias BB.Dsl.Info

  @doc """
  Starts the supervisor tree for a robot module.

  ## Options

    * `:params` - Initial parameter values as a nested keyword list matching
      the parameter group structure. Overrides DSL defaults and persisted values.

          BB.Supervisor.start_link(MyRobot, params: [
            motion: [max_speed: 5.0, acceleration: 2.0],
            debug_mode: true
          ])

    * `:simulation` - Simulation mode (`:kinematic` or `:external`). When set,
      actuators are replaced with simulated versions and controllers may be
      omitted.

    * `:cancel_timeout` - How long, in milliseconds, a cancelled command has to
      stop before it is killed: a positive integer, or `:infinity` (default
      `3000`). The runtime stops the commands a command cancels together, and
      waits for them before starting it, so keep this below the 5 second
      `BB.Robot.Runtime.execute/3` call timeout. With `:infinity`, a cancelled
      command that never stops blocks the runtime for good: no command can
      start, and `MyRobot.disarm()` can't get through, although
      `BB.Safety.disarm/2` still disarms directly once its call times out.

  All options are also passed through to sensor, actuator, and controller
  child processes via the `:bb` key in their start options.
  """
  @spec start_link(module, Keyword.t()) :: Supervisor.on_start()
  def start_link(robot_module, opts \\ []) do
    settings = Info.settings(robot_module)
    sup_mod = settings.supervisor_module || Supervisor

    children = build_children(robot_module, settings, opts)

    sup_mod.start_link(children, strategy: :rest_for_one, name: robot_module)
  end

  defp build_children(robot_module, settings, opts) do
    registry_child =
      {settings.registry_module,
       Keyword.merge(settings.registry_options,
         keys: :unique,
         name: BB.Process.registry_name(robot_module)
       )}

    pubsub_child =
      {settings.registry_module,
       Keyword.merge(settings.registry_options,
         keys: :duplicate,
         name: BB.PubSub.registry_name(robot_module)
       )}

    # Task supervisor for general async tasks
    task_supervisor_child =
      {Task.Supervisor, name: BB.Process.via(robot_module, BB.TaskSupervisor)}

    # DynamicSupervisor for command GenServers (temporary, not restarted on crash)
    command_supervisor_child =
      {DynamicSupervisor,
       name: BB.Process.via(robot_module, BB.CommandSupervisor), strategy: :one_for_one}

    # Runtime manages robot state, state machine, and command execution
    runtime_child = {BB.Robot.Runtime, {robot_module, opts}}

    # External communication, not hardware - stays at root
    bridge_supervisor_child = {BB.BridgeSupervisor, {robot_module, opts}}

    # All hardware-facing subsystems share a restart budget under the topology
    # supervisor; its death triggers safety force-disarm. Transient rather than
    # permanent: a supervisor that exhausts its budget exits `:shutdown`, which
    # transient declines to restart, so the hardware subtree stays down and the
    # root — and with it the robot's safety controller — stays up. The child
    # spec is retained, so acknowledging the fault can start it again.
    topology_supervisor_child =
      Supervisor.child_spec({BB.TopologySupervisor, {robot_module, opts}}, restart: :transient)

    [
      registry_child,
      pubsub_child,
      {BB.Safety.Controller, robot_module},
      task_supervisor_child,
      command_supervisor_child,
      runtime_child,
      bridge_supervisor_child,
      topology_supervisor_child,
      {BB.Safety.DisarmOnStop, robot_module}
    ]
  end
end
