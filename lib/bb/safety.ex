# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Safety do
  @moduledoc """
  Safety system API.

  This module provides the API for arming/disarming robots and managing safety state.
  The `disarm/1` callback that components implement is now defined in `BB.Controller`
  and `BB.Actuator` behaviours.

  Each robot has its own `BB.Safety.Controller`, started in the robot's
  supervision tree, and these functions go to that robot's controller. A robot
  that is not running reads as `:disarmed`, and calls that change its state
  return `{:error, :not_registered}`. See `BB.Safety.Controller` for when the
  disarm callbacks run, including when the robot stops or its controller
  crashes.

  ## Safety States

  - `:disarmed` - Robot is safely disarmed, all disarm callbacks succeeded
  - `:armed` - Robot is armed and ready to operate
  - `:disarming` - Disarm in progress, callbacks running concurrently
  - `:error` - Disarm attempted but one or more callbacks failed; hardware may not be safe

  When in `:error` state, the robot cannot be armed until `force_disarm/1` is called
  to acknowledge the error and reset to `:disarmed`.

  Disarm callbacks run concurrently with a timeout. If any callback fails or times out,
  the robot transitions to `:error` state.

  ## Recovering from Hardware Failure

  When the robot's `BB.TopologySupervisor` exhausts its restart budget it stops,
  and the robot is disarmed and latched in `:error`. `force_disarm/1` is the
  whole recovery: it resets the robot to `:disarmed` and starts the topology
  supervisor again. If the topology cannot start, the robot goes back to
  `:error`.

  A robot whose topology supervisor is not running cannot be armed, whatever its
  safety state: `arm/1` returns `{:error, :topology_not_running}`.

  ## Implementing Disarm Callbacks

  Controllers and actuators implement the `disarm/1` callback via their behaviours:

      defmodule MyActuator do
        use GenServer
        use BB.Actuator

        @impl BB.Actuator
        def disarm(opts) do
          pin = Keyword.fetch!(opts, :pin)
          MyHardware.disable(pin)
          :ok
        end

        def init(opts) do
          BB.Safety.register(__MODULE__,
            robot: opts[:bb].robot,
            path: opts[:bb].path,
            opts: [pin: opts[:pin]]
          )
          # ...
        end
      end

  If your actuator doesn't need special disarm logic, you can implement a no-op:

      @impl BB.Actuator
      def disarm(_opts), do: :ok

  ## Important Limitations

  The BEAM virtual machine provides soft real-time guarantees, not hard real-time.
  Disarm callbacks may be delayed by garbage collection, scheduler load, or other
  system activity. For safety-critical applications, always implement hardware-level
  safety controls as your primary protection.

  See the Safety documentation topic for detailed recommendations.
  """

  alias BB.Dsl.Command, as: DslCommand
  alias BB.Dsl.Info
  alias BB.Robot.Runtime
  alias BB.Safety.Controller

  require Logger

  @disarm_command_cap_ms 30_000

  # --- API (delegates to Controller) ---

  @doc """
  Check if a robot is armed.

  Fast ETS read - does not go through GenServer.
  """
  defdelegate armed?(robot_module), to: BB.Safety.Controller

  @doc """
  Get current safety state for a robot.

  Fast ETS read - does not go through GenServer.
  Returns `:armed`, `:disarmed`, `:disarming`, or `:error`.
  """
  defdelegate state(robot_module), to: BB.Safety.Controller

  @doc """
  Get the current arm epoch for a robot.

  Every successful arm allocates a new epoch, and it is discarded as soon as a
  disarm begins, so an epoch identifies one arming session rather than the
  robot. Outbound actuator commands are stamped with the epoch current at the
  moment they are sent, and refused if they arrive under a different one — see
  `BB.Actuator`.

  Returns `{:ok, epoch}` while armed and `:error` otherwise. A long-lived
  process holding state gathered under one arming session can compare the
  epoch it last acted under against this one to find out whether a
  disarm/re-arm cycle has happened underneath it:

      case BB.Safety.epoch(MyRobot) do
        {:ok, ^last_epoch} -> :same_session
        {:ok, _epoch} -> :rearmed_since
        :error -> :not_armed
      end

  Fast ETS read - does not go through GenServer.
  """
  defdelegate epoch(robot_module), to: BB.Safety.Controller

  @doc """
  Check if a robot is in error state.

  Returns `true` if a disarm operation failed and the robot requires
  manual intervention via `force_disarm/1`.

  Fast ETS read - does not go through GenServer.
  """
  defdelegate in_error?(robot_module), to: BB.Safety.Controller

  @doc """
  Check if a robot is currently disarming.

  Returns `true` while disarm callbacks are running.

  Fast ETS read - does not go through GenServer.
  """
  defdelegate disarming?(robot_module), to: BB.Safety.Controller

  @doc """
  Arm the robot.

  If the robot's DSL declares a command with `arm true` (set explicitly, or
  implicitly when the handler is `BB.Command.Arm`), this function dispatches
  that command via `BB.Robot.Runtime.execute/3` and awaits its result. The
  command is responsible for performing whatever work the user wants done
  on arming (e.g. moving joints to a home pose) and for flipping safety state
  via `BB.Safety.Controller.arm/1`.

  If no `arm`-flagged command is defined, this function falls through to the
  safety controller's direct state-flip behaviour — the historical default.

  Cannot arm if the robot is in `:error` state; call `force_disarm/1` first.
  Cannot arm while the robot's topology supervisor is not running, whichever
  path is taken.

  Cannot arm while a running actuator, sensor or controller implements
  `disarm/1` but has not registered it with `register/2`: the error is a
  `BB.Error.Safety.DisarmNotRegistered` naming each one.

  A disarm requested while the arm command is running wins: the command's
  arm is refused with `{:error, :disarm_requested}` and the robot stays
  `:disarmed`. See `BB.Safety.Controller`.

  Returns `:ok` or `{:error, :already_armed | :in_error | :not_registered |
  :topology_not_running | %BB.Error.Safety.DisarmNotRegistered{} | term()}`. When routed through a command, the error reason is whatever the
  command returned (typically a `BB.Error.State` exception or a
  `:command_failed` tuple).
  """
  @spec arm(module()) :: :ok | {:error, term()}
  def arm(robot_module) do
    case routed_command(robot_module, :__bb_arm_command__) do
      nil -> Controller.arm(robot_module)
      command_name -> route_arm(robot_module, command_name)
    end
  end

  @doc """
  Disarm the robot.

  If the robot's DSL declares a command with `disarm true` (set explicitly, or
  implicitly when the handler is `BB.Command.Disarm`), this function
  dispatches that command via `BB.Robot.Runtime.execute/3` and awaits its
  result. The command is responsible for any pre-disarm work and for flipping
  safety state via `BB.Safety.Controller.disarm/2`. If the command returns
  successfully, the robot is in whatever state the command left it in
  (typically `:disarmed`). If the command returns an error, is cancelled, is
  killed, or reports success, without the safety state having been flipped,
  the robot is escalated to `:error` — an incomplete disarm sequence means
  hardware may not be in a safe state — and its disarm callbacks are run on
  the way. See `BB.Safety.Controller.transition_to_error/1`. The runtime
  escalates the same way whenever a disarm command ends with the robot still
  armed, however the command was started.

  The wait for the command is bounded by its own `:timeout` plus five seconds,
  or by #{@disarm_command_cap_ms} ms if it has none. A command still running
  then is treated as failed, and killed.

  The disarm command always runs while the robot is armed. It cancels every
  running command, in every category, and ignores its own `allowed_states`
  and its category's limit. A disarm requested while the disarm command is
  already running waits for that command rather than starting another. While
  it runs, the robot is in its pre-disarm state, where only commands that
  list that state in `allowed_states` can start. If
  the command still can't start, for example because the runtime has
  stopped, or is refused before `handle_command/3` because the robot's safety
  state changed, this function disarms the hardware directly through the
  safety controller, skipping the command's pre-disarm work, rather than
  leaving the robot armed.

  If no `disarm`-flagged command is defined, this function falls through to
  the safety controller's direct disarm behaviour — the historical default.

  ## Options

    * `:timeout` - timeout in milliseconds for each disarm callback. Defaults
      to 5000ms. Used when the safety controller disarms directly: when no
      `disarm`-flagged command is defined, or when it couldn't start.
      Otherwise the command's own `:timeout` is used.

  Returns `:ok` or `{:error, :already_disarmed | :already_disarming |
  :already_in_error | {:disarm_failed, failures} |
  {:disarm_command_failed, reason} | term()}`.
  """
  @spec disarm(module(), keyword()) :: :ok | {:error, term()}
  def disarm(robot_module, opts \\ []) do
    case routed_command(robot_module, :__bb_disarm_command__) do
      nil ->
        Controller.disarm(robot_module, opts)

      command_name ->
        # The command may be refused - while an arm command is still running,
        # the robot is `:disarmed` - and must not leave that arm to go ahead.
        Controller.fence_arming(robot_module)
        route_disarm(robot_module, command_name, opts)
    end
  end

  defp routed_command(robot_module, fun) do
    if function_exported?(robot_module, fun, 0) do
      apply(robot_module, fun, [])
    end
  end

  defp route_arm(robot_module, command_name) do
    case Runtime.execute(robot_module, command_name, %{}) do
      {:ok, pid} ->
        case BB.Command.await(pid, await_timeout(robot_module, command_name)) do
          {:ok, _} -> :ok
          {:ok, _, _opts} -> :ok
          {:error, reason} -> {:error, reason}
        end

      {:error, _} = error ->
        error
    end
  end

  defp route_disarm(robot_module, command_name, opts) do
    case start_disarm_command(robot_module, command_name) do
      {:ok, pid} -> await_disarm_command(robot_module, command_name, pid, opts)
      {:error, reason} -> disarm_without_command(robot_module, command_name, reason, opts)
    end
  end

  # A disarm command whose robot changed safety state while its own `init/1`
  # ran is refused before `handle_command/3`, so it did no more than one
  # refused before it started, and is answered the same way.
  defp await_disarm_command(robot_module, command_name, pid, opts) do
    case BB.Command.await(pid, disarm_await_timeout(robot_module, command_name)) do
      {:error, :safety_state_changed = reason} ->
        disarm_without_command(robot_module, command_name, reason, opts)

      result ->
        stop_stuck_disarm_command(pid, result)
        handle_disarm_result(robot_module, command_name, result)
    end
  end

  # A disarm command still running once the wait is over has had its time, and
  # is likely blocked in a callback. It is killed before anything else, so it
  # can't carry on alongside the disarm callbacks, and a later disarm starts it
  # afresh rather than joining one that is stuck.
  defp stop_stuck_disarm_command(pid, {:error, {:command_failed, :timeout}}),
    do: Process.exit(pid, :kill)

  defp stop_stuck_disarm_command(_pid, _result), do: :ok

  defp start_disarm_command(robot_module, command_name) do
    Runtime.execute(robot_module, command_name, %{})
  catch
    :exit, reason -> {:error, {:exit, reason}}
  end

  # The disarm command couldn't start, so its pre-disarm work is skipped and
  # the hardware is disarmed directly: a refused disarm must not leave the
  # robot armed.
  defp disarm_without_command(robot_module, command_name, reason, opts) do
    if Controller.state(robot_module) == :armed do
      Logger.error(
        "Disarm command #{inspect(command_name)} for #{inspect(robot_module)} could not " <>
          "start (#{inspect(reason)}), so the robot is being disarmed directly"
      )
    end

    Controller.disarm(robot_module, opts)
  end

  defp handle_disarm_result(robot_module, command_name, result) do
    handle_disarm_result(result, Controller.state(robot_module), robot_module, command_name)
  end

  # A command that reports success while the robot is still armed has not
  # disarmed it, whatever it says.
  defp handle_disarm_result({:ok, _}, :armed, robot_module, command_name),
    do: escalate_disarm_failure(robot_module, command_name, :not_disarmed)

  defp handle_disarm_result({:ok, _, _}, :armed, robot_module, command_name),
    do: escalate_disarm_failure(robot_module, command_name, :not_disarmed)

  # The runtime latches :error itself when a disarm command ends with the
  # robot still armed, and may do so before this reads the state, so a robot
  # in :error gets the same answer as one this escalates - including only once
  # the disarm callbacks have run.
  defp handle_disarm_result({:ok, _}, :error, robot_module, _command_name),
    do: already_escalated(robot_module, :not_disarmed)

  defp handle_disarm_result({:ok, _, _}, :error, robot_module, _command_name),
    do: already_escalated(robot_module, :not_disarmed)

  defp handle_disarm_result({:ok, _}, _state, _robot_module, _command_name), do: :ok
  defp handle_disarm_result({:ok, _, _}, _state, _robot_module, _command_name), do: :ok

  defp handle_disarm_result({:error, reason}, state, robot_module, command_name)
       when state in [:armed, :disarming],
       do: escalate_disarm_failure(robot_module, command_name, reason)

  # The safety controller disarmed the robot and some of its disarm callbacks
  # failed: its own report says so.
  defp handle_disarm_result({:error, {:disarm_failed, _}} = error, :error, _robot, _command),
    do: error

  defp handle_disarm_result({:error, reason}, :error, robot_module, _command_name),
    do: already_escalated(robot_module, reason)

  defp handle_disarm_result({:error, reason}, _state, _robot_module, _command_name),
    do: {:error, reason}

  # The disarm command didn't get the robot to a terminal safety state, so it
  # is parked in :error for the operator to acknowledge. The safety controller
  # runs the disarm callbacks as it does, and declines if a disarm already in
  # progress left the robot :disarmed.
  defp escalate_disarm_failure(robot_module, command_name, reason) do
    Logger.error(
      "Disarm command #{inspect(command_name)} for #{inspect(robot_module)} failed: " <>
        inspect(reason)
    )

    transition_to_error(robot_module)
    {:error, {:disarm_command_failed, reason}}
  end

  # Another escalation may still be running the disarm callbacks. This call
  # queues behind it, so it returns once they have run.
  defp already_escalated(robot_module, reason) do
    transition_to_error(robot_module)
    {:error, {:disarm_command_failed, reason}}
  end

  # The robot is latched in :error before its callbacks run, and they carry
  # on if the call times out waiting for them.
  defp transition_to_error(robot_module) do
    _ = Controller.transition_to_error(robot_module)
  catch
    :exit, {:timeout, _} -> :ok
  end

  # A disarm can't wait for ever on a command that may never finish: one with
  # no timeout of its own gets #{@disarm_command_cap_ms} ms.
  defp disarm_await_timeout(robot_module, command_name) do
    case await_timeout(robot_module, command_name) do
      :infinity -> @disarm_command_cap_ms
      ms -> ms
    end
  end

  # The await timeout must accommodate the command's own timeout (if set),
  # plus some headroom for the command server's terminate sequence. If the
  # command sets `:infinity`, we use `:infinity` here too.
  defp await_timeout(robot_module, command_name) do
    case command_timeout(robot_module, command_name) do
      :infinity -> :infinity
      ms when is_integer(ms) -> ms + 5_000
      _ -> :infinity
    end
  end

  defp command_timeout(robot_module, command_name) do
    robot_module
    |> Info.commands()
    |> Enum.find_value(:infinity, fn
      %DslCommand{name: ^command_name, timeout: timeout} -> timeout
      _ -> false
    end)
  end

  @doc """
  Force disarm from error state.

  Use this function to acknowledge the fault that put the robot in `:error` —
  a failed disarm, or a topology supervisor that gave up — and reset the robot
  to `:disarmed` state. This should only be called after manually verifying
  that hardware is in a safe state.

  If the robot's topology supervisor has stopped, it is started again, so a
  single call brings the robot back. A topology that is still running (after a
  failed disarm callback, say) is left alone. If the restart fails because the
  hardware is still missing, the robot goes back to `:error` and
  `{:error, {:topology_restart_failed, reason}}` is returned.

  **WARNING**: This bypasses safety checks. Only use when you have manually
  verified that all actuators are disabled and the robot is safe.

  Returns `:ok` or `{:error, :not_in_error | :not_registered |
  {:topology_restart_failed, term()}}`.
  """
  defdelegate force_disarm(robot_module), to: BB.Safety.Controller

  @doc """
  Register a safety handler (actuator/sensor/controller).

  Called by processes in their `init/1`. The opts should contain all
  hardware-specific parameters needed to call `disarm/1` without GenServer state.

  Writes directly to ETS to avoid blocking on the Controller's mailbox.

  The registration outlives the process that made it: if the process crashes,
  its `disarm/1` still runs on the next disarm, with the opts it registered.
  Registering again under the same path - as the restarted process does -
  replaces it. Registrations are removed when the robot stops, after its
  handlers have been disarmed.

  ## Options

  - `:robot` (required) - The robot module
  - `:path` (required) - The path to this component. Identifies the
    registration, so it must be the component's own path - pass `bb.path`.
  - `:opts` - Hardware-specific options passed to `disarm/1`

  ## Example

      BB.Safety.register(__MODULE__,
        robot: MyRobot,
        path: [:arm, :shoulder_joint, :servo],
        opts: [pin: 18]
      )
  """
  defdelegate register(module, opts), to: BB.Safety.Controller

  @doc """
  Report a hardware error from a component.

  Publishes a `BB.Safety.HardwareError` message to `[:safety, :error]` for
  subscribers to handle. This is a pure notification - it does not disarm the
  robot or change safety state.

  Components that detect an unrecoverable hardware fault should `raise` or
  exit instead of (or in addition to) calling this function. The supervisor
  will restart the offending process; if the restart budget on the topology
  supervisor is exhausted, the safety controller will force-disarm the robot.
  This is the OTP-native way to signal hardware failure: let it crash, and
  let supervision escalate.

  ## Parameters

  - `robot_module` - The robot module
  - `path` - Path to the component reporting the error (e.g., `[:dynamixel, :servo_1]`)
  - `error` - Component-specific error details

  ## Example

      # In a controller detecting servo overheating - publish for observers,
      # then crash so the supervisor decides whether to escalate:
      BB.Safety.report_error(MyRobot, [:dynamixel, :servo_1], {:hardware_error, 0x04})
      raise BB.Error.Hardware.Overheat, servo: 1
  """
  defdelegate report_error(robot_module, path, error), to: BB.Safety.Controller
end
