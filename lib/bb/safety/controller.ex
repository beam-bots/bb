# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Safety.Controller do
  @moduledoc """
  Global safety controller that owns arm/disarm state for all robots.

  Part of BB's application supervision tree (not per-robot), so it survives
  robot crashes and maintains safety state. Runs at high scheduler priority.

  Uses two ETS tables:

  1. **Robots table** (protected set) - safety state per robot, writes only via GenServer
  2. **Handlers table** (public set) - direct writes for registration, one row per
     `{robot, path}`

  Monitors robot supervisors and cleans up state when they terminate.

  ## Handler Registrations Outlive Their Processes

  A registration belongs to the component at its path, not to the process that
  made it. It is kept when that process dies, replaced when the restarted
  process registers again, and removed only when the robot itself stops - after
  its handlers have been disarmed.

  `disarm/1` exists to make hardware safe after the process that drove it has
  gone, so its registration has to survive that process. Dropping it on the
  process's `:DOWN` would skip the hardware in any disarm that ran before the
  replacement registered, or that ran because the replacement never came: when
  the topology supervisor gives up or the robot stops, every handler is shut
  down - and its `:DOWN` delivered - before the supervisor's own. Keying by path
  also means each component is disarmed exactly once, with the options it most
  recently registered.

  ## Safety States

  - `:disarmed` - Robot is safely disarmed, all disarm callbacks succeeded
  - `:armed` - Robot is armed and ready to operate
  - `:disarming` - Disarm in progress, callbacks running concurrently
  - `:error` - Disarm attempted but one or more callbacks failed; hardware may not be safe

  When in `:error` state, the robot cannot be armed until `force_disarm/1` is called
  to acknowledge the error and reset to `:disarmed`.

  Disarm callbacks run concurrently with a timeout. If any callback fails or times out,
  the robot transitions to `:error` state.

  ## Arm Epochs

  Each successful arm allocates an *arm epoch* — a fencing token identifying
  that arming session. It is valid only while the robot stays `:armed`, and is
  discarded on the transition to `:disarming`, before any disarm callback runs,
  so that nothing authorised against the old session can still be applied once
  a disarm has begun. `:disarmed` and `:error` therefore have no epoch at all,
  and a later arm allocates a fresh one rather than resurrecting the old.

  Epochs come from `System.unique_integer/1` rather than a per-robot counter,
  so a robot that deregisters and registers again cannot be handed an epoch it
  has used before.

  Note: The executing/idle distinction is handled by Runtime as it's not safety-critical.
  """
  use GenServer
  require Logger

  alias BB.{Message, PubSub}
  alias BB.Safety.HardwareError
  alias BB.StateMachine.Transition

  @robots_table Module.concat(__MODULE__, Robots)
  @handlers_table Module.concat(__MODULE__, Handlers)
  @task_supervisor Module.concat(__MODULE__, TaskSupervisor)
  @default_disarm_timeout_ms 5_000

  @type safety_state :: :disarmed | :armed | :disarming | :error
  @type epoch :: pos_integer()

  @doc false
  def start_link(opts) do
    GenServer.start_link(__MODULE__, opts, name: __MODULE__)
  end

  @doc """
  Check if a robot is armed.

  Fast ETS read - does not go through GenServer.
  """
  @spec armed?(module()) :: boolean()
  def armed?(robot_module) do
    case :ets.lookup(@robots_table, robot_module) do
      [{^robot_module, :armed, _ref, _epoch}] -> true
      _ -> false
    end
  end

  @doc """
  Get the current arm epoch for a robot.

  The epoch identifies the robot's current arming session. It changes on every
  arm and is discarded the moment a disarm begins, so a caller holding one can
  tell whether the robot has been armed continuously since it was taken.

  Returns `:error` whenever the robot is not armed — including while it is
  disarming, in `:error` state, or not registered at all. Those cases have no
  epoch rather than a stale one, so there is nothing to compare against.

  Fast ETS read - does not go through GenServer.
  """
  @spec epoch(module()) :: {:ok, epoch()} | :error
  def epoch(robot_module) do
    case :ets.lookup(@robots_table, robot_module) do
      [{^robot_module, :armed, _ref, epoch}] -> {:ok, epoch}
      _ -> :error
    end
  end

  @doc """
  Get current safety state for a robot.

  Fast ETS read - does not go through GenServer.
  Returns `:armed`, `:disarmed`, or `:error`.
  """
  @spec state(module()) :: safety_state()
  def state(robot_module) do
    case :ets.lookup(@robots_table, robot_module) do
      [{^robot_module, state, _ref, _epoch}] -> state
      [] -> :disarmed
    end
  end

  @doc """
  Check if a robot is in error state.

  Returns `true` if a disarm operation failed and the robot requires
  manual intervention via `force_disarm/1`.

  Fast ETS read - does not go through GenServer.
  """
  @spec in_error?(module()) :: boolean()
  def in_error?(robot_module) do
    case :ets.lookup(@robots_table, robot_module) do
      [{^robot_module, :error, _ref, _epoch}] -> true
      _ -> false
    end
  end

  @doc """
  Check if a robot is currently disarming.

  Returns `true` while disarm callbacks are running.

  Fast ETS read - does not go through GenServer.
  """
  @spec disarming?(module()) :: boolean()
  def disarming?(robot_module) do
    case :ets.lookup(@robots_table, robot_module) do
      [{^robot_module, :disarming, _ref, _epoch}] -> true
      _ -> false
    end
  end

  @doc """
  Register a robot when it starts.

  Called by `BB.Supervisor` during robot startup. Sets up monitoring of the
  robot's supervision tree for automatic cleanup on crash.
  """
  @spec register_robot(module()) :: :ok | {:error, term()}
  def register_robot(robot_module) do
    GenServer.call(__MODULE__, {:register_robot, robot_module})
  end

  @doc """
  Register a robot's topology supervisor.

  Called by `BB.TopologySupervisor` during its own startup. When the topology
  supervisor terminates (because its restart budget is exhausted) the safety
  controller force-disarms the robot and transitions it to `:error` state.
  """
  @spec register_topology_supervisor(module()) :: :ok | {:error, :not_registered}
  def register_topology_supervisor(robot_module) do
    GenServer.call(__MODULE__, {:register_topology_supervisor, robot_module, self()})
  end

  @doc """
  Register a safety handler (actuator/sensor/controller).

  Called by processes in their `init/1`. The opts should contain all
  hardware-specific parameters needed to call `disarm/1` without GenServer state.

  The registration is keyed by robot and path. Registering again under the same
  path - as a restarted process does - replaces it, and it is kept after the
  registering process dies, until the robot stops. See "Handler Registrations
  Outlive Their Processes" above.

  Writes directly to ETS to avoid blocking on the Controller's mailbox.
  """
  @spec register(module(), keyword()) :: :ok
  def register(module, opts) do
    robot = Keyword.fetch!(opts, :robot)
    path = Keyword.fetch!(opts, :path)
    disarm_opts = Keyword.get(opts, :opts, [])

    # A single insert, so a concurrent disarm sees either the old registration
    # or the new one - never neither.
    :ets.insert(@handlers_table, {{robot, path}, module, disarm_opts})

    :ok
  end

  @doc """
  Get list of registered handler modules for a robot.

  Used by Runtime to verify all safety handlers have registered on startup.
  """
  @spec registered_handlers(module()) :: [module()]
  def registered_handlers(robot_module) do
    :ets.select(@handlers_table, [{{{robot_module, :_}, :"$1", :_}, [], [:"$1"]}])
  end

  @doc """
  Arm the robot.

  Goes through GenServer to ensure proper state transitions and event publishing.
  Cannot arm if robot is in `:error` state - must call `force_disarm/1` first.

  Cannot arm while the robot's `BB.TopologySupervisor` is not running, whatever
  the safety state says - there would be no sensors, controllers or actuators
  behind it. Returns `{:error, :topology_not_running}` in that case.
  """
  @spec arm(module()) ::
          :ok
          | {:error,
             :already_armed | :disarming | :in_error | :not_registered | :topology_not_running}
  def arm(robot_module), do: GenServer.call(__MODULE__, {:arm, robot_module})

  @doc """
  Disarm the robot.

  Goes through GenServer. Calls all registered `disarm/1` callbacks before
  updating state. If any callback fails, the robot transitions to `:error`
  state instead of `:disarmed`, and this function returns an error with
  details of the failures.

  When in `:error` state, the robot cannot be armed until `force_disarm/1`
  is called to acknowledge the failure and reset to `:disarmed`.

  ## Options

    * `:timeout` - timeout in milliseconds for each disarm callback.
      Defaults to #{@default_disarm_timeout_ms}ms. The GenServer call timeout
      is set to `timeout + 5000` to allow for processing overhead.
  """
  @spec disarm(module(), keyword()) ::
          :ok | {:error, :already_disarmed | :not_registered | {:disarm_failed, list()}}
  def disarm(robot_module, opts \\ []) do
    timeout = Keyword.get(opts, :timeout, @default_disarm_timeout_ms)
    call_timeout = timeout + 5_000
    GenServer.call(__MODULE__, {:disarm, robot_module, timeout}, call_timeout)
  end

  @doc """
  Force disarm from error state.

  Use this function to acknowledge the fault that put the robot in `:error`
  and reset it to `:disarmed` state. This should only be called after manually
  verifying that hardware is in a safe state.

  If the robot's `BB.TopologySupervisor` has stopped - because its restart
  budget was exhausted - it is restarted once the robot is `:disarmed`, so a
  single call brings the robot back. A topology that is still running is left
  alone. If the restart fails (for example the hardware is still missing), the
  robot is put back in `:error` and `{:error, {:topology_restart_failed,
  reason}}` is returned.

  **WARNING**: This bypasses safety checks. Only use when you have manually
  verified that all actuators are disabled and the robot is safe.
  """
  @spec force_disarm(module()) ::
          :ok | {:error, :not_in_error | :not_registered | {:topology_restart_failed, term()}}
  def force_disarm(robot_module) do
    with :ok <- GenServer.call(__MODULE__, {:force_disarm, robot_module}) do
      ensure_topology_running(robot_module)
    end
  end

  @doc """
  Transition the robot to `:error` state.

  Used by `BB.Safety.disarm/2`'s command-routing layer when a user-defined
  disarm command fails before it can complete the actual hardware-safe
  disarm sequence. By the issue's failure semantics, an incomplete disarm
  means hardware may not be in a safe state, so the robot is parked in
  `:error` and requires `force_disarm/1` to recover.

  Returns `:ok` even if the robot is already in `:error` (idempotent).
  Returns `{:error, :not_registered}` if the robot is unknown.
  Returns `{:error, :already_disarmed}` if the robot is already disarmed —
  no escalation is needed because the disarm command did, in fact, succeed
  at flipping state before returning its error.
  """
  @spec transition_to_error(module()) ::
          :ok | {:error, :already_disarmed | :not_registered}
  def transition_to_error(robot_module) do
    GenServer.call(__MODULE__, {:transition_to_error, robot_module})
  end

  @doc """
  Report a hardware error from a component.

  Publishes a `BB.Safety.HardwareError` message to `[:safety, :error]`. Does
  not affect safety state - components that need to escalate should crash so
  the supervision tree can decide whether the topology supervisor's restart
  budget is exhausted.
  """
  @spec report_error(module(), [atom()], term()) :: :ok
  def report_error(robot_module, path, error) do
    GenServer.cast(__MODULE__, {:report_error, robot_module, path, error})
  end

  # --- GenServer Callbacks ---

  @impl GenServer
  def init(_opts) do
    Process.flag(:priority, :high)

    # Robots table (protected): safety state, writes only via GenServer
    # {robot_module, :armed | :disarmed, supervisor_monitor_ref, arm_epoch | nil}
    :ets.new(@robots_table, [:named_table, :protected, :set, read_concurrency: true])

    # Handlers table (public set): direct writes for registration
    # {{robot_module, path}, module, opts}
    :ets.new(@handlers_table, [:named_table, :public, :set, read_concurrency: true])

    {:ok, %{topology_monitors: %{}}}
  end

  @impl GenServer
  def handle_call({:register_robot, robot_module}, _from, state) do
    # The supervisor is registered directly with the robot_module name
    case Process.whereis(robot_module) do
      pid when is_pid(pid) ->
        ref = Process.monitor(pid)
        :ets.insert(@robots_table, {robot_module, :disarmed, ref, nil})
        {:reply, :ok, state}

      nil ->
        {:reply, {:error, :supervisor_not_found}, state}
    end
  end

  def handle_call({:register_topology_supervisor, robot_module, pid}, _from, state) do
    case :ets.lookup(@robots_table, robot_module) do
      [{^robot_module, _safety_state, _ref, _epoch}] ->
        topology_ref = Process.monitor(pid)

        new_state =
          update_in(state.topology_monitors, &Map.put(&1, topology_ref, robot_module))

        {:reply, :ok, new_state}

      [] ->
        {:reply, {:error, :not_registered}, state}
    end
  end

  def handle_call({:arm, robot_module}, _from, state) do
    case :ets.lookup(@robots_table, robot_module) do
      [{^robot_module, :disarmed, ref, _}] ->
        {:reply, arm_disarmed(robot_module, ref, state), state}

      [{^robot_module, :armed, _, _}] ->
        {:reply, {:error, :already_armed}, state}

      [{^robot_module, :disarming, _, _}] ->
        {:reply, {:error, :disarming}, state}

      [{^robot_module, :error, _, _}] ->
        {:reply, {:error, :in_error}, state}

      [] ->
        {:reply, {:error, :not_registered}, state}
    end
  end

  def handle_call({:disarm, robot_module, timeout}, _from, state) do
    case :ets.lookup(@robots_table, robot_module) do
      [{^robot_module, :disarmed, _, _}] ->
        {:reply, {:error, :already_disarmed}, state}

      [{^robot_module, :disarming, _, _}] ->
        {:reply, {:error, :already_disarming}, state}

      [{^robot_module, :error, _, _}] ->
        {:reply, {:error, :already_in_error}, state}

      [{^robot_module, :armed, ref, _}] ->
        # Immediately transition to :disarming to prevent new commands. Dropping
        # the epoch in the same write shuts out commands already stamped against
        # the session being torn down, not just ones issued from here on.
        :ets.insert(@robots_table, {robot_module, :disarming, ref, nil})
        publish_transition(robot_module, :armed, :disarming)

        # Run callbacks concurrently with timeout
        case disarm_all_handlers(robot_module, timeout) do
          :ok ->
            :ets.insert(@robots_table, {robot_module, :disarmed, ref, nil})
            publish_transition(robot_module, :disarming, :disarmed)
            {:reply, :ok, state}

          {:error, failures} ->
            :ets.insert(@robots_table, {robot_module, :error, ref, nil})
            publish_transition(robot_module, :disarming, :error)
            {:reply, {:error, {:disarm_failed, failures}}, state}
        end

      [] ->
        {:reply, {:error, :not_registered}, state}
    end
  end

  def handle_call({:transition_to_error, robot_module}, _from, state) do
    case :ets.lookup(@robots_table, robot_module) do
      [{^robot_module, :disarmed, _, _}] ->
        {:reply, {:error, :already_disarmed}, state}

      [{^robot_module, :error, _, _}] ->
        # Idempotent — already in error
        {:reply, :ok, state}

      [{^robot_module, current, ref, _}] ->
        Logger.critical(
          "Transitioning #{inspect(robot_module)} to :error - " <>
            "disarm command failed to complete safely from #{current}"
        )

        :ets.insert(@robots_table, {robot_module, :error, ref, nil})
        publish_transition(robot_module, current, :error)
        {:reply, :ok, state}

      [] ->
        {:reply, {:error, :not_registered}, state}
    end
  end

  def handle_call({:force_disarm, robot_module}, _from, state) do
    case :ets.lookup(@robots_table, robot_module) do
      [{^robot_module, :error, ref, _}] ->
        Logger.warning(
          "Force disarm called for #{inspect(robot_module)} - " <>
            "operator has acknowledged hardware may not be in safe state"
        )

        :ets.insert(@robots_table, {robot_module, :disarmed, ref, nil})
        publish_transition(robot_module, :error, :disarmed)
        {:reply, :ok, state}

      [{^robot_module, _, _, _}] ->
        {:reply, {:error, :not_in_error}, state}

      [] ->
        {:reply, {:error, :not_registered}, state}
    end
  end

  def handle_call({:topology_restart_failed, robot_module, reason}, _from, state) do
    case :ets.lookup(@robots_table, robot_module) do
      [{^robot_module, :error, _, _}] ->
        # The failed topology's :DOWN got here first and has already latched it.
        {:reply, :ok, state}

      [{^robot_module, current, ref, _}] ->
        Logger.critical(
          "Restarting the topology supervisor for #{inspect(robot_module)} failed - " <>
            "returning to :error: #{inspect(reason)}"
        )

        :ets.insert(@robots_table, {robot_module, :error, ref, nil})
        publish_transition(robot_module, current, :error)
        {:reply, :ok, state}

      [] ->
        {:reply, :ok, state}
    end
  end

  @impl GenServer
  def handle_cast({:report_error, robot_module, path, error}, state) do
    Logger.error(
      "Hardware error reported for #{inspect(robot_module)} at #{inspect(path)}: #{inspect(error)}"
    )

    publish_hardware_error(robot_module, path, error)

    {:noreply, state}
  end

  @impl GenServer
  def handle_info({:DOWN, ref, :process, _pid, reason}, state) do
    cond do
      Map.has_key?(state.topology_monitors, ref) ->
        handle_topology_down(ref, reason, state)

      match?([[_]], :ets.match(@robots_table, {:"$1", :_, ref, :_})) ->
        handle_root_down(ref, reason, state)

      true ->
        {:noreply, state}
    end
  end

  defp handle_topology_down(ref, reason, state) do
    {robot_module, topology_monitors} = Map.pop(state.topology_monitors, ref)

    if robot_shutting_down?(robot_module) do
      Logger.debug(
        "Topology supervisor for #{inspect(robot_module)} stopped during robot shutdown - ignoring"
      )
    else
      force_disarm_for_topology_failure(robot_module, reason)
    end

    {:noreply, %{state | topology_monitors: topology_monitors}}
  end

  defp force_disarm_for_topology_failure(robot_module, reason) do
    Logger.critical(
      "Topology supervisor for #{inspect(robot_module)} has stopped " <>
        "(#{Exception.format_exit(reason)}) - force-disarming"
    )

    previous_state = state(robot_module)

    case disarm_all_handlers(robot_module, @default_disarm_timeout_ms) do
      :ok ->
        Logger.info(
          "All disarm callbacks succeeded for #{inspect(robot_module)} after topology failure"
        )

      {:error, failures} ->
        Logger.critical(
          "DISARM CALLBACKS FAILED for #{inspect(robot_module)} after topology failure: " <>
            "#{length(failures)} handler(s) failed to disarm - HARDWARE MAY NOT BE SAFE"
        )
    end

    case :ets.lookup(@robots_table, robot_module) do
      [{^robot_module, _state, sup_ref, _epoch}] ->
        :ets.insert(@robots_table, {robot_module, :error, sup_ref, nil})
        publish_transition(robot_module, previous_state, :error)

      [] ->
        :ok
    end
  end

  defp robot_shutting_down?(robot_module) do
    case Process.whereis(BB.PubSub.registry_name(robot_module)) do
      nil -> true
      _pid -> false
    end
  end

  defp handle_root_down(ref, reason, state) do
    [[robot_module]] = :ets.match(@robots_table, {:"$1", :_, ref, :_})

    Logger.log(
      root_down_log_level(reason),
      "Robot #{inspect(robot_module)} supervisor stopped (#{Exception.format_exit(reason)}), " <>
        "disarming all handlers"
    )

    case disarm_all_handlers(robot_module, @default_disarm_timeout_ms) do
      :ok ->
        Logger.info("All disarm callbacks succeeded for crashed robot #{inspect(robot_module)}")

      {:error, failures} ->
        Logger.critical(
          "DISARM CALLBACKS FAILED for crashed robot #{inspect(robot_module)}: " <>
            "#{length(failures)} handler(s) failed to disarm - HARDWARE MAY NOT BE SAFE"
        )
    end

    :ets.delete(@robots_table, robot_module)
    :ets.match_delete(@handlers_table, {{robot_module, :_}, :_, :_})

    topology_monitors =
      state.topology_monitors
      |> Enum.reject(fn {_ref, robot} -> robot == robot_module end)
      |> Map.new()

    {:noreply, %{state | topology_monitors: topology_monitors}}
  end

  defp root_down_log_level(reason) when reason in [:normal, :shutdown], do: :warning
  defp root_down_log_level({:shutdown, _}), do: :warning
  defp root_down_log_level(_reason), do: :error

  # --- Private Functions ---

  # Unique rather than counted, so an epoch is never reissued to a robot that
  # deregistered and came back, nor reused across a controller restart.
  @spec allocate_epoch() :: epoch()
  defp allocate_epoch, do: System.unique_integer([:monotonic, :positive])

  defp arm_disarmed(robot_module, ref, state) do
    if topology_running?(robot_module, state) do
      :ets.insert(@robots_table, {robot_module, :armed, ref, allocate_epoch()})
      publish_transition(robot_module, :disarmed, :armed)
      :ok
    else
      {:error, :topology_not_running}
    end
  end

  defp topology_running?(robot_module, state) do
    robot_module in Map.values(state.topology_monitors)
  end

  # Runs in the caller of `force_disarm/1`, never in the controller:
  # `BB.TopologySupervisor.init/1` calls `register_topology_supervisor/1`, so
  # restarting it from inside a `handle_call` would deadlock.
  defp ensure_topology_running(robot_module) do
    case Supervisor.restart_child(robot_module, BB.TopologySupervisor) do
      {:ok, _pid} ->
        :ok

      {:error, :running} ->
        :ok

      {:error, reason} ->
        :ok = GenServer.call(__MODULE__, {:topology_restart_failed, robot_module, reason})
        {:error, {:topology_restart_failed, reason}}
    end
  catch
    # The root supervisor has gone or is shutting down, taking the robot's
    # registration with it.
    :exit, {reason, _call} when reason in [:noproc, :normal, :shutdown] ->
      {:error, :not_registered}

    :exit, {{:shutdown, _}, _call} ->
      {:error, :not_registered}
  end

  defp disarm_all_handlers(robot_module, timeout) do
    handlers = :ets.match_object(@handlers_table, {{robot_module, :_}, :_, :_})

    # Unlinked, because `safe_disarm/3` can only catch what the callback raises
    # or throws. A callback can also be killed from outside - most commonly by
    # a process it `start_link`ed failing to start, as reopening a vanished
    # serial port does - and a linked task would pass that exit on to this
    # controller, taking every robot's safety state and the other callbacks
    # still running down with it.
    failures =
      @task_supervisor
      |> Task.Supervisor.async_stream_nolink(
        handlers,
        fn {{_robot, path}, module, opts} ->
          {path, safe_disarm(module, path, opts)}
        end,
        timeout: timeout,
        on_timeout: :kill_task,
        ordered: false,
        zip_input_on_exit: true
      )
      |> Enum.reduce([], fn
        {:ok, {_path, :ok}}, acc ->
          acc

        {:ok, {path, {:error, error}}}, acc ->
          [{path, error} | acc]

        {:exit, {{{_robot, path}, _module, _opts}, :timeout}}, acc ->
          Logger.error("Disarm failed for #{inspect(path)}: timed out after #{timeout}ms")
          [{path, {:timeout, timeout}} | acc]

        {:exit, {{{_robot, path}, _module, _opts}, reason}}, acc ->
          Logger.error("Disarm failed for #{inspect(path)}: exited #{inspect(reason)}")
          [{path, {:exit, reason}} | acc]
      end)

    case failures do
      [] -> :ok
      _ -> {:error, failures}
    end
  end

  defp safe_disarm(module, path, opts) do
    case module.disarm(opts) do
      :ok ->
        :ok

      {:error, reason} ->
        Logger.error("Disarm failed for #{inspect(path)}: returned {:error, #{inspect(reason)}}")

        {:error, {:returned_error, reason}}
    end
  rescue
    e ->
      Logger.error("Disarm failed for #{inspect(path)}: #{Exception.message(e)}")
      {:error, {:exception, Exception.message(e)}}
  catch
    kind, reason ->
      Logger.error("Disarm failed for #{inspect(path)}: #{inspect({kind, reason})}")
      {:error, {kind, reason}}
  end

  @impl GenServer
  def terminate(reason, _state) do
    armed_robots =
      @robots_table
      |> :ets.tab2list()
      |> Enum.filter(fn {_robot_module, safety_state, _ref, _epoch} ->
        safety_state in [:armed, :disarming]
      end)

    if armed_robots != [] do
      Logger.warning("Safety controller terminating (#{inspect(reason)}), disarming all robots")
      Enum.each(armed_robots, &emergency_disarm_robot/1)
    end

    :ok
  end

  defp emergency_disarm_robot({robot_module, _safety_state, _ref, _epoch}) do
    Logger.info("Attempting emergency disarm for #{inspect(robot_module)}")

    case disarm_all_handlers(robot_module, @default_disarm_timeout_ms) do
      :ok ->
        Logger.info("Emergency disarm succeeded for #{inspect(robot_module)}")

      {:error, failures} ->
        Logger.critical(
          "EMERGENCY DISARM FAILED for #{inspect(robot_module)}: " <>
            "#{length(failures)} handler(s) failed - HARDWARE MAY NOT BE SAFE"
        )
    end
  end

  defp publish_transition(robot_module, from, to) do
    message = Message.new!(Transition, :state_machine, from: from, to: to)
    safe_publish(robot_module, [:state_machine], message)
  end

  defp publish_hardware_error(robot_module, path, error) do
    message = Message.new!(HardwareError, :safety, path: path, error: error)
    safe_publish(robot_module, [:safety, :error], message)
  end

  defp safe_publish(robot_module, path, message) do
    PubSub.publish(robot_module, path, message)
  rescue
    ArgumentError -> :ok
  end
end
