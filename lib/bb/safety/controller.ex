# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Safety.Controller do
  @moduledoc """
  A robot's safety controller: owns its arm/disarm state and runs its disarm
  callbacks.

  Every robot has its own, started by `BB.Supervisor` straight after the
  registries it needs and before anything else, so it is the last of the
  robot's processes to stop. One robot's slow disarm therefore holds up no
  other robot. It runs at high scheduler priority and traps exits.

  Each controller owns two ETS tables, named after its robot:

  1. **State table** (protected) - the robot's safety state and arm epoch,
     written only by the controller and read directly by `state/1`,
     `armed?/1`, `epoch/1` and friends without a message round trip
  2. **Handlers table** (public) - one row per registered path, written
     directly by `register/2`

  Both go with the controller. While it is not running - before the robot
  starts, after it stops, or while a crashed controller is being replaced -
  the robot reads as `:disarmed` with no epoch, and the calls return
  `{:error, :not_registered}`.

  ## When the Disarm Callbacks Run

  - **On `disarm/2`** - the operator's disarm.
  - **When the topology supervisor gives up** - see "Recovering from Hardware
    Failure" in `BB.Safety`. The robot is latched in `:error`.
  - **When the robot's hardware is about to be stopped** - the robot is being
    stopped, or its supervisor is restarting everything after one of the
    processes the hardware depends on. `BB.Safety.DisarmOnStop`, the robot's
    last child and so the first to be stopped, asks for this disarm before
    the topology is shut down, while the hardware-facing processes are all
    still running. An armed robot goes through `:disarming` to `:disarmed`
    (or `:error` if a callback fails) exactly as on `disarm/2`, and the
    topology stopping afterwards is expected rather than a fault.
  - **When the controller itself terminates** without that having happened
    first - its robot's supervisor was killed, or the controller crashed.
    The supervisor then stops and restarts everything started after the
    controller, so the hardware is restarted under the new controller, which
    starts `:disarmed`.

  The last two run whatever the robot's state, so a robot is disarmed on the
  way down even if it was never armed.

  A controller killed outright (`Process.exit(pid, :kill)`) cannot run its
  callbacks. The supervisor still stops every hardware-facing process and
  command, and restarts them under a new controller, `:disarmed`; but the
  hardware is left in whatever state those processes leave it in when they
  stop.

  ## Handler Registrations Outlive Their Processes

  A registration belongs to the component at its path, not to the process that
  made it. It is kept when that process dies, replaced when the restarted
  process registers again, and removed only when the controller stops - after
  its handlers have been disarmed.

  `disarm/1` exists to make hardware safe after the process that drove it has
  gone, so its registration has to survive that process. Dropping it on the
  process's `:DOWN` would skip the hardware in any disarm that ran before the
  replacement registered, or that ran because the replacement never came: when
  the topology supervisor gives up, every handler is shut down - and its
  `:DOWN` delivered - before the supervisor's own. Keying by path also means
  each component is disarmed exactly once, with the options it most recently
  registered.

  ## Arming Requires Every Disarm to Be Registered

  `arm/1` refuses with `BB.Error.Safety.DisarmNotRegistered` while any running
  actuator, sensor or controller exports `disarm/1` but has no registration at
  its path. Nothing else would ever call that `disarm/1`. The check reads the
  components that are actually running, so under simulation it sees
  `BB.Sim.Actuator` in place of the real actuator and ignores controllers left
  out with `simulation: :omit`. A component without `disarm/1` has nothing to
  check.

  It runs on every arm, not at startup, because registration has no deadline:
  a component may register from `handle_continue/2`, and one restarted later
  registers again. Before asking the controller, `arm/1` waits for each
  unregistered component to finish its `init/1` and any `handle_continue/2`
  (a `:sys.get_state/1` round trip), so one that registers there is never
  refused for arming too soon after it starts.

  ## Safety States

  - `:disarmed` - Robot is safely disarmed, all disarm callbacks succeeded
  - `:armed` - Robot is armed and ready to operate
  - `:disarming` - Disarm in progress, callbacks running concurrently
  - `:error` - Disarm attempted but one or more callbacks failed; hardware may not be safe

  When in `:error` state, the robot cannot be armed until `force_disarm/1` is called
  to acknowledge the error and reset to `:disarmed`.

  Disarm callbacks run concurrently with a timeout, each in a task unlinked
  from the controller. If any callback fails or times out, the robot
  transitions to `:error` state.

  ## A Disarm Stops Commands Already Running From Arming

  An arm command - one that homes the robot first, say - runs while the robot
  is still `:disarmed`, so a disarm requested meanwhile has nothing to disarm.
  Every disarm request, accepted or not, therefore fences off the commands
  running when it arrives: `arm/1` called from one of them returns
  `{:error, :disarm_requested}`. A command started after the disarm is not
  affected. The fence identifies a command by its process, so it covers
  `arm/1` called from the command itself - as `BB.Command.Arm` does - but not
  from another process the command starts.

  An arm command may not be running yet: it may be waiting for the commands
  it cancels to stop. So a disarm request on a disarmed robot also gives its
  safety state a new generation, without a transition, and the runtime
  refuses every command requested before then, but the disarm command, with
  `{:error, :safety_state_changed}`, as it does after any transition.

  ## Arm Epochs

  Each successful arm allocates an *arm epoch* — a fencing token identifying
  that arming session. It is valid only while the robot stays `:armed`, and is
  discarded on the transition to `:disarming`, before any disarm callback runs,
  so that nothing authorised against the old session can still be applied once
  a disarm has begun. `:disarmed` and `:error` therefore have no epoch at all,
  and a later arm allocates a fresh one rather than resurrecting the old.

  Epochs come from `System.unique_integer/1` rather than a per-robot counter,
  so a robot whose controller restarts cannot be handed an epoch it has used
  before.

  Note: The executing/idle distinction is handled by Runtime as it's not safety-critical.
  """
  use GenServer
  require Logger

  alias BB.Error.Safety.DisarmNotRegistered
  alias BB.{Message, PubSub}
  alias BB.Safety.HardwareError
  alias BB.StateMachine.Transition

  @default_disarm_timeout_ms 5_000

  # Long enough for a disarm already under way to finish and for `terminate/2`
  # to run its own, so the supervisor does not kill the controller mid-disarm.
  @shutdown_ms 2 * @default_disarm_timeout_ms + 5_000

  @type safety_state :: :disarmed | :armed | :disarming | :error
  @type epoch :: pos_integer()

  @typedoc """
  The robot's safety state together with a generation that changes on every
  safety transition, and on every disarm request while disarmed. Two equal
  values mean neither came between them, which the epoch can't say: every
  period of being `:disarmed` has none.
  """
  @type arming :: {safety_state(), pos_integer() | nil}

  @doc false
  def child_spec(robot_module) do
    %{
      id: __MODULE__,
      start: {__MODULE__, :start_link, [robot_module]},
      shutdown: @shutdown_ms
    }
  end

  @doc false
  def start_link(robot_module) do
    GenServer.start_link(__MODULE__, robot_module, name: via(robot_module))
  end

  @doc """
  Check if a robot is armed.

  Fast ETS read - does not go through GenServer.
  """
  @spec armed?(module()) :: boolean()
  def armed?(robot_module), do: match?({:armed, _epoch}, lookup(robot_module))

  @doc """
  Get the current arm epoch for a robot.

  The epoch identifies the robot's current arming session. It changes on every
  arm and is discarded the moment a disarm begins, so a caller holding one can
  tell whether the robot has been armed continuously since it was taken.

  Returns `:error` whenever the robot is not armed — including while it is
  disarming, in `:error` state, or not running at all. Those cases have no
  epoch rather than a stale one, so there is nothing to compare against.

  Fast ETS read - does not go through GenServer.
  """
  @spec epoch(module()) :: {:ok, epoch()} | :error
  def epoch(robot_module) do
    case lookup(robot_module) do
      {:armed, epoch} -> {:ok, epoch}
      _ -> :error
    end
  end

  @doc """
  Get current safety state for a robot.

  Fast ETS read - does not go through GenServer.
  Returns `:armed`, `:disarmed`, `:disarming` or `:error`, and `:disarmed` for
  a robot that is not running.
  """
  @spec state(module()) :: safety_state()
  def state(robot_module) do
    case lookup(robot_module) do
      {safety_state, _epoch} -> safety_state
      :not_running -> :disarmed
    end
  end

  @doc """
  Check if a robot is in error state.

  Returns `true` if a disarm operation failed and the robot requires
  manual intervention via `force_disarm/1`.

  Fast ETS read - does not go through GenServer.
  """
  @spec in_error?(module()) :: boolean()
  def in_error?(robot_module), do: match?({:error, _epoch}, lookup(robot_module))

  @doc """
  Check if a robot is currently disarming.

  Returns `true` while disarm callbacks are running.

  Fast ETS read - does not go through GenServer.
  """
  @spec disarming?(module()) :: boolean()
  def disarming?(robot_module), do: match?({:disarming, _epoch}, lookup(robot_module))

  @doc false
  # Read once, so the state and generation always come from the same
  # transition.
  @spec arming(module()) :: arming()
  def arming(robot_module) do
    case read_state(robot_module) do
      {safety_state, _epoch, generation} -> {safety_state, generation}
      :not_running -> {:disarmed, nil}
    end
  end

  @doc """
  Register a robot's topology supervisor.

  Called by `BB.TopologySupervisor` during its own startup. When the topology
  supervisor terminates (because its restart budget is exhausted) the safety
  controller force-disarms the robot and transitions it to `:error` state.
  """
  @spec register_topology_supervisor(module()) :: :ok | {:error, :not_registered}
  def register_topology_supervisor(robot_module) do
    call(robot_module, {:register_topology_supervisor, self()})
  end

  @doc """
  Register a safety handler (actuator/sensor/controller).

  Called by processes in their `init/1`. The opts should contain all
  hardware-specific parameters needed to call `disarm/1` without GenServer state.

  The registration is keyed by path. Registering again under the same path -
  as a restarted process does - replaces it, and it is kept after the
  registering process dies, until the controller stops. See "Handler
  Registrations Outlive Their Processes" above.

  Writes directly to ETS to avoid blocking on the Controller's mailbox.

  A component inside a running robot always has a controller to register
  with: the controller starts before the robot's hardware processes and stops
  after them. One started on its own - in a unit test, say - has none, so its
  registration is dropped with a warning, and there is no robot to disarm it.
  """
  @spec register(module(), keyword()) :: :ok
  def register(module, opts) do
    robot = Keyword.fetch!(opts, :robot)
    path = Keyword.fetch!(opts, :path)
    disarm_opts = Keyword.get(opts, :opts, [])

    # A single insert, so a concurrent disarm sees either the old registration
    # or the new one - never neither.
    insert_handler(robot, {path, module, disarm_opts})
  end

  @doc """
  Arm the robot.

  Goes through GenServer to ensure proper state transitions and event publishing.
  Cannot arm if robot is in `:error` state - must call `force_disarm/1` first.

  Cannot arm while the robot's `BB.TopologySupervisor` is not running, whatever
  the safety state says - there would be no sensors, controllers or actuators
  behind it. Returns `{:error, :topology_not_running}` in that case.

  Returns `{:error, :disarm_requested}` when called from a command that was
  already running when a disarm was requested. See "A Disarm Stops Commands
  Already Running From Arming" above.

  Returns `{:error, %BB.Error.Safety.DisarmNotRegistered{}}` while a running
  component exports `disarm/1` without having registered it. See "Arming
  Requires Every Disarm to Be Registered" above.
  """
  @spec arm(module()) ::
          :ok
          | {:error,
             :already_armed
             | :disarming
             | :disarm_requested
             | :in_error
             | :not_registered
             | :topology_not_running
             | BB.Error.t()}
  def arm(robot_module) do
    await_unregistered_components(robot_module)
    call(robot_module, :arm)
  end

  @doc """
  Disarm the robot.

  Goes through GenServer. Calls all registered `disarm/1` callbacks before
  updating state. If any callback fails, the robot transitions to `:error`
  state instead of `:disarmed`, and this function returns an error with
  details of the failures.

  When in `:error` state, the robot cannot be armed until `force_disarm/1`
  is called to acknowledge the failure and reset to `:disarmed`.

  Whatever it returns, the request stops commands already running from arming
  the robot afterwards. See "A Disarm Stops Commands Already Running From
  Arming" above.

  ## Options

    * `:timeout` - timeout in milliseconds for each disarm callback.
      Defaults to #{@default_disarm_timeout_ms}ms. The GenServer call timeout
      is set to `timeout + 5000` to allow for processing overhead.
  """
  @spec disarm(module(), keyword()) ::
          :ok
          | {:error,
             :already_disarmed
             | :already_disarming
             | :already_in_error
             | :not_registered
             | {:disarm_failed, list()}}
  def disarm(robot_module, opts \\ []) do
    timeout = Keyword.get(opts, :timeout, @default_disarm_timeout_ms)
    call_timeout = timeout + 5_000
    call(robot_module, {:disarm, timeout}, call_timeout)
  end

  @doc false
  # Called by the runtime for every disarm command requested on a disarmed
  # robot, since one that is refused never reaches `disarm/2` and must still
  # stop running commands from arming.
  @spec fence_arming(module()) :: :ok | {:error, :not_registered}
  def fence_arming(robot_module), do: call(robot_module, :fence_arming)

  @doc false
  # Called by `BB.Safety.DisarmOnStop` as it is stopped, just before the
  # topology is.
  @spec hardware_stopping(module()) :: :ok
  def hardware_stopping(robot_module) do
    call(robot_module, :hardware_stopping, :infinity)
    :ok
  catch
    # The controller is stopping too - its supervisor was killed - and disarms
    # in its own `terminate/2`.
    :exit, _reason -> :ok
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
    with :ok <- call(robot_module, :force_disarm) do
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

  A robot still `:armed` has its disarm callbacks run once it is in `:error`,
  so the hardware is made safe even though the command never got that far.

  Returns `:ok` even if the robot is already in `:error` (idempotent).
  Returns `{:error, :not_registered}` if the robot is not running.
  Returns `{:error, :already_disarmed}` if the robot is already disarmed —
  no escalation is needed because the disarm command did, in fact, succeed
  at flipping state before returning its error.
  """
  @spec transition_to_error(module()) ::
          :ok | {:error, :already_disarmed | :not_registered}
  def transition_to_error(robot_module) do
    call(robot_module, :transition_to_error, @default_disarm_timeout_ms + 5_000)
  end

  @doc """
  Transition the robot to `:error` state, as `transition_to_error/1` does, but
  only if it is still armed under `epoch`.

  For an escalation decided in one process and carried out in another: by the
  time it runs, the robot may have been disarmed, acknowledged and armed
  again, and the new arming must be left alone. Returns
  `{:error, :arming_ended}` if the robot is no longer armed under `epoch`.

  Returns as soon as the robot is latched, while the disarm callbacks are
  still running, so the caller can rely on nothing arming or commanding the
  robot from then on without waiting seconds for the hardware.
  `transition_to_error/1` called meanwhile waits for the callbacks to finish.
  """
  @spec transition_to_error(module(), epoch()) :: :ok | {:error, :arming_ended | :not_registered}
  def transition_to_error(robot_module, epoch) do
    call(robot_module, {:transition_to_error, epoch}, @default_disarm_timeout_ms + 5_000)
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
    GenServer.cast(via(robot_module), {:report_error, path, error})
  end

  # --- GenServer Callbacks ---

  @impl GenServer
  def init(robot_module) do
    # Trapping exits is what makes `terminate/2` run when the robot's
    # supervisor stops or dies.
    Process.flag(:trap_exit, true)
    Process.flag(:priority, :high)

    :ets.new(state_table(robot_module), [:named_table, :protected, :set, read_concurrency: true])
    put_state(robot_module, :disarmed)

    :ets.new(handlers_table(robot_module), [
      :named_table,
      :public,
      :set,
      read_concurrency: true
    ])

    # Linked to this controller rather than supervised beside it, so that it
    # is still running when `terminate/2` disarms, whichever way the robot's
    # supervisor went down.
    {:ok, task_supervisor} = Task.Supervisor.start_link()

    {:ok,
     %{
       robot: robot_module,
       task_supervisor: task_supervisor,
       topology: nil,
       fenced: %{},
       disarmed_for_stop?: false
     }}
  end

  @impl GenServer
  def handle_call({:register_topology_supervisor, pid}, _from, state) do
    if state.topology, do: Process.demonitor(state.topology, [:flush])

    {:reply, :ok, %{state | topology: Process.monitor(pid), disarmed_for_stop?: false}}
  end

  def handle_call(:arm, {caller, _tag}, state) do
    reply =
      case {Map.has_key?(state.fenced, caller), lookup(state.robot)} do
        {true, _} -> {:error, :disarm_requested}
        {false, {:disarmed, _}} -> arm_disarmed(state)
        {false, {:armed, _}} -> {:error, :already_armed}
        {false, {:disarming, _}} -> {:error, :disarming}
        {false, {:error, _}} -> {:error, :in_error}
      end

    {:reply, reply, state}
  end

  def handle_call({:disarm, timeout}, _from, state) do
    state = fence_off_arming(state)

    reply =
      case lookup(state.robot) do
        {:disarmed, _} -> {:error, :already_disarmed}
        {:disarming, _} -> {:error, :already_disarming}
        {:error, _} -> {:error, :already_in_error}
        {:armed, _} -> disarm_armed(state, timeout)
      end

    {:reply, reply, state}
  end

  def handle_call(:fence_arming, _from, state) do
    {:reply, :ok, fence_off_arming(state)}
  end

  def handle_call(:hardware_stopping, _from, state) do
    if state.topology, do: Process.demonitor(state.topology, [:flush])

    Logger.info("Hardware for #{inspect(state.robot)} is stopping - disarming all handlers")

    state = fence_off_arming(%{state | topology: nil})
    disarm_for_stop(state)

    {:reply, :ok, %{state | disarmed_for_stop?: true}}
  end

  def handle_call(:transition_to_error, _from, state) do
    reply =
      case lookup(state.robot) do
        {:disarmed, _} ->
          {:error, :already_disarmed}

        {:error, _} ->
          :ok

        {current, _} ->
          Logger.critical(
            "Transitioning #{inspect(state.robot)} to :error - " <>
              "disarm command failed to complete safely from #{current}"
          )

          latch_error(state.robot, current)
          disarm_latched(state, current)
      end

    {:reply, reply, state}
  end

  def handle_call({:transition_to_error, epoch}, from, state) do
    case lookup(state.robot) do
      {:armed, ^epoch} ->
        Logger.critical(
          "Transitioning #{inspect(state.robot)} to :error - " <>
            "disarm command ended with the robot still armed"
        )

        latch_error(state.robot, :armed)
        GenServer.reply(from, :ok)
        disarm_latched(state, :armed)
        {:noreply, state}

      _other ->
        {:reply, {:error, :arming_ended}, state}
    end
  end

  def handle_call(:force_disarm, _from, state) do
    reply =
      case lookup(state.robot) do
        {:error, _} ->
          Logger.warning(
            "Force disarm called for #{inspect(state.robot)} - " <>
              "operator has acknowledged hardware may not be in safe state"
          )

          put_state(state.robot, :disarmed)
          publish_transition(state.robot, :error, :disarmed)
          :ok

        _ ->
          {:error, :not_in_error}
      end

    {:reply, reply, state}
  end

  def handle_call({:topology_restart_failed, reason}, _from, state) do
    case lookup(state.robot) do
      {:error, _} ->
        # The failed topology's :DOWN got here first and has already latched it.
        :ok

      {current, _} ->
        Logger.critical(
          "Restarting the topology supervisor for #{inspect(state.robot)} failed - " <>
            "returning to :error: #{inspect(reason)}"
        )

        latch_error(state.robot, current)
    end

    {:reply, :ok, state}
  end

  @impl GenServer
  def handle_cast({:report_error, path, error}, state) do
    Logger.error(
      "Hardware error reported for #{inspect(state.robot)} at #{inspect(path)}: #{inspect(error)}"
    )

    publish_hardware_error(state.robot, path, error)

    {:noreply, state}
  end

  @impl GenServer
  def handle_info({:DOWN, ref, :process, _pid, reason}, %{topology: ref} = state) do
    state = fence_off_arming(%{state | topology: nil})
    force_disarm_for_topology_failure(state, reason)
    {:noreply, state}
  end

  def handle_info({:DOWN, ref, :process, pid, _reason}, state) do
    case state.fenced do
      %{^pid => ^ref} -> {:noreply, %{state | fenced: Map.delete(state.fenced, pid)}}
      _ -> {:noreply, state}
    end
  end

  # Without its task supervisor the controller cannot run a disarm, so it
  # stops - and its own supervisor restarts the robot under a new one.
  def handle_info({:EXIT, pid, reason}, %{task_supervisor: pid} = state) do
    {:stop, {:task_supervisor_exited, reason}, state}
  end

  def handle_info({:EXIT, _pid, _reason}, state), do: {:noreply, state}

  @impl GenServer
  def terminate(_reason, %{disarmed_for_stop?: true}), do: :ok

  def terminate(reason, state) do
    Logger.log(
      terminate_log_level(reason),
      "Safety controller for #{inspect(state.robot)} terminating " <>
        "(#{Exception.format_exit(reason)}) - disarming all handlers"
    )

    disarm_for_stop(state)
  end

  # --- Private Functions ---

  defp via(robot_module), do: BB.Process.via(robot_module, __MODULE__)

  defp state_table(robot_module), do: Module.concat(robot_module, SafetyState)

  defp handlers_table(robot_module), do: Module.concat(robot_module, SafetyHandlers)

  defp call(robot_module, request, timeout \\ 5_000) do
    GenServer.call(via(robot_module), request, timeout)
  rescue
    # Raised by the via lookup when the robot's registry is not running.
    ArgumentError -> {:error, :not_registered}
  catch
    :exit, {:noproc, _call} -> {:error, :not_registered}
  end

  defp lookup(robot_module) do
    case read_state(robot_module) do
      {safety_state, epoch, _generation} -> {safety_state, epoch}
      :not_running -> :not_running
    end
  end

  defp read_state(robot_module) do
    case :ets.lookup(state_table(robot_module), :safety) do
      [{:safety, safety_state, epoch, generation}] -> {safety_state, epoch, generation}
      [] -> :not_running
    end
  rescue
    ArgumentError -> :not_running
  end

  # Unique rather than counted, like the epoch, so a generation is never
  # reissued to a robot whose controller restarted.
  defp put_state(robot_module, safety_state, epoch \\ nil) do
    generation = System.unique_integer([:monotonic, :positive])
    :ets.insert(state_table(robot_module), {:safety, safety_state, epoch, generation})
  end

  defp insert_handler(robot_module, {path, module, _opts} = registration) do
    :ets.insert(handlers_table(robot_module), registration)
    :ok
  rescue
    ArgumentError ->
      Logger.warning(
        "Not registering #{inspect(module)} at #{inspect(path)} for disarm: " <>
          "#{inspect(robot_module)} has no running safety controller"
      )

      :ok
  end

  # Unique rather than counted, so an epoch is never reissued to a robot whose
  # controller restarted.
  @spec allocate_epoch() :: epoch()
  defp allocate_epoch, do: System.unique_integer([:monotonic, :positive])

  defp arm_disarmed(%{topology: nil}), do: {:error, :topology_not_running}

  defp arm_disarmed(state) do
    case unregistered_components(state.robot) do
      [] ->
        put_state(state.robot, :armed, allocate_epoch())
        publish_transition(state.robot, :disarmed, :armed)
        :ok

      unregistered ->
        {:error,
         DisarmNotRegistered.exception(
           robot: state.robot,
           components: Enum.map(unregistered, fn {path, module, _pid} -> {path, module} end)
         )}
    end
  end

  defp unregistered_components(robot_module) do
    registered_paths = registered_paths(robot_module)

    robot_module
    |> BB.Process.components()
    |> Enum.filter(fn {path, module, _pid} ->
      exports_disarm?(module) and not MapSet.member?(registered_paths, path)
    end)
    |> Enum.sort()
  end

  defp registered_paths(robot_module) do
    handlers_table(robot_module)
    |> :ets.select([{{:"$1", :_, :_}, [], [:"$1"]}])
    |> MapSet.new()
  rescue
    ArgumentError -> MapSet.new()
  end

  defp exports_disarm?(module) do
    Code.ensure_loaded?(module) and function_exported?(module, :disarm, 1)
  end

  # Only narrows the window in which a component still starting would be
  # refused; the controller's own check decides. So a robot whose registry is
  # not running is left for `call/2` to report.
  defp await_unregistered_components(robot_module) do
    robot_module
    |> unregistered_components()
    |> Enum.each(&await_started/1)
  rescue
    ArgumentError -> :ok
  end

  # Returns once the component has finished `init/1` and any
  # `handle_continue/2`, which is as long as a component registering from
  # either can take. One that has died or doesn't answer is left for the
  # controller's check to refuse.
  defp await_started({_path, _module, pid}) do
    :sys.get_state(pid)
  catch
    :exit, _reason -> :ok
  end

  defp disarm_armed(state, timeout) do
    # Immediately transition to :disarming to prevent new commands. Dropping
    # the epoch in the same write shuts out commands already stamped against
    # the session being torn down, not just ones issued from here on.
    put_state(state.robot, :disarming)
    publish_transition(state.robot, :armed, :disarming)

    case disarm_all_handlers(state, timeout) do
      :ok ->
        put_state(state.robot, :disarmed)
        publish_transition(state.robot, :disarming, :disarmed)
        :ok

      {:error, failures} ->
        put_state(state.robot, :error)
        publish_transition(state.robot, :disarming, :error)
        {:error, {:disarm_failed, failures}}
    end
  end

  # An armed robot is disarmed as `disarm/2` would. Any other is disarmed
  # anyway, in case the hardware is not as safe as its state says, and is
  # latched in `:error` if that fails.
  defp disarm_for_stop(state) do
    case lookup(state.robot) do
      {:armed, _} ->
        disarm_armed(state, @default_disarm_timeout_ms)

      {current, _} ->
        with {:error, failures} <- disarm_all_handlers(state, @default_disarm_timeout_ms) do
          log_disarm_failures(state.robot, failures, "while stopping")
          latch_error(state.robot, current)
        end
    end

    :ok
  end

  defp force_disarm_for_topology_failure(state, reason) do
    Logger.critical(
      "Topology supervisor for #{inspect(state.robot)} has stopped " <>
        "(#{Exception.format_exit(reason)}) - force-disarming"
    )

    previous_state = state(state.robot)

    case disarm_all_handlers(state, @default_disarm_timeout_ms) do
      :ok ->
        Logger.info(
          "All disarm callbacks succeeded for #{inspect(state.robot)} after topology failure"
        )

      {:error, failures} ->
        log_disarm_failures(state.robot, failures, "after topology failure")
    end

    put_state(state.robot, :error)
    publish_transition(state.robot, previous_state, :error)
  end

  defp latch_error(_robot_module, :error), do: :ok

  defp latch_error(robot_module, from) do
    put_state(robot_module, :error)
    publish_transition(robot_module, from, :error)
    :ok
  end

  # Latched first, so nothing can arm or command the robot while its
  # callbacks run. A robot already `:disarming` is having them run by the
  # disarm in progress.
  defp disarm_latched(state, :armed) do
    with {:error, failures} <- disarm_all_handlers(state, @default_disarm_timeout_ms) do
      log_disarm_failures(state.robot, failures, "after a failed disarm command")
    end

    :ok
  end

  defp disarm_latched(_state, _from), do: :ok

  defp log_disarm_failures(robot_module, failures, context) do
    Logger.critical(
      "DISARM CALLBACKS FAILED for #{inspect(robot_module)} #{context}: " <>
        "#{length(failures)} handler(s) failed to disarm - HARDWARE MAY NOT BE SAFE"
    )
  end

  defp terminate_log_level(reason) when reason in [:normal, :shutdown], do: :warning
  defp terminate_log_level({:shutdown, _}), do: :warning
  defp terminate_log_level(_reason), do: :error

  # Every command running now is refused if it later tries to arm. A command
  # not yet running - an arm command waiting for the commands it cancels to
  # stop, say - is one the runtime or `BB.Command.Server` hasn't yet checked
  # the arming of, so a disarmed robot is given a new generation to fail that
  # check. The registry is gone if the robot's supervisor was killed, and then
  # so are its commands.
  defp fence_off_arming(state) do
    renew_disarmed_generation(state.robot)

    fenced =
      state.robot
      |> BB.Command.list()
      |> Enum.reduce(state.fenced, fn %{pid: pid}, fenced ->
        Map.put_new_lazy(fenced, pid, fn -> Process.monitor(pid) end)
      end)

    %{state | fenced: fenced}
  rescue
    ArgumentError -> state
  end

  # Without a transition: an armed robot's disarm makes its own, and nothing
  # can arm a robot that is disarming or in `:error`.
  defp renew_disarmed_generation(robot_module) do
    case lookup(robot_module) do
      {:disarmed, nil} -> put_state(robot_module, :disarmed)
      _other -> :ok
    end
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
        with :ok <- call(robot_module, {:topology_restart_failed, reason}) do
          {:error, {:topology_restart_failed, reason}}
        end
    end
  catch
    # The root supervisor has gone or is shutting down, taking the robot's
    # registration with it.
    :exit, {reason, _call} when reason in [:noproc, :normal, :shutdown] ->
      {:error, :not_registered}

    :exit, {{:shutdown, _}, _call} ->
      {:error, :not_registered}
  end

  defp disarm_all_handlers(state, timeout) do
    handlers = :ets.tab2list(handlers_table(state.robot))

    # Unlinked, because `safe_disarm/3` can only catch what the callback raises
    # or throws. A callback can also be killed from outside - most commonly by
    # a process it `start_link`ed failing to start, as reopening a vanished
    # serial port does - and a linked task would pass that exit on to this
    # controller, taking the robot's safety state and the other callbacks
    # still running down with it.
    failures =
      state.task_supervisor
      |> Task.Supervisor.async_stream_nolink(
        handlers,
        fn {path, module, opts} -> {path, safe_disarm(module, path, opts)} end,
        timeout: timeout,
        on_timeout: :kill_task,
        # Every callback at once, so the disarm takes one callback's timeout
        # at most, not one per batch of schedulers.
        max_concurrency: max(length(handlers), 1),
        ordered: false,
        zip_input_on_exit: true
      )
      |> Enum.reduce([], fn
        {:ok, {_path, :ok}}, acc ->
          acc

        {:ok, {path, {:error, error}}}, acc ->
          [{path, error} | acc]

        {:exit, {{path, _module, _opts}, :timeout}}, acc ->
          Logger.error("Disarm failed for #{inspect(path)}: timed out after #{timeout}ms")
          [{path, {:timeout, timeout}} | acc]

        {:exit, {{path, _module, _opts}, reason}}, acc ->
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
