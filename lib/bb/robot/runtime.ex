# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Robot.Runtime do
  @moduledoc """
  Runtime process for a BB robot.

  Manages the robot's runtime state including:
  - The `BB.Robot` struct (static topology)
  - The `BB.Robot.State` ETS table (dynamic joint state)
  - Robot state machine (disarmed/idle/executing)
  - Command execution lifecycle
  - Sensor telemetry collection (subscribes to `JointState` messages)

  ## Robot States

  The robot progresses through these states:
  - `:disarmed` - Robot is not armed, commands restricted
  - `:idle` - Robot is armed and ready for commands
  - `:executing` - A command is currently executing
  - `:preparing_to_disarm` - The robot's pre-disarm state (named by the
    `states` section's `pre_disarm_state`): a disarm command is running, and
    only commands allowed in this state can start

  ## State Transitions

  ```
  :disarmed ──arm──→ :idle
  :idle ──execute──→ :executing
  :executing ──complete──→ :idle
  :idle | :executing ──disarm command starts──→ :preparing_to_disarm
  :preparing_to_disarm ──disarm command ends, disarmed──→ :disarmed
  :preparing_to_disarm ──disarm command ends, still armed──→ previous state
  ```

  ## Command Execution

  Commands execute as supervised GenServers. The caller receives the command
  pid and can use `BB.Command.await/2` or `BB.Command.yield/2` to get the
  result. The Runtime monitors the command server and transitions back to
  `:idle` when it completes.

  A command with a `cancel` option starts only once the commands it cancels
  have stopped. Its caller's reply is deferred until then, and the Runtime
  goes on answering meanwhile. A command the Runtime has dropped, for a
  `cancel` option or a disarm, is tracked until its process has gone, keeping
  its category slot while a `cancel` waits on it, and then gets a final
  `:cancelled` `BB.Command.Event`. A command started in the pre-disarm state
  waits in the same way for every dropped command still stopping.
  """

  use GenServer
  require Logger

  alias BB.Command.{Context, Event, Server}
  alias BB.Dsl.Info
  alias BB.Error.Category.Full, as: CategoryFullError
  alias BB.Error.Invalid.Command, as: InvalidCommandError
  alias BB.Error.Invalid.CommandResult
  alias BB.Error.State.CommandCrashed
  alias BB.Error.State.Invalid, as: StateInvalidError
  alias BB.Error.State.NotAllowed, as: StateError
  alias BB.Error.State.Preempted
  alias BB.{Message, PubSub}
  alias BB.Message.Sensor.JointState
  alias BB.Parameter.Changed, as: ParameterChanged
  alias BB.Parameter.Rejected, as: ParameterRejected
  alias BB.Parameter.Schema, as: ParameterSchema
  alias BB.Parameter.Type, as: ParameterType
  alias BB.Robot.ParamResolver
  alias BB.Robot.State, as: RobotState
  alias BB.Safety.Controller, as: SafetyController
  alias BB.StateMachine.Transition

  alias BB.Robot.CommandInfo

  @disarm_start_attempts 5

  defstruct [
    :robot_module,
    :robot,
    :robot_state,
    :operational_state,
    :commands,
    :executing_commands,
    :stopping_commands,
    :pending_starts,
    :category_counts,
    :category_limits,
    :valid_states,
    :pre_disarm_state,
    :parameter_store,
    :parameter_store_state,
    :simulation_mode,
    :cancel_timeout,
    # Legacy fields for backwards compatibility during migration
    :current_command_pid,
    :current_command_ref,
    :current_command_name,
    :current_execution_id
  ]

  @type robot_state :: :disarmed | :disarming | :idle | :executing | :error | atom()
  @type simulation_mode :: nil | :kinematic | :external
  @typep pending_start :: %{
           from: GenServer.from(),
           command: BB.Dsl.Command.t(),
           goal: map(),
           category: atom(),
           arming: SafetyController.arming(),
           waiting_on: MapSet.t(reference())
         }
  @type t :: %__MODULE__{
          robot_module: module(),
          robot: BB.Robot.t(),
          robot_state: RobotState.t(),
          operational_state: atom(),
          commands: %{atom() => BB.Dsl.Command.t()},
          executing_commands: %{reference() => CommandInfo.t()},
          stopping_commands: %{
            reference() => {BB.Command.execution_id(), CommandInfo.t(), holds_slot? :: boolean()}
          },
          pending_starts: %{BB.Command.execution_id() => pending_start()},
          category_counts: %{atom() => non_neg_integer()},
          category_limits: %{atom() => pos_integer()},
          valid_states: [atom()],
          pre_disarm_state: atom(),
          parameter_store: module() | nil,
          parameter_store_state: term() | nil,
          simulation_mode: simulation_mode(),
          cancel_timeout: pos_integer(),
          # Legacy fields
          current_command_pid: pid() | nil,
          current_command_ref: reference() | nil,
          current_command_name: atom() | nil,
          current_execution_id: reference() | nil
        }

  @doc """
  Starts the runtime for a robot module.
  """
  def start_link({robot_module, opts}) do
    GenServer.start_link(__MODULE__, {robot_module, opts}, name: via(robot_module))
  end

  @doc """
  Returns the via tuple for process registration.
  """
  def via(robot_module) do
    BB.Process.via(robot_module, __MODULE__)
  end

  @doc """
  Get the current robot state machine state.

  Returns `:disarmed` if the robot is not armed (via BB.Safety),
  otherwise returns the internal operational state.

  For backwards compatibility:
  - When `operational_state` is `:idle` but commands are executing, returns `:executing`
  - Custom operational states (e.g., `:recording`) are returned directly

  Reads directly from ETS for fast concurrent access.
  """
  @spec state(module()) :: robot_state()
  def state(robot_module) do
    safety_state = BB.Safety.state(robot_module)

    case safety_state do
      :armed ->
        robot_state = get_robot_state(robot_module)
        internal_state = RobotState.get_robot_state(robot_state)

        # Backwards compatibility: when operational_state is :idle and commands
        # are running, return :executing
        if internal_state == :idle and executing?(robot_module) do
          :executing
        else
          internal_state
        end

      :disarmed ->
        :disarmed

      :disarming ->
        :disarming

      :error ->
        :error
    end
  end

  @doc """
  Get the actual operational state, without backwards compatibility translation.

  Unlike `state/1`, this returns the actual operational state regardless of
  whether commands are executing. Use this when you need to know the true
  operational context (e.g., `:idle`, `:recording`, `:reacting`).

  Reads directly from ETS for fast concurrent access.
  """
  @spec operational_state(module()) :: atom()
  def operational_state(robot_module) do
    robot_state = get_robot_state(robot_module)
    RobotState.get_robot_state(robot_state)
  end

  @doc """
  Check if any command is currently executing.

  Reads directly from ETS for fast concurrent access.
  """
  @spec executing?(module()) :: boolean()
  def executing?(robot_module) do
    GenServer.call(via(robot_module), :any_executing?)
  end

  @doc """
  Check if a specific category has commands executing.

  Like `executing?/1`, it doesn't count cancelled commands that are still
  stopping or commands waiting for them to start, though their slots count
  against the category in `category_availability/1`.
  """
  @spec executing?(module(), atom()) :: boolean()
  def executing?(robot_module, category) do
    GenServer.call(via(robot_module), {:category_executing?, category})
  end

  @doc """
  Get information about all currently executing commands.

  Reads the robot's registry directly, so an unresponsive runtime does not
  block introspection.
  """
  @spec executing_commands(module()) :: [map()]
  defdelegate executing_commands(robot_module), to: BB.Command, as: :list

  @doc """
  Get the availability of each command category.

  Returns a map of category names to `{current_count, limit}` tuples. The
  count includes the slots of cancelled commands that are still stopping and
  of commands waiting for them to start, so it can briefly exceed the limit.
  """
  @spec category_availability(module()) :: %{atom() => {non_neg_integer(), pos_integer()}}
  def category_availability(robot_module) do
    GenServer.call(via(robot_module), :category_availability)
  end

  @doc """
  Transition the operational state during command execution.

  This is called by `BB.Command.transition_state/2` to change the robot's
  operational state mid-execution. Only the command with the matching
  execution_id can trigger a transition.
  """
  @spec transition_operational_state(module(), reference(), atom()) :: :ok | {:error, term()}
  def transition_operational_state(robot_module, execution_id, target_state) do
    GenServer.call(via(robot_module), {:transition_operational_state, execution_id, target_state})
  end

  @doc """
  Get the simulation mode for a robot.

  Returns `nil` if running in hardware mode, or the simulation mode atom
  (e.g., `:kinematic`, `:external`) if running in simulation.
  """
  @spec simulation_mode(module()) :: simulation_mode()
  def simulation_mode(robot_module) do
    GenServer.call(via(robot_module), :get_simulation_mode)
  end

  @doc """
  Transition the robot to a new state.

  Returns `{:error, :disarming}` for a transition into or out of the robot's
  pre-disarm state, which only a disarm command can make.
  """
  @spec transition(module(), robot_state()) :: {:ok, robot_state()} | {:error, term()}
  def transition(robot_module, new_state) do
    GenServer.call(via(robot_module), {:transition, new_state})
  end

  @doc """
  Check if the robot is in one of the allowed states.

  Reads directly from ETS for fast concurrent access.
  """
  @spec check_allowed(module(), [robot_state()]) :: :ok | {:error, StateError.t()}
  def check_allowed(robot_module, allowed_states) do
    current = state(robot_module)

    if current in allowed_states do
      :ok
    else
      {:error, StateError.exception(current_state: current, allowed_states: allowed_states)}
    end
  end

  @doc """
  Get the robot state (ETS-backed joint positions/velocities).
  """
  @spec get_robot_state(module()) :: RobotState.t()
  def get_robot_state(robot_module) do
    GenServer.call(via(robot_module), :get_robot_state)
  end

  @doc """
  Get the static robot struct (topology).
  """
  @spec get_robot(module()) :: BB.Robot.t()
  def get_robot(robot_module) do
    GenServer.call(via(robot_module), :get_robot)
  end

  @doc false
  # Reports a value a component refused. The runtime publishes `rejected` on
  # `[:param_rejected | path]` and, given `{:revert, value}`, puts the parameter
  # back to `value` only while it still holds the refused value, so a newer
  # `BB.Parameter.set/3` is never overwritten.
  #
  # A cast rather than a call: a command server can't block on the runtime,
  # which starts and stops commands synchronously.
  @spec reject_parameter(module(), ParameterRejected.t(), :keep | {:revert, term()}) :: :ok
  def reject_parameter(robot_module, %ParameterRejected{} = rejected, revert) do
    GenServer.cast(via(robot_module), {:reject_parameter, rejected, revert})
  end

  @doc """
  Get all joint configurations as a map.

  Reads directly from ETS for fast concurrent access. Returns a map of joint
  names to their current configurations, each shaped to its joint's type — a
  float for single-DoF joints, a `BB.Math.Transform2D` for planar and a
  `BB.Math.Transform` for floating. See `BB.Robot.State` for the full table.

  Configurations are updated automatically by the Runtime when sensors publish
  `JointState` messages.

  ## Examples

      iex> BB.Robot.Runtime.configurations(MyRobot)
      %{pan_joint: 0.0, tilt_joint: 0.0}

  """
  @spec configurations(module()) :: %{atom() => RobotState.configuration()}
  def configurations(robot_module) do
    robot_state = get_robot_state(robot_module)
    RobotState.get_all_configurations(robot_state)
  end

  @doc """
  Get all joint velocities as a map.

  Reads directly from ETS for fast concurrent access. Returns a map of joint
  names to their current velocities, each shaped to its joint's type — a float
  for single-DoF joints, a `BB.Message.Geometry.Twist2D` for planar and a
  `BB.Message.Geometry.Twist` for floating. See `BB.Robot.State` for the full
  table.

  Velocities are updated automatically by the Runtime when sensors publish
  `JointState` messages.

  ## Examples

      iex> BB.Robot.Runtime.velocities(MyRobot)
      %{pan_joint: 0.0, tilt_joint: 0.0}

  """
  @spec velocities(module()) :: %{atom() => RobotState.velocity()}
  def velocities(robot_module) do
    robot_state = get_robot_state(robot_module)
    RobotState.get_all_velocities(robot_state)
  end

  @doc """
  Execute a command with the given goal.

  Returns `{:ok, pid}` where `pid` is the command server process.
  Use `BB.Command.await/2` or `BB.Command.yield/2` to get the result.

  ## Examples

      {:ok, cmd} = Runtime.execute(MyRobot, :navigate, %{target: pose})
      {:ok, result} = BB.Command.await(cmd)

      # Or with timeout
      case BB.Command.yield(cmd, 5000) do
        nil -> still_running()
        {:ok, result} -> handle_result(result)
        {:error, reason} -> handle_error(reason)
      end

  ## Errors

  - `{:error, %StateError{}}` - Robot not in allowed state
  - `{:error, {:unknown_command, name}}` - Command not found
  - `{:error, %BB.Error.Category.Full{}}` - The command's category is at its limit
  - `{:error, %BB.Error.State.Preempted{}}` - The command was waiting for the
    commands it cancels to stop, and a disarm or another command cancelling
    its category took its place
  - `{:error, :safety_state_changed}` - The robot's safety state changed -
    it was disarmed, re-armed, latched in `:error`, or armed and disarmed
    again - between the request and the command starting, for example while
    it waited for the commands it cancels to stop. A
    change while the command's own `init/1` runs is returned through
    `BB.Command.await/2` instead. Returned for the disarm command only once
    it has started over on whatever the robot is by then five times, the
    safety state changing each time
  - Other errors are returned through `BB.Command.await/2`
  """
  @spec execute(module(), atom(), map()) :: {:ok, pid()} | {:error, term()}
  def execute(robot_module, command_name, goal) do
    execution_id = make_ref()

    case GenServer.call(via(robot_module), {:execute, command_name, goal, execution_id}) do
      {:ok, pid} ->
        {:ok, pid}

      {:error, _} = error ->
        error
    end
  end

  @doc """
  Cancel the currently executing command.

  Stops the command server with `:cancelled` reason, without waiting for it
  to stop. Awaiting callers will receive the result from the command's
  `result/1` callback. See `BB.Command.cancel/1`.
  """
  @spec cancel(module()) :: :ok | {:error, :no_execution}
  def cancel(robot_module) do
    GenServer.call(via(robot_module), :cancel)
  end

  @impl GenServer
  def init({robot_module, opts}) do
    robot = robot_module.robot()
    {:ok, robot_state} = RobotState.new(robot, history: Info.joint_history(robot_module))

    commands =
      robot_module
      |> Info.commands()
      |> Enum.filter(&is_struct(&1, BB.Dsl.Command))
      |> Map.new(&{&1.name, &1})

    # Subscribe to all sensor messages to receive JointState updates
    PubSub.subscribe(robot_module, [:sensor])

    # Initialize parameter store if configured
    {store_module, store_state} = init_parameter_store(robot_module)

    # Get initial operational state and valid states from DSL
    initial_state = Info.initial_state(robot_module)
    pre_disarm_state = Info.pre_disarm_state(robot_module)
    # Only a disarm puts the robot in its pre-disarm state.
    valid_states = Info.state_names(robot_module) -- [pre_disarm_state]
    category_limits = Info.category_limits(robot_module)

    # Internal state tracks operational state (not safety state)
    # The armed/disarmed state is owned by BB.Safety.Controller
    simulation_mode = Keyword.get(opts, :simulation)

    state = %__MODULE__{
      robot_module: robot_module,
      robot: robot,
      robot_state: robot_state,
      operational_state: initial_state,
      commands: commands,
      executing_commands: %{},
      stopping_commands: %{},
      pending_starts: %{},
      category_counts: Map.new(Map.keys(category_limits), &{&1, 0}),
      category_limits: category_limits,
      valid_states: valid_states,
      pre_disarm_state: pre_disarm_state,
      parameter_store: store_module,
      parameter_store_state: store_state,
      simulation_mode: simulation_mode,
      cancel_timeout: cancel_timeout!(opts),
      # Legacy fields - kept for backwards compatibility
      current_command_pid: nil,
      current_command_ref: nil,
      current_command_name: nil,
      current_execution_id: nil
    }

    # Register DSL-defined parameters (applies defaults)
    register_dsl_parameters(state)

    # Load and apply persisted values (override defaults)
    state = load_persisted_parameters(state)

    # Apply start_link params (override persisted values)
    case apply_startup_params(state, opts) do
      {:ok, state} ->
        # Resolve param refs and subscribe to changes
        state = resolve_and_subscribe_param_refs(state)
        # Set initial operational state in ETS
        state = set_robot_machine_state(state, initial_state)
        {:ok, state}

      {:error, reason} ->
        {:stop, reason}
    end
  end

  defp resolve_and_subscribe_param_refs(state) do
    robot = state.robot

    if map_size(robot.param_subscriptions) > 0 do
      # Resolve all param refs using current parameter values
      resolved_robot = ParamResolver.resolve_all(robot, state.robot_state)

      # Subscribe to parameter changes for all referenced parameters
      for param_path <- Map.keys(robot.param_subscriptions) do
        PubSub.subscribe(state.robot_module, [:param | param_path])
      end

      %{state | robot: resolved_robot}
    else
      state
    end
  end

  @impl GenServer
  # Only a disarm command moves the robot into or out of its pre-disarm state.
  def handle_call({:transition, new_state}, _from, %{pre_disarm_state: pre_disarm} = state)
      when state.operational_state == pre_disarm or new_state == pre_disarm do
    {:reply, {:error, :disarming}, state}
  end

  def handle_call({:transition, new_state}, _from, state) do
    {:reply, {:ok, new_state}, move_to(state, new_state)}
  end

  def handle_call(:get_robot_state, _from, state) do
    {:reply, state.robot_state, state}
  end

  def handle_call(:get_robot, _from, state) do
    {:reply, state.robot, state}
  end

  def handle_call(:get_simulation_mode, _from, state) do
    {:reply, state.simulation_mode, state}
  end

  def handle_call(:any_executing?, _from, state) do
    {:reply, map_size(state.executing_commands) > 0, state}
  end

  def handle_call({:category_executing?, category}, _from, state) do
    executing? =
      Enum.any?(state.executing_commands, fn {_id, info} -> info.category == category end)

    {:reply, executing?, state}
  end

  def handle_call(:category_availability, _from, state) do
    availability =
      Map.new(state.category_limits, fn {category, limit} ->
        current = Map.get(state.category_counts, category, 0)
        {category, {current, limit}}
      end)

    {:reply, availability, state}
  end

  def handle_call({:transition_operational_state, execution_id, target_state}, _from, state) do
    cond do
      not Map.has_key?(state.executing_commands, execution_id) ->
        {:reply, {:error, :not_executing}, state}

      leaving_pre_disarm_early?(state, state.executing_commands[execution_id]) ->
        {:reply, {:error, :disarming}, state}

      target_state not in state.valid_states ->
        {:reply,
         {:error,
          StateInvalidError.exception(state: target_state, valid_states: state.valid_states)},
         state}

      true ->
        old_state = state.operational_state
        state = set_robot_machine_state(state, target_state)
        state = %{state | operational_state: target_state}

        if old_state != target_state do
          publish_transition(state, old_state, target_state)
        end

        {:reply, :ok, state}
    end
  end

  def handle_call({:execute, command_name, goal, execution_id}, from, state) do
    case Map.fetch(state.commands, command_name) do
      {:ok, command} ->
        handle_execute_command(command, goal, execution_id, from, state)

      :error ->
        {:reply, {:error, {:unknown_command, command_name}}, state}
    end
  end

  def handle_call(:cancel, _from, %{current_command_pid: nil} = state) do
    {:reply, {:error, :no_execution}, state}
  end

  def handle_call(:cancel, _from, state) do
    # Stop the command server - it will notify us via {:command_complete, ...} cast
    stop_cancelled_command(state, state.current_command_pid, {:shutdown, :cancelled})
    {:reply, :ok, state}
  end

  def handle_call({:command_complete, _execution_id, _next_state}, _from, state) do
    # This is now handled via cast, but keep for backwards compatibility
    {:reply, :ok, state}
  end

  # Parameter handling

  def handle_call({:set_parameter, path, value}, _from, state) do
    case validate_and_set_parameter(state, path, value) do
      {:ok, old_value, new_value} ->
        save_to_store(state, path, new_value)
        publish_parameter_change(state.robot_module, path, old_value, new_value, :local)
        {:reply, :ok, state}

      {:error, _} = error ->
        {:reply, error, state}
    end
  end

  def handle_call({:set_parameters, params}, _from, state) do
    case validate_all_parameters(state, params) do
      {:ok, validated} ->
        Enum.each(validated, fn {path, value} ->
          old_value = get_current_param_value(state, path)
          RobotState.set_parameter(state.robot_state, path, value)
          save_to_store(state, path, value)
          publish_parameter_change(state.robot_module, path, old_value, value, :local)
        end)

        {:reply, :ok, state}

      {:error, _} = error ->
        {:reply, error, state}
    end
  end

  def handle_call({:register_parameters, path, component_module}, _from, state) do
    case register_component_parameters(state, path, component_module) do
      :ok -> {:reply, :ok, state}
      {:error, _} = error -> {:reply, error, state}
    end
  end

  @impl GenServer
  def handle_cast({:command_complete, execution_id, result}, state) do
    if Map.has_key?(state.executing_commands, execution_id) do
      handle_command_completion(state, execution_id, result)
    else
      # Stale completion - ignore
      {:noreply, state}
    end
  end

  def handle_cast({:reject_parameter, %ParameterRejected{} = rejected, revert}, state) do
    PubSub.publish(
      state.robot_module,
      [:param_rejected | rejected.path],
      Message.new!(ParameterRejected, :parameter, Map.to_list(Map.from_struct(rejected)))
    )

    revert_rejected_parameter(state, rejected, revert)
    {:noreply, state}
  end

  def handle_cast({:command_crashed, execution_id, error}, state) do
    case Map.get(state.executing_commands, execution_id) do
      nil ->
        {:noreply, state}

      command_info ->
        Logger.error("Command #{inspect(command_info.name)} crashed: #{inspect(error)}")
        handle_command_completion(state, execution_id, {:error, error})
    end
  end

  defp handle_command_completion(state, execution_id, result) do
    command_info = Map.get(state.executing_commands, execution_id)
    old_state = state.operational_state

    demonitor_command(command_info)

    next_state = next_operational_state(state, command_info, result)
    publish_command_result(state.robot_module, command_info, execution_id, result)

    escalate_unfinished_disarm(state, command_info, result)

    state = remove_command_from_tracking(state, execution_id, command_info.category)
    was_last_command = map_size(state.executing_commands) == 0

    state = handle_completion_transitions(state, old_state, next_state, was_last_command)

    {:noreply, state}
  end

  # Only the disarm command takes the robot out of its pre-disarm state: to the
  # state its result names if the robot is no longer armed, otherwise back to
  # the state it was in before. A disarm's result doesn't apply once the robot
  # has been armed again.
  defp next_operational_state(state, command_info, result) do
    current = state.operational_state

    cond do
      disarm_command?(state, command_info) ->
        resume_state =
          if current == state.pre_disarm_state, do: command_info.resume_state, else: current

        case BB.Safety.epoch(state.robot_module) do
          {:ok, _epoch} -> resume_state
          :error -> extract_next_state(result, resume_state, state.valid_states)
        end

      current == state.pre_disarm_state ->
        current

      true ->
        extract_next_state(result, current, state.valid_states)
    end
  end

  defp leaving_pre_disarm_early?(state, command_info) do
    state.operational_state == state.pre_disarm_state and
      not disarm_command?(state, command_info)
  end

  # A disarm command that ends with the robot still under the arming it was
  # ending - cancelled, killed, crashed, or claiming success without
  # disarming - has left the hardware armed, whoever started it. The robot is
  # latched in :error before it leaves its pre-disarm state, so no command
  # can start in between; the controller replies once latched and runs the
  # disarm callbacks after.
  defp escalate_unfinished_disarm(state, command_info, result) do
    if disarm_command?(state, command_info) and
         ending_current_arming?(command_info, BB.Safety.epoch(state.robot_module)) do
      {:ok, epoch} = command_info.ending_arming

      Logger.error(
        "Disarm command #{inspect(command_info.name)} for #{inspect(state.robot_module)} " <>
          "ended with the robot still armed (#{inspect(result)}), so it is being latched in :error"
      )

      latch_unfinished_disarm(state.robot_module, epoch)
    end
  end

  defp latch_unfinished_disarm(robot_module, epoch) do
    SafetyController.transition_to_error(robot_module, epoch)
  catch
    :exit, reason ->
      Logger.critical(
        "Could not latch #{inspect(robot_module)} in :error after an unfinished disarm " <>
          "command: #{inspect(reason)} - HARDWARE MAY NOT BE SAFE"
      )
  end

  defp demonitor_command(command_info) do
    if command_info && command_info.ref do
      Process.demonitor(command_info.ref, [:flush])
    end
  end

  defp publish_command_result(robot_module, command_info, execution_id, result) do
    path = [:command, command_info.name, execution_id]

    case result do
      {:ok, value} ->
        publish_command_event(robot_module, path, :succeeded, %{result: value})

      {:ok, value, _opts} ->
        publish_command_event(robot_module, path, :succeeded, %{result: value})

      {:error, reason} ->
        publish_command_event(robot_module, path, :failed, %{reason: reason})

      # BB.Command.Server validates result/1 before casting, so this should be
      # unreachable. Taking the runtime down over a malformed completion would
      # force-disarm the robot, which is out of all proportion to the mistake.
      other ->
        error = CommandResult.exception(command: command_info.name, value: other)
        Logger.error(Exception.message(error))
        publish_command_event(robot_module, path, :failed, %{reason: error})
    end
  end

  defp remove_command_from_tracking(state, execution_id, category) do
    %{
      state
      | executing_commands: Map.delete(state.executing_commands, execution_id),
        category_counts: release_slot(state.category_counts, category)
    }
    |> forget_legacy_command([execution_id])
  end

  defp handle_completion_transitions(state, old_state, next_state, was_last_command) do
    cond do
      old_state != next_state ->
        state = set_robot_machine_state(state, next_state)

        # Backwards compat: from :idle state, show :executing -> next_state
        if was_last_command and old_state == :idle do
          publish_transition(state, :executing, next_state)
        else
          publish_transition(state, old_state, next_state)
        end

        state

      was_last_command and old_state == :idle ->
        # No state change, but publish :executing -> :idle for backwards compat
        publish_transition(state, :executing, :idle)
        state

      true ->
        state
    end
  end

  defp extract_next_state({:ok, _value, opts}, current_state, valid_states) when is_list(opts) do
    case Keyword.fetch(opts, :next_state) do
      :error ->
        current_state

      {:ok, next_state} ->
        if next_state in valid_states do
          next_state
        else
          error = StateInvalidError.exception(state: next_state, valid_states: valid_states)
          Logger.error(Exception.message(error))
          current_state
        end
    end
  end

  defp extract_next_state(_, current_state, _valid_states), do: current_state

  defp find_command_by_ref(executing_commands, ref) do
    Enum.find_value(executing_commands, fn {execution_id, command_info} ->
      if command_info.ref == ref do
        {execution_id, command_info}
      end
    end)
  end

  # A command the runtime dropped has finished only once its process has gone,
  # whatever it reported on the way, so its exit is what ends it.
  @impl GenServer
  def handle_info({:DOWN, ref, :process, _pid, reason}, state)
      when is_map_key(state.stopping_commands, ref) do
    {{execution_id, command_info, holds_slot?}, stopping_commands} =
      Map.pop!(state.stopping_commands, ref)

    publish_command_event(
      state.robot_module,
      [:command, command_info.name, execution_id],
      :cancelled,
      %{reason: reason}
    )

    %{state | stopping_commands: stopping_commands}
    |> release_held_slot(command_info.category, holds_slot?)
    |> start_released(ref)
    |> then(&{:noreply, &1})
  end

  def handle_info({:DOWN, ref, :process, _pid, reason}, state) do
    # Find the command with this monitor ref
    case find_command_by_ref(state.executing_commands, ref) do
      {execution_id, command_info} ->
        Logger.warning("Command #{inspect(command_info.name)} process died: #{inspect(reason)}")

        # Treat crash as completion with error result
        handle_command_completion(state, execution_id, {:error, {:crashed, reason}})

      nil ->
        {:noreply, state}
    end
  end

  def handle_info({:bb, _path, %Message{payload: %JointState{}} = message}, state) do
    update_joint_state(state.robot_state, message)
    {:noreply, state}
  end

  def handle_info(
        {:bb, [:param | param_path], %Message{payload: %ParameterChanged{new_value: new_value}}},
        state
      ) do
    if Map.has_key?(state.robot.param_subscriptions, param_path) do
      robot =
        ParamResolver.update_for_param(
          state.robot,
          param_path,
          new_value,
          state.robot_state
        )

      {:noreply, %{state | robot: robot}}
    else
      {:noreply, state}
    end
  end

  def handle_info(_msg, state) do
    {:noreply, state}
  end

  @impl GenServer
  def terminate(_reason, state) do
    # Close parameter store
    close_parameter_store(state)

    if state.robot_state do
      RobotState.delete(state.robot_state)
    end

    :ok
  end

  # A disarm already running is joined rather than cancelled: cancelling it
  # part-way through its pre-disarm work would leave the hardware armed.
  defp handle_execute_command(%{disarm: true} = command, goal, execution_id, _from, state) do
    case active_disarm(state) do
      nil -> start_disarm(command, goal, execution_id, state)
      disarm -> {:reply, {:ok, disarm.pid}, state}
    end
  end

  # The arming is taken before anything else, because telling the cancelled
  # commands to stop can block, and the robot can be disarmed and re-armed,
  # or latched in `:error`, meanwhile.
  defp handle_execute_command(command, goal, execution_id, from, state) do
    goal = coerce_goal(goal, command.arguments)
    arming = SafetyController.arming(state.robot_module)

    case check_state_allowed(command, state) do
      :ok ->
        {waiting_on, state} = stop_cancelled(command, state)
        waiting_on = MapSet.union(waiting_on, awaited_by_pre_disarm_work(state))
        admit(command, goal, execution_id, from, arming, waiting_on, state)

      {:error, _} = error ->
        {:reply, error, state}
    end
  end

  # A command waiting for others to stop holds its slot from now on, and the
  # caller's reply waits with it, so the runtime goes on answering meanwhile.
  defp admit(command, goal, execution_id, from, arming, waiting_on, state) do
    category = command.category || :default

    with :ok <- check_arming_unchanged(arming, state),
         :ok <- check_capacity(category, waiting_on, state) do
      if MapSet.size(waiting_on) == 0 do
        {reply, state} = start_and_track(command, goal, execution_id, arming, state, [])
        {:reply, reply, state}
      else
        pending = %{
          from: from,
          command: command,
          goal: goal,
          category: category,
          arming: arming,
          waiting_on: waiting_on
        }

        {:noreply,
         %{
           state
           | pending_starts: Map.put(state.pending_starts, execution_id, pending),
             category_counts: take_slot(state.category_counts, category)
         }}
      end
    else
      {:error, _} = error -> {:reply, error, state}
    end
  end

  # The robot can be disarmed directly, and even re-armed, while a command
  # waits for others to stop, and its caller may have given up. A command
  # admitted under the old arming must not start in a new one, or on a
  # disarmed robot, and one nobody is waiting for must not start at all.
  defp start_pending(state, execution_id, pending) do
    state = %{
      state
      | pending_starts: Map.delete(state.pending_starts, execution_id),
        category_counts: release_slot(state.category_counts, pending.category)
    }

    {reply, state} =
      with :ok <- check_caller_alive(pending.from),
           :ok <- check_arming_unchanged(pending.arming, state),
           :ok <- check_state_allowed(pending.command, state) do
        start_and_track(pending.command, pending.goal, execution_id, pending.arming, state, [])
      else
        {:error, _} = error -> {error, state}
      end

    GenServer.reply(pending.from, reply)
    state
  end

  defp start_released(state, ref) do
    Enum.reduce(state.pending_starts, state, fn {execution_id, pending}, state ->
      pending = %{pending | waiting_on: MapSet.delete(pending.waiting_on, ref)}

      if MapSet.size(pending.waiting_on) == 0 do
        start_pending(state, execution_id, pending)
      else
        %{state | pending_starts: Map.put(state.pending_starts, execution_id, pending)}
      end
    end)
  end

  # `Process.alive?/1` raises for a pid on another node, so a remote caller is
  # taken to be still waiting.
  defp check_caller_alive({caller, _tag}) when node(caller) != node(), do: :ok

  defp check_caller_alive({caller, _tag}) do
    if Process.alive?(caller), do: :ok, else: {:error, :caller_down}
  end

  # A pending start that loses to a disarm, or to another command cancelling
  # its category, is refused as it would have been cancelled had it started.
  defp preempt_pending_starts(state, preempted?, preempting_command) do
    {preempted, kept} = Map.split_with(state.pending_starts, fn {_id, p} -> preempted?.(p) end)

    Enum.reduce(preempted, %{state | pending_starts: kept}, fn {_id, pending}, state ->
      error =
        Preempted.exception(
          preempted_operation: pending.command.name,
          preempting_operation: preempting_command.name
        )

      GenServer.reply(pending.from, {:error, error})
      %{state | category_counts: release_slot(state.category_counts, pending.category)}
    end)
  end

  # The disarm command still ending the robot's current arming. One that has
  # disarmed the robot is no longer active, even before its exit reaches the
  # runtime, so it can't be joined by a disarm that follows a re-arm.
  defp active_disarm(state) do
    arming = BB.Safety.epoch(state.robot_module)

    Enum.find_value(state.executing_commands, fn {_id, info} ->
      if disarm_command?(state, info) and ending_current_arming?(info, arming), do: info
    end)
  end

  defp ending_current_arming?(%CommandInfo{ending_arming: {:ok, _} = arming}, arming), do: true
  defp ending_current_arming?(_info, _arming), do: false

  defp disarm_command?(state, %CommandInfo{name: name}) do
    match?(%{disarm: true}, Map.get(state.commands, name))
  end

  # A disarm must never wait: it refuses every command waiting to start, tells
  # every running command to stop, whatever its category, without waiting for
  # them, and takes no notice of category limits. A disarm command refused on a
  # disarmed robot still refuses those waiting, and fences off those running,
  # since one may be an arm command.
  defp start_disarm(command, goal, execution_id, state) do
    request = {command, coerce_goal(goal, command.arguments), execution_id}
    attempt_disarm(request, resume_state(state), @disarm_start_attempts, state)
  end

  # Telling the running commands to stop, and starting the disarm command, can
  # both block, and the robot can be disarmed directly, and even re-armed,
  # meanwhile. A disarm request always wins, so rather than being refused, the
  # disarm starts over on whatever the robot is by then: it ends a new arming,
  # and on a robot left disarmed it does what any disarm on a disarmed robot
  # does.
  #
  # WARNING: a disarm handler whose own `init/1` changes the safety state, for
  # example by calling `BB.Safety.Controller.disarm/2`, changes it again on
  # every attempt, so the attempts are capped. The robot is disarmed, or being
  # disarmed, by then, and `BB.Safety.disarm/2` disarms it directly when the
  # command can't start.
  defp attempt_disarm(_request, _resume_state, 0, state),
    do: {:reply, {:error, :safety_state_changed}, state}

  defp attempt_disarm({command, _goal, _execution_id} = request, resume_state, attempts, state) do
    fence_arming_if_disarmed(state.robot_module)
    arming = SafetyController.arming(state.robot_module)
    state = preempt_pending_starts(state, fn _pending -> true end, command)

    case check_state_allowed(command, state) do
      :ok ->
        state
        |> drop_all_commands()
        |> start_disarm_command(request, {arming, attempts}, resume_state)

      {:error, _} = error ->
        {:reply, error, state}
    end
  end

  # Only a disarmed robot: an armed one's disarm is fenced by the controller's
  # own disarm, and the controller can be busy in that for seconds. A fence
  # that times out is still queued ahead of any arm requested after it, so the
  # runtime carries on rather than crash.
  #
  # WARNING: the controller can be busy while the robot reads `:disarmed`, for
  # example running the disarm callbacks for `hardware_stopping/1`, and this
  # call's timeout matches the caller's own in `execute/3`. A fence that times
  # out can cost the disarm's caller its reply, though the disarm still starts.
  defp fence_arming_if_disarmed(robot_module) do
    if BB.Safety.state(robot_module) == :disarmed do
      SafetyController.fence_arming(robot_module)
    end
  catch
    :exit, {:timeout, _call} -> :ok
  end

  defp start_disarm_command(state, request, {arming, attempts}, resume_state) do
    # Read before the arming is compared again, so an unchanged arming vouches
    # for the epoch being the one the disarm command ends.
    epoch = BB.Safety.epoch(state.robot_module)

    case check_arming_unchanged(arming, state) do
      :ok ->
        track_disarm_command(state, request, {arming, epoch, attempts}, resume_state)

      {:error, :safety_state_changed} ->
        attempt_disarm(request, resume_state, attempts - 1, state)
    end
  end

  # The command server compares the arming again before it reports having
  # started, so a disarm command that starts ends the arming recorded here.
  defp track_disarm_command(state, request, {arming, epoch, attempts}, resume_state) do
    {command, goal, execution_id} = request
    state = enter_pre_disarm(state, epoch)
    info = [ending_arming: epoch, resume_state: resume_state]

    case start_and_track(command, goal, execution_id, arming, state, info) do
      {{:ok, _pid} = started, state} ->
        {:reply, started, state}

      {{:error, :safety_state_changed}, state} ->
        state = leave_pre_disarm(state, resume_state)
        attempt_disarm(request, resume_state, attempts - 1, state)

      {error, state} ->
        {:reply, error, leave_pre_disarm(state, resume_state)}
    end
  end

  # The state a disarm returns the robot to if it ends without disarming. A
  # robot already in its pre-disarm state is there for a disarm this one is
  # replacing, so it inherits that disarm's.
  defp resume_state(%{operational_state: pre_disarm, pre_disarm_state: pre_disarm} = state) do
    Enum.find_value(state.executing_commands, Info.initial_state(state.robot_module), fn
      {_id, %CommandInfo{resume_state: resume_state}} when resume_state != nil -> resume_state
      _other -> nil
    end)
  end

  defp resume_state(state), do: state.operational_state

  # While an armed robot's disarm command runs, only commands allowed in its
  # pre-disarm state can start: the disarm's own work, such as moving to a
  # home position. A robot that isn't armed has nothing to protect. The state
  # is entered before the command is tracked, so subscribers never see the
  # robot pass through `:executing` on the way.
  defp enter_pre_disarm(state, {:ok, _epoch}), do: move_to(state, state.pre_disarm_state)
  defp enter_pre_disarm(state, :error), do: state

  # Every command was dropped when the disarm failed to start, so nothing is
  # left to hold the robot in its pre-disarm state.
  defp leave_pre_disarm(
         %{operational_state: pre_disarm, pre_disarm_state: pre_disarm} = state,
         resume_state
       ),
       do: move_to(state, resume_state)

  defp leave_pre_disarm(state, _resume_state), do: state

  defp move_to(%{operational_state: target} = state, target), do: state

  defp move_to(state, target) do
    from = state.operational_state
    state = set_robot_machine_state(state, target)
    publish_transition(state, from, target)
    state
  end

  defp start_and_track(command, goal, execution_id, arming, state, info) do
    category = command.category || :default

    case start_command_server(state, command, category, goal, execution_id, arming) do
      {:ok, pid} ->
        state = %{state | category_counts: take_slot(state.category_counts, category)}
        {{:ok, pid}, track_command(state, command, category, goal, execution_id, pid, info)}

      {:error, _} = error ->
        {error, state}
    end
  end

  defp track_command(state, command, category, goal, execution_id, pid, info) do
    monitor_ref = Process.monitor(pid)

    path = [:command, command.name, execution_id]
    publish_command_event(state.robot_module, path, :started, %{goal: goal})

    command_info =
      struct!(
        %CommandInfo{name: command.name, pid: pid, ref: monitor_ref, category: category},
        info
      )

    new_state = %{
      state
      | executing_commands: Map.put(state.executing_commands, execution_id, command_info),
        # Legacy fields for backwards compatibility
        current_command_pid: pid,
        current_command_ref: monitor_ref,
        current_command_name: command.name,
        current_execution_id: execution_id
    }

    # Backwards compatibility: publish :idle -> :executing transition when first command starts
    # This maintains the old PubSub contract where state would transition to :executing
    if map_size(state.executing_commands) == 0 and state.operational_state == :idle do
      publish_transition(new_state, :idle, :executing)
    end

    new_state
  end

  defp start_command_server(state, command, category, goal, execution_id, arming) do
    case spawn_command_server(state, command, category, goal, execution_id, arming) do
      {:ok, pid} -> {:ok, pid}
      {:error, :safety_state_changed} = error -> error
      {:error, reason} -> {:error, start_failure(command, reason)}
    end
  end

  # A server that raised while starting exits with `{reason, stacktrace}`, where
  # the reason is an exception or a bare Erlang error such as `:undef`.
  defp start_failure(
         command,
         {reason, [{_module, _function, _arity, _location} | _] = stacktrace}
       ) do
    {handler_module, _opts} = normalize_handler(command.handler)

    CommandCrashed.exception(
      command: handler_module,
      exception: Exception.normalize(:error, reason, stacktrace)
    )
  end

  defp start_failure(command, reason) do
    InvalidCommandError.exception(
      command: command.name,
      reason: "its handler failed to start: #{describe_start_failure(reason)}"
    )
  end

  defp describe_start_failure(exception) when is_exception(exception),
    do: Exception.message(exception)

  defp describe_start_failure(reason), do: inspect(reason)

  # The cancelled commands have stopped before the new command starts, so what
  # they do as they stop - sending an actuator a final hold, say - can't land
  # after its first commands. They are stopped together, off this process, and
  # each keeps its slot until it has gone, so the wait is at most the robot's
  # `:cancel_timeout` however many there are. The new command also waits for
  # any still stopping in those categories from earlier, and takes the place
  # of any command waiting to start in one of them.
  defp stop_cancelled(%{cancel: []}, state), do: {MapSet.new(), state}

  defp stop_cancelled(%{cancel: categories} = command, state) do
    {to_stop, to_keep} =
      Map.split_with(state.executing_commands, fn {_id, info} ->
        info.category in categories and not disarm_command?(state, info)
      end)

    state =
      state
      |> preempt_pending_starts(&(&1.category in categories), command)
      |> Map.put(:executing_commands, to_keep)

    state =
      Enum.reduce(to_stop, state, fn {id, info}, state ->
        stop_cancelled_command(state, info.pid, {:shutdown, :cancelled})
        track_stopping(state, id, info, true)
      end)

    {stopping_in(state, categories), state}
  end

  # The commands a disarm dropped can go on commanding actuators until they
  # have stopped, and the robot is still armed, so pre-disarm work such as
  # parking waits for every command still stopping, or the actuators would
  # take commands from both.
  defp awaited_by_pre_disarm_work(
         %{operational_state: pre_disarm, pre_disarm_state: pre_disarm} = state
       ),
       do: MapSet.new(Map.keys(state.stopping_commands))

  defp awaited_by_pre_disarm_work(_state), do: MapSet.new()

  defp stopping_in(state, categories) do
    for {ref, {_id, info, _holds_slot?}} <- state.stopping_commands,
        info.category in categories,
        into: MapSet.new(),
        do: ref
  end

  defp check_arming_unchanged(arming, state) do
    case SafetyController.arming(state.robot_module) do
      ^arming -> :ok
      _ -> {:error, :safety_state_changed}
    end
  end

  # The slots that the commands being waited for hold in this category are
  # about to be freed, so they don't count against it.
  defp check_capacity(category, waiting_on, state) do
    current = Map.get(state.category_counts, category, 0)
    limit = Map.get(state.category_limits, category, 1)

    freeing =
      Enum.count(waiting_on, fn ref ->
        match?({_id, %CommandInfo{category: ^category}, true}, state.stopping_commands[ref])
      end)

    if current - freeing < limit do
      :ok
    else
      {:error, CategoryFullError.exception(category: category, limit: limit, current: current)}
    end
  end

  # Nothing is waited for: every command is told to stop, and none holds a slot
  # any longer, including those already stopping, so the disarm's own work can
  # take one. They stop with the reason a command gives itself on the safety
  # transition, so callers see the same outcome whichever reaches the command
  # first.
  defp drop_all_commands(state) do
    stopping_commands =
      Map.new(state.stopping_commands, fn {ref, {id, info, _holds_slot?}} ->
        {ref, {id, info, false}}
      end)

    Enum.reduce(
      state.executing_commands,
      %{
        state
        | executing_commands: %{},
          stopping_commands: stopping_commands,
          category_counts:
            Map.new(state.category_counts, fn {category, _count} -> {category, 0} end)
      },
      fn {id, info}, state ->
        stop_cancelled_command(state, info.pid, {:shutdown, :disarmed})
        track_stopping(state, id, info, false)
      end
    )
  end

  # A dropped command is no longer running, but it is kept track of until it
  # has stopped, because until then it may still be commanding actuators.
  defp track_stopping(state, execution_id, command_info, holds_slot?) do
    %{
      state
      | stopping_commands:
          Map.put(
            state.stopping_commands,
            command_info.ref,
            {execution_id, command_info, holds_slot?}
          )
    }
    |> forget_legacy_command([execution_id])
  end

  defp release_held_slot(state, category, true),
    do: %{state | category_counts: release_slot(state.category_counts, category)}

  defp release_held_slot(state, _category, false), do: state

  defp forget_legacy_command(state, execution_ids) do
    if state.current_execution_id in execution_ids do
      %{
        state
        | current_command_pid: nil,
          current_command_ref: nil,
          current_command_name: nil,
          current_execution_id: nil
      }
    else
      state
    end
  end

  # Checked here, because every cancel would crash on a bad value. A command
  # that cancels others is answered only once they have stopped, so a longer
  # timeout would let its caller's `execute/3` call time out first.
  defp cancel_timeout!(opts) do
    max = BB.Command.max_cancel_timeout()

    case Keyword.get(opts, :cancel_timeout, BB.Command.default_cancel_timeout()) do
      timeout when is_integer(timeout) and timeout > 0 and timeout <= max ->
        timeout

      other ->
        raise ArgumentError,
              "expected :cancel_timeout to be a positive integer of at most #{max} " <>
                "milliseconds, got: " <> inspect(other)
    end
  end

  defp take_slot(counts, category), do: Map.update(counts, category, 1, &(&1 + 1))
  defp release_slot(counts, category), do: Map.update(counts, category, 0, &max(&1 - 1, 0))

  # Stopping runs the command's own callbacks, which can block or call back
  # into the runtime, so when nothing waits for it, it is done off this
  # process. The task supervisor has no child limit, so a task that can't be
  # started means something is badly wrong, and a command never told to stop
  # would hold its slot for good.
  defp stop_cancelled_command(state, pid, reason) do
    {:ok, _task} =
      Task.Supervisor.start_child(
        BB.Process.via(state.robot_module, BB.TaskSupervisor),
        BB.Command,
        :stop,
        [pid, reason, state.cancel_timeout]
      )
  end

  defp spawn_command_server(state, command, category, goal, execution_id, arming) do
    robot_module = state.robot_module
    robot = state.robot
    robot_state = state.robot_state

    # Build context
    context = %Context{
      robot_module: robot_module,
      robot: robot,
      robot_state: robot_state,
      execution_id: execution_id
    }

    # Extract handler module and options from child_spec format
    {handler_module, handler_opts} = normalize_handler(command.handler)

    registry_name =
      BB.Process.via(robot_module, BB.Command.registry_key(execution_id), %{
        name: command.name,
        category: category,
        started_at: DateTime.utc_now()
      })

    child_spec = %{
      id: execution_id,
      start:
        {Server, :start_link,
         [
           [
             callback_module: handler_module,
             context: context,
             goal: goal,
             execution_id: execution_id,
             runtime_pid: self(),
             arming: arming,
             disarm?: command.disarm,
             timeout: command.timeout,
             options: handler_opts
           ],
           [name: registry_name]
         ]},
      restart: :temporary
    }

    DynamicSupervisor.start_child(command_supervisor_name(robot_module), child_spec)
  end

  defp normalize_handler({module, opts}) when is_atom(module) and is_list(opts) do
    {module, opts}
  end

  defp normalize_handler(module) when is_atom(module) do
    {module, []}
  end

  defp command_supervisor_name(robot_module) do
    BB.Process.via(robot_module, BB.CommandSupervisor)
  end

  defp publish_command_event(robot_module, path, status, data) do
    message = Message.new!(Event, :command, status: status, data: data)
    PubSub.publish(robot_module, path, message)
  end

  defp check_state_allowed(command, state) do
    case BB.Safety.state(state.robot_module) do
      :error -> {:error, :safety_error}
      :disarming -> {:error, :disarming}
      :armed -> check_operational_state(command, state)
      :disarmed -> check_disarmed_state(command)
    end
  end

  # A disarm must run from any armed state, including a custom one a command
  # moved the robot into, so its `allowed_states` don't apply while armed.
  defp check_operational_state(%{disarm: true}, _state), do: :ok

  defp check_operational_state(command, state) do
    current_state = state.operational_state
    allowed_states = command.allowed_states

    if current_state in allowed_states do
      :ok
    else
      {:error, StateError.exception(current_state: current_state, allowed_states: allowed_states)}
    end
  end

  defp check_disarmed_state(command) do
    if :disarmed in command.allowed_states do
      :ok
    else
      {:error,
       StateError.exception(current_state: :disarmed, allowed_states: command.allowed_states)}
    end
  end

  defp publish_transition(state, from, to) do
    message = Message.new!(Transition, :state_machine, from: from, to: to)
    PubSub.publish(state.robot_module, [:state_machine], message)
  end

  defp set_robot_machine_state(state, new_robot_state) do
    RobotState.set_robot_state(state.robot_state, new_robot_state)
    %{state | operational_state: new_robot_state}
  end

  # A publisher can name a joint this robot doesn't have, or report a value whose
  # shape doesn't match the joint's type. Neither is grounds for taking the
  # runtime down, so a rejected entry is dropped and the rest are applied.
  #
  # History records each configuration at the message's own time rather than at
  # arrival, which is the nearest thing to when it was measured that arrives
  # with it.
  defp update_joint_state(robot_state, %Message{payload: %JointState{} = joint_state} = message) do
    names = joint_state.names || []

    Enum.each(names |> Enum.zip(joint_state.positions || []), fn {name, configuration} ->
      RobotState.set_configuration(robot_state, name, configuration, message.monotonic_time)
    end)

    Enum.each(names |> Enum.zip(joint_state.velocities || []), fn {name, velocity} ->
      RobotState.set_velocity(robot_state, name, velocity)
    end)
  end

  # Parameter helpers

  defp validate_and_set_parameter(state, path, value) do
    old_value = get_current_param_value(state, path)

    case validate_parameter(state, path, value) do
      {:ok, new_value} ->
        RobotState.set_parameter(state.robot_state, path, new_value)
        {:ok, old_value, new_value}

      {:error, _} = error ->
        error
    end
  end

  defp validate_all_parameters(state, params) do
    results =
      Enum.map(params, fn {path, value} -> {path, validate_parameter(state, path, value)} end)

    case Enum.filter(results, &match?({_path, {:error, _reason}}, &1)) do
      [] ->
        {:ok, Enum.map(results, fn {path, {:ok, value}} -> {path, value} end)}

      errors ->
        {:error, Enum.map(errors, fn {path, {:error, reason}} -> {path, reason} end)}
    end
  end

  defp coerce_to_declared_unit(state, path, value),
    do: ParameterType.coerce(declared_type(state, path), value)

  defp declared_type(state, path) do
    with {:ok, schema_path, %Spark.Options{schema: schema_opts}} <-
           RobotState.find_schema_for_parameter(state.robot_state, path),
         param_name = path |> Enum.drop(length(schema_path)) |> List.first(),
         {:ok, param_opts} <- Keyword.fetch(schema_opts, param_name) do
      {type, _min, _max} = ParameterType.describe(Keyword.get(param_opts, :type))
      type
    else
      _ -> nil
    end
  end

  defp validate_parameter(state, path, value) do
    case RobotState.find_schema_for_parameter(state.robot_state, path) do
      {:ok, schema_path, schema} ->
        # Extract the parameter name from the path
        param_name =
          path
          |> Enum.drop(length(schema_path))
          |> List.first()

        validate_against_schema(schema, param_name, value)

      {:error, :not_found} ->
        {:error, {:unregistered_parameter, path}}
    end
  end

  defp validate_against_schema(%Spark.Options{schema: schema_opts}, param_name, value) do
    case Keyword.fetch(schema_opts, param_name) do
      {:ok, param_opts} ->
        # Build a mini-schema for just this parameter
        mini_schema = Spark.Options.new!([{param_name, param_opts}])

        case Spark.Options.validate([{param_name, value}], mini_schema) do
          {:ok, validated} ->
            {type, _min, _max} = ParameterType.describe(Keyword.get(param_opts, :type))
            {:ok, ParameterType.coerce(type, Keyword.fetch!(validated, param_name))}

          {:error, error} ->
            {:error, error}
        end

      :error ->
        {:error, {:unknown_parameter, param_name}}
    end
  end

  defp get_current_param_value(state, path) do
    case RobotState.get_parameter(state.robot_state, path) do
      {:ok, value} -> value
      {:error, :not_found} -> nil
    end
  end

  defp register_component_parameters(state, path, component_module) do
    if BB.Parameter.implements?(component_module) do
      schema = component_module.param_schema()
      RobotState.register_parameter_schema(state.robot_state, path, schema)

      # Initialise parameters with defaults from schema
      initialise_defaults_from_schema(state, path, schema)

      :ok
    else
      {:error, {:not_a_parameter_component, component_module}}
    end
  end

  defp initialise_defaults_from_schema(state, base_path, %Spark.Options{schema: schema_opts}) do
    Enum.each(schema_opts, fn {param_name, param_opts} ->
      case Keyword.fetch(param_opts, :default) do
        {:ok, default} ->
          full_path = base_path ++ [param_name]
          {type, _min, _max} = ParameterType.describe(Keyword.get(param_opts, :type))
          value = ParameterType.coerce(type, default)
          RobotState.set_parameter(state.robot_state, full_path, value)
          publish_parameter_change(state.robot_module, full_path, nil, value, :init)

        :error ->
          :ok
      end
    end)
  end

  defp revert_rejected_parameter(_state, _rejected, :keep), do: :ok

  defp revert_rejected_parameter(state, %ParameterRejected{path: path, value: refused}, {
         :revert,
         value
       }) do
    case RobotState.get_parameter(state.robot_state, path) do
      {:ok, ^refused} ->
        RobotState.set_parameter(state.robot_state, path, value)
        save_to_store(state, path, value)
        publish_parameter_change(state.robot_module, path, refused, value, :rejected)

      _ ->
        :ok
    end
  end

  defp publish_parameter_change(robot_module, path, old_value, new_value, source) do
    message =
      Message.new!(ParameterChanged, :parameter,
        path: path,
        old_value: old_value,
        new_value: new_value,
        source: source
      )

    PubSub.publish(robot_module, [:param | path], message)
  end

  # Parameter store helpers

  defp init_parameter_store(robot_module) do
    case Info.settings(robot_module).parameter_store do
      nil ->
        {nil, nil}

      store_module when is_atom(store_module) ->
        init_store(store_module, robot_module, [])

      {store_module, opts} when is_atom(store_module) and is_list(opts) ->
        init_store(store_module, robot_module, opts)
    end
  end

  defp init_store(store_module, robot_module, opts) do
    case store_module.init(robot_module, opts) do
      {:ok, store_state} ->
        {store_module, store_state}

      {:error, reason} ->
        require Logger

        Logger.warning(
          "Failed to initialize parameter store #{inspect(store_module)}: #{inspect(reason)}"
        )

        {nil, nil}
    end
  end

  defp load_persisted_parameters(%{parameter_store: nil} = state), do: state

  defp load_persisted_parameters(
         %{parameter_store: store, parameter_store_state: store_state} = state
       ) do
    case store.load(store_state) do
      {:ok, parameters} ->
        Enum.each(parameters, &apply_persisted_value(state, &1))
        state

      {:error, reason} ->
        require Logger
        Logger.warning("Failed to load persisted parameters: #{inspect(reason)}")
        state
    end
  end

  defp apply_persisted_value(state, {path, value}) do
    case RobotState.get_parameter(state.robot_state, path) do
      {:ok, _current} ->
        value = coerce_to_declared_unit(state, path, value)
        RobotState.set_parameter(state.robot_state, path, value)
        publish_parameter_change(state.robot_module, path, nil, value, :persisted)

      {:error, :not_found} ->
        :ok
    end
  end

  defp save_to_store(%{parameter_store: nil}, _path, _value), do: :ok

  defp save_to_store(%{parameter_store: store, parameter_store_state: store_state}, path, value) do
    case store.save(store_state, path, value) do
      :ok ->
        :ok

      {:error, reason} ->
        require Logger
        Logger.warning("Failed to persist parameter #{inspect(path)}: #{inspect(reason)}")
        :ok
    end
  end

  defp close_parameter_store(%{parameter_store: nil}), do: :ok

  defp close_parameter_store(%{parameter_store: store, parameter_store_state: store_state}) do
    store.close(store_state)
  end

  defp register_dsl_parameters(state) do
    robot_module = state.robot_module

    if function_exported?(robot_module, :__bb_parameter_schema__, 0) do
      schema_list = robot_module.__bb_parameter_schema__()
      defaults = robot_module.__bb_default_parameters__()

      schema_list
      |> Enum.group_by(fn {path, _opts} -> Enum.take(path, length(path) - 1) end)
      |> Enum.each(&register_schema_group(state.robot_state, &1))

      Enum.each(defaults, &apply_default_value(state, &1))
    end
  end

  defp register_schema_group(robot_state, {prefix_path, params}) do
    schema_opts = Enum.map(params, fn {path, opts} -> {List.last(path), opts} end)
    schema = Spark.Options.new!(schema_opts)
    RobotState.register_parameter_schema(robot_state, prefix_path, schema)
  end

  defp apply_default_value(state, {path, value}) do
    value = coerce_to_declared_unit(state, path, value)
    RobotState.set_parameter(state.robot_state, path, value)
    publish_parameter_change(state.robot_module, path, nil, value, :init)
  end

  defp apply_startup_params(state, opts) do
    case Keyword.fetch(opts, :params) do
      {:ok, params} when is_list(params) ->
        validate_and_apply_startup_params(state, params)

      :error ->
        {:ok, state}
    end
  end

  defp validate_and_apply_startup_params(state, params) do
    robot_module = state.robot_module

    if function_exported?(robot_module, :__bb_parameter_schema__, 0) do
      schema = ParameterSchema.build_nested_schema(robot_module.__bb_parameter_schema__())

      with {:ok, validated} <- Spark.Options.validate(params, schema) do
        apply_validated_startup_params(state, validated)
      end
    else
      {:ok, state}
    end
  end

  defp apply_validated_startup_params(state, validated) do
    validated
    |> ParameterSchema.flatten_params()
    |> Enum.each(fn {path, value} ->
      value = coerce_to_declared_unit(state, path, value)
      RobotState.set_parameter(state.robot_state, path, value)
      publish_parameter_change(state.robot_module, path, nil, value, :startup)
    end)

    {:ok, state}
  end

  # Coerce goal values to their declared types and fill in declared defaults.
  #
  # Callers that go through `Map.new(keyword)` from the generated robot
  # functions get atom keys + native Elixir values for free. Callers like the
  # LiveView dashboard arrive with string values from HTML form submissions —
  # `"ee_link"` instead of `:ee_link`, `"0.03"` instead of `0.03`. This lets
  # those values reach the handler with their declared types.
  #
  # Coercion is best-effort: if a string can't be parsed, the original value
  # is left in place so the handler can decide how to handle it. Unknown atoms
  # specifically use `String.to_existing_atom/1` to avoid uncontrolled atom
  # table growth.
  @doc false
  @spec coerce_goal(map(), [BB.Dsl.Command.Argument.t()]) :: map()
  def coerce_goal(goal, arguments) when is_map(goal) and is_list(arguments) do
    Enum.reduce(arguments, goal, fn arg, acc ->
      case Map.fetch(acc, arg.name) do
        {:ok, value} ->
          Map.put(acc, arg.name, coerce_value(value, arg.type))

        :error ->
          maybe_put_default(acc, arg)
      end
    end)
  end

  defp maybe_put_default(goal, %{default: nil}), do: goal
  defp maybe_put_default(goal, %{name: name, default: default}), do: Map.put(goal, name, default)

  defp coerce_value(value, _type) when not is_binary(value), do: value

  defp coerce_value(value, :atom) do
    String.to_existing_atom(value)
  rescue
    ArgumentError -> value
  end

  defp coerce_value(value, :integer) do
    case Integer.parse(value) do
      {int, ""} -> int
      _ -> value
    end
  end

  defp coerce_value(value, :float) do
    case Float.parse(value) do
      {float, ""} -> float
      _ -> value
    end
  end

  defp coerce_value("true", :boolean), do: true
  defp coerce_value("false", :boolean), do: false

  defp coerce_value(value, {:in, allowed}) do
    coerced = coerce_value(value, :atom)
    if coerced in allowed, do: coerced, else: value
  end

  defp coerce_value(value, _type), do: value
end
