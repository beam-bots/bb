# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Command.Server do
  @moduledoc """
  GenServer wrapper for command callback modules.

  This module manages the lifecycle of user-defined command modules, handling:
  - Parameter reference resolution at startup
  - Subscription to parameter changes
  - Safety state change notifications
  - Delegation of GenServer callbacks to user module
  - Result extraction and delivery to awaiting callers

  Command servers are temporary - they are not restarted on crash.
  """

  use GenServer

  alias BB.Command.Context
  alias BB.Command.ResultCache
  alias BB.Component.OptionsSchema
  alias BB.Error.Invalid.CommandResult
  alias BB.Error.State.CommandCrashed
  alias BB.Parameter.Changed, as: ParameterChanged
  alias BB.PubSub
  alias BB.Safety.Controller, as: SafetyController
  alias BB.Server.ParamResolution
  alias BB.StateMachine.Transition

  require Logger

  defstruct [
    :callback_module,
    :context,
    :goal,
    :execution_id,
    :runtime_pid,
    :arming,
    :disarm?,
    :timeout_ref,
    :resolved_opts,
    :raw_opts,
    :param_subscriptions,
    :param_values,
    :awaiting,
    :user_state
  ]

  @type t :: %__MODULE__{
          callback_module: module(),
          context: Context.t(),
          goal: BB.Command.goal(),
          execution_id: reference(),
          runtime_pid: pid(),
          arming: SafetyController.arming(),
          disarm?: boolean(),
          timeout_ref: reference() | nil,
          resolved_opts: keyword(),
          raw_opts: keyword(),
          param_subscriptions: ParamResolution.subscriptions(),
          param_values: ParamResolution.values(),
          awaiting: [GenServer.from()],
          user_state: term()
        }

  @doc false
  def start_link(init_arg) do
    GenServer.start_link(__MODULE__, init_arg)
  end

  @doc false
  def start_link(init_arg, opts) do
    GenServer.start_link(__MODULE__, init_arg, opts)
  end

  @impl GenServer
  def init(init_arg) do
    context = Keyword.fetch!(init_arg, :context)
    arming = Keyword.fetch!(init_arg, :arming)

    # Subscribed before the arming the runtime admitted this command under is
    # compared, so a safety transition the runtime didn't see is caught either
    # here, before the command's own `init/1`, or as a message once the command
    # runs.
    PubSub.subscribe(context.robot_module, [:state_machine])

    case SafetyController.arming(context.robot_module) do
      ^arming -> init_subscribed(init_arg, context)
      _changed -> {:stop, :safety_state_changed}
    end
  end

  # The command's own `init/1` can block, and the robot can be disarmed and
  # re-armed meanwhile. The transition waits in the mailbox behind this
  # continue, so the arming is compared again before the command runs. A
  # disarm command's was compared as its `init/1` returned instead.
  @impl GenServer
  def handle_continue(:execute, %{disarm?: true} = state), do: execute(state)

  def handle_continue(:execute, %{arming: arming} = state) do
    case SafetyController.arming(state.context.robot_module) do
      ^arming -> execute(state)
      _changed -> {:stop, {:shutdown, :safety_state_changed}, state}
    end
  end

  def handle_continue(continue_arg, state) do
    case wrap_callback(state, state.callback_module, :handle_continue, [
           continue_arg,
           state.user_state
         ]) do
      {:noreply, user_state} ->
        {:noreply, %{state | user_state: user_state}}

      {:noreply, user_state, action} ->
        {:noreply, %{state | user_state: user_state}, action}

      {:stop, reason, user_state} ->
        {:stop, reason, %{state | user_state: user_state}}
    end
  end

  @impl GenServer
  def handle_call(:await, from, state) do
    # Don't reply now - will reply in terminate with result
    {:noreply, %{state | awaiting: [from | state.awaiting]}}
  end

  def handle_call(request, from, state) do
    case wrap_callback(state, state.callback_module, :handle_call, [
           request,
           from,
           state.user_state
         ]) do
      {:reply, reply, user_state} ->
        {:reply, reply, %{state | user_state: user_state}}

      {:reply, reply, user_state, action} ->
        {:reply, reply, %{state | user_state: user_state}, action}

      {:noreply, user_state} ->
        {:noreply, %{state | user_state: user_state}}

      {:noreply, user_state, action} ->
        {:noreply, %{state | user_state: user_state}, action}

      {:stop, reason, user_state} ->
        {:stop, reason, %{state | user_state: user_state}}

      {:stop, reason, reply, user_state} ->
        {:stop, reason, reply, %{state | user_state: user_state}}
    end
  end

  @impl GenServer
  def handle_cast(request, state) do
    case wrap_callback(state, state.callback_module, :handle_cast, [request, state.user_state]) do
      {:noreply, user_state} ->
        {:noreply, %{state | user_state: user_state}}

      {:noreply, user_state, action} ->
        {:noreply, %{state | user_state: user_state}, action}

      {:stop, reason, user_state} ->
        {:stop, reason, %{state | user_state: user_state}}
    end
  end

  @impl GenServer
  def handle_info({:bb, [:state_machine], %{payload: %Transition{to: new_safety_state}}}, state)
      when new_safety_state in [:disarming, :disarmed, :error] do
    case wrap_callback(state, state.callback_module, :handle_safety_state_change, [
           new_safety_state,
           state.user_state
         ]) do
      {:continue, user_state} ->
        {:noreply, %{state | user_state: user_state}}

      {:stop, reason, user_state} ->
        {:stop, reason, %{state | user_state: user_state}}
    end
  end

  def handle_info({:bb, [:param | param_path], %{payload: %ParameterChanged{} = changed}}, state) do
    case ParamResolution.handle_change(
           param_path,
           state.param_subscriptions,
           state.param_values,
           state.context.robot_state
         ) do
      {:changed, param_values} ->
        new_resolved = ParamResolution.substitute(state.raw_opts, param_values)

        with {:ok, new_resolved} <-
               OptionsSchema.validate(state.callback_module, new_resolved, []),
             {:ok, new_user_state} <-
               wrap_callback(state, state.callback_module, :handle_options, [
                 new_resolved,
                 state.user_state
               ]) do
          {:noreply,
           %{
             state
             | resolved_opts: new_resolved,
               param_values: param_values,
               user_state: new_user_state
           }}
        else
          {:stop, reason} ->
            {:stop, reason, state}

          {:error, reason} ->
            ParamResolution.reject(
              state.context.robot_state,
              state.callback_module,
              changed,
              state.param_values,
              param_values,
              reason
            )

            {:noreply, state}
        end

      :ignored ->
        {:noreply, state}
    end
  end

  def handle_info(:command_timeout, state) do
    {:stop, {:shutdown, :timeout}, state}
  end

  def handle_info(msg, state) do
    case wrap_callback(state, state.callback_module, :handle_info, [msg, state.user_state]) do
      {:noreply, user_state} ->
        {:noreply, %{state | user_state: user_state}}

      {:noreply, user_state, action} ->
        {:noreply, %{state | user_state: user_state}, action}

      {:stop, reason, user_state} ->
        {:stop, reason, %{state | user_state: user_state}}
    end
  end

  @impl GenServer
  def terminate(reason, state) do
    # Cancel timeout timer
    if state.timeout_ref, do: Process.cancel_timer(state.timeout_ref)

    result = extract_result(reason, state)

    # Store result in cache for callers who haven't awaited yet
    ResultCache.store(self(), result)

    # Reply to all awaiting callers
    for from <- state.awaiting do
      GenServer.reply(from, result)
    end

    # Report completion to Runtime
    GenServer.cast(state.runtime_pid, {:command_complete, state.execution_id, result})

    terminate_callback(reason, state)
  end

  defp terminate_callback(reason, state) do
    state.callback_module.terminate(reason, state.user_state)
    :ok
  rescue
    e ->
      Logger.error(
        "Command #{inspect(state.callback_module)} terminate/2 raised: #{Exception.message(e)}"
      )
  end

  defp execute(state) do
    case wrap_callback(state, state.callback_module, :handle_command, [
           state.goal,
           state.context,
           state.user_state
         ]) do
      {:noreply, user_state} ->
        {:noreply, %{state | user_state: user_state}}

      {:noreply, user_state, action} ->
        {:noreply, %{state | user_state: user_state}, action}

      {:stop, reason, user_state} ->
        {:stop, reason, %{state | user_state: user_state}}
    end
  end

  defp init_subscribed(init_arg, context) do
    callback_module = Keyword.fetch!(init_arg, :callback_module)
    goal = Keyword.fetch!(init_arg, :goal)
    execution_id = Keyword.fetch!(init_arg, :execution_id)
    runtime_pid = Keyword.fetch!(init_arg, :runtime_pid)
    raw_opts = Keyword.get(init_arg, :options, [])
    timeout = Keyword.get(init_arg, :timeout)

    # Resolve ParamRefs and subscribe to changes (use robot_state from context to avoid deadlock)
    {param_subscriptions, resolved_opts} =
      ParamResolution.resolve_and_subscribe(raw_opts, context.robot_state)

    param_values = ParamResolution.values(param_subscriptions, resolved_opts)

    # Start timeout timer if specified
    timeout_ref =
      if timeout && timeout != :infinity do
        Process.send_after(self(), :command_timeout, timeout)
      end

    base = %__MODULE__{
      callback_module: callback_module,
      context: context,
      goal: goal,
      execution_id: execution_id,
      runtime_pid: runtime_pid,
      arming: Keyword.fetch!(init_arg, :arming),
      disarm?: Keyword.get(init_arg, :disarm?, false),
      timeout_ref: timeout_ref,
      raw_opts: raw_opts,
      param_subscriptions: param_subscriptions,
      awaiting: []
    }

    ParamResolution.init_with_fallback(
      context.robot_state,
      callback_module,
      param_subscriptions,
      param_values,
      &start(base, &1)
    )
  end

  # A disarm request always wins, so a disarm command whose caller has been
  # told it started must run. Its arming is compared once more as its own
  # `init/1` returns, where a change is still a failure to start, and the
  # runtime starts it again on the robot's new arming.
  defp continue_to_execute(%{disarm?: false} = state), do: {:ok, state, {:continue, :execute}}

  defp continue_to_execute(%{arming: arming} = state) do
    case SafetyController.arming(state.context.robot_module) do
      ^arming ->
        {:ok, state, {:continue, :execute}}

      _changed ->
        terminate_callback({:shutdown, :safety_state_changed}, state)
        {:stop, :safety_state_changed}
    end
  end

  defp extract_result({:shutdown, :safety_state_changed}, _state),
    do: {:error, :safety_state_changed}

  # A callback that raised never got to record a result, so `result/1` would
  # describe a command that hadn't finished rather than the crash.
  defp extract_result({exception, stacktrace}, state)
       when is_exception(exception) and is_list(stacktrace) do
    {:error, CommandCrashed.exception(command: state.callback_module, exception: exception)}
  end

  defp extract_result(_reason, state) do
    validate_result(state.callback_module.result(state.user_state), state.callback_module)
  rescue
    e ->
      Logger.error(
        "Command #{inspect(state.callback_module)} result/1 raised: #{Exception.message(e)}"
      )

      {:error, CommandCrashed.exception(command: state.callback_module, exception: e)}
  end

  defp validate_result({:ok, _} = result, _module), do: result
  defp validate_result({:error, _} = result, _module), do: result

  defp validate_result({:ok, _, opts} = result, module) do
    if Keyword.keyword?(opts), do: result, else: invalid_result(result, module)
  end

  defp validate_result(value, module), do: invalid_result(value, module)

  defp invalid_result(value, module) do
    error = CommandResult.exception(command: module, value: value)
    Logger.error(Exception.message(error))
    {:error, error}
  end

  # Wraps user callbacks in try/rescue to ensure awaiters are notified on crash
  defp wrap_callback(state, module, function, args) do
    apply(module, function, args)
  rescue
    exception ->
      stacktrace = __STACKTRACE__

      # Notify all awaiting processes of the crash (if state exists)
      if state do
        error =
          CommandCrashed.exception(
            command: state.callback_module,
            exception: exception
          )

        for from <- state.awaiting do
          GenServer.reply(from, {:error, error})
        end

        # Report failure to Runtime
        GenServer.cast(state.runtime_pid, {:command_crashed, state.execution_id, error})
      end

      # Re-raise to trigger normal GenServer crash handling
      reraise exception, stacktrace
  end

  defp start(base, param_values) do
    resolved_opts = ParamResolution.substitute(base.raw_opts, param_values)

    with {:ok, resolved_opts} <- OptionsSchema.validate(base.callback_module, resolved_opts, []) do
      user_opts =
        Keyword.merge(resolved_opts,
          bb: %{robot: base.context.robot_module},
          goal: base.goal,
          context: base.context
        )

      case wrap_callback(nil, base.callback_module, :init, [user_opts]) do
        {:ok, user_state} ->
          state = %{
            base
            | resolved_opts: resolved_opts,
              param_values: param_values,
              user_state: user_state
          }

          continue_to_execute(state)

        {:error, reason} ->
          {:error, reason}

        {:stop, reason} ->
          {:stop, reason}
      end
    end
  end
end
