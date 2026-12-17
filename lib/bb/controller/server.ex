# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Controller.Server do
  @moduledoc """
  Wrapper GenServer for controller callback modules.

  This module manages the lifecycle of user-defined controller modules, handling:
  - Parameter reference resolution at startup
  - Subscription to parameter changes
  - Delegation of GenServer callbacks to user module

  User modules implement the `BB.Controller` behaviour and define callbacks.
  This server wraps them, providing the actual GenServer implementation.
  """

  use GenServer

  alias BB.Component.OptionsSchema
  alias BB.Parameter.Changed, as: ParameterChanged
  alias BB.Server.ParamResolution

  @framework_keys [:bb]

  defstruct [
    :callback_module,
    :resolved_opts,
    :raw_opts,
    :param_subscriptions,
    :param_values,
    :bb,
    :user_state
  ]

  @type t :: %__MODULE__{
          callback_module: module(),
          resolved_opts: keyword(),
          raw_opts: keyword(),
          param_subscriptions: ParamResolution.subscriptions(),
          param_values: ParamResolution.values(),
          bb: %{robot: module(), path: [atom()]},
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
    callback_module = Keyword.fetch!(init_arg, :__callback_module__)
    raw_opts = Keyword.delete(init_arg, :__callback_module__)
    bb = Keyword.fetch!(raw_opts, :bb)

    {param_subscriptions, resolved_opts} =
      ParamResolution.resolve_and_subscribe(raw_opts, bb.robot)

    param_values = ParamResolution.values(param_subscriptions, resolved_opts)

    base = %__MODULE__{
      callback_module: callback_module,
      raw_opts: raw_opts,
      param_subscriptions: param_subscriptions,
      bb: bb
    }

    ParamResolution.init_with_fallback(
      bb.robot,
      bb.path,
      param_subscriptions,
      param_values,
      &start(base, &1)
    )
  end

  @impl GenServer
  def handle_info({:bb, [:param | param_path], %{payload: %ParameterChanged{} = changed}}, state) do
    case ParamResolution.handle_change(
           param_path,
           state.param_subscriptions,
           state.param_values,
           state.bb.robot
         ) do
      {:changed, param_values} ->
        new_resolved = ParamResolution.substitute(state.raw_opts, param_values)

        with {:ok, new_resolved} <-
               OptionsSchema.validate(state.callback_module, new_resolved, @framework_keys),
             {:ok, new_user_state} <-
               state.callback_module.handle_options(new_resolved, state.user_state) do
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
              state.bb.robot,
              state.bb.path,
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

  def handle_info(msg, state) do
    case state.callback_module.handle_info(msg, state.user_state) do
      {:noreply, new_user_state} ->
        {:noreply, %{state | user_state: new_user_state}}

      {:noreply, new_user_state, timeout_or_continue} ->
        {:noreply, %{state | user_state: new_user_state}, timeout_or_continue}

      {:stop, reason, new_user_state} ->
        {:stop, reason, %{state | user_state: new_user_state}}
    end
  end

  @impl GenServer
  def handle_call(request, from, state) do
    case state.callback_module.handle_call(request, from, state.user_state) do
      {:reply, reply, new_user_state} ->
        {:reply, reply, %{state | user_state: new_user_state}}

      {:reply, reply, new_user_state, timeout_or_continue} ->
        {:reply, reply, %{state | user_state: new_user_state}, timeout_or_continue}

      {:noreply, new_user_state} ->
        {:noreply, %{state | user_state: new_user_state}}

      {:noreply, new_user_state, timeout_or_continue} ->
        {:noreply, %{state | user_state: new_user_state}, timeout_or_continue}

      {:stop, reason, new_user_state} ->
        {:stop, reason, %{state | user_state: new_user_state}}

      {:stop, reason, reply, new_user_state} ->
        {:stop, reason, reply, %{state | user_state: new_user_state}}
    end
  end

  @impl GenServer
  def handle_cast(request, state) do
    case state.callback_module.handle_cast(request, state.user_state) do
      {:noreply, new_user_state} ->
        {:noreply, %{state | user_state: new_user_state}}

      {:noreply, new_user_state, timeout_or_continue} ->
        {:noreply, %{state | user_state: new_user_state}, timeout_or_continue}

      {:stop, reason, new_user_state} ->
        {:stop, reason, %{state | user_state: new_user_state}}
    end
  end

  @impl GenServer
  def handle_continue(continue_arg, state) do
    case state.callback_module.handle_continue(continue_arg, state.user_state) do
      {:noreply, new_user_state} ->
        {:noreply, %{state | user_state: new_user_state}}

      {:noreply, new_user_state, timeout_or_continue} ->
        {:noreply, %{state | user_state: new_user_state}, timeout_or_continue}

      {:stop, reason, new_user_state} ->
        {:stop, reason, %{state | user_state: new_user_state}}
    end
  end

  @impl GenServer
  def terminate(reason, state) do
    state.callback_module.terminate(reason, state.user_state)
  end

  defp start(base, param_values) do
    resolved_opts = ParamResolution.substitute(base.raw_opts, param_values)

    with {:ok, resolved_opts} <-
           OptionsSchema.validate(base.callback_module, resolved_opts, @framework_keys) do
      state = %{base | resolved_opts: resolved_opts, param_values: param_values}

      case base.callback_module.init(resolved_opts) do
        {:ok, user_state} ->
          {:ok, %{state | user_state: user_state}}

        {:ok, user_state, timeout_or_continue} ->
          {:ok, %{state | user_state: user_state}, timeout_or_continue}

        {:error, reason} ->
          {:error, reason}

        {:stop, reason} ->
          {:stop, reason}

        :ignore ->
          :ignore
      end
    end
  end
end
