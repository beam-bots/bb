# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Sensor.Server do
  @moduledoc """
  Wrapper GenServer for sensor callback modules.

  This module manages the lifecycle of user-defined sensor modules, handling:
  - Parameter reference resolution at startup
  - Subscription to parameter changes
  - For joint-attached sensors, transmission resolution and a `:sensor_profile` opt
  - Delegation of GenServer callbacks to user module

  User modules implement the `BB.Sensor` behaviour and define callbacks.
  This server wraps them, providing the actual GenServer implementation.
  """

  use GenServer

  alias BB.Component.OptionsSchema
  alias BB.Parameter.Changed, as: ParameterChanged
  alias BB.Sensor.SensorProfile
  alias BB.Server.ParamResolution
  alias BB.Transmission
  alias BB.Transmission.Resolver, as: TransmissionResolver

  @framework_keys [:bb, :sensor_profile]

  defstruct [
    :callback_module,
    :resolved_opts,
    :raw_opts,
    :param_subscriptions,
    :param_values,
    :transmission,
    :transmission_subscriptions,
    :transmission_values,
    :sensor_name,
    :joint_name,
    :bb,
    :user_state
  ]

  @type t :: %__MODULE__{
          callback_module: module(),
          resolved_opts: keyword(),
          raw_opts: keyword(),
          param_subscriptions: ParamResolution.subscriptions(),
          param_values: ParamResolution.values(),
          transmission: Transmission.t() | nil,
          transmission_subscriptions: TransmissionResolver.subscriptions(),
          transmission_values: TransmissionResolver.values(),
          sensor_name: atom() | nil,
          joint_name: atom() | nil,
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

    sensor_name = List.last(bb.path)
    joint_name = joint_name_for_sensor(bb, sensor_name)

    {transmission, transmission_subscriptions, transmission_values} =
      if joint_name do
        TransmissionResolver.resolve_and_subscribe(bb.robot, :sensor, sensor_name)
      else
        {nil, %{}, %{}}
      end

    base = %__MODULE__{
      callback_module: callback_module,
      raw_opts: raw_opts,
      param_subscriptions: param_subscriptions,
      transmission: transmission,
      transmission_subscriptions: transmission_subscriptions,
      sensor_name: sensor_name,
      joint_name: joint_name,
      bb: bb
    }

    ParamResolution.init_with_fallback(
      bb.robot,
      bb.path,
      param_subscriptions,
      Map.merge(transmission_values, param_values),
      &start(base, &1)
    )
  end

  defp joint_name_for_sensor(%{robot: robot_module}, sensor_name) do
    case Map.get(robot_module.robot().sensors, sensor_name) do
      %{attached_to: {:joint, joint_name}} -> joint_name
      _ -> nil
    end
  end

  @impl GenServer
  def handle_info({:bb, [:param | param_path], %{payload: %ParameterChanged{} = changed}}, state) do
    transmission_result =
      TransmissionResolver.handle_change(
        param_path,
        state.transmission,
        state.transmission_subscriptions,
        state.transmission_values,
        state.bb.robot,
        :sensor,
        state.sensor_name
      )

    param_result =
      ParamResolution.handle_change(
        param_path,
        state.param_subscriptions,
        state.param_values,
        state.bb.robot
      )

    case {transmission_result, param_result} do
      {:ignored, :ignored} ->
        {:noreply, state}

      _ ->
        apply_change(
          state,
          changed,
          changed_or(transmission_result, {state.transmission, state.transmission_values}),
          changed_or(param_result, state.param_values)
        )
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

  defp start(base, values) do
    param_values = Map.take(values, Map.keys(base.param_subscriptions))
    transmission_values = Map.take(values, Map.values(base.transmission_subscriptions))

    transmission =
      TransmissionResolver.put_values(
        base.transmission,
        base.transmission_subscriptions,
        transmission_values,
        base.bb.robot,
        :sensor,
        base.sensor_name
      )

    resolved_opts =
      base.raw_opts
      |> ParamResolution.substitute(param_values)
      |> Keyword.put(:sensor_profile, %SensorProfile{
        joint_name: base.joint_name,
        transmission: transmission
      })

    with {:ok, resolved_opts} <-
           OptionsSchema.validate(base.callback_module, resolved_opts, @framework_keys) do
      state = %{
        base
        | resolved_opts: resolved_opts,
          param_values: param_values,
          transmission: transmission,
          transmission_values: transmission_values
      }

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

  defp changed_or({:changed, transmission, values}, _current), do: {transmission, values}
  defp changed_or({:changed, value}, _current), do: value
  defp changed_or(:ignored, current), do: current

  # The transmission and parameter values only reach the state once the sensor
  # has accepted them, so a refusal leaves it running on what it had.
  defp apply_change(state, changed, {transmission, transmission_values}, param_values) do
    new_resolved =
      state.raw_opts
      |> ParamResolution.substitute(param_values)
      |> Keyword.put(:sensor_profile, %SensorProfile{
        joint_name: state.joint_name,
        transmission: transmission
      })

    with {:ok, new_resolved} <-
           OptionsSchema.validate(state.callback_module, new_resolved, @framework_keys),
         {:ok, new_user_state} <-
           state.callback_module.handle_options(new_resolved, state.user_state) do
      {:noreply,
       %{
         state
         | resolved_opts: new_resolved,
           param_values: param_values,
           transmission: transmission,
           transmission_values: transmission_values,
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
          Map.merge(state.transmission_values, state.param_values),
          Map.merge(transmission_values, param_values),
          reason
        )

        {:noreply, state}
    end
  end
end
