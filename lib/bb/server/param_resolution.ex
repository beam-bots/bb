# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Server.ParamResolution do
  @moduledoc """
  Shared parameter resolution logic for wrapper servers.

  Resolves `ParamRef` values in options, subscribes to their parameters'
  changes, and reports a parameter value the component refuses. Used by:

  - `BB.Actuator.Server`
  - `BB.Command.Server`
  - `BB.Controller.Server`
  - `BB.Estimator.Server`
  - `BB.Sensor.Server`

  A server keeps the values of the parameters its component is running on,
  and takes a changed parameter's new value only. A value the component
  refuses therefore stays out of its options even when a change to a
  different parameter arrives before the runtime has put the refused one
  back, as it can when `BB.Parameter.set_many/2` changes several at once.
  The kept values are also what a refused parameter is put back to, never the
  `old_value` of the change being handled: when several changes queue up
  behind each other, that is a value the component never ran on.
  `BB.Transmission.Resolver` keeps a joint-attached component's transmission
  parameters the same way.

  ## Usage

  In your server's `init/1`:

      {param_subscriptions, resolved_opts} =
        ParamResolution.resolve_and_subscribe(raw_opts, robot_module)

      param_values = ParamResolution.values(param_subscriptions, resolved_opts)

      # `start/2` substitutes the values into the options, validates them and
      # calls the component's `init/1`, returning `{:error, reason}` on a
      # refusal. A sensor or actuator merges its transmission's raw values in
      # too, and passes their paths as `held` so they are never put back.
      ParamResolution.init_with_fallback(
        robot_module,
        path,
        param_subscriptions,
        param_values,
        &start(base, &1)
      )

  In `handle_info/2` for parameter changes:

      def handle_info({:bb, [:param | path], %{payload: %ParameterChanged{} = changed}}, state) do
        case ParamResolution.handle_change(path, state.param_subscriptions, state.param_values, robot) do
          {:changed, param_values} ->
            new_opts = ParamResolution.substitute(state.raw_opts, param_values)
            # validate and call the component's `handle_options/2`; on
            # `{:error, reason}` call `reject/6` and keep the state as it was

          :ignored ->
            {:noreply, state}
        end
      end
  """

  require Logger

  alias BB.Dsl.ParamRef
  alias BB.Error.Invalid.Parameter.Rejected, as: RejectedError
  alias BB.Parameter.Changed, as: ParameterChanged
  alias BB.Parameter.Rejected
  alias BB.PubSub
  alias BB.Robot.Runtime
  alias BB.Robot.State, as: RobotState
  alias Spark.Options.ValidationError

  @type subscriptions :: %{[atom()] => atom()}
  @type values :: %{[atom()] => term()}

  @doc """
  Resolve ParamRefs in options and subscribe to parameter change topics.

  Returns `{subscriptions_map, resolved_opts}` where:
  - `subscriptions_map` maps parameter paths to option keys
  - `resolved_opts` has ParamRefs replaced with their current values

  This is a convenience function that calls `resolve/2` and `subscribe/2`.
  """
  @spec resolve_and_subscribe(keyword(), module() | RobotState.t()) ::
          {subscriptions(), keyword()}
  def resolve_and_subscribe(opts, robot_module_or_state) do
    {robot_module, robot_state} = normalise_robot_arg(robot_module_or_state)

    # Subscribed before resolving, so a change landing in between is still
    # delivered: a server takes only the changed parameter's value from each
    # change, and would otherwise run on the stale one until it changed again.
    subscribe(robot_module, Map.new(for {key, %ParamRef{path: path}} <- opts, do: {path, key}))
    resolve(opts, robot_state)
  end

  @doc """
  Resolve ParamRefs in options without subscribing.

  Takes either a robot module or a `BB.Robot.State` struct directly.
  Passing the state directly avoids a lookup and potential deadlock
  during init when the Runtime is still starting.
  """
  @spec resolve(keyword(), module() | RobotState.t()) :: {subscriptions(), keyword()}
  def resolve(opts, robot_module_or_state) do
    robot_state =
      case robot_module_or_state do
        %RobotState{} = state -> state
        module when is_atom(module) -> Runtime.get_robot_state(module)
      end

    {subscriptions, resolved} =
      Enum.reduce(opts, {%{}, []}, fn {key, value}, {subs, resolved} ->
        case value do
          %ParamRef{path: path} ->
            {:ok, resolved_value} = RobotState.get_parameter(robot_state, path)
            {Map.put(subs, path, key), [{key, resolved_value} | resolved]}

          _ ->
            {subs, [{key, value} | resolved]}
        end
      end)

    {subscriptions, Enum.reverse(resolved)}
  end

  @doc """
  Subscribe to parameter change topics for tracked parameters.
  """
  @spec subscribe(module(), subscriptions()) :: :ok
  def subscribe(robot_module, subscriptions) do
    for param_path <- Map.keys(subscriptions) do
      PubSub.subscribe(robot_module, [:param | param_path])
    end

    :ok
  end

  @doc """
  The value of each parameter in `subscriptions`, taken from options that
  `resolve/2` has resolved and nothing has validated yet.
  """
  @spec values(subscriptions(), keyword()) :: values()
  def values(subscriptions, resolved_opts) do
    Map.new(subscriptions, fn {param_path, key} ->
      {param_path, Keyword.fetch!(resolved_opts, key)}
    end)
  end

  @doc """
  Replace each `ParamRef` in `opts` with its parameter's value in `values`.
  """
  @spec substitute(keyword(), values()) :: keyword()
  def substitute(opts, values) do
    Enum.map(opts, fn
      {key, %ParamRef{path: path}} -> {key, Map.fetch!(values, path)}
      option -> option
    end)
  end

  @doc """
  Handle a parameter change message.

  Returns `{:changed, values}` with the changed parameter's current value in
  place, or `:ignored` if the parameter isn't one of `subscriptions` or its
  value is the one in `values` already.
  """
  @spec handle_change([atom()], subscriptions(), values(), module() | RobotState.t()) ::
          {:changed, values()} | :ignored
  def handle_change(param_path, subscriptions, values, robot_module_or_state)
      when is_map_key(subscriptions, param_path) do
    {_robot_module, robot_state} = normalise_robot_arg(robot_module_or_state)
    {:ok, value} = RobotState.get_parameter(robot_state, param_path)

    case values do
      %{^param_path => ^value} -> :ignored
      _ -> {:changed, Map.put(values, param_path, value)}
    end
  end

  def handle_change(_param_path, _subscriptions, _values, _robot_module_or_state), do: :ignored

  @doc """
  Start a component, falling back on its parameters' declared defaults if it
  refuses the values it was started with.

  `values` holds the raw value of every parameter the component takes:
  those behind its options, which `subscriptions` maps to option keys, and,
  for a sensor or actuator, those behind its joint's transmission. `attempt`
  is called with such values and returns what the server's `init/1` returns,
  or `{:error, reason}` when the component refuses them - its `init/1`
  returned `{:error, reason}`, or the options failed its `options_schema/0`.

  The refused parameters are reported, and each one whose declared default
  differs from its value is put back to that default, unless it is in
  `held`. `attempt` is then called once more with those defaults. If no
  parameter could be put back, or the defaults are refused too, the server
  stops with the reason.

  When `init/1` refuses, every parameter in `values` is taken to be refused,
  transmission parameters included. When `options_schema/0` fails, only the
  parameter behind the option it failed on is; a failure on an option no
  parameter sets is a configuration error, so the server stops with it
  straight away and leaves every parameter's value alone.

  A sensor or actuator passes its joint's transmission parameters in `held`.
  They are reported with the rest but never put back: a server can restart
  while the robot is armed, and the transmission maps joint positions to
  motor positions for every component on the joint, so putting it back would
  move what the other components drive or measure without them refusing
  anything.
  """
  @spec init_with_fallback(
          module() | RobotState.t(),
          [atom()] | module(),
          subscriptions(),
          values(),
          (values() -> result),
          held :: [[atom()]]
        ) :: result | {:stop, term()}
        when result: term()
  def init_with_fallback(
        robot_module_or_state,
        component,
        subscriptions,
        values,
        attempt,
        held \\ []
      ) do
    case attempt.(values) do
      {:error, reason} ->
        fall_back(
          robot_module_or_state,
          component,
          subscriptions,
          values,
          held,
          reason,
          attempt
        )

      result ->
        result
    end
  end

  @doc """
  Report that a component refused the change in `changed`.

  `kept` holds the raw values of every parameter the component reads, through
  its options or its transmission, that it keeps running on, and `refused`
  the ones it was offered. Both must hold the changed parameter. Logs a
  warning, emits
  `[:bb, :parameter, :rejected]` telemetry, and asks the runtime to publish
  `BB.Parameter.Rejected` and put the parameter back to the value the
  component kept.

  A change that was itself the runtime putting a value back is reported but
  never reverted, so two components that can't agree on a value don't write
  it back and forth.
  """
  @spec reject(
          module() | RobotState.t(),
          [atom()] | module(),
          ParameterChanged.t(),
          kept :: values(),
          refused :: values(),
          reason :: term()
        ) :: :ok
  def reject(
        robot_module_or_state,
        component,
        %ParameterChanged{} = changed,
        kept,
        refused,
        reason
      ) do
    value = Map.fetch!(refused, changed.path)
    report(robot_module_or_state, component, changed.path, value, revert(changed, kept), reason)
  end

  defp fall_back(
         robot_module_or_state,
         component,
         subscriptions,
         values,
         held,
         reason,
         attempt
       ) do
    {_robot_module, robot_state} = normalise_robot_arg(robot_module_or_state)
    refused = refused_values(reason, subscriptions, values)

    defaults =
      refused
      |> Map.new(fn {param_path, value} ->
        {param_path, default_or(robot_state, param_path, value)}
      end)
      |> Map.merge(Map.take(refused, held))

    for {param_path, value} <- refused do
      revert = revert_to_default(value, Map.fetch!(defaults, param_path))
      report(robot_module_or_state, component, param_path, value, revert, reason)
    end

    retry(
      robot_module_or_state,
      component,
      subscriptions,
      values,
      Map.merge(values, defaults),
      reason,
      attempt
    )
  end

  defp refused_values(%ValidationError{} = error, subscriptions, values) do
    option = hd(error.keys_path ++ [error.key])
    Map.filter(values, fn {param_path, _value} -> subscriptions[param_path] == option end)
  end

  defp refused_values(_reason, _subscriptions, values), do: values

  defp default_or(robot_state, param_path, value) do
    case RobotState.get_parameter_default(robot_state, param_path) do
      {:ok, default} -> default
      {:error, :not_found} -> value
    end
  end

  defp revert_to_default(value, value), do: :keep
  defp revert_to_default(_value, default), do: {:revert, default}

  defp retry(
         _robot_module_or_state,
         _component,
         _subscriptions,
         values,
         values,
         reason,
         _attempt
       ),
       do: {:stop, reason}

  defp retry(robot_module_or_state, component, subscriptions, _values, defaults, _reason, attempt) do
    case attempt.(defaults) do
      {:error, reason} ->
        for {param_path, value} <- refused_values(reason, subscriptions, defaults) do
          report(robot_module_or_state, component, param_path, value, :keep, reason)
        end

        {:stop, reason}

      result ->
        result
    end
  end

  defp revert(%ParameterChanged{source: :rejected}, _kept), do: :keep

  defp revert(%ParameterChanged{path: path}, kept), do: {:revert, Map.fetch!(kept, path)}

  defp report(robot_module_or_state, component, param_path, value, revert, reason) do
    robot_module = robot_module(robot_module_or_state)

    error =
      RejectedError.exception(
        param_path: param_path,
        value: value,
        component: component,
        reason: reason
      )

    Logger.warning("#{inspect(robot_module)}: #{Exception.message(error)}")

    :telemetry.execute(
      [:bb, :parameter, :rejected],
      %{count: 1},
      %{robot: robot_module, path: param_path, component: component, reason: reason}
    )

    Runtime.reject_parameter(
      robot_module,
      %Rejected{path: param_path, value: value, component: component, error: error},
      revert
    )
  end

  defp robot_module(%RobotState{} = state), do: state.robot.name
  defp robot_module(module) when is_atom(module), do: module

  defp normalise_robot_arg(%RobotState{} = state) do
    {state.robot.name, state}
  end

  defp normalise_robot_arg(module) when is_atom(module) do
    {module, Runtime.get_robot_state(module)}
  end
end
