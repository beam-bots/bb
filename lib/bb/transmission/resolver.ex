# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Transmission.Resolver do
  @moduledoc """
  Resolve an attachment's transmission against the runtime parameter store.

  Transmissions are properties of individual attachments — actuators and
  joint-attached sensors. Their fields (`reduction`, `offset`, `reversed?`)
  may be literal values or `BB.Dsl.ParamRef` references. At compile time the
  parameterised fields appear as `nil` on the optimised attachment info and
  the parameter paths are recorded in `BB.Robot.param_subscriptions`. This
  module fills the `nil` fields in with current parameter values at process
  startup and re-resolves when the parameter changes.
  """

  alias BB.PubSub
  alias BB.Robot
  alias BB.Robot.Runtime
  alias BB.Robot.State, as: RobotState
  alias BB.Robot.Units

  @type kind :: :actuator | :sensor
  @type field :: :reduction | :offset | :reversed?
  @type subscriptions :: %{field() => [atom()]}
  @type values :: %{[atom()] => term()}

  @doc """
  Resolve an attachment's transmission against the current parameter store
  without subscribing to changes.

  Suitable for one-shot lookups from helpers that don't run as a long-lived
  process (e.g. `BB.Actuator.publish_begin_motion/3`). Returns the resolved
  transmission, or `nil` if the attachment has no transmission.
  """
  @spec resolve(module(), kind(), atom()) :: BB.Transmission.t() | nil
  def resolve(robot_module, kind, attachment_name) do
    robot = robot_module.robot()

    case attachment_transmission(robot, kind, attachment_name) do
      nil ->
        nil

      transmission ->
        subscriptions = collect_subscriptions(robot.param_subscriptions, kind, attachment_name)
        values = read_values(subscriptions, Runtime.get_robot_state(robot_module))
        joint_type = joint_type_for_attachment(robot, kind, attachment_name)
        convert_fields(transmission, subscriptions, values, joint_type)
    end
  end

  @doc """
  Resolve an attachment's transmission for use by a server process and
  subscribe to parameter changes for any parameterised fields.

  Returns `{resolved_transmission_or_nil, subscriptions_map, values}`. The
  subscriptions map maps each transmission field that came from a `param/1`
  reference to its parameter path; the empty map means everything was a
  literal at compile time. `values` holds each of those parameters' raw
  values, units and all, which the server keeps alongside the transmission
  so that a refused change can be put back to the values it was resolved
  from.

  When the attachment has no transmission, returns `{nil, %{}, %{}}` and
  subscribes to nothing.
  """
  @spec resolve_and_subscribe(module(), kind(), atom()) ::
          {BB.Transmission.t() | nil, subscriptions(), values()}
  def resolve_and_subscribe(robot_module, kind, attachment_name) do
    robot = robot_module.robot()

    case attachment_transmission(robot, kind, attachment_name) do
      nil ->
        {nil, %{}, %{}}

      transmission ->
        subscriptions = collect_subscriptions(robot.param_subscriptions, kind, attachment_name)

        # Subscribed before reading, so a change landing in between is still
        # delivered: `handle_change/7` takes only the changed parameter's value.
        for path <- Map.values(subscriptions) do
          PubSub.subscribe(robot_module, [:param | path])
        end

        values = read_values(subscriptions, Runtime.get_robot_state(robot_module))
        joint_type = joint_type_for_attachment(robot, kind, attachment_name)

        {convert_fields(transmission, subscriptions, values, joint_type), subscriptions, values}
    end
  end

  @doc """
  Re-resolve the transmission after a parameter change.

  Call from a server's `handle_info` when a `[:param | path]` message
  arrives, with the transmission and raw values the server is running on.
  Only the changed parameter's value is read from the store; every other
  field keeps the value in `values`, so a refused value still waiting to be
  put back never reaches the transmission through a change to another field.

  Returns `{:changed, new_transmission, new_values}` if the change affects
  this transmission, or `:ignored` if the parameter isn't one of its fields'
  or its value is the one in `values` already.
  """
  @spec handle_change(
          [atom()],
          BB.Transmission.t(),
          subscriptions(),
          values(),
          module(),
          kind(),
          atom()
        ) :: {:changed, BB.Transmission.t(), values()} | :ignored
  def handle_change(
        param_path,
        current,
        subscriptions,
        values,
        robot_module,
        kind,
        attachment_name
      )
      when is_map_key(values, param_path) do
    {:ok, value} =
      robot_module
      |> Runtime.get_robot_state()
      |> RobotState.get_parameter(param_path)

    case values do
      %{^param_path => ^value} ->
        :ignored

      _ ->
        values = Map.put(values, param_path, value)

        {:changed,
         put_values(current, subscriptions, values, robot_module, kind, attachment_name), values}
    end
  end

  def handle_change(_path, _current, _subscriptions, _values, _robot, _kind, _name), do: :ignored

  @doc """
  Resolve the parameterised fields of `transmission` from the raw parameter
  values in `values` rather than from the store.

  A server uses this to start a component on values other than the stored
  ones, such as the parameters' declared defaults after the component refused
  the stored values. `values` must hold every parameter in `subscriptions`.
  Returns `nil` when `transmission` is `nil`.
  """
  @spec put_values(
          BB.Transmission.t() | nil,
          subscriptions(),
          values(),
          module(),
          kind(),
          atom()
        ) :: BB.Transmission.t() | nil
  def put_values(transmission, subscriptions, values, robot_module, kind, attachment_name) do
    joint_type = joint_type_for_attachment(robot_module.robot(), kind, attachment_name)
    convert_fields(transmission, subscriptions, values, joint_type)
  end

  defp attachment_transmission(robot, :actuator, name) do
    case robot.actuators[name] do
      %{transmission: transmission} -> transmission
      _ -> nil
    end
  end

  defp attachment_transmission(robot, :sensor, name) do
    case robot.sensors[name] do
      %{transmission: transmission} -> transmission
      _ -> nil
    end
  end

  defp joint_type_for_attachment(robot, :actuator, name) do
    case robot.actuators[name] do
      %{joint: joint_name} -> joint_type(robot, joint_name)
      _ -> nil
    end
  end

  defp joint_type_for_attachment(robot, :sensor, name) do
    case robot.sensors[name] do
      %{attached_to: {:joint, joint_name}} -> joint_type(robot, joint_name)
      _ -> nil
    end
  end

  defp joint_type(robot, joint_name) do
    case Robot.get_joint(robot, joint_name) do
      {:ok, %{type: type}} -> type
      {:error, _} -> nil
    end
  end

  defp collect_subscriptions(param_subscriptions, kind, attachment_name) do
    Enum.flat_map(param_subscriptions, fn {param_path, locations} ->
      Enum.flat_map(locations, fn
        {^kind, ^attachment_name, [:transmission, field]} -> [{field, param_path}]
        _ -> []
      end)
    end)
    |> Enum.into(%{})
  end

  defp read_values(subscriptions, robot_state) do
    Map.new(Map.values(subscriptions), fn path ->
      {:ok, value} = RobotState.get_parameter(robot_state, path)
      {path, value}
    end)
  end

  defp convert_fields(transmission, subscriptions, values, joint_type) do
    Enum.reduce(subscriptions, transmission, fn {field, path}, acc ->
      Map.put(acc, field, convert_for_field(field, Map.fetch!(values, path), joint_type))
    end)
  end

  defp convert_for_field(:reduction, value, _joint_type) when is_number(value),
    do: value * 1.0

  defp convert_for_field(:reversed?, value, _joint_type) when is_boolean(value), do: value

  defp convert_for_field(:offset, %Localize.Unit{} = value, type)
       when type in [:revolute, :continuous],
       do: Units.to_radians(value)

  defp convert_for_field(:offset, %Localize.Unit{} = value, :prismatic),
    do: Units.to_meters(value)

  defp convert_for_field(:offset, %Localize.Unit{} = value, _),
    do: Units.to_radians(value)
end
