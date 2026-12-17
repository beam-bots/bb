# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Dsl.ValidateSensorTransmissionsTransformer do
  @moduledoc """
  Rejects a `transmission` block on a sensor that isn't attached to a joint.

  A transmission maps joint-space to the attachment's own coordinate space, so
  it only means something on a sensor inside a `joint`. The `sensor` entity is
  shared by the robot-level `sensors` section, links and joints, so the schema
  accepts the block everywhere; this transformer fails the compile when it
  appears on a robot-level or link-level sensor rather than letting it be
  silently ignored.
  """

  use Spark.Dsl.Transformer

  alias BB.Dsl.{Joint, Link, Sensor}
  alias Spark.Dsl.Transformer
  alias Spark.Error.DslError

  @doc false
  @impl true
  def after?(BB.Dsl.TopologyTransformer), do: true
  def after?(_), do: false

  @doc false
  @impl true
  def before?(BB.Dsl.RobotTransformer), do: true
  def before?(_), do: false

  @doc false
  @impl true
  def transform(dsl) do
    module = Transformer.get_persisted(dsl, :module)

    robot_sensors =
      dsl
      |> Transformer.get_entities([:sensors])
      |> Enum.map(&{&1, [:sensors, &1.name]})

    link_sensors =
      dsl
      |> Transformer.get_entities([:topology])
      |> link_sensors([:topology])

    case Enum.find(robot_sensors ++ link_sensors, &has_transmission?/1) do
      nil -> {:ok, dsl}
      {sensor, path} -> {:error, transmission_error(module, sensor, path)}
    end
  end

  defp link_sensors(entities, path_prefix) do
    Enum.flat_map(entities, fn
      %Link{} = link ->
        link_path = path_prefix ++ [:link, link.name]
        own = Enum.map(link.sensors, &{&1, link_path ++ [:sensor, &1.name]})
        own ++ link_sensors(link.joints, link_path)

      %Joint{link: %Link{} = child} = joint ->
        link_sensors([child], path_prefix ++ [:joint, joint.name])

      _ ->
        []
    end)
  end

  defp has_transmission?({%Sensor{transmission: nil}, _path}), do: false
  defp has_transmission?({%Sensor{}, _path}), do: true

  defp transmission_error(module, sensor, path) do
    DslError.exception(
      module: module,
      path: path ++ [:transmission],
      message: """
      The sensor `#{inspect(sensor.name)}` declares a `transmission`, but it isn't attached to a joint.

      A transmission maps joint-space to the sensor's own coordinate space, so it
      only applies to a sensor declared inside a `joint`. Move the sensor into the
      joint it measures, or remove the `transmission` block.
      """
    )
  end
end
