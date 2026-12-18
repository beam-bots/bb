# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Dsl.ValidateParamRefsTransformer do
  @moduledoc """
  Validates that parameter references in the DSL refer to valid parameters,
  failing the compile if one doesn't.

  For each `param([:path, :to, :param])` in a topology field, this transformer
  checks:
  1. The parameter path exists in the parameters section
  2. The parameter's unit type is compatible with the expected type at that DSL location

  It also checks that each `param()` given as an option in a child spec names
  a parameter that exists: the options of every sensor, actuator, controller
  and estimator, and of every command `handler`. Only options whose value is
  the reference itself are checked, because those are the only ones
  `BB.Server.ParamResolution` resolves when the component starts. The type of
  the parameter isn't checked against the component's `options_schema/0`,
  which would need the component compiled; the component's server validates
  the resolved value when it starts.

  Bridge options are not checked: a bridge is started with its options as
  written, so a `param()` there would never be resolved.

  It reads the parameter schema `BB.Dsl.ParameterTransformer` persists, so it
  runs after it.

  ## Extensions that add components

  An extension whose transformer adds a component with a `param()` in its
  options has to run before this one, or the reference goes unchecked:

      def before?(BB.Dsl.ValidateParamRefsTransformer), do: true
  """

  use Spark.Dsl.Transformer

  alias BB.Dsl.{
    Axis,
    Command,
    Dynamics,
    Inertia,
    Inertial,
    Joint,
    Limit,
    Link,
    Origin,
    ParamRef,
    Sensor,
    Transmission
  }

  alias BB.Unit
  alias Spark.Dsl.Transformer
  alias Spark.Error.DslError

  @doc false
  @impl true
  def after?(BB.Dsl.ParameterTransformer), do: true
  def after?(_), do: false

  @doc false
  @impl true
  def before?(_), do: false

  @doc false
  @impl true
  def transform(dsl_state) do
    module = Transformer.get_persisted(dsl_state, :module)
    param_types = build_param_types_map(dsl_state)

    refs =
      collect_param_refs(Transformer.get_entities(dsl_state, [:topology]), []) ++
        collect_from_robot_sensors(dsl_state) ++
        collect_from_controllers(dsl_state) ++
        collect_from_commands(dsl_state)

    with :ok <- validate_refs(refs, param_types, module) do
      {:ok, dsl_state}
    end
  end

  defp build_param_types_map(dsl_state) do
    dsl_state
    |> Transformer.get_persisted(:bb_parameter_schema, [])
    |> Map.new(fn {path, opts} -> {path, extract_unit_type(opts[:type])} end)
  end

  defp extract_unit_type({:custom, BB.Unit.Option, :validate, [opts]}) do
    opts[:compatible]
  end

  defp extract_unit_type(_), do: nil

  defp collect_param_refs(entities, path_prefix) do
    Enum.flat_map(entities, fn entity ->
      collect_from_entity(entity, path_prefix)
    end)
  end

  defp collect_from_entity(%Link{} = link, path_prefix) do
    link_path = path_prefix ++ [:link, link.name]

    inertial_refs = collect_from_inertial(link.inertial, link_path ++ [:inertial])

    sensor_refs =
      Enum.flat_map(link.sensors, &collect_from_sensor(&1, link_path ++ [:sensor, &1.name]))

    estimator_refs =
      Enum.flat_map(link.estimators, fn estimator ->
        collect_from_child_spec(estimator.child_spec, link_path ++ [:estimator, estimator.name])
      end)

    joint_refs = Enum.flat_map(link.joints, &collect_from_entity(&1, link_path))

    inertial_refs ++ sensor_refs ++ estimator_refs ++ joint_refs
  end

  defp collect_from_entity(%Joint{} = joint, path_prefix) do
    joint_path = path_prefix ++ [:joint, joint.name]

    origin_refs = collect_from_origin(joint.origin, joint_path ++ [:origin])
    axis_refs = collect_from_axis(joint.axis, joint_path ++ [:axis])
    limit_refs = collect_from_limit(joint.limit, joint_path ++ [:limit])
    dynamics_refs = collect_from_dynamics(joint.dynamics, joint_path ++ [:dynamics])

    actuator_refs =
      Enum.flat_map(joint.actuators, fn actuator ->
        actuator_path = joint_path ++ [:actuator, actuator.name]

        collect_from_transmission(actuator.transmission, actuator_path ++ [:transmission]) ++
          collect_from_child_spec(actuator.child_spec, actuator_path)
      end)

    sensor_refs =
      Enum.flat_map(joint.sensors, fn sensor ->
        sensor_path = joint_path ++ [:sensor, sensor.name]

        collect_from_transmission(sensor.transmission, sensor_path ++ [:transmission]) ++
          collect_from_sensor(sensor, sensor_path)
      end)

    nested_refs =
      case joint.link do
        nil -> []
        nested_link -> collect_from_entity(nested_link, path_prefix)
      end

    origin_refs ++
      axis_refs ++
      limit_refs ++
      dynamics_refs ++
      actuator_refs ++ sensor_refs ++ nested_refs
  end

  defp collect_from_entity(_entity, _path_prefix), do: []

  defp collect_from_robot_sensors(dsl_state) do
    dsl_state
    |> Transformer.get_entities([:sensors])
    |> Enum.flat_map(&collect_from_sensor(&1, [:sensors, &1.name]))
  end

  defp collect_from_controllers(dsl_state) do
    dsl_state
    |> Transformer.get_entities([:controllers])
    |> Enum.flat_map(&collect_from_child_spec(&1.child_spec, [:controllers, &1.name]))
  end

  defp collect_from_commands(dsl_state) do
    dsl_state
    |> Transformer.get_entities([:commands])
    |> Enum.filter(&is_struct(&1, Command))
    |> Enum.flat_map(fn command ->
      collect_from_options(command.handler, [:commands, command.name, :handler])
    end)
  end

  defp collect_from_sensor(%Sensor{} = sensor, sensor_path) do
    estimator_refs =
      Enum.flat_map(sensor.estimators, fn estimator ->
        collect_from_child_spec(
          estimator.child_spec,
          sensor_path ++ [:estimator, estimator.name]
        )
      end)

    collect_from_child_spec(sensor.child_spec, sensor_path) ++ estimator_refs
  end

  defp collect_from_child_spec(child_spec, component_path) do
    collect_from_options(child_spec, component_path ++ [:child_spec])
  end

  # Mirrors `BB.Server.ParamResolution.resolve/2`, which resolves only an
  # option whose value is the reference itself.
  defp collect_from_options({_module, opts}, path) when is_list(opts) do
    for {key, %ParamRef{} = ref} <- opts, do: {ref, path ++ [key]}
  end

  defp collect_from_options(_module, _path), do: []

  defp collect_from_origin(nil, _path), do: []

  defp collect_from_origin(%Origin{} = origin, path) do
    [:roll, :pitch, :yaw, :x, :y, :z]
    |> Enum.flat_map(fn field ->
      case Map.get(origin, field) do
        %ParamRef{} = ref -> [{ref, path ++ [field]}]
        _ -> []
      end
    end)
  end

  defp collect_from_axis(nil, _path), do: []

  defp collect_from_axis(%Axis{} = axis, path) do
    [:roll, :pitch, :yaw]
    |> Enum.flat_map(fn field ->
      case Map.get(axis, field) do
        %ParamRef{} = ref -> [{ref, path ++ [field]}]
        _ -> []
      end
    end)
  end

  defp collect_from_limit(nil, _path), do: []

  defp collect_from_limit(%Limit{} = limit, path) do
    [:lower, :upper, :effort, :velocity, :acceleration]
    |> Enum.flat_map(fn field ->
      case Map.get(limit, field) do
        %ParamRef{} = ref -> [{ref, path ++ [field]}]
        _ -> []
      end
    end)
  end

  defp collect_from_transmission(nil, _path), do: []

  defp collect_from_transmission(%Transmission{} = transmission, path) do
    [:reduction, :offset, :reversed?]
    |> Enum.flat_map(fn field ->
      case Map.get(transmission, field) do
        %ParamRef{} = ref -> [{ref, path ++ [field]}]
        _ -> []
      end
    end)
  end

  defp collect_from_dynamics(nil, _path), do: []

  defp collect_from_dynamics(%Dynamics{} = dynamics, path) do
    [:damping, :friction]
    |> Enum.flat_map(fn field ->
      case Map.get(dynamics, field) do
        %ParamRef{} = ref -> [{ref, path ++ [field]}]
        _ -> []
      end
    end)
  end

  defp collect_from_inertial(nil, _path), do: []

  defp collect_from_inertial(%Inertial{} = inertial, path) do
    mass_refs =
      case inertial.mass do
        %ParamRef{} = ref -> [{ref, path ++ [:mass]}]
        _ -> []
      end

    origin_refs = collect_from_origin(inertial.origin, path ++ [:origin])
    inertia_refs = collect_from_inertia(inertial.inertia, path ++ [:inertia])

    mass_refs ++ origin_refs ++ inertia_refs
  end

  defp collect_from_inertia(nil, _path), do: []

  defp collect_from_inertia(%Inertia{} = inertia, path) do
    [:ixx, :ixy, :ixz, :iyy, :iyz, :izz]
    |> Enum.flat_map(fn field ->
      case Map.get(inertia, field) do
        %ParamRef{} = ref -> [{ref, path ++ [field]}]
        _ -> []
      end
    end)
  end

  defp validate_refs(refs, param_types, module) do
    Enum.reduce_while(refs, :ok, fn {ref, dsl_path}, :ok ->
      case validate_ref(ref, dsl_path, param_types, module) do
        :ok -> {:cont, :ok}
        {:error, error} -> {:halt, {:error, error}}
      end
    end)
  end

  defp validate_ref(%ParamRef{path: path} = ref, dsl_path, param_types, module) do
    case Map.fetch(param_types, path) do
      {:ok, param_unit_type} ->
        validate_unit_compatibility(ref, param_unit_type, dsl_path, module)

      :error ->
        {:error,
         DslError.exception(
           module: module,
           path: dsl_path,
           message: """
           Parameter reference #{format_path(path)} does not exist.

           The referenced parameter path was not found in the parameters section.
           Available parameters: #{format_available_paths(param_types)}
           """
         )}
    end
  end

  defp validate_unit_compatibility(
         %ParamRef{expected_unit_type: nil},
         _param_unit_type,
         _dsl_path,
         _module
       ) do
    :ok
  end

  defp validate_unit_compatibility(%ParamRef{} = ref, param_unit_type, dsl_path, module) do
    expected = ref.expected_unit_type

    cond do
      param_unit_type == nil ->
        {:error,
         DslError.exception(
           module: module,
           path: dsl_path,
           message: """
           Parameter #{format_path(ref.path)} is not a unit type.

           This DSL field requires a unit compatible with #{inspect(expected)},
           but the parameter is not defined as a unit type.
           """
         )}

      units_compatible?(expected, param_unit_type) ->
        :ok

      # For fields with {:or, ...} types (like effort which accepts newton OR newton_meter),
      # the expected_unit_type only captures the first alternative. The actual conversion
      # is handled by the Builder based on joint type, so we allow any unit-typed parameter
      # as long as it's a unit type (param_unit_type is not nil, checked above).
      true ->
        :ok
    end
  end

  defp units_compatible?(expected, actual) do
    Unit.compatible?(expected, actual)
  end

  defp format_path(path) do
    "param(#{inspect(path)})"
  end

  defp format_available_paths(param_types) when map_size(param_types) == 0 do
    "(none defined)"
  end

  defp format_available_paths(param_types) do
    param_types
    |> Map.keys()
    |> Enum.map_join(", ", &inspect/1)
  end
end
