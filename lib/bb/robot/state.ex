# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Robot.State do
  @moduledoc """
  ETS-backed mutable state for robot instances.

  This module manages joint configurations, velocities, and computed transforms
  for robot instances. Each robot instance has its own ETS table for
  concurrent read access.

  ## Configurations, not positions

  A joint's configuration is a point in its own configuration space, and its
  shape depends on the joint's type:

  | Joint type | DoF | Configuration | Velocity |
  |---|---|---|---|
  | `:fixed` | 0 | `0.0`, the only one it has | `0.0` |
  | `:revolute`, `:continuous` | 1 | `float` angle in radians | `float` rad/s |
  | `:prismatic` | 1 | `float` displacement in metres | `float` m/s |
  | `:planar` | 3 | `BB.Math.Transform2D` | `BB.Message.Geometry.Twist2D` |
  | `:floating` | 6 | `BB.Math.Transform` | `BB.Message.Geometry.Twist` |

  "Position" is the wrong word for a 4x4 homogeneous transform, which is why
  these functions say "configuration" — the standard term for a point in a
  robot's configuration space, and correct for every joint type.

  Writes are whole-configuration and atomic. There is no API for setting part of
  a floating joint, because a partial update invites inconsistent intermediate
  states and the natural producer of such a configuration is an estimator
  emitting a complete pose.

  A fixed joint has zero degrees of freedom, so its configuration space is a
  single point and `0.0` is the only value it accepts. It is still present in
  `get_all_configurations/1` so that map can be handed straight back to
  `set_configurations/2`.

  ## Usage

      # Create state for a robot instance
      {:ok, state} = BB.Robot.State.new(robot)

      # Set/get a joint configuration
      :ok = BB.Robot.State.set_configuration(state, :shoulder, 0.5)
      {:ok, angle} = BB.Robot.State.get_configuration(state, :shoulder)

      # Get every joint's configuration as a map
      configurations = BB.Robot.State.get_all_configurations(state)

      # Clean up when done
      :ok = BB.Robot.State.delete(state)

  ## History

  A state created with the `:history` option also records every configuration
  written to it against a `System.monotonic_time(:nanosecond)` timestamp, so
  `get_all_configurations_at/2` can say where every joint was at a past
  moment. A running robot's state has history unless the robot is configured
  with `joint_history false`; see `BB.Dsl.JointHistory`.

  This is for consumers with latency of their own. A camera frame captured at
  `t` and delivered 40ms later should be paired with the robot's configuration
  at `t`, not at delivery.

  Each joint's history is its own series, kept for `keep` nanoseconds back from
  its newest sample. The newest sample older than that is kept too, so a joint
  that has been still for longer than `keep` can still be answered for. Fixed
  joints have no history, since they have nothing to record.

  A lookup resolves each joint independently:

  - **At a sample** - that sample.
  - **Between two samples** - interpolated, if interpolation is enabled and
    the samples are no more than `max_gap` apart; otherwise the earlier
    sample.
  - **After the joint's newest sample** - the newest sample. Joint-state
    producers commonly publish only when a joint moves, so silence means it
    hasn't. This is also what a lookup gets when the sample that would answer
    it is still in flight.
  - **Before the joint's oldest sample** - a `BB.Error.State.OutsideJointHistory`
    error.

  A lookup later than now is refused outright, rather than extrapolated.

  Timestamps are node-local, so a time taken on another node is meaningless
  here.
  """

  alias BB.Error.Invalid.JointConfig
  alias BB.Error.Kinematics.UnknownJoint
  alias BB.Error.State.JointHistoryDisabled
  alias BB.Error.State.OutsideJointHistory
  alias BB.Math.Transform
  alias BB.Math.Transform2D
  alias BB.Math.Vec3
  alias BB.Message.Geometry.Twist
  alias BB.Message.Geometry.Twist2D
  alias BB.Parameter.Type, as: ParameterType
  alias BB.Robot

  defstruct [:table, :robot, :history]

  @type t :: %__MODULE__{
          table: :ets.table(),
          robot: Robot.t(),
          history: history() | nil
        }

  @typedoc """
  How history is kept, with durations in integer nanoseconds.

  `BB.Dsl.Info.joint_history/1` returns this shape from a robot's DSL.
  """
  @type history_options :: %{
          keep: non_neg_integer(),
          interpolation?: boolean(),
          max_gap: non_neg_integer()
        }

  @typep history :: %{
           table: :ets.table(),
           keep: non_neg_integer(),
           interpolation?: boolean(),
           max_gap: non_neg_integer()
         }

  @typedoc """
  A joint's configuration, shaped to its type.

  See the module documentation for which shape belongs to which joint type.
  """
  @type configuration :: float() | Transform2D.t() | Transform.t()

  @typedoc "A joint's velocity, shaped to its type."
  @type velocity :: float() | Twist2D.t() | Twist.t()

  @doc """
  Create a new state table for a robot.

  ## Options

  - `:history` - a `t:history_options/0` map to record configuration history,
    or `nil` (the default) not to. See "History" in the module documentation.

  Returns `{:ok, state}` on success.
  """
  @spec new(Robot.t(), [{:history, history_options() | nil}]) :: {:ok, t()}
  def new(%Robot{} = robot, opts \\ []) do
    table =
      :ets.new(:robot_state, [
        :set,
        :public,
        read_concurrency: true,
        write_concurrency: false
      ])

    state = %__MODULE__{
      table: table,
      robot: robot,
      history: new_history(Keyword.get(opts, :history))
    }

    initialise_joints(state)

    {:ok, state}
  end

  @doc """
  Delete a state table and free resources.
  """
  @spec delete(t()) :: :ok
  def delete(%__MODULE__{table: table, history: history}) do
    :ets.delete(table)
    if history, do: :ets.delete(history.table)
    :ok
  end

  @doc """
  Get the current configuration of a joint.

  ## Examples

      {:ok, 0.5} = BB.Robot.State.get_configuration(state, :shoulder)
      {:ok, %BB.Math.Transform{}} = BB.Robot.State.get_configuration(state, :base)
  """
  @spec get_configuration(t(), atom()) :: {:ok, configuration()} | {:error, UnknownJoint.t()}
  def get_configuration(%__MODULE__{table: table} = state, joint_name) do
    with {:ok, joint} <- fetch_joint(state, joint_name) do
      {:ok, read(table, :configuration, joint_name, joint.type)}
    end
  end

  @doc """
  Set the configuration of a joint.

  The value's shape must match the joint's type, so a `BB.Math.Transform2D`
  aimed at a revolute joint is an error rather than a wrong pose.

  `monotonic_time` is when the configuration was true, in
  `System.monotonic_time(:nanosecond)`, and is what history records it
  against. Pass the measurement's own time where there is one - a
  `BB.Message`'s `monotonic_time`, say - rather than letting it default to
  now.

  ## Examples

      :ok = BB.Robot.State.set_configuration(state, :shoulder, 0.5)
      :ok = BB.Robot.State.set_configuration(state, :base, transform)
      :ok = BB.Robot.State.set_configuration(state, :shoulder, 0.5, message.monotonic_time)
  """
  @spec set_configuration(t(), atom(), configuration(), integer()) ::
          :ok | {:error, UnknownJoint.t() | JointConfig.t()}
  def set_configuration(
        %__MODULE__{table: table} = state,
        joint_name,
        value,
        monotonic_time \\ System.monotonic_time(:nanosecond)
      ) do
    with {:ok, joint} <- fetch_joint(state, joint_name),
         {:ok, encoded} <- encode(joint, :configuration, value) do
      :ets.insert(table, {{:configuration, joint_name}, encoded})
      record(state, joint, encoded, monotonic_time)
      :ok
    end
  end

  @doc """
  Get the current velocity of a joint.
  """
  @spec get_velocity(t(), atom()) :: {:ok, velocity()} | {:error, UnknownJoint.t()}
  def get_velocity(%__MODULE__{table: table} = state, joint_name) do
    with {:ok, joint} <- fetch_joint(state, joint_name) do
      {:ok, read(table, :velocity, joint_name, joint.type)}
    end
  end

  @doc """
  Set the velocity of a joint.
  """
  @spec set_velocity(t(), atom(), velocity()) ::
          :ok | {:error, UnknownJoint.t() | JointConfig.t()}
  def set_velocity(%__MODULE__{table: table} = state, joint_name, value) do
    with {:ok, joint} <- fetch_joint(state, joint_name),
         {:ok, encoded} <- encode(joint, :velocity, value) do
      :ets.insert(table, {{:velocity, joint_name}, encoded})
      :ok
    end
  end

  @doc """
  Get every joint's configuration as a map.

  Every joint in the robot is present, shaped to its own type.

  ## Examples

      iex> BB.Robot.State.get_all_configurations(state)
      %{shoulder: 0.5, elbow: -0.2, base: %BB.Math.Transform{}}
  """
  @spec get_all_configurations(t()) :: %{atom() => configuration()}
  def get_all_configurations(%__MODULE__{} = state), do: read_all(state, :configuration)

  @doc """
  Get every joint's velocity as a map.
  """
  @spec get_all_velocities(t()) :: %{atom() => velocity()}
  def get_all_velocities(%__MODULE__{} = state), do: read_all(state, :velocity)

  @doc """
  Get every joint's configuration as it was at `monotonic_time`.

  `monotonic_time` is a `System.monotonic_time(:nanosecond)` value. Every joint
  in the robot is present, shaped to its own type, as with
  `get_all_configurations/1`. See "History" in the module documentation for
  how each joint is resolved.

  Returns `BB.Error.State.JointHistoryDisabled` for a state with no history,
  and `BB.Error.State.OutsideJointHistory` for a time later than now or older
  than some joint's oldest sample.

  ## Examples

      {:ok, configurations} =
        BB.Robot.State.get_all_configurations_at(state, frame.monotonic_time)
  """
  @spec get_all_configurations_at(t(), integer()) ::
          {:ok, %{atom() => configuration()}}
          | {:error, JointHistoryDisabled.t() | OutsideJointHistory.t()}
  def get_all_configurations_at(%__MODULE__{history: nil}, _monotonic_time) do
    {:error, JointHistoryDisabled.exception([])}
  end

  def get_all_configurations_at(%__MODULE__{} = state, monotonic_time)
      when is_integer(monotonic_time) do
    now = System.monotonic_time(:nanosecond)

    if monotonic_time > now do
      {:error,
       OutsideJointHistory.exception(
         direction: :future,
         requested_time: monotonic_time,
         boundary_time: now
       )}
    else
      configurations_at(state, monotonic_time)
    end
  end

  @doc """
  Set multiple joint configurations at once.

  Every value is validated before anything is written, so a rejected map leaves
  the table untouched rather than applying part of itself.

  `monotonic_time` is recorded in history against every configuration in the
  map, as in `set_configuration/4`.

  ## Examples

      :ok = BB.Robot.State.set_configurations(state, %{
        shoulder: 0.5,
        elbow: -0.3,
        base: transform
      })
  """
  @spec set_configurations(t(), %{atom() => configuration()}, integer()) ::
          :ok | {:error, UnknownJoint.t() | JointConfig.t()}
  def set_configurations(
        %__MODULE__{robot: robot} = state,
        configurations,
        monotonic_time \\ System.monotonic_time(:nanosecond)
      )
      when is_map(configurations) do
    with {:ok, entries} <- write_all(state, :configuration, configurations) do
      Enum.each(entries, fn {{:configuration, joint_name}, encoded} ->
        record(state, Map.fetch!(robot.joints, joint_name), encoded, monotonic_time)
      end)
    end
  end

  @doc """
  Set multiple joint velocities at once.
  """
  @spec set_velocities(t(), %{atom() => velocity()}) ::
          :ok | {:error, UnknownJoint.t() | JointConfig.t()}
  def set_velocities(%__MODULE__{} = state, velocities) when is_map(velocities) do
    with {:ok, _entries} <- write_all(state, :velocity, velocities), do: :ok
  end

  @doc """
  Reset all joints to their identity configurations and zero velocities.
  """
  @spec reset(t()) :: :ok
  def reset(%__MODULE__{} = state) do
    initialise_joints(state)
    :ok
  end

  @doc """
  Get the configurations of joints along a path from root to a target link.

  Returns a list of `{joint_name, configuration}` tuples in traversal order.
  """
  @spec get_chain_configurations(t(), atom()) :: [{atom(), configuration()}]
  def get_chain_configurations(%__MODULE__{robot: robot} = state, target_link) do
    case Robot.path_to(robot, target_link) do
      {:error, _} ->
        []

      {:ok, path} ->
        path
        |> Enum.filter(&Map.has_key?(robot.joints, &1))
        |> Enum.map(fn joint_name ->
          {:ok, configuration} = get_configuration(state, joint_name)
          {joint_name, configuration}
        end)
    end
  end

  @doc """
  Get the current robot state machine state.

  Returns the state atom (e.g., `:disarmed`, `:idle`, `:executing`).
  """
  @spec get_robot_state(t()) :: atom()
  def get_robot_state(%__MODULE__{table: table}) do
    case :ets.lookup(table, :robot_state) do
      [{:robot_state, state}] -> state
      [] -> :disarmed
    end
  end

  @doc """
  Set the robot state machine state.
  """
  @spec set_robot_state(t(), atom()) :: :ok
  def set_robot_state(%__MODULE__{table: table}, state) when is_atom(state) do
    :ets.insert(table, {:robot_state, state})
    :ok
  end

  # Parameter functions

  @doc """
  Get a parameter value by path.

  Returns `{:ok, value}` if the parameter exists, `{:error, :not_found}` otherwise.
  """
  @spec get_parameter(t(), [atom()]) :: {:ok, term()} | {:error, :not_found}
  def get_parameter(%__MODULE__{table: table}, path) when is_list(path) do
    case :ets.lookup(table, {:param, path}) do
      [{{:param, ^path}, value}] -> {:ok, value}
      [] -> {:error, :not_found}
    end
  end

  @doc """
  Get a parameter's declared default, in its declared unit.

  Returns `{:ok, default}` if the parameter's schema declares one,
  `{:error, :not_found}` otherwise.
  """
  @spec get_parameter_default(t(), [atom()]) :: {:ok, term()} | {:error, :not_found}
  def get_parameter_default(%__MODULE__{} = state, path) when is_list(path) do
    with {:ok, schema_path, %Spark.Options{schema: schema_opts}} <-
           find_schema_for_parameter(state, path),
         param_name = path |> Enum.drop(length(schema_path)) |> List.first(),
         {:ok, param_opts} <- Keyword.fetch(schema_opts, param_name),
         {:ok, default} <- Keyword.fetch(param_opts, :default) do
      {type, _min, _max} = ParameterType.describe(Keyword.get(param_opts, :type))
      {:ok, ParameterType.coerce(type, default)}
    else
      _ -> {:error, :not_found}
    end
  end

  @doc """
  Set a parameter value by path.

  This is a low-level function that does not validate or notify.
  Use `BB.Parameter.set/3` for the validated, notifying version.
  """
  @spec set_parameter(t(), [atom()], term()) :: :ok
  def set_parameter(%__MODULE__{table: table}, path, value) when is_list(path) do
    :ets.insert(table, {{:param, path}, value})
    :ok
  end

  @doc """
  Set multiple parameters atomically.

  This is a low-level function that does not validate or notify.
  """
  @spec set_parameters(t(), [{[atom()], term()}]) :: :ok
  def set_parameters(%__MODULE__{table: table}, params) when is_list(params) do
    entries = Enum.map(params, fn {path, value} -> {{:param, path}, value} end)
    :ets.insert(table, entries)
    :ok
  end

  @doc """
  List all parameters, optionally filtered by path prefix.

  Returns a list of `{path, metadata}` tuples where metadata includes
  the current value and schema information if registered.
  """
  @spec list_parameters(t(), [atom()]) :: [{[atom()], map()}]
  def list_parameters(%__MODULE__{table: table}, prefix \\ []) when is_list(prefix) do
    # Get all parameter entries
    params =
      :ets.match_object(table, {{:param, :_}, :_})
      |> Enum.filter(fn {{:param, path}, _value} ->
        List.starts_with?(path, prefix)
      end)

    # Get schemas to enrich metadata
    schemas = get_all_schemas(table)

    Enum.map(params, fn {{:param, path}, value} ->
      schema_info = find_schema_for_path(schemas, path)
      {path, build_parameter_metadata(value, schema_info, path)}
    end)
  end

  @doc """
  Register a parameter schema for a component path.

  The schema is stored and used for validation and metadata.
  """
  @spec register_parameter_schema(t(), [atom()], Spark.Options.t()) :: :ok
  def register_parameter_schema(%__MODULE__{table: table}, path, schema)
      when is_list(path) do
    :ets.insert(table, {{:param_schema, path}, schema})
    :ok
  end

  @doc """
  Get the registered schema for a path prefix.

  Returns `{:ok, schema}` if found, `{:error, :not_found}` otherwise.
  """
  @spec get_parameter_schema(t(), [atom()]) :: {:ok, Spark.Options.t()} | {:error, :not_found}
  def get_parameter_schema(%__MODULE__{table: table}, path) when is_list(path) do
    case :ets.lookup(table, {:param_schema, path}) do
      [{{:param_schema, ^path}, schema}] -> {:ok, schema}
      [] -> {:error, :not_found}
    end
  end

  @doc """
  Find the schema that applies to a given parameter path.

  Searches for the longest matching schema prefix.
  """
  @spec find_schema_for_parameter(t(), [atom()]) ::
          {:ok, [atom()], Spark.Options.t()} | {:error, :not_found}
  def find_schema_for_parameter(%__MODULE__{table: table}, path) when is_list(path) do
    schemas = get_all_schemas(table)

    case find_schema_for_path(schemas, path) do
      nil -> {:error, :not_found}
      {schema_path, schema} -> {:ok, schema_path, schema}
    end
  end

  defp get_all_schemas(table) do
    :ets.match_object(table, {{:param_schema, :_}, :_})
    |> Enum.map(fn {{:param_schema, path}, schema} -> {path, schema} end)
  end

  defp find_schema_for_path(schemas, path) do
    # Find the schema where path is exactly one level deeper than schema_path
    # e.g., path [:motion, :max_speed] matches schema_path [:motion]
    # but path [:totally_fake, :param] does NOT match schema_path []
    schemas
    |> Enum.filter(fn {schema_path, _schema} ->
      List.starts_with?(path, schema_path) and length(path) == length(schema_path) + 1
    end)
    |> Enum.max_by(fn {schema_path, _schema} -> length(schema_path) end, fn -> nil end)
  end

  defp build_parameter_metadata(value, nil, _path) do
    # No schema - this shouldn't happen for registered parameters
    %{value: value}
  end

  defp build_parameter_metadata(value, {schema_path, %Spark.Options{schema: schema_opts}}, path) do
    # The parameter name is the part of the path after the schema path
    param_name =
      path
      |> Enum.drop(length(schema_path))
      |> List.first()

    param_opts = Keyword.get(schema_opts, param_name, [])
    {type, min, max} = ParameterType.describe(Keyword.get(param_opts, :type))

    %{
      value: value,
      type: type,
      min: min,
      max: max,
      doc: Keyword.get(param_opts, :doc),
      default: Keyword.get(param_opts, :default)
    }
  end

  defp initialise_joints(%__MODULE__{table: table, robot: robot} = state) do
    joint_entries =
      Enum.flat_map(robot.joints, fn {joint_name, joint} ->
        [
          {{:configuration, joint_name}, encoded_default(joint.type, :configuration)},
          {{:velocity, joint_name}, encoded_default(joint.type, :velocity)}
        ]
      end)

    # Internal state is :idle/:executing (armed/disarmed is in BB.Safety.Controller)
    entries = [{:robot_state, :idle} | joint_entries]
    :ets.insert(table, entries)

    now = System.monotonic_time(:nanosecond)

    Enum.each(robot.joints, fn {_joint_name, joint} ->
      record(state, joint, encoded_default(joint.type, :configuration), now)
    end)
  end

  defp fetch_joint(%__MODULE__{robot: robot}, joint_name), do: Robot.get_joint(robot, joint_name)

  defp read(table, kind, joint_name, joint_type) do
    case :ets.lookup(table, {kind, joint_name}) do
      [{{^kind, ^joint_name}, stored}] -> decode(joint_type, kind, stored)
      [] -> decode(joint_type, kind, encoded_default(joint_type, kind))
    end
  end

  defp read_all(%__MODULE__{table: table, robot: robot}, kind) do
    Map.new(robot.joints, fn {joint_name, joint} ->
      {joint_name, read(table, kind, joint_name, joint.type)}
    end)
  end

  # Every value is encoded before anything is inserted, so a map containing one
  # bad entry leaves the table untouched rather than applying its valid half.
  defp write_all(%__MODULE__{table: table} = state, kind, values) do
    with {:ok, entries} <- encode_all(state, kind, values) do
      :ets.insert(table, entries)
      {:ok, entries}
    end
  end

  defp encode_all(state, kind, values) do
    Enum.reduce_while(values, {:ok, []}, fn {joint_name, value}, {:ok, encoded} ->
      with {:ok, joint} <- fetch_joint(state, joint_name),
           {:ok, value} <- encode(joint, kind, value) do
        {:cont, {:ok, [{{kind, joint_name}, value} | encoded]}}
      else
        {:error, reason} -> {:halt, {:error, reason}}
      end
    end)
  end

  # ----------------------------------------------------------------------------
  # History
  #
  # An ordered set keyed by `{joint_name, monotonic_time}`, so each joint's
  # samples sit together in time order and the samples either side of any
  # moment are one `prev`/`next` away. Values use the same storage encoding as
  # the main table. A second write at the same time replaces the first.
  # ----------------------------------------------------------------------------

  defp new_history(nil), do: nil

  defp new_history(%{keep: keep, interpolation?: interpolation?, max_gap: max_gap}) do
    table = :ets.new(:robot_joint_history, [:ordered_set, :public, read_concurrency: true])
    %{table: table, keep: keep, interpolation?: interpolation?, max_gap: max_gap}
  end

  defp record(%__MODULE__{history: nil}, _joint, _encoded, _monotonic_time), do: :ok
  defp record(_state, %{type: :fixed}, _encoded, _monotonic_time), do: :ok

  defp record(%__MODULE__{history: history}, joint, encoded, monotonic_time) do
    :ets.insert(history.table, {{joint.name, monotonic_time}, encoded})
    prune(history, joint.name, monotonic_time - history.keep)
  end

  # Samples older than the cutoff go, except the newest of them: it is what the
  # joint's configuration was *at* the cutoff, and without it a joint that has
  # been still for longer than `keep` would have no history at all. Pruning on
  # every insert keeps each pass down to the one or two samples that have just
  # aged out.
  defp prune(history, joint_name, cutoff) do
    case sample_key_before(history.table, joint_name, cutoff) do
      nil -> :ok
      retained -> delete_older(history.table, joint_name, retained)
    end
  end

  defp delete_older(table, joint_name, key) do
    case :ets.prev(table, key) do
      {^joint_name, _time} = older ->
        :ets.delete(table, older)
        delete_older(table, joint_name, older)

      _other_joint_or_end ->
        :ok
    end
  end

  defp configurations_at(%__MODULE__{robot: robot, history: history}, monotonic_time) do
    Enum.reduce_while(robot.joints, {:ok, %{}}, fn {joint_name, joint}, {:ok, configurations} ->
      case configuration_at(history, joint, monotonic_time) do
        {:ok, configuration} -> {:cont, {:ok, Map.put(configurations, joint_name, configuration)}}
        {:error, _} = error -> {:halt, error}
      end
    end)
  end

  defp configuration_at(_history, %{type: :fixed}, _monotonic_time) do
    {:ok, decode(:fixed, :configuration, encoded_default(:fixed, :configuration))}
  end

  defp configuration_at(history, joint, monotonic_time) do
    case sample_at_or_before(history.table, joint.name, monotonic_time) do
      nil ->
        {:error,
         OutsideJointHistory.exception(
           direction: :past,
           joint: joint.name,
           requested_time: monotonic_time,
           boundary_time: oldest_time_after(history.table, joint.name, monotonic_time)
         )}

      {^monotonic_time, encoded} ->
        {:ok, decode(joint.type, :configuration, encoded)}

      earlier ->
        later = sample_after(history.table, joint.name, monotonic_time)
        {:ok, resolve(history, joint.type, earlier, later, monotonic_time)}
    end
  end

  defp resolve(history, joint_type, {earlier_time, earlier}, {later_time, later}, monotonic_time)
       when history.interpolation? and later_time - earlier_time <= history.max_gap do
    ratio = (monotonic_time - earlier_time) / (later_time - earlier_time)
    interpolate(joint_type, earlier, later, ratio)
  end

  defp resolve(_history, joint_type, {_earlier_time, earlier}, _later, _monotonic_time) do
    decode(joint_type, :configuration, earlier)
  end

  defp interpolate(type, earlier, later, ratio) when type in [:revolute, :prismatic] do
    earlier + (later - earlier) * ratio
  end

  # A continuous joint has no limits, so its reported angle may wrap: going
  # from 3.1 to -3.1 is a short step forward, not most of a turn backward.
  defp interpolate(:continuous, earlier, later, ratio) do
    earlier + :math.atan2(:math.sin(later - earlier), :math.cos(later - earlier)) * ratio
  end

  defp interpolate(:planar, earlier, later, ratio) do
    Transform2D.interpolate(
      decode(:planar, :configuration, earlier),
      decode(:planar, :configuration, later),
      ratio
    )
  end

  defp interpolate(:floating, earlier, later, ratio) do
    Transform.interpolate(
      decode(:floating, :configuration, earlier),
      decode(:floating, :configuration, later),
      ratio
    )
  end

  # The keys found by `prev`/`next` can be pruned before their values are read,
  # so a key without a value is treated as a sample that isn't there.
  defp sample_at_or_before(table, joint_name, monotonic_time) do
    case :ets.lookup(table, {joint_name, monotonic_time}) do
      [{_key, encoded}] -> {monotonic_time, encoded}
      [] -> table |> sample_key_before(joint_name, monotonic_time) |> sample(table)
    end
  end

  defp sample_after(table, joint_name, monotonic_time) do
    table |> sample_key_after(joint_name, monotonic_time) |> sample(table)
  end

  defp oldest_time_after(table, joint_name, monotonic_time) do
    case sample_key_after(table, joint_name, monotonic_time) do
      {^joint_name, time} -> time
      nil -> nil
    end
  end

  defp sample_key_before(table, joint_name, monotonic_time) do
    case :ets.prev(table, {joint_name, monotonic_time}) do
      {^joint_name, _time} = key -> key
      _other_joint_or_end -> nil
    end
  end

  defp sample_key_after(table, joint_name, monotonic_time) do
    case :ets.next(table, {joint_name, monotonic_time}) do
      {^joint_name, _time} = key -> key
      _other_joint_or_end -> nil
    end
  end

  defp sample(nil, _table), do: nil

  defp sample({_joint_name, time} = key, table) do
    case :ets.lookup(table, key) do
      [{^key, encoded}] -> {time, encoded}
      [] -> nil
    end
  end

  # ----------------------------------------------------------------------------
  # Storage encoding
  #
  # Every value here is stored as a flat tuple of floats: plain terms, copied
  # into the table and back with no arithmetic in either direction.
  #
  # That the encoding is arithmetic-free is the point. Decomposing a 4x4 to a
  # quaternion and translation is a `sqrt` with a branch on the trace, 16 numbers
  # to 7 is not a bijection, and the round-trip would run on *every read* — so
  # error would accumulate rather than being a one-off. Storing the entries
  # themselves is bit-exact by construction.
  #
  # Nothing backend-specific may reach ETS: an `%Nx.Tensor{}` carries backend
  # state, which under EXLA is a reference to accelerator memory that is not
  # meaningfully shareable through a table and may be invalidated out from under
  # a reader. No value stored here is tensor-backed, and none should become one.
  # ----------------------------------------------------------------------------

  # A fixed joint's configuration space is a single point, so the one thing you
  # may assign is that point. Accepting it keeps read-modify-write working — the
  # value comes straight back out of `get_all_configurations/1` — while a nonzero
  # angle or a `Transform` aimed at a welded joint is still caught. Forward
  # kinematics ignores the value either way, since both motion masks are zero.
  defp encode(%{type: :fixed}, _kind, value) when is_number(value) and value == 0, do: {:ok, 0.0}

  defp encode(%{type: type}, _kind, value)
       when type in [:revolute, :continuous, :prismatic] and is_number(value) do
    {:ok, value / 1}
  end

  defp encode(%{type: :planar}, :configuration, %Transform2D{} = value) do
    {:ok, {value.x, value.y, value.theta}}
  end

  defp encode(%{type: :planar}, :velocity, %Twist2D{} = value) do
    {:ok, {value.vx, value.vy, value.omega}}
  end

  defp encode(%{type: :floating}, :configuration, %Transform{} = value) do
    {:ok, Transform.elements(value)}
  end

  defp encode(%{type: :floating}, :velocity, %Twist{linear: linear, angular: angular}) do
    {:ok,
     {Vec3.x(linear), Vec3.y(linear), Vec3.z(linear), Vec3.x(angular), Vec3.y(angular),
      Vec3.z(angular)}}
  end

  defp encode(joint, kind, value), do: {:error, invalid(joint, kind, value)}

  defp decode(type, _kind, stored) when type in [:fixed, :revolute, :continuous, :prismatic] do
    stored
  end

  defp decode(:planar, :configuration, {x, y, theta}), do: Transform2D.new(x, y, theta)
  defp decode(:planar, :velocity, {vx, vy, omega}), do: %Twist2D{vx: vx, vy: vy, omega: omega}

  defp decode(:floating, :configuration, elements) do
    Transform.from_elements(elements)
  end

  defp decode(:floating, :velocity, {lx, ly, lz, ax, ay, az}) do
    %Twist{linear: Vec3.new(lx, ly, lz), angular: Vec3.new(ax, ay, az)}
  end

  defp encoded_default(:planar, :configuration), do: {0.0, 0.0, 0.0}
  defp encoded_default(:planar, :velocity), do: {0.0, 0.0, 0.0}

  defp encoded_default(:floating, :configuration) do
    Transform.elements(Transform.identity())
  end

  defp encoded_default(:floating, :velocity), do: {0.0, 0.0, 0.0, 0.0, 0.0, 0.0}

  defp encoded_default(_type, _kind), do: 0.0

  defp invalid(%{name: name, type: type}, kind, value) do
    JointConfig.exception(
      joint: name,
      field: kind,
      value: value,
      expected: expected(type, kind)
    )
  end

  defp expected(:fixed, _kind), do: 0.0
  defp expected(:planar, :configuration), do: Transform2D
  defp expected(:planar, :velocity), do: Twist2D
  defp expected(:floating, :configuration), do: Transform
  defp expected(:floating, :velocity), do: Twist
  defp expected(_type, _kind), do: :float
end
