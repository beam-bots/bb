# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Parameter do
  @moduledoc """
  Runtime-adjustable parameters for robot components.

  Parameters provide a way to configure robot behaviour at runtime without
  recompilation. They support validation, change notifications via PubSub,
  and optional persistence.

  ## Behaviour

  Components that expose parameters implement the `BB.Parameter` behaviour:

      defmodule MyController do
        use GenServer
        @behaviour BB.Parameter

        @impl BB.Parameter
        def param_schema do
          Spark.Options.new!(
            kp: [type: :float, required: true, doc: "Proportional gain"],
            ki: [type: :float, default: 0.0, doc: "Integral gain"],
            kd: [type: :float, default: 0.0, doc: "Derivative gain"]
          )
        end
      end

  ## Unit-Typed Parameters

  A parameter declared as `{:unit, unit_type}` accepts any value compatible
  with `unit_type` and is converted into it before being stored, so every
  reader sees the declared unit regardless of what the writer used:

      :ok = BB.Parameter.set(MyRobot, [:motion, :trim], ~u(0.26 radian))
      {:ok, ~u(14.8969 degree)} = BB.Parameter.get(MyRobot, [:motion, :trim])

  Bounds are checked against the value as written, so a `min`/`max` declared in
  one unit still rejects an out-of-range value given in another.

  ## Path-Based Identification

  Parameters are identified by hierarchical paths that match the PubSub
  convention:

  - `[:robot, :max_velocity]` - Robot-level parameter
  - `[:controller, :pid, :kp]` - Component parameter
  - `[:sensor, :imu, :sample_rate]` - Sensor configuration

  ## Usage

      # Read a parameter (fast, direct ETS access)
      {:ok, value} = BB.Parameter.get(MyRobot, [:motion, :max_speed])

      # Write a parameter (validated, publishes change)
      :ok = BB.Parameter.set(MyRobot, [:motion, :max_speed], 2.0)

      # Atomic batch update
      :ok = BB.Parameter.set_many(MyRobot, [
        {[:controller, :pid, :kp], 2.0},
        {[:controller, :pid, :ki], 0.2}
      ])

      # List parameters
      params = BB.Parameter.list(MyRobot, prefix: [:controller])

  ## Change Notifications

  Parameter changes are published via `BB.PubSub` with the `:param` prefix:

      BB.PubSub.subscribe(MyRobot, [:param, :controller, :pid])
      # Receives: {:bb, [:param, :controller, :pid, :kp], %BB.Message{}}

  ## Refusing a value

  A value that passes the parameter's declared schema may still be one a
  component can't use - a resolution a camera can't produce, a gain a servo's
  register won't hold. A component that takes the parameter through
  `param/1` refuses it by returning `{:error, reason}` from `handle_options/2`,
  and a value that fails the component's own `options_schema/0` is refused
  the same way, with the `Spark.Options.ValidationError` as the reason. The
  component keeps running on the options it had, and its server:

  - logs a warning carrying a `BB.Error.Invalid.Parameter.Rejected`;
  - emits `[:bb, :parameter, :rejected]` telemetry;
  - asks the runtime to publish `BB.Parameter.Rejected` on
    `[:param_rejected | path]` and to put the parameter back to the value the
    component kept - the one it is running on, through its options or its
    joint's transmission. That is not necessarily the value the change
    replaced: when several changes queue up behind each other, the component
    may never have taken it. The runtime persists that value and publishes it as a
    `BB.Parameter.Changed` with `source: :rejected`, so every other component
    and bridge sees the value go back.

  The runtime only puts the value back while the parameter still holds the
  refused one, so a newer `set/3` is never overwritten. A value that was
  itself put back is never put back again when it is refused: it is reported
  and left alone, so two components that disagree can't write it back and
  forth.

  Changes are applied asynchronously, so `set/3` has returned `:ok` long
  before a component refuses. Subscribe to `[:param_rejected]` to hear about
  every refusal, or to `[:param_rejected | path]` for one parameter:

      BB.PubSub.subscribe(MyRobot, [:param_rejected])
      # Receives: {:bb, [:param_rejected, :camera, :width], %BB.Message{
      #   payload: %BB.Parameter.Rejected{}}}

  A component should not refuse a change that makes its hardware safer, such
  as a lower speed or effort limit: refusing keeps the old, less safe value in
  force. It should stop instead, by returning `{:stop, reason}`.

  ### At start-up

  A component can also be started on a value it can't use - one persisted by
  the parameter store, set while it wasn't running, or written for different
  hardware. This applies to every start, not just the robot's: a component
  its supervisor restarts, which can happen while the robot is armed, falls
  back in the same way. Its `init/1` refuses by returning `{:error, reason}`, and a value
  failing its `options_schema/0` is refused the same way. Each refused
  parameter is reported as above, every one whose declared default differs
  from its value is put back to that default (persisted, and published with
  `source: :rejected`), and `init/1` is called once more with the defaults. If
  the defaults are refused too, or none of the refused parameters had a
  different default to go back to, the component stops as it would have
  before, and its supervisor restarts it or gives up.

  A refusal from `init/1` covers every parameter the component takes. A
  failed `options_schema/0` covers only the parameter behind the option it
  failed on, and a failure on an option no parameter sets stops the component
  straight away, leaving every parameter's value as it was.

  The parameters the robot's topology reads - those behind a joint's origin,
  axis, limits or dynamics, or a sensor's or actuator's transmission - are
  reported with the rest but never put back, whichever component refuses
  them: one taking a transmission parameter as an option is held to this
  just as the sensor or actuator with the transmission is. They shape the
  robot for every component, so putting one back would move what the others
  drive or measure, or the limits they are held to, armed or not. A component
  that refuses because of one of them therefore stops once the defaults of
  its other parameters are refused too.

  Going back to the defaults is not local to the component. The store holds
  one value per parameter, so every other component taking a parameter that
  is put back is changed to the default too, through its
  `handle_options/2`. And it can loosen a limit: if an operator stored a
  speed or effort limit below its declared default, and `init/1` refuses
  because of some other parameter, the component starts on the higher
  default and the store is changed to say so. Declare a parameter that limits
  the hardware with a conservative default.
  """

  alias BB.Robot.Runtime
  alias BB.Robot.State, as: RobotState

  @doc """
  Returns a compiled `Spark.Options` schema for this component's parameters.

  The schema defines parameter names, types, defaults, and constraints.
  """
  @callback param_schema() :: Spark.Options.t()

  @doc """
  Get a parameter value.

  Returns `{:ok, value}` if the parameter exists, `{:error, :not_found}` otherwise.

  This is a fast operation - it reads directly from ETS.

  ## Examples

      {:ok, 1.5} = BB.Parameter.get(MyRobot, [:motion, :max_speed])
      {:error, :not_found} = BB.Parameter.get(MyRobot, [:nonexistent])
  """
  @spec get(module(), [atom()]) :: {:ok, term()} | {:error, :not_found}
  def get(robot_module, path) when is_atom(robot_module) and is_list(path) do
    robot_state = get_robot_state(robot_module)
    RobotState.get_parameter(robot_state, path)
  end

  @doc """
  Get a parameter value, raising if not found.

  ## Examples

      1.5 = BB.Parameter.get!(MyRobot, [:motion, :max_speed])
  """
  @spec get!(module(), [atom()]) :: term()
  def get!(robot_module, path) do
    case get(robot_module, path) do
      {:ok, value} -> value
      {:error, :not_found} -> raise ArgumentError, "parameter not found: #{inspect(path)}"
    end
  end

  @doc """
  Set a parameter value.

  The value is validated against the registered schema (if any) before being
  stored. On success, a change notification is published via PubSub.

  Returns `:ok` on success, `{:error, reason}` on validation failure. `:ok`
  means the value was stored and published, not that every component has
  taken it: one that can't use it refuses it afterwards, and the runtime puts
  back the value that component is running on. See "Refusing a value" above.

  ## Examples

      :ok = BB.Parameter.set(MyRobot, [:motion, :max_speed], 2.0)
      {:error, reason} = BB.Parameter.set(MyRobot, [:motion, :max_speed], -1.0)
  """
  @spec set(module(), [atom()], term()) :: :ok | {:error, term()}
  def set(robot_module, path, value) when is_atom(robot_module) and is_list(path) do
    GenServer.call(Runtime.via(robot_module), {:set_parameter, path, value})
  end

  @doc """
  Set multiple parameters atomically.

  All parameters are validated before any are written. If any validation fails,
  no parameters are changed.

  Each parameter is published separately once written, and a component that
  refuses one has only that one put back, so a batch can end up partly
  reverted. See "Refusing a value" above.

  ## Examples

      :ok = BB.Parameter.set_many(MyRobot, [
        {[:controller, :pid, :kp], 2.0},
        {[:controller, :pid, :ki], 0.2}
      ])
  """
  @spec set_many(module(), [{[atom()], term()}]) :: :ok | {:error, [{[atom()], term()}]}
  def set_many(robot_module, params) when is_atom(robot_module) and is_list(params) do
    GenServer.call(Runtime.via(robot_module), {:set_parameters, params})
  end

  @doc """
  List all parameters, optionally filtered by path prefix.

  Returns a list of `{path, metadata}` tuples whose metadata carries the current
  `value`, the declared `type`, its `min`/`max` bounds (`nil` when unbounded),
  the `doc` and the `default`.

  ## Options

  - `:prefix` - Only return parameters under this path prefix (default: `[]`)

  ## Examples

      # All parameters
      params = BB.Parameter.list(MyRobot)

      # Parameters under [:controller]
      params = BB.Parameter.list(MyRobot, prefix: [:controller])
  """
  @spec list(module(), keyword()) :: [{[atom()], map()}]
  def list(robot_module, opts \\ []) when is_atom(robot_module) do
    prefix = Keyword.get(opts, :prefix, [])
    robot_state = get_robot_state(robot_module)
    RobotState.list_parameters(robot_state, prefix)
  end

  @doc """
  Register a component's parameters with the robot.

  Called by components during init to register their parameter schema.
  Parameters are initialised with default values from the schema.

  ## Examples

      def init(opts) do
        bb = Keyword.fetch!(opts, :bb)
        BB.Parameter.register(bb.robot, bb.path, __MODULE__)
        {:ok, %{bb: bb}}
      end
  """
  @spec register(module(), [atom()], module()) :: :ok | {:error, term()}
  def register(robot_module, path, component_module)
      when is_atom(robot_module) and is_list(path) and is_atom(component_module) do
    GenServer.call(Runtime.via(robot_module), {:register_parameters, path, component_module})
  end

  @doc """
  Check if a module implements the BB.Parameter behaviour.
  """
  @spec implements?(module()) :: boolean()
  def implements?(module) when is_atom(module) do
    function_exported?(module, :param_schema, 0)
  end

  # ===========================================================================
  # Remote Parameter Access (via bridges)
  # ===========================================================================

  @doc """
  List parameters available on a remote system via a bridge.

  Returns a list of parameter info from the remote (e.g., flight controller).
  The bridge must implement `list_remote/1`.

  ## Examples

      {:ok, params} = BB.Parameter.list_remote(MyRobot, :mavlink)
      # => [{id: "PITCH_RATE_P", value: 0.1, type: :float, doc: "..."}, ...]
  """
  @spec list_remote(module(), atom()) :: {:ok, [map()]} | {:error, term()}
  def list_remote(robot_module, bridge_name)
      when is_atom(robot_module) and is_atom(bridge_name) do
    GenServer.call(bridge_via(robot_module, bridge_name), :list_remote)
  end

  @doc """
  Get a parameter value from a remote system via a bridge.

  The bridge must implement `get_remote/2`.

  ## Examples

      {:ok, 0.15} = BB.Parameter.get_remote(MyRobot, :mavlink, "PITCH_RATE_P")
  """
  @spec get_remote(module(), atom(), BB.Bridge.param_id()) ::
          {:ok, term()} | {:error, term()}
  def get_remote(robot_module, bridge_name, param_id)
      when is_atom(robot_module) and is_atom(bridge_name) do
    GenServer.call(bridge_via(robot_module, bridge_name), {:get_remote, param_id})
  end

  @doc """
  Set a parameter value on a remote system via a bridge.

  The bridge must implement `set_remote/3`.

  ## Examples

      :ok = BB.Parameter.set_remote(MyRobot, :mavlink, "PITCH_RATE_P", 0.15)
  """
  @spec set_remote(module(), atom(), BB.Bridge.param_id(), term()) ::
          :ok | {:error, term()}
  def set_remote(robot_module, bridge_name, param_id, value)
      when is_atom(robot_module) and is_atom(bridge_name) do
    GenServer.call(bridge_via(robot_module, bridge_name), {:set_remote, param_id, value})
  end

  @doc """
  Subscribe to changes for a remote parameter via a bridge.

  When the remote parameter changes, the bridge publishes via `BB.PubSub`.
  The path structure is determined by the bridge implementation.

  The bridge must implement `subscribe_remote/2`.

  ## Examples

      :ok = BB.Parameter.subscribe_remote(MyRobot, :mavlink, "PITCH_RATE_P")
  """
  @spec subscribe_remote(module(), atom(), BB.Bridge.param_id()) ::
          :ok | {:error, term()}
  def subscribe_remote(robot_module, bridge_name, param_id)
      when is_atom(robot_module) and is_atom(bridge_name) do
    GenServer.call(bridge_via(robot_module, bridge_name), {:subscribe_remote, param_id})
  end

  defp get_robot_state(robot_module) do
    Runtime.get_robot_state(robot_module)
  end

  defp bridge_via(robot_module, bridge_name) do
    BB.Process.via(robot_module, bridge_name)
  end
end
