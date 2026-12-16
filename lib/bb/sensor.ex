# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Sensor do
  @moduledoc """
  Behaviour and API for sensors in the BB framework.

  This module serves two purposes:

  1. **Behaviour** - Defines callbacks for sensor implementations
  2. **API** - Provides functions for working with sensors

  ## Behaviour

  Sensors read from hardware or other sources and publish messages. They can
  be attached at the robot level, to links, or to joints.

  ## Usage

  The `use BB.Sensor` macro sets up your module as a sensor callback module.
  Your module is NOT a GenServer - the framework provides a wrapper GenServer
  (`BB.Sensor.Server`) that delegates to your callbacks.

  ### Required Callbacks

  - `init/1` - Initialise sensor state from resolved options

  ### Optional Callbacks

  - `disarm/1` - Make hardware safe (only for sensors with active hardware)
  - `estimator_source/0` - Where nested estimators take their inputs from,
    for a sensor that doesn't publish its readings on `BB.PubSub`
  - `handle_options/2` - React to parameter changes at runtime
  - `handle_call/3`, `handle_cast/2`, `handle_info/2` - Standard GenServer-style callbacks
  - `handle_continue/2`, `terminate/2` - Lifecycle callbacks
  - `options_schema/0` - Define accepted configuration options

  ### Options Schema

  If your sensor accepts configuration options, pass them via `:options_schema`:

      defmodule MyTemperatureSensor do
        use BB.Sensor,
          options_schema: [
            bus: [type: :string, required: true, doc: "I2C bus name"],
            address: [type: :integer, required: true, doc: "I2C device address"],
            poll_interval_ms: [type: :pos_integer, default: 1000, doc: "Poll interval"]
          ]

        @impl BB.Sensor
        def init(opts) do
          bus = Keyword.fetch!(opts, :bus)
          address = Keyword.fetch!(opts, :address)
          bb = Keyword.fetch!(opts, :bb)
          {:ok, %{bus: bus, address: address, bb: bb}}
        end
      end

  For sensors that don't need configuration, omit `:options_schema`:

      defmodule SimpleSensor do
        use BB.Sensor

        @impl BB.Sensor
        def init(opts) do
          {:ok, %{bb: opts[:bb]}}
        end
      end

  ### Parameter References

  Options can reference parameters for runtime-adjustable configuration:

      sensor :temp, {MyTempSensor, poll_interval: param([:sensors, :poll_rate])}

  When the parameter changes, `handle_options/2` is called with the new resolved
  options. Override it to update your state accordingly, or return
  `{:error, reason}` to refuse a value you can't use - see
  `c:handle_options/2`.

  ### Auto-injected Options

  The `:bb` option is automatically provided and should NOT be included in your
  `options_schema`. It contains `%{robot: module, path: [atom]}`.

  ### Safety Registration

  Most sensors don't require safety callbacks since they only read data.
  If your sensor controls hardware that needs to be disabled on disarm
  (e.g., a spinning LIDAR), implement the optional `disarm/1` callback and
  register with `BB.Safety.register/2` in `init/1`. Registration is not
  automatic: without it, `disarm/1` never runs. Pass the options `disarm/1`
  needs, since it is called without your process's state, possibly after it
  has crashed:

      defmodule MyHardwareSensor do
        use BB.Sensor

        @impl BB.Sensor
        def init(opts) do
          bb = Keyword.fetch!(opts, :bb)
          BB.Safety.register(__MODULE__, robot: bb.robot, path: bb.path, opts: [])
          {:ok, %{}}
        end

        @impl BB.Sensor
        def disarm(opts), do: stop_hardware(opts)
      end

  Arming checks that each running sensor implementing `disarm/1` has a
  registration at its own `bb.path`, and refuses with
  `BB.Error.Safety.DisarmNotRegistered` if one hasn't. It checks on every arm,
  after waiting for any unregistered sensor to finish `init/1` and
  `handle_continue/2`, so registering from either is fine. A sensor without
  `disarm/1` isn't checked.
  """

  # ----------------------------------------------------------------------------
  # Behaviour
  # ----------------------------------------------------------------------------

  @doc """
  Initialise sensor state from resolved options.

  Called with options after parameter references have been resolved.
  The `:bb` key contains `%{robot: module, path: [atom]}`.

  Return `{:ok, state}` or `{:ok, state, timeout_or_continue}` on success,
  `{:stop, reason}` to abort startup, or `:ignore` to skip this sensor.

  Return `{:error, reason}` to refuse the parameter values the options were
  resolved from, before touching any hardware. The refusal is reported as one
  from `c:handle_options/2` is, every option taken from a parameter is put
  back to the parameter's declared default, and `init/1` is called once more
  with the defaults. Parameters behind the joint's transmission are reported
  too but never put back, because the other components on the joint use
  them. The sensor stops if the defaults are refused too, or if none of its
  options' parameters had a different default to go back to. This happens on
  every start, including a restart while the robot is armed. Return
  `{:stop, reason}` for anything else, such as hardware that can't be
  reached. See "Refusing a value" in `BB.Parameter`.

  The defaults may be less conservative than the refused values - a higher
  speed or effort limit than the one stored - so give a parameter that limits
  the hardware a conservative default.
  """
  @callback init(opts :: keyword()) ::
              {:ok, state :: term()}
              | {:ok, state :: term(), timeout() | :hibernate | {:continue, term()}}
              | {:error, reason :: term()}
              | {:stop, reason :: term()}
              | :ignore

  @doc """
  Make the hardware safe.

  Called with the opts provided at registration. Must work without GenServer state.
  This callback is optional for sensors - only implement it if your sensor
  controls hardware that needs to be disabled on disarm (e.g., a spinning LIDAR).
  """
  @callback disarm(opts :: keyword()) :: :ok | {:error, term()}

  @doc """
  Handle parameter changes at runtime.

  Called when a referenced parameter changes. The `new_opts` contain all options
  with the updated parameter value(s) resolved.

  Return:

  - `{:ok, new_state}` to accept the new options.
  - `{:error, reason}` to refuse them. The sensor keeps running on its previous
    options and state, and the runtime puts the parameter back to the value
    the sensor kept and publishes `BB.Parameter.Rejected`. Leave the hardware
    exactly as it was: refusing after applying part of a change is a bug.
    Prefer a `BB.Error` for `reason`.
  - `{:stop, reason}` to shut down.

  Don't refuse a change that makes the hardware safer, such as a lower speed or
  effort limit: refusing keeps the old, less safe value in force. Stop instead.
  See "Refusing a value" in `BB.Parameter`.
  """
  @callback handle_options(new_opts :: keyword(), state :: term()) ::
              {:ok, new_state :: term()}
              | {:error, reason :: term()}
              | {:stop, reason :: term()}

  @doc """
  Handle synchronous calls.

  Same semantics as `c:GenServer.handle_call/3`.
  """
  @callback handle_call(request :: term(), from :: GenServer.from(), state :: term()) ::
              {:reply, reply :: term(), new_state :: term()}
              | {:reply, reply :: term(), new_state :: term(),
                 timeout() | :hibernate | {:continue, term()}}
              | {:noreply, new_state :: term()}
              | {:noreply, new_state :: term(), timeout() | :hibernate | {:continue, term()}}
              | {:stop, reason :: term(), new_state :: term()}
              | {:stop, reason :: term(), reply :: term(), new_state :: term()}

  @doc """
  Handle asynchronous casts.

  Same semantics as `c:GenServer.handle_cast/2`.
  """
  @callback handle_cast(request :: term(), state :: term()) ::
              {:noreply, new_state :: term()}
              | {:noreply, new_state :: term(), timeout() | :hibernate | {:continue, term()}}
              | {:stop, reason :: term(), new_state :: term()}

  @doc """
  Handle all other messages.

  Same semantics as `c:GenServer.handle_info/2`.
  """
  @callback handle_info(msg :: term(), state :: term()) ::
              {:noreply, new_state :: term()}
              | {:noreply, new_state :: term(), timeout() | :hibernate | {:continue, term()}}
              | {:stop, reason :: term(), new_state :: term()}

  @doc """
  Handle continue instructions.

  Same semantics as `c:GenServer.handle_continue/2`.
  """
  @callback handle_continue(continue_arg :: term(), state :: term()) ::
              {:noreply, new_state :: term()}
              | {:noreply, new_state :: term(), timeout() | :hibernate | {:continue, term()}}
              | {:stop, reason :: term(), new_state :: term()}

  @doc """
  Clean up before termination.

  Same semantics as `c:GenServer.terminate/2`.
  """
  @callback terminate(reason :: term(), state :: term()) :: term()

  @doc """
  Returns the options schema for this sensor.

  The schema should NOT include the `:bb` option - it is auto-injected.
  If this callback is not implemented, the module cannot accept options
  in the DSL (must be used as a bare module).
  """
  @callback options_schema() :: Spark.Options.t()

  @doc """
  Where estimators nested inside this sensor take their inputs from.

  Return a `BB.Estimator.Source` module, or `{module, args}` to have `args`
  passed to its `c:BB.Estimator.Source.subscribe/3`. A sensor that doesn't
  define this publishes its readings on `BB.PubSub`, and its estimators
  receive them through `BB.Estimator.Source.PubSub`.
  """
  @callback estimator_source() :: module() | {module(), keyword()}

  @optional_callbacks [
    disarm: 1,
    estimator_source: 0,
    handle_options: 2,
    handle_call: 3,
    handle_cast: 2,
    handle_info: 2,
    handle_continue: 2,
    terminate: 2
  ]

  alias BB.Component.OptionsSchema

  @doc false
  defmacro __using__(opts) do
    schema_opts = opts[:options_schema]

    quote do
      @behaviour BB.Sensor

      # Default implementations - all overridable
      @impl BB.Sensor
      def handle_options(_new_opts, state), do: {:ok, state}

      @impl BB.Sensor
      def handle_call(_request, _from, state), do: {:reply, {:error, :not_implemented}, state}

      @impl BB.Sensor
      def handle_cast(_request, state), do: {:noreply, state}

      @impl BB.Sensor
      def handle_info(_msg, state), do: {:noreply, state}

      @impl BB.Sensor
      def handle_continue(_continue_arg, state), do: {:noreply, state}

      @impl BB.Sensor
      def terminate(_reason, _state), do: :ok

      defoverridable handle_options: 2,
                     handle_call: 3,
                     handle_cast: 2,
                     handle_info: 2,
                     handle_continue: 2,
                     terminate: 2

      unquote(OptionsSchema.inject(BB.Sensor, schema_opts))
    end
  end

  # ----------------------------------------------------------------------------
  # Outbound publishing
  # ----------------------------------------------------------------------------

  alias BB.Message
  alias BB.Message.Sensor.JointState
  alias BB.Transmission
  alias BB.Transmission.Resolver, as: TransmissionResolver

  @doc """
  Translate a sensor-space outbound message into joint-space using the
  transmission of the sensor at `sensor_path`.

  Convenient for sensor drivers that build a message in their own
  coordinate space and then publish it on a topic of their own choosing.
  Performs a fresh transmission resolution against the current parameter
  store on every call, so it stays correct across runtime parameter
  changes without the caller needing to subscribe.

  Returns the message unchanged when the sensor has no transmission
  (i.e. it isn't joint-attached, or its transmission block is absent).
  """
  @spec to_joint_space(module(), [atom()], Message.t()) :: Message.t()
  def to_joint_space(robot, sensor_path, %Message{} = sensor_message) do
    sensor_name = List.last(sensor_path)
    transmission = TransmissionResolver.resolve(robot, :sensor, sensor_name)
    Transmission.unapply_to_payload(sensor_message, transmission)
  end

  @doc """
  Publish a single-joint `JointState` message for the sensor at
  `sensor_path`, converting the supplied sensor-space values into
  joint-space before publishing.

  `path` is the sensor's full path (i.e. the `:bb.path` injected into
  driver opts). `opts` is the keyword list accepted by
  `BB.Message.Sensor.JointState`'s schema, with `:positions`,
  `:velocities`, and `:efforts` in the sensor's own coordinate space.

  The published message goes to `[:sensor | path]`. The frame_id is the
  joint name above the sensor (when joint-attached) or the sensor name
  itself (otherwise).
  """
  @spec publish_joint_state(module(), [atom()], keyword()) :: :ok
  def publish_joint_state(robot, path, opts) do
    sensor_name = List.last(path)
    frame_id = frame_id_for_sensor(robot, sensor_name)

    opts =
      opts
      |> Keyword.put_new(:names, [frame_id])

    {:ok, sensor_message} = Message.new(JointState, frame_id, opts)
    joint_message = to_joint_space(robot, path, sensor_message)
    BB.publish(robot, [:sensor | path], joint_message)
  end

  defp frame_id_for_sensor(robot, sensor_name) do
    case Map.get(robot.robot().sensors, sensor_name) do
      %{attached_to: {:joint, joint_name}} -> joint_name
      _ -> sensor_name
    end
  end
end
