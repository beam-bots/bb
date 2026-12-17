# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Message do
  @moduledoc """
  Message envelope and behaviour for payload types.

  Messages in BB are wrapped in a standard envelope containing timing,
  coordinate frame, and payload data.

  The `:robot` field identifies the publishing robot module and is filled
  in automatically by `BB.PubSub.publish/3` just before dispatch. It is
  `nil` on freshly-constructed messages that have not yet been published,
  and lets subscribers that listen to more than one robot attribute each
  delivered message to its source.

  The `:arm_epoch` field carries the robot's arm epoch as it stood when the
  message was sent, and is `nil` on everything else. `BB.Actuator`'s send
  functions stamp it — deliberately at send time rather than in `new/3`, so a
  command built while disarmed and sent after arming carries the epoch it was
  actually sent under. `BB.Actuator.Server` refuses a command whose epoch is
  missing or belongs to an earlier arming session, which is what stops a
  command outliving the arming session that authorised it. See
  `BB.Safety.epoch/1`.

  ## Usage

  Use the `use BB.Message` macro to define a payload type:

      defmodule MyPayload do
        defstruct [:value]

        use BB.Message,
          schema: [
            value: [type: :float, required: true]
          ]
      end

      {:ok, msg} = MyPayload.new(:base_link, value: 1.5)
      msg = MyPayload.new!(:base_link, value: 1.5)

  The macro will:
  - Validate struct fields match schema keys at compile time
  - Implement the `schema/0` callback
  - Generate `new/2` and `new!/2` helpers, which call `new/4` and `new!/4`

  Note: `defstruct` must be defined before `use BB.Message`.

  ## Checks across fields

  A schema validates each field on its own. A payload whose fields constrain
  one another - a buffer whose size follows from its dimensions, say - also
  implements `c:validate/1`, which `new/4` calls with the built payload, so
  the check holds however the message is constructed.

  ## When the reading was taken

  `new/4` stamps the envelope with the time it is called. A sensor that knows
  when its reading was actually taken - a hardware timestamp, or a frame that
  spent time in a pipe before it could be parsed - passes `:monotonic_time`
  and `:wall_time` instead, since those are what consumers measure age and
  latency against.
  """

  defstruct [:monotonic_time, :wall_time, :node, :frame_id, :payload, :robot, :arm_epoch]

  @type t :: %__MODULE__{
          monotonic_time: integer(),
          wall_time: integer(),
          node: node(),
          frame_id: atom(),
          payload: struct(),
          robot: module() | nil,
          arm_epoch: BB.Safety.Controller.epoch() | nil
        }

  @doc "Returns a compiled Spark.Options schema for this payload type"
  @callback schema() :: Spark.Options.t()

  @doc """
  Check a payload's fields against one another, once each has passed the
  schema. Return an exception on failure, as the schema does.
  """
  @callback validate(payload :: struct()) :: :ok | {:error, Exception.t()}

  @optional_callbacks validate: 1

  @envelope_schema Spark.Options.new!(
                     monotonic_time: [
                       type: :integer,
                       doc:
                         "When the reading was taken, from `System.monotonic_time(:nanosecond)`. Defaults to now."
                     ],
                     wall_time: [
                       type: :integer,
                       doc:
                         "When the reading was taken, from `System.system_time(:nanosecond)`. Defaults to now."
                     ]
                   )

  @doc false
  defmacro __using__(opts) do
    schema_opts = opts[:schema] || raise ArgumentError, "schema option is required"

    quote do
      @behaviour BB.Message

      @__bb_message_schema Spark.Options.new!(unquote(schema_opts))

      @impl BB.Message
      def schema, do: @__bb_message_schema

      @spec new(atom(), keyword()) :: {:ok, BB.Message.t()} | {:error, term()}
      def new(frame_id, attrs) when is_atom(frame_id) and is_list(attrs) do
        BB.Message.new(__MODULE__, frame_id, attrs)
      end

      @spec new!(atom(), keyword()) :: BB.Message.t()
      def new!(frame_id, attrs) when is_atom(frame_id) and is_list(attrs) do
        BB.Message.new!(__MODULE__, frame_id, attrs)
      end
    end
  end

  @doc """
  Create a new message with validated payload.

  Validates the attributes against the payload module's schema, and with
  its `c:validate/1` if it has one, then wraps the resulting struct in a
  message envelope. The envelope is stamped with the local node name, and
  with the current monotonic and wall-clock times unless `opts` says when
  the reading was taken, so messages remain interpretable across nodes and
  after recording.

  ## Options

  #{Spark.Options.docs(@envelope_schema)}

  ## Examples

      alias BB.Message.Geometry.Pose
      alias BB.Math.Transform

      {:ok, msg} = BB.Message.new(Pose, :end_effector, [
        transform: Transform.identity()
      ])
  """
  @spec new(module(), atom(), keyword(), keyword()) :: {:ok, t()} | {:error, term()}
  def new(payload_module, frame_id, attrs, opts \\ [])
      when is_atom(payload_module) and is_atom(frame_id) and is_list(attrs) and is_list(opts) do
    with {:ok, opts} <- Spark.Options.validate(opts, @envelope_schema),
         {:ok, validated} <- Spark.Options.validate(attrs, payload_module.schema()),
         payload = struct(payload_module, validated),
         :ok <- validate_payload(payload_module, payload) do
      {:ok,
       %__MODULE__{
         monotonic_time: Keyword.get_lazy(opts, :monotonic_time, &monotonic_now/0),
         wall_time: Keyword.get_lazy(opts, :wall_time, &wall_now/0),
         node: Node.self(),
         frame_id: frame_id,
         payload: payload
       }}
    end
  end

  @doc """
  Like `new/4` but raises on validation error.

  ## Examples

      msg = BB.Message.new!(Pose, :end_effector, [
        transform: Transform.identity()
      ])
  """
  @spec new!(module(), atom(), keyword(), keyword()) :: t()
  def new!(payload_module, frame_id, attrs, opts \\ []) do
    case new(payload_module, frame_id, attrs, opts) do
      {:ok, msg} -> msg
      {:error, err} -> raise err
    end
  end

  @doc """
  Get the payload schema from a message.

  ## Examples

      BB.Message.schema(msg)  #=> %Spark.Options{...}
  """
  @spec schema(t()) :: Spark.Options.t()
  def schema(%__MODULE__{payload: payload}), do: payload.__struct__.schema()

  defp validate_payload(payload_module, payload) do
    if function_exported?(payload_module, :validate, 1),
      do: payload_module.validate(payload),
      else: :ok
  end

  defp monotonic_now, do: System.monotonic_time(:nanosecond)
  defp wall_now, do: System.system_time(:nanosecond)
end
