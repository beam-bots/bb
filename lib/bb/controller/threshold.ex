# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Controller.Threshold do
  @moduledoc """
  Convenience wrapper around PatternMatch for threshold monitoring.

  Transforms threshold options into a PatternMatch configuration and
  delegates all message handling to PatternMatch.

  ## Options

  - `:topic` - PubSub topic path to subscribe to (required)
  - `:message_types` - Payload modules to receive (default: `[]`, every message
    under the topic)
  - `:field` - Field path to extract from message payload (required)
  - `:min` - Minimum acceptable value (at least one of min/max required; no
    greater than `:max`)
  - `:max` - Maximum acceptable value (at least one of min/max required)
  - `:allow_nil?` - Ignore a `nil` reading (default: `false`)
  - `:action` - Action to trigger when threshold exceeded (required)
  - `:cooldown_ms` - Minimum ms between triggers (default: 1000)

  ## Example

      controller :over_current, {BB.Controller.Threshold,
        topic: [:sensor, :dynamixel],
        message_types: [BB.Servo.Robotis.Message.ServoStatus],
        field: :current,
        max: 1.21,
        action: command(:disarm)
      }

  ## Missing readings

  A message whose payload has the field but holds `nil` there, such as a status
  message whose read failed, triggers the action. A threshold that can't see its
  reading can't tell whether the limit has been crossed. Set `allow_nil?: true`
  to ignore `nil` instead. While readings keep arriving `nil`, the action fires
  again on the first one after each `:cooldown_ms`, so a field the publisher
  never fills triggers for as long as it publishes.

  A message whose payload doesn't have the field at all is a different kind of
  message, and is ignored. `:message_types` makes that explicit.

  For a nested `:field`, a `nil` anywhere along the path counts as a `nil`
  reading, and a map that lacks the next key is ignored.

  ## Non-numeric readings

  A field that holds anything other than a number or `nil` - `:error`, a
  string, a list, a map - can't be checked against a limit. Either the publisher
  reports a failed read as something other than `nil`, or `:field` points at the
  wrong part of the message, such as `JointState`'s `:positions` list. Rather
  than compare it by term order, under which every non-number is above every
  number, the controller raises `BB.Error.Invalid.Reading` and crashes.

  The action does not fire. The controller's supervisor restarts it, so:

  - a one-off non-numeric reading costs a restart, and is otherwise lost;
  - readings that keep arriving non-numeric crash it again and again, until
    the restarts escalate through supervision and the robot latches `:error`.

  ## Parameters

  `:min`, `:max`, `:allow_nil?`, `:field` and `:cooldown_ms` follow a parameter
  they reference: the next reading after a change is checked against the new
  values. A `:min` or `:max` parameter must be a `:float`. `:topic`,
  `:message_types` and `:action` are fixed when the controller starts: no
  parameter type can hold a list or an action.

  A change that leaves `:min` above `:max` stops the controller with a
  `Spark.Options.ValidationError`, as does such a band at start. Its restarts
  fail on the same stored value, so the failure escalates until the robot
  latches `:error`. Fix the parameter, then `BB.Safety.force_disarm/1`.
  Giving the `min` parameter a range that lies entirely at or below the `max`
  parameter's rules it out. Otherwise, each change is checked on its own, so
  widen the band before narrowing it: to move it up, raise `max` before `min`;
  to move it down, lower `min` before `max`.
  """

  use BB.Controller,
    options_schema: [
      topic: [type: {:list, :atom}, required: true, doc: "PubSub topic path to subscribe to"],
      message_types: [
        type: {:list, :atom},
        default: [],
        doc: "Payload modules to receive; empty receives every message under the topic"
      ],
      field: [
        type: {:or, [:atom, {:list, :atom}]},
        required: true,
        doc: "Field path to extract from message payload"
      ],
      min: [type: :float, doc: "Minimum acceptable value; no greater than `max`"],
      max: [type: :float, doc: "Maximum acceptable value"],
      allow_nil?: [
        type: :boolean,
        default: false,
        doc:
          "Ignore a nil reading. When false, a field the message has but holds nil, such as a reading that failed, triggers the action"
      ],
      action: [
        type:
          {:or,
           [{:struct, BB.Controller.Action.Command}, {:struct, BB.Controller.Action.Callback}]},
        required: true,
        doc: "Action to trigger when threshold exceeded"
      ],
      cooldown_ms: [
        type: :non_neg_integer,
        default: 1000,
        doc: "Minimum milliseconds between triggers"
      ]
    ]

  alias BB.Controller.PatternMatch
  alias BB.Error.Invalid
  alias Spark.Options.ValidationError

  @impl BB.Controller
  def init(opts) do
    case pattern_match_opts(opts) do
      {:ok, pattern_opts} -> PatternMatch.init(pattern_opts)
      {:error, error} -> {:stop, error}
    end
  end

  @impl BB.Controller
  def handle_options(opts, state) do
    case pattern_match_opts(opts) do
      {:ok, pattern_opts} -> PatternMatch.handle_options(pattern_opts, state)
      {:error, error} -> {:stop, error}
    end
  end

  defdelegate handle_info(msg, state), to: PatternMatch

  @spec pattern_match_opts(keyword()) :: {:ok, keyword()} | {:error, ValidationError.t()}
  defp pattern_match_opts(opts) do
    with :ok <- validate_bounds(opts[:min], opts[:max]) do
      {:ok, Keyword.put(opts, :match, build_match_fn(opts))}
    end
  end

  # Spark validates each key on its own, so these cross-key rules are checked
  # here - as a `Spark.Options.ValidationError`, so a caller sees one kind of
  # option failure rather than two. `init/1` holds the same rules as
  # `handle_options/2`, so a restart can't accept a value the running controller
  # refused.
  defp validate_bounds(nil, nil) do
    {:error,
     ValidationError.exception(
       key: :min,
       value: nil,
       message: "BB.Controller.Threshold requires at least one of :min or :max"
     )}
  end

  defp validate_bounds(min, max) when is_number(min) and is_number(max) and min > max do
    {:error,
     ValidationError.exception(
       key: :min,
       value: min,
       message:
         "invalid value for :min option: #{inspect(min)} is above :max (#{inspect(max)}), " <>
           "so every reading would be out of range"
     )}
  end

  defp validate_bounds(_min, _max), do: :ok

  defp build_match_fn(opts) do
    controller = List.last(opts[:bb].path)
    field = opts[:field]
    path = List.wrap(field)
    min = opts[:min]
    max = opts[:max]
    allow_nil? = opts[:allow_nil?]

    fn msg ->
      case fetch_field(msg.payload, path) do
        {:ok, nil} ->
          not allow_nil?

        {:ok, value} when is_number(value) ->
          threshold_exceeded?(value, min, max)

        {:ok, value} ->
          raise Invalid.Reading, controller: controller, field: field, value: value

        :error ->
          false
      end
    end
  end

  defp fetch_field(value, []), do: {:ok, value}
  defp fetch_field(nil, [_ | _]), do: {:ok, nil}

  defp fetch_field(%{} = map, [key | rest]) do
    with {:ok, value} <- Map.fetch(map, key), do: fetch_field(value, rest)
  end

  defp fetch_field(_value, _path), do: :error

  defp threshold_exceeded?(value, min, max) do
    below_min? = if min, do: value < min, else: false
    above_max? = if max, do: value > max, else: false
    below_min? or above_max?
  end
end
