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
  - `:min` - Minimum acceptable value (at least one of min/max required)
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
      min: [type: :float, doc: "Minimum acceptable value"],
      max: [type: :float, doc: "Maximum acceptable value"],
      allow_nil?: [
        type: :boolean,
        default: false,
        doc:
          "Ignore a nil reading. When false, a field the message has but holds nil, such as a reading that failed, triggers the action"
      ],
      action: [type: :any, required: true, doc: "Action to trigger when threshold exceeded"],
      cooldown_ms: [
        type: :non_neg_integer,
        default: 1000,
        doc: "Minimum milliseconds between triggers"
      ]
    ]

  alias BB.Controller.PatternMatch
  alias BB.Error.Invalid

  @impl BB.Controller
  def init(opts) do
    min = opts[:min]
    max = opts[:max]

    unless min || max do
      raise ArgumentError, "BB.Controller.Threshold requires at least one of :min or :max"
    end

    pattern_opts = Keyword.put(opts, :match, build_match_fn(opts))

    PatternMatch.init(pattern_opts)
  end

  defdelegate handle_info(msg, state), to: PatternMatch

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
