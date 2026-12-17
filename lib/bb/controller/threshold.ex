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
  - `:field` - Field path to extract from message payload (required; not `nil`
    or empty)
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
  reading, and a map that lacks the next key is ignored. Anything else along
  the path that isn't a map is a non-numeric reading.

  ## Non-numeric readings

  A field that holds anything other than a number or `nil` - `:error`, a
  string, a list, a map - can't be checked against a limit, and nor can a
  nested `:field` whose path runs through something other than a map or `nil`,
  such as `supply: :error` for `field: [:supply, :voltage]`. Either the publisher
  reports a failed read as something other than `nil`, or `:field` points at the
  wrong part of the message, such as `JointState`'s `:positions` list. Rather
  than compare it by term order, under which every non-number is above every
  number, the controller fires its action as a trip would, subject to
  `:cooldown_ms`, then raises `BB.Error.Invalid.Reading` and crashes. A
  `command(:disarm)` action has started disarming the robot before the
  controller goes down, and carries on without it.

  The controller's supervisor restarts it, so:

  - a one-off non-numeric reading trips the action once and costs a restart;
  - the restart forgets the last trigger, so the cooldown starts again;
  - readings that keep arriving non-numeric fire the action and crash it again
    and again, until the restarts escalate through supervision and the robot
    latches `:error`.

  ## Parameters

  `:min`, `:max`, `:allow_nil?`, `:field` and `:cooldown_ms` follow a parameter
  they reference: the next reading after a change is checked against the new
  values. A `:min` or `:max` parameter must be a `:float`. `:topic`,
  `:message_types` and `:action` are fixed when the controller starts: no
  parameter type can hold a list or an action.

  A change that leaves `:min` above `:max` is refused with a
  `Spark.Options.ValidationError`: the controller keeps checking against the
  band it had, and the parameter is put back (see "Refusing a value" in
  `BB.Parameter`). Such a band at start stops the controller, and its restarts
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
        doc: "Field path to extract from message payload; not `nil` or empty"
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
      {:error, _error} = refused -> refused
    end
  end

  # The action runs before the raise, so a reading that can't be checked still
  # gets the safety response a trip would, rather than none while the
  # controller restarts.
  @impl BB.Controller
  def handle_info({:bb, _path, %BB.Message{} = msg} = info, state) do
    reply = PatternMatch.handle_info(info, state)
    raise_unless_checkable!(msg, state.opts)
    reply
  end

  def handle_info(msg, state), do: PatternMatch.handle_info(msg, state)

  @spec pattern_match_opts(keyword()) :: {:ok, keyword()} | {:error, ValidationError.t()}
  defp pattern_match_opts(opts) do
    with :ok <- validate_field(opts[:field]),
         :ok <- validate_bounds(opts[:min], opts[:max]) do
      {:ok, Keyword.put(opts, :match, build_match_fn(opts))}
    end
  end

  # The schema's `:atom` admits `nil`, and its list admits `[]`. Either would
  # make the whole payload the reading, which trips and crashes on every
  # message.
  defp validate_field(field) when field in [nil, []] do
    {:error,
     ValidationError.exception(
       key: :field,
       value: field,
       message:
         "invalid value for :field option: expected a field name or a non-empty path, " <>
           "got: #{inspect(field)}"
     )}
  end

  defp validate_field(_field), do: :ok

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
    path = List.wrap(opts[:field])
    min = opts[:min]
    max = opts[:max]
    allow_nil? = opts[:allow_nil?]

    fn msg ->
      case classify_reading(msg.payload, path) do
        :missing -> false
        nil -> not allow_nil?
        {:number, value} -> threshold_exceeded?(value, min, max)
        {:not_a_number, _value} -> true
      end
    end
  end

  # The match function and this share `classify_reading/2` so the action and the
  # crash can't disagree about which readings are non-numeric.
  defp raise_unless_checkable!(msg, opts) do
    field = opts[:field]

    case classify_reading(msg.payload, List.wrap(field)) do
      {:not_a_number, value} ->
        raise Invalid.Reading,
          controller: List.last(opts[:bb].path),
          field: field,
          value: value

      _checkable_or_missing ->
        :ok
    end
  end

  defp classify_reading(payload, path) do
    case fetch_field(payload, path) do
      :error -> :missing
      {:ok, nil} -> nil
      {:ok, value} when is_number(value) -> {:number, value}
      {:ok, value} -> {:not_a_number, value}
      {:not_traversable, value} -> {:not_a_number, value}
    end
  end

  defp fetch_field(value, []), do: {:ok, value}
  defp fetch_field(nil, [_ | _]), do: {:ok, nil}

  defp fetch_field(%{} = map, [key | rest]) do
    with {:ok, value} <- Map.fetch(map, key), do: fetch_field(value, rest)
  end

  defp fetch_field(value, [_ | _]), do: {:not_traversable, value}

  defp threshold_exceeded?(value, min, max) do
    below_min? = if min, do: value < min, else: false
    above_max? = if max, do: value > max, else: false
    below_min? or above_max?
  end
end
