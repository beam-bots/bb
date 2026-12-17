# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Controller.PatternMatch do
  @moduledoc """
  Controller that triggers an action when a message matches a predicate.

  This is the base reactive controller implementation. Other reactive controllers
  like `BB.Controller.Threshold` are convenience wrappers around this module.

  ## Options

  - `:topic` - PubSub topic path to subscribe to (required)
  - `:message_types` - Payload modules to receive (default: `[]`, every message
    under the topic)
  - `:match` - Predicate taking the message and returning a boolean (required)
  - `:action` - Action to trigger on match (required)
  - `:cooldown_ms` - Minimum ms between triggers (default: 1000)

  ## Example

      controller :collision, {BB.Controller.PatternMatch,
        topic: [:sensor, :proximity],
        message_types: [MyRobot.Message.Proximity],
        match: fn msg -> msg.payload.distance < 0.05 end,
        action: command(:disarm)
      }

  The predicate is handed every message published under `:topic`, unless
  `:message_types` narrows it. A topic often carries more than one payload type,
  such as a servo's `JointState` and status message at the same joint path, and
  a predicate that reads a field one of them lacks raises and crashes the
  controller.

  ## Parameters

  `:cooldown_ms` follows a parameter it references. A change counts from the
  last trigger, not from the change. `:topic`, `:message_types`, `:match` and
  `:action` are fixed when the controller starts: no parameter type can hold a
  list, a function or an action.
  """

  use BB.Controller,
    options_schema: [
      topic: [type: {:list, :atom}, required: true, doc: "PubSub topic path to subscribe to"],
      message_types: [
        type: {:list, :atom},
        default: [],
        doc: "Payload modules to receive; empty receives every message under the topic"
      ],
      match: [
        type: {:fun, 1},
        required: true,
        doc: "Predicate taking the message and returning a boolean"
      ],
      action: [
        type:
          {:or,
           [{:struct, BB.Controller.Action.Command}, {:struct, BB.Controller.Action.Callback}]},
        required: true,
        doc: "Action to trigger on match"
      ],
      cooldown_ms: [
        type: :non_neg_integer,
        default: 1000,
        doc: "Minimum milliseconds between triggers"
      ]
    ]

  alias BB.Controller.Action
  alias BB.Controller.Action.{Callback, Command, Context}
  alias BB.Robot.Runtime

  @impl BB.Controller
  def init(opts) do
    bb = Keyword.fetch!(opts, :bb)
    BB.subscribe(bb.robot, opts[:topic], message_types: Keyword.get(opts, :message_types, []))

    {:ok,
     %{
       opts: opts,
       last_triggered: :never
     }}
  end

  @impl BB.Controller
  def handle_info({:bb, _path, %BB.Message{} = msg}, state) do
    opts = state.opts

    if opts[:match].(msg) and cooldown_elapsed?(state) do
      context = build_context(opts)
      Action.execute(opts[:action], msg, context)
      {:noreply, %{state | last_triggered: System.monotonic_time(:millisecond)}}
    else
      {:noreply, state}
    end
  end

  def handle_info(_msg, state), do: {:noreply, state}

  @impl BB.Controller
  def handle_options(new_opts, state), do: {:ok, %{state | opts: new_opts}}

  defp cooldown_elapsed?(%{last_triggered: :never}), do: true

  defp cooldown_elapsed?(state) do
    now = System.monotonic_time(:millisecond)
    now - state.last_triggered >= state.opts[:cooldown_ms]
  end

  defp build_context(opts) do
    bb = opts[:bb]

    %Context{
      robot_module: bb.robot,
      robot: bb.robot.robot(),
      robot_state: robot_state(opts[:action], bb.robot),
      controller_name: bb.path |> List.last()
    }
  end

  # Only a callback reads the robot's state, so only a callback waits on the
  # runtime for it. A `command(:disarm)` must get through while the runtime is
  # busy or stuck, which is what its fallback to the safety controller is for.
  defp robot_state(%Callback{}, robot), do: Runtime.state(robot)
  defp robot_state(%Command{}, _robot), do: nil
end
