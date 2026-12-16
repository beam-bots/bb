# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Parameter.Rejected do
  @moduledoc """
  Payload type for a parameter value a component refused.

  A component refuses a value by returning `{:error, reason}` from
  `handle_options/2` or `init/1`, or when the value fails its
  `options_schema/0`. The runtime publishes this payload on
  `[:param_rejected | path]` and, unless the refused value was itself a revert,
  puts the parameter back to the value the component kept. See
  "Refusing a value" in `BB.Parameter`.

  It is published under `:param_rejected` rather than `:param` so that it
  never reaches a subscriber to `[:param | path]` that only expects
  `BB.Parameter.Changed`.

  ## Example

      BB.subscribe(MyRobot, [:param_rejected])

      # Receive:
      # {:bb, [:param_rejected, :motion, :max_speed],
      #  %BB.Message{payload: %BB.Parameter.Rejected{...}}}
  """

  defstruct [:path, :value, :component, :error]

  use BB.Message,
    schema: [
      path: [
        type: {:list, :atom},
        required: true,
        doc: "The parameter path whose value was refused"
      ],
      value: [
        type: :any,
        required: false,
        doc: "The refused value"
      ],
      component: [
        type: {:or, [{:list, :atom}, :atom]},
        required: true,
        doc: "The refusing component: its path in the robot, or its handler module for a command"
      ],
      error: [
        type: {:struct, BB.Error.Invalid.Parameter.Rejected},
        required: true,
        doc: "Why the value was refused"
      ]
    ]

  @type t :: %__MODULE__{
          path: [atom()],
          value: term(),
          component: [atom()] | module(),
          error: BB.Error.Invalid.Parameter.Rejected.t()
        }
end
