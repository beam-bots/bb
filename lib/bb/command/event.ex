# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Command.Event do
  @moduledoc """
  Payload type for command execution events.

  Published to `[:command, command_name, execution_id]` path during command lifecycle.

  Every command that starts publishes `:started`, then exactly one of:

  - `:succeeded` - it finished with `{:ok, result}` or `{:ok, result, opts}`;
    `data.result` holds the result.
  - `:failed` - it finished with `{:error, reason}`, crashed or was killed;
    `data.reason` holds the reason. A command stopped with
    `BB.Command.cancel/1,2` reports whatever its `result/1` returns, so it
    publishes one of these two.
  - `:cancelled` - the runtime dropped it, because another command's `cancel`
    option or a disarm replaced it, and it has since stopped. It is published
    once the command's process has gone, not when it is dropped, so a
    command's `:cancelled` can arrive after the `:started` of the command that
    replaced it. `data.reason` holds the process's exit reason:
    `{:shutdown, :cancelled}` for a `cancel` option, `{:shutdown, :disarmed}`
    for a disarm, `:killed` if it didn't stop within the robot's
    `:cancel_timeout`, or the reason it finished with if it finished by itself
    first.
  """

  defstruct [:status, :data]

  use BB.Message,
    schema: [
      status: [
        type: {:in, [:started, :succeeded, :failed, :cancelled]},
        required: true,
        doc: "The command execution status"
      ],
      data: [
        type: :map,
        default: %{},
        doc: "Additional data associated with the event"
      ]
    ]

  @type status :: :started | :succeeded | :failed | :cancelled

  @type t :: %__MODULE__{
          status: status(),
          data: map()
        }
end
