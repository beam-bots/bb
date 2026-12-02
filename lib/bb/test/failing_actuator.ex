# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Test.FailingActuator do
  @moduledoc """
  Test double: an actuator whose `disarm/1` fails in a chosen way.

  It registers with `BB.Safety` at init, and `fail_mode:` picks what its
  `disarm/1` does:

  - `:error` - returns `{:error, :hardware_failure}`.
  - `:raise` - raises.
  - `:throw` - throws `:hardware_timeout`.
  - `:gated` - sends `{:disarming, pid}` to the process stored under
    `{BB.Test.FailingActuator, robot}` in `:persistent_term`, then waits for
    that process to send `pid` `:release` before succeeding. A test can then
    hold a disarm open without guessing how long it takes. The gate also opens
    if that process exits, so the disarm that runs when the robot is stopped
    after its test has finished does not hold up the safety controller.
  - anything else, or nothing - succeeds.

  Commands are accepted and ignored.
  """
  use BB.Actuator, options_schema: [fail_mode: [type: :atom, required: false]]

  @impl BB.Actuator
  def capabilities(_opts), do: [:position_feedback]

  @impl BB.Actuator
  def disarm(opts) do
    case opts[:fail_mode] do
      :error -> {:error, :hardware_failure}
      :raise -> raise "Hardware communication failed"
      :throw -> throw(:hardware_timeout)
      :gated -> await_release(opts[:robot])
      _ -> :ok
    end
  end

  @impl BB.Actuator
  def init(opts) do
    bb = Keyword.fetch!(opts, :bb)

    BB.Safety.register(__MODULE__,
      robot: bb.robot,
      path: bb.path,
      opts: [fail_mode: opts[:fail_mode], robot: bb.robot]
    )

    {:ok, %{}}
  end

  @impl BB.Actuator
  def handle_command(_message, state), do: {:noreply, state}

  defp await_release(robot) do
    holder = :persistent_term.get({__MODULE__, robot})
    holder_ref = Process.monitor(holder)
    send(holder, {:disarming, self()})

    receive do
      :release -> :ok
      {:DOWN, ^holder_ref, :process, ^holder, _reason} -> :ok
    end
  end
end
