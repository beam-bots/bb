# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Robot.CommandInfo do
  @moduledoc """
  Information about a currently executing command.

  The runtime keeps this for admission control and preemption. Introspection
  goes through `BB.Command.list/1`, which reads the robot's registry.

  A disarm command records the arming it is ending (`BB.Safety.epoch/1` when
  it started), and a command started as part of a disarm's pre-disarm work is
  marked as such.
  """

  defstruct [:name, :pid, :ref, :category, ending_arming: :error, disarm_work?: false]

  @type t :: %__MODULE__{
          name: atom(),
          pid: pid(),
          ref: reference(),
          category: atom(),
          ending_arming: {:ok, BB.Safety.Controller.epoch()} | :error,
          disarm_work?: boolean()
        }
end
