# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Robot.CommandInfo do
  @moduledoc """
  Information about a currently executing command.

  The runtime keeps this for admission control and preemption. Introspection
  goes through `BB.Command.list/1`, which reads the robot's registry.

  A disarm command records the arming it is ending (`BB.Safety.epoch/1` when
  it started) and, if it moved the robot into its pre-disarm state, the state
  the robot was in before.
  """

  defstruct [:name, :pid, :ref, :category, :resume_state, ending_arming: :error]

  @type t :: %__MODULE__{
          name: atom(),
          pid: pid(),
          ref: reference(),
          category: atom(),
          ending_arming: {:ok, BB.Safety.Controller.epoch()} | :error,
          resume_state: atom() | nil
        }
end
