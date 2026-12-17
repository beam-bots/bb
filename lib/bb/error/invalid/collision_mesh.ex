# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Error.Invalid.CollisionMesh do
  @moduledoc """
  A collision mesh could not be loaded.

  Raised by collision checking when a `mesh` collision geometry's file is
  missing, unreadable, not an STL, malformed, or has no vertices. A
  malformed mesh is rejected rather than read in part, since any vertex left
  out could shrink its bounds. `filename` is the resolved path that was
  loaded and `reason` is the error `BB.Collision.Mesh.load_bounds/1`
  returned.

  `reason` is `{:no_application, robot_module}` when the filename is relative
  but the robot module doesn't belong to a loaded application, so there is
  no priv directory to resolve it against; `filename` is then the filename
  as declared.
  """
  use BB.Error, class: :invalid, fields: [:filename, :reason]

  @type t :: %__MODULE__{filename: String.t(), reason: term()}

  defimpl BB.Error.Severity do
    def severity(_), do: :error
  end

  def message(%{filename: filename, reason: {:no_application, robot_module}}) do
    "Could not resolve collision mesh #{inspect(filename)}: relative mesh filenames are " <>
      "resolved against the priv directory of the robot's application, and " <>
      "#{inspect(robot_module)} doesn't belong to a loaded application. " <>
      "Use an absolute filename."
  end

  def message(%{filename: filename, reason: reason}) do
    "Could not load collision mesh #{inspect(filename)}: #{inspect(reason)}"
  end
end
