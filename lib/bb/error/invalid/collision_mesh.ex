# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Error.Invalid.CollisionMesh do
  @moduledoc """
  A collision mesh could not be loaded.

  Raised by collision checking when a `mesh` collision geometry's file is
  missing, unreadable, not an STL, or has no vertices. `reason` is the error
  `BB.Collision.Mesh.load_bounds/1` returned.
  """
  use BB.Error, class: :invalid, fields: [:filename, :reason]

  @type t :: %__MODULE__{filename: String.t(), reason: term()}

  defimpl BB.Error.Severity do
    def severity(_), do: :error
  end

  def message(%{filename: filename, reason: reason}) do
    "Could not load collision mesh #{inspect(filename)} " <>
      "(resolved to #{Path.expand(filename)}): #{inspect(reason)}"
  end
end
