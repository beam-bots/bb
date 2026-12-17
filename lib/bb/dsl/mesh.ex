# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Dsl.Mesh do
  @moduledoc """
  A 3D model (mesh)
  """
  defstruct __identifier__: nil,
            __spark_metadata__: nil,
            filename: nil,
            scale: 1

  alias Spark.Dsl.Entity

  @type t :: %__MODULE__{
          __identifier__: any,
          __spark_metadata__: Entity.spark_meta(),
          filename: String.t(),
          scale: number
        }

  @doc "Validate a mesh scale (any number but zero, which collapses the mesh to a point)"
  @spec validate_scale(any) :: {:ok, number} | {:error, String.t()}
  def validate_scale(scale) when scale == 0, do: {:error, "A mesh scale can't be zero"}
  def validate_scale(scale) when is_number(scale), do: {:ok, scale}

  def validate_scale(scale),
    do: {:error, "Expected a number for mesh scale, got: #{inspect(scale)}"}
end
