# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Telemetry do
  @moduledoc """
  Helpers for emitting `:telemetry` events.

  Every event BB emits, with its measurements and metadata, is listed in the
  [Telemetry Events reference](telemetry-events.md).
  """

  @doc """
  Wraps a function in a telemetry span.

  This is a convenience wrapper around `:telemetry.span/3` that handles
  the common pattern of extracting metadata from the result.

  ## Parameters

  - `event` - The event name prefix (e.g., `[:bb, :motion, :solve]`)
  - `metadata` - Initial metadata map
  - `fun` - Function to execute, should return `{result, stop_metadata}`.
    `:telemetry` does not carry the start metadata over to the `:stop`
    event, so merge it into `stop_metadata` for handlers to see it there

  ## Examples

      metadata = %{robot: :my_robot}

      BB.Telemetry.span([:bb, :motion, :solve], metadata, fn ->
        result = do_solve()
        {result, Map.merge(metadata, %{iterations: 10, residual: 0.001})}
      end)
  """
  @spec span([atom()], map(), (-> {any(), map()})) :: any()
  def span(event, metadata, fun) when is_list(event) and is_map(metadata) do
    :telemetry.span(event, metadata, fun)
  end

  @doc """
  Emits a telemetry event.

  Convenience wrapper around `:telemetry.execute/3`.

  ## Examples

      BB.Telemetry.emit([:bb, :custom, :event], %{count: 1}, %{robot: :my_robot})
  """
  @spec emit([atom()], map(), map()) :: :ok
  def emit(event, measurements, metadata) do
    :telemetry.execute(event, measurements, metadata)
  end
end
