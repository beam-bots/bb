# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Collision.Mesh.Cache do
  @moduledoc """
  Owns the ETS table `BB.Collision.Mesh` caches mesh bounds and priv
  directories in.

  Started under `BB.Application`, so the table exists before any collision
  check runs and outlives the processes that read and write it.
  """

  use GenServer

  @table_name :bb_collision_mesh_cache

  @doc """
  Starts the cache.
  """
  def start_link(opts \\ []) do
    GenServer.start_link(__MODULE__, opts, name: __MODULE__)
  end

  @doc """
  Removes every cached entry.
  """
  @spec clear() :: :ok
  def clear do
    :ets.delete_all_objects(@table_name)
    :ok
  end

  @doc """
  Fetches the value cached under `key`.

  Returns `{:ok, value}` if found, `:miss` if not.
  """
  @spec fetch(term()) :: {:ok, term()} | :miss
  def fetch(key) do
    case :ets.lookup(@table_name, key) do
      [{^key, value}] -> {:ok, value}
      [] -> :miss
    end
  end

  @doc """
  Caches `value` under `key`.
  """
  @spec put(term(), term()) :: :ok
  def put(key, value) do
    :ets.insert(@table_name, {key, value})
    :ok
  end

  @impl GenServer
  def init(_opts) do
    :ets.new(@table_name, [:named_table, :public, :set, read_concurrency: true])
    {:ok, %{}}
  end
end
