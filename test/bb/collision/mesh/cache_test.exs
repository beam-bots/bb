# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Collision.Mesh.CacheTest do
  # Synchronous because clearing empties the one shared table, which would
  # race the async tests that read and write it.
  use ExUnit.Case, async: false

  alias BB.Collision.Mesh
  alias BB.Collision.Mesh.Cache

  @table_name :bb_collision_mesh_cache

  test "an entry outlives the process that stored it" do
    key = {__MODULE__, make_ref()}
    {pid, monitor} = spawn_monitor(fn -> Cache.put(key, :value) end)
    assert_receive {:DOWN, ^monitor, :process, ^pid, :normal}

    assert Cache.fetch(key) == {:ok, :value}
    assert :ets.info(@table_name, :owner) == Process.whereis(Cache)
  end

  test "clear_cache/0 removes every cached entry" do
    key = {__MODULE__, make_ref()}
    :ok = Cache.put(key, :value)

    assert :ok = Mesh.clear_cache()

    assert Cache.fetch(key) == :miss
  end
end
