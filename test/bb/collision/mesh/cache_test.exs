# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Collision.Mesh.CacheTest do
  use ExUnit.Case, async: true

  alias BB.Collision.Mesh
  alias BB.Collision.Mesh.Cache

  @fixtures_dir Path.join([__DIR__, "..", "..", "..", "fixtures"])

  test "an entry outlives the process that stored it" do
    key = {__MODULE__, make_ref()}
    {pid, monitor} = spawn_monitor(fn -> Cache.put(key, :value) end)
    assert_receive {:DOWN, ^monitor, :process, ^pid, :normal}

    assert Cache.fetch(key) == {:ok, :value}
  end

  test "processes loading the same mesh bounds at once all succeed" do
    path = Path.join(@fixtures_dir, "cube.stl")

    results =
      1..16
      |> Enum.map(fn _ -> Task.async(fn -> Mesh.load_bounds(path) end) end)
      |> Task.await_many()

    assert Enum.all?(results, &match?({:ok, _bounds}, &1))
  end
end
