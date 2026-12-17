# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Collision.MeshTest do
  use ExUnit.Case, async: true

  alias BB.Collision.Mesh
  alias BB.Collision.Mesh.Cache
  alias BB.Math.Vec3

  @fixtures_dir Path.join([__DIR__, "..", "..", "fixtures"])

  describe "load_bounds/1" do
    test "loads ASCII STL file" do
      path = Path.join(@fixtures_dir, "cube.stl")
      assert {:ok, bounds} = Mesh.load_bounds(path)

      {min_pt, max_pt} = bounds.aabb
      assert_in_delta Vec3.x(min_pt), 0.0, 0.001
      assert_in_delta Vec3.y(min_pt), 0.0, 0.001
      assert_in_delta Vec3.z(min_pt), 0.0, 0.001
      assert_in_delta Vec3.x(max_pt), 1.0, 0.001
      assert_in_delta Vec3.y(max_pt), 1.0, 0.001
      assert_in_delta Vec3.z(max_pt), 1.0, 0.001
    end

    test "computes bounding sphere" do
      path = Path.join(@fixtures_dir, "cube.stl")
      assert {:ok, bounds} = Mesh.load_bounds(path)

      {centre, radius} = bounds.bounding_sphere

      # Centre should be at (0.5, 0.5, 0.5)
      assert_in_delta Vec3.x(centre), 0.5, 0.001
      assert_in_delta Vec3.y(centre), 0.5, 0.001
      assert_in_delta Vec3.z(centre), 0.5, 0.001

      # Radius should be distance from centre to corner: sqrt(0.5^2 * 3) ≈ 0.866
      expected_radius = :math.sqrt(0.75)
      assert_in_delta radius, expected_radius, 0.001
    end

    test "caches results" do
      path = Path.join(@fixtures_dir, "cube.stl")

      # First load
      {:ok, bounds1} = Mesh.load_bounds(path)

      # Second load should return same result (from cache)
      {:ok, bounds2} = Mesh.load_bounds(path)

      assert bounds1 == bounds2
    end

    test "returns error for non-existent file" do
      assert {:error, {:file_stat_error, :enoent}} = Mesh.load_bounds("/nonexistent/file.stl")
    end

    @tag :tmp_dir
    test "loads a file rewritten within the same second again", %{tmp_dir: tmp_dir} do
      path = write_ascii_stl(tmp_dir, [{0, 0, 0}, {1, 0, 0}, {0, 1, 0}], "small")
      mtime = File.stat!(path, time: :posix).mtime
      assert {:ok, %{aabb: {_min_pt, small_max}}} = Mesh.load_bounds(path)

      larger = write_ascii_stl(tmp_dir, [{0, 0, 0}, {10, 0, 0}, {0, 10, 0}], "large")
      File.write!(path, File.read!(larger))
      File.touch!(path, mtime)

      assert {:ok, %{aabb: {_min_pt, large_max}}} = Mesh.load_bounds(path)
      assert {Vec3.x(small_max), Vec3.x(large_max)} == {1.0, 10.0}
    end
  end

  describe "load_bounds!/1" do
    test "returns bounds for valid file" do
      path = Path.join(@fixtures_dir, "cube.stl")
      bounds = Mesh.load_bounds!(path)

      assert is_map(bounds)
      assert Map.has_key?(bounds, :aabb)
      assert Map.has_key?(bounds, :bounding_sphere)
    end

    test "raises for invalid file" do
      error =
        assert_raise BB.Error.Invalid.CollisionMesh, ~r/nonexistent\/file\.stl/, fn ->
          Mesh.load_bounds!("/nonexistent/file.stl")
        end

      assert %{filename: "/nonexistent/file.stl", reason: {:file_stat_error, :enoent}} = error
    end
  end

  describe "resolve_path!/2" do
    test "resolves a relative filename against the robot application's priv directory" do
      assert Mesh.resolve_path!("meshes/arm.stl", BB.ExampleRobots.CollisionTestArm) ==
               Path.join(to_string(:code.priv_dir(:bb)), "meshes/arm.stl")
    end

    test "returns an absolute filename unchanged" do
      assert Mesh.resolve_path!("/srv/meshes/arm.stl", BB.ExampleRobots.CollisionTestArm) ==
               "/srv/meshes/arm.stl"
    end

    test "raises when a relative filename's robot module belongs to no application" do
      error =
        assert_raise BB.Error.Invalid.CollisionMesh, ~r/Use an absolute filename/, fn ->
          Mesh.resolve_path!("meshes/arm.stl", __MODULE__)
        end

      assert %{filename: "meshes/arm.stl", reason: {:no_application, __MODULE__}} = error
    end

    test "looks the priv directory up again when the application's version has changed" do
      stale_dir = "/srv/releases/bb-0.0.0/priv"
      Cache.put({:priv_dir, Mesh}, {:bb, ~c"0.0.0", stale_dir})

      assert Mesh.resolve_path!("meshes/arm.stl", Mesh) ==
               Path.join(to_string(:code.priv_dir(:bb)), "meshes/arm.stl")
    end

    test "returns an absolute filename unchanged when the robot module belongs to no application" do
      assert Mesh.resolve_path!("/srv/meshes/arm.stl", __MODULE__) == "/srv/meshes/arm.stl"
    end
  end

  describe "compute_bounds/1" do
    test "computes AABB from vertices" do
      vertices = [
        {0.0, 0.0, 0.0},
        {2.0, 0.0, 0.0},
        {0.0, 3.0, 0.0},
        {0.0, 0.0, 4.0}
      ]

      {:ok, bounds} = Mesh.compute_bounds(vertices)
      {min_pt, max_pt} = bounds.aabb

      assert_in_delta Vec3.x(min_pt), 0.0, 0.001
      assert_in_delta Vec3.y(min_pt), 0.0, 0.001
      assert_in_delta Vec3.z(min_pt), 0.0, 0.001
      assert_in_delta Vec3.x(max_pt), 2.0, 0.001
      assert_in_delta Vec3.y(max_pt), 3.0, 0.001
      assert_in_delta Vec3.z(max_pt), 4.0, 0.001
    end

    test "computes bounding sphere from vertices" do
      vertices = [
        {-1.0, 0.0, 0.0},
        {1.0, 0.0, 0.0},
        {0.0, -1.0, 0.0},
        {0.0, 1.0, 0.0}
      ]

      {:ok, bounds} = Mesh.compute_bounds(vertices)
      {centre, radius} = bounds.bounding_sphere

      # Centre should be at origin
      assert_in_delta Vec3.x(centre), 0.0, 0.001
      assert_in_delta Vec3.y(centre), 0.0, 0.001
      assert_in_delta Vec3.z(centre), 0.0, 0.001

      # Radius should be 1.0
      assert_in_delta radius, 1.0, 0.001
    end

    test "handles single vertex" do
      vertices = [{5.0, 5.0, 5.0}]

      {:ok, bounds} = Mesh.compute_bounds(vertices)
      {min_pt, max_pt} = bounds.aabb
      {centre, radius} = bounds.bounding_sphere

      assert_in_delta Vec3.x(min_pt), 5.0, 0.001
      assert_in_delta Vec3.x(max_pt), 5.0, 0.001
      assert_in_delta Vec3.x(centre), 5.0, 0.001
      assert_in_delta radius, 0.0, 0.001
    end

    test "returns error for empty vertex list" do
      assert {:error, :empty_mesh} = Mesh.compute_bounds([])
    end

    test "handles negative coordinates" do
      vertices = [
        {-2.0, -3.0, -4.0},
        {1.0, 2.0, 3.0}
      ]

      {:ok, bounds} = Mesh.compute_bounds(vertices)
      {min_pt, max_pt} = bounds.aabb

      assert_in_delta Vec3.x(min_pt), -2.0, 0.001
      assert_in_delta Vec3.y(min_pt), -3.0, 0.001
      assert_in_delta Vec3.z(min_pt), -4.0, 0.001
      assert_in_delta Vec3.x(max_pt), 1.0, 0.001
      assert_in_delta Vec3.y(max_pt), 2.0, 0.001
      assert_in_delta Vec3.z(max_pt), 3.0, 0.001
    end
  end

  describe "ASCII STL parsing" do
    @describetag :tmp_dir

    test "loads an STL whose name contains the word vertex", %{tmp_dir: tmp_dir} do
      path = write_ascii_stl(tmp_dir, [{0, 0, 0}, {1, 0, 0}, {0, 2, 0}], "vertex_model")

      assert {:ok, %{aabb: {_min_pt, max_pt}}} = Mesh.load_bounds(path)
      assert Vec3.y(max_pt) == 2.0
    end

    test "rejects a vertex it can't parse rather than dropping it", %{tmp_dir: tmp_dir} do
      for bad_vertex <- [
            "vertex 5,0,0",
            "vertex 5 0",
            "vertex - 0 0",
            "vertex nan 0 0",
            "vertex 5x 0 0"
          ] do
        path =
          write_stl(tmp_dir, """
          solid broken
            facet normal 0 0 1
              outer loop
                vertex 0 0 0
                vertex 1 0 0
                #{bad_vertex}
              endloop
            endfacet
          endsolid broken
          """)

        assert {^bad_vertex, {:error, {:malformed_vertex, 6}}} =
                 {bad_vertex, Mesh.load_bounds(path)}
      end
    end

    test "reads a facet written on one line", %{tmp_dir: tmp_dir} do
      path =
        write_stl(tmp_dir, """
        solid x
          facet normal 0 0 1
            outer loop
              vertex 0 0 0
              vertex 1 0 0
              vertex 0 1 0
            endloop
          endfacet facet normal 0 0 1 outer loop vertex 100 100 100 vertex 101 100 100 vertex 100 101 100 endloop
          endfacet
        endsolid x
        """)

      assert {:ok, %{aabb: {min_pt, max_pt}}} = Mesh.load_bounds(path)
      assert {Vec3.x(min_pt), Vec3.y(min_pt), Vec3.z(min_pt)} == {0.0, 0.0, 0.0}
      assert {Vec3.x(max_pt), Vec3.y(max_pt), Vec3.z(max_pt)} == {101.0, 101.0, 100.0}
    end

    test "reads keywords in any case", %{tmp_dir: tmp_dir} do
      path =
        write_stl(tmp_dir, """
        SOLID x
          facet normal 0 0 1
            outer loop
              vertex 0 0 0
              vertex 1 0 0
              vertex 0 1 0
            endloop
          endfacet
          FACET NORMAL 0 0 1
            OUTER LOOP
              VERTEX 50 50 50
              Vertex 51 50 50
              vertex 50 51 50
            ENDLOOP
          ENDFACET
        ENDSOLID x
        """)

      assert {:ok, %{aabb: {_min_pt, max_pt}}} = Mesh.load_bounds(path)
      assert {Vec3.x(max_pt), Vec3.y(max_pt), Vec3.z(max_pt)} == {51.0, 51.0, 50.0}
    end

    test "reads every solid in the file", %{tmp_dir: tmp_dir} do
      path =
        write_stl(tmp_dir, """
        solid first
          facet normal 0 0 1
            outer loop
              vertex 0 0 0
              vertex 1 0 0
              vertex 0 1 0
            endloop
          endfacet
        endsolid first
        solid second
          facet normal 0 0 1
            outer loop
              vertex 7 0 0
              vertex 8 0 0
              vertex 7 9 0
            endloop
          endfacet
        endsolid second
        """)

      assert {:ok, %{aabb: {_min_pt, max_pt}}} = Mesh.load_bounds(path)
      assert {Vec3.x(max_pt), Vec3.y(max_pt)} == {8.0, 9.0}
    end

    test "rejects geometry on a `solid` or `endsolid` line", %{tmp_dir: tmp_dir} do
      facet =
        "facet normal 0 0 1 outer loop vertex 5 5 5 vertex 6 5 5 vertex 5 6 5 endloop endfacet"

      for {stl, line} <- [
            {"solid x #{facet}\n#{facet}\nendsolid x\n", 1},
            {"solid x\n#{facet}\nendsolid x #{facet}\n", 3}
          ] do
        path = write_stl(tmp_dir, stl)

        assert {:error, {:unexpected_token, "facet", ^line}} = Mesh.load_bounds(path)
      end
    end

    test "rejects anything outside the facet structure", %{tmp_dir: tmp_dir} do
      for {body, reason} <- [
            {"vertex 0 0 0\nvertex 1 0 0\nendloop", {:unexpected_token, "endloop", 6}},
            {"vertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nvertex 9 9 9\nendloop",
             {:unexpected_token, "vertex", 7}},
            {"vertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0 0\nendloop", {:unexpected_token, "0", 6}},
            {"vertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\ncolour 1 0 0\nendloop",
             {:unexpected_token, "colour", 7}}
          ] do
        path =
          write_stl(tmp_dir, """
          solid broken
            facet normal 0 0 1
              outer loop
          #{body}
            endfacet
          endsolid broken
          """)

        assert {^body, {:error, ^reason}} = {body, Mesh.load_bounds(path)}
      end
    end

    test "rejects a file that ends before `endsolid`", %{tmp_dir: tmp_dir} do
      path =
        write_stl(tmp_dir, """
        solid broken
          facet normal 0 0 1
            outer loop
              vertex 0 0 0
              vertex 1 0 0
              vertex 0 1 0
            endloop
          endfacet
          facet normal 0 0 1
            outer loop
              vertex 0 0 0
        """)

      assert {:error, :truncated_stl} = Mesh.load_bounds(path)
    end

    test "load_bounds!/1 raises for malformed geometry", %{tmp_dir: tmp_dir} do
      path =
        write_stl(tmp_dir, """
        solid broken
          facet normal 0 0 1
            outer loop
              vertex 0 0 0
              vertex 1 0 0
              vertex 9 x 0
            endloop
          endfacet
        endsolid broken
        """)

      assert %BB.Error.Invalid.CollisionMesh{reason: {:malformed_vertex, 6}} =
               assert_raise(BB.Error.Invalid.CollisionMesh, fn -> Mesh.load_bounds!(path) end)
    end
  end

  describe "binary STL parsing" do
    @tag :tmp_dir
    test "rejects a file with more triangles than its header declares", %{tmp_dir: tmp_dir} do
      triangle = fn {x, y, z} ->
        normal = <<0.0::little-float-32, 0.0::little-float-32, 1.0::little-float-32>>

        vertices =
          for vertex <- [{0.0, 0.0, 0.0}, {x, 0.0, 0.0}, {0.0, y, z}], into: <<>> do
            {vx, vy, vz} = vertex
            <<vx::little-float-32, vy::little-float-32, vz::little-float-32>>
          end

        normal <> vertices <> <<0::16>>
      end

      data =
        String.duplicate(<<0>>, 80) <>
          <<1::little-unsigned-32>> <> triangle.({1.0, 1.0, 0.0}) <> triangle.({5.0, 5.0, 5.0})

      path = write_stl(tmp_dir, data)

      assert {:error, :oversized_stl} = Mesh.load_bounds(path)
    end

    test "parses binary STL" do
      # Create a minimal binary STL in memory with one triangle
      header = String.duplicate(<<0>>, 80)
      num_triangles = <<1::little-unsigned-32>>

      # Normal (0, 0, 1)
      normal = <<0.0::little-float-32, 0.0::little-float-32, 1.0::little-float-32>>

      # Vertices forming a triangle
      v1 = <<0.0::little-float-32, 0.0::little-float-32, 0.0::little-float-32>>
      v2 = <<1.0::little-float-32, 0.0::little-float-32, 0.0::little-float-32>>
      v3 = <<0.0::little-float-32, 1.0::little-float-32, 0.0::little-float-32>>

      # Attribute byte count
      attr = <<0::16>>

      binary_stl = header <> num_triangles <> normal <> v1 <> v2 <> v3 <> attr

      # Write to temp file
      path =
        Path.join(System.tmp_dir!(), "test_binary_#{:erlang.unique_integer([:positive])}.stl")

      File.write!(path, binary_stl)

      try do
        {:ok, bounds} = Mesh.load_bounds(path)
        {min_pt, max_pt} = bounds.aabb

        assert_in_delta Vec3.x(min_pt), 0.0, 0.001
        assert_in_delta Vec3.y(min_pt), 0.0, 0.001
        assert_in_delta Vec3.z(min_pt), 0.0, 0.001
        assert_in_delta Vec3.x(max_pt), 1.0, 0.001
        assert_in_delta Vec3.y(max_pt), 1.0, 0.001
        assert_in_delta Vec3.z(max_pt), 0.0, 0.001
      after
        File.rm(path)
      end
    end
  end

  defp write_ascii_stl(dir, [v1, v2, v3], name) do
    vertex_lines =
      Enum.map_join([v1, v2, v3], "\n", fn {x, y, z} -> "      vertex #{x} #{y} #{z}" end)

    write_stl(dir, """
    solid #{name}
      facet normal 0 0 1
        outer loop
    #{vertex_lines}
        endloop
      endfacet
    endsolid #{name}
    """)
  end

  defp write_stl(dir, data) do
    path = Path.join(dir, "mesh_#{:erlang.unique_integer([:positive])}.stl")
    File.write!(path, data)
    path
  end
end
