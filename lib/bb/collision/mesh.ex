# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Collision.Mesh do
  @moduledoc """
  Mesh loading and bounding geometry computation for collision detection.

  This module provides basic mesh support for collision detection by computing
  bounding primitives (spheres or AABBs) from mesh vertices. Triangle-level
  collision detection is not supported - meshes are approximated by their
  bounding geometry.

  Currently supports:
  - Binary STL files
  - ASCII STL files

  A malformed file is rejected rather than read in part, since a vertex left
  out could shrink the bounds. An ASCII file is read as whitespace-separated
  tokens with keywords in any case, so a facet may share a line with others:
  every token must be where the STL grammar puts it, every facet must have
  three vertices that each parse to three finite numbers, and the file must
  reach `endsolid`. A binary file must be exactly as long as its triangle
  count says.

  `load_bounds/1` returns an error tuple when a file can't be loaded;
  `load_bounds!/1`, which collision checking uses, raises
  `BB.Error.Invalid.CollisionMesh`. Both take the path as given, so a
  relative one is read from the working directory. `BB.Collision` first
  resolves a robot's relative mesh filenames against its application's priv
  directory with `resolve_path!/2`.

  ## Usage

      # Load mesh and compute bounds
      {:ok, bounds} = BB.Collision.Mesh.load_bounds("/path/to/model.stl")

      # bounds contains:
      %{
        aabb: {min_vec3, max_vec3},
        bounding_sphere: {centre_vec3, radius}
      }

  ## Caching

  Mesh bounds are cached in an ETS table, owned by `BB.Collision.Mesh.Cache`
  under the `:bb` application, to avoid repeated file parsing. The cache key
  includes the file path, modification time, size and inode, so a rewritten
  file is loaded again. The priv directory
  `resolve_path!/2` resolves against is cached per robot module and looked
  up again when the robot's application version changes, as it does in a
  hot upgrade.
  """

  alias BB.Collision.Mesh.Cache
  alias BB.Error.Invalid.CollisionMesh
  alias BB.Math.Vec3

  @type bounds :: %{
          aabb: {Vec3.t(), Vec3.t()},
          bounding_sphere: {Vec3.t(), float()}
        }

  @doc """
  Load mesh bounds from a file.

  Parses the mesh file, computes bounding geometry, and caches the result.
  Subsequent calls with the same file (unchanged) return cached bounds.

  Returns `{:ok, bounds}` or `{:error, reason}`.
  """
  @spec load_bounds(String.t()) :: {:ok, bounds()} | {:error, term()}
  def load_bounds(path) do
    with {:ok, cache_key} <- get_cache_key(path) do
      case Cache.fetch(cache_key) do
        {:ok, bounds} ->
          {:ok, bounds}

        :miss ->
          load_and_cache_bounds(path, cache_key)
      end
    end
  end

  @doc """
  Load mesh bounds, raising `BB.Error.Invalid.CollisionMesh` on error.
  """
  @spec load_bounds!(String.t()) :: bounds()
  def load_bounds!(path) do
    case load_bounds(path) do
      {:ok, bounds} -> bounds
      {:error, reason} -> raise CollisionMesh, filename: path, reason: reason
    end
  end

  @doc """
  Resolve a robot's mesh filename to the path collision checking loads.

  A relative filename is resolved against the priv directory
  (`:code.priv_dir/1`) of the application that defines `robot_module`, so
  it finds the same file under `mix`, in a release and on a Nerves device.
  An absolute filename is returned unchanged.

  Raises `BB.Error.Invalid.CollisionMesh` if the filename is relative and
  `robot_module` doesn't belong to a loaded application.
  """
  @spec resolve_path!(String.t(), module()) :: String.t()
  def resolve_path!(filename, robot_module) do
    case Path.type(filename) do
      :absolute -> filename
      _relative -> Path.expand(filename, priv_dir!(filename, robot_module))
    end
  end

  # Looking up a module's application scans every loaded application and
  # `:code.priv_dir/1` calls the code server, so the answer is cached per
  # robot module rather than recomputed on every collision check. The
  # application's version is cached with it so that a hot upgrade, which
  # moves the priv directory, isn't served the old version's meshes.
  defp priv_dir!(filename, robot_module) do
    cache_key = {:priv_dir, robot_module}

    with :miss <- cached_priv_dir(cache_key),
         {:ok, {_app, _vsn, dir} = entry} <-
           robot_module |> Application.get_application() |> priv_dir_entry() do
      Cache.put(cache_key, entry)
      dir
    else
      {:ok, dir} -> dir
      :error -> raise CollisionMesh, filename: filename, reason: {:no_application, robot_module}
    end
  end

  defp cached_priv_dir(cache_key) do
    with {:ok, {app, vsn, dir}} <- Cache.fetch(cache_key),
         ^vsn <- Application.spec(app, :vsn) do
      {:ok, dir}
    else
      _stale_or_missing -> :miss
    end
  end

  defp priv_dir_entry(nil), do: :error

  # The version is read before the directory so that an upgrade landing
  # between the two caches the new directory against the old version, which
  # the next check looks up again, rather than the old directory against the
  # new version, which it would keep.
  defp priv_dir_entry(app) do
    vsn = Application.spec(app, :vsn)

    case :code.priv_dir(app) do
      {:error, :bad_name} -> :error
      dir -> {:ok, {app, vsn, List.to_string(dir)}}
    end
  end

  defp load_and_cache_bounds(path, cache_key) do
    with {:ok, vertices} <- parse_mesh(path),
         {:ok, bounds} <- compute_bounds(vertices) do
      Cache.put(cache_key, bounds)
      {:ok, bounds}
    end
  end

  @doc """
  Scale a mesh's axis-aligned box about the mesh's origin.

  The scale is uniform, so a negative one inverts the mesh through its
  origin, negating every axis, rather than mirroring it in one plane. The
  box's corners are swapped back into order so its extents stay
  non-negative.
  """
  @spec scale_aabb({Vec3.t(), Vec3.t()}, number()) :: {Vec3.t(), Vec3.t()}
  def scale_aabb({min_pt, max_pt}, scale) when scale < 0 do
    {Vec3.scale(max_pt, scale), Vec3.scale(min_pt, scale)}
  end

  def scale_aabb({min_pt, max_pt}, scale) do
    {Vec3.scale(min_pt, scale), Vec3.scale(max_pt, scale)}
  end

  @doc """
  Clear the mesh bounds cache.
  """
  @spec clear_cache() :: :ok
  defdelegate clear_cache, to: Cache, as: :clear

  @doc """
  Compute bounding geometry from a list of vertices.

  Each vertex should be a `{x, y, z}` tuple of floats.
  """
  @spec compute_bounds([{float(), float(), float()}]) :: {:ok, bounds()} | {:error, :empty_mesh}
  def compute_bounds([]), do: {:error, :empty_mesh}

  def compute_bounds(vertices) when is_list(vertices) do
    aabb = compute_aabb(vertices)
    bounding_sphere = compute_bounding_sphere(vertices, aabb)
    {:ok, %{aabb: aabb, bounding_sphere: bounding_sphere}}
  end

  # ============================================================================
  # STL Parsing
  # ============================================================================

  defp parse_mesh(path) do
    case File.read(path) do
      {:ok, data} ->
        parse_stl(data)

      {:error, reason} ->
        {:error, {:file_read_error, reason}}
    end
  end

  # A binary STL's header can also start with "solid", so an ASCII file is
  # told apart by holding a keyword that follows it.
  defp parse_stl(data) do
    if Regex.match?(~r/\Asolid\s/i, data) and Regex.match?(~r/facet|endsolid/i, data) do
      parse_ascii_stl(data)
    else
      parse_binary_stl(data)
    end
  end

  defp parse_binary_stl(data) when byte_size(data) < 84 do
    {:error, :invalid_stl}
  end

  defp parse_binary_stl(
         <<_header::binary-size(80), num_triangles::little-unsigned-32, rest::binary>>
       ) do
    case byte_size(rest) - num_triangles * 50 do
      0 -> parse_binary_triangles(rest, num_triangles, [])
      shortfall when shortfall < 0 -> {:error, :truncated_stl}
      # Triangles past the declared count would otherwise be ignored and the
      # bounds come out too small.
      _excess -> {:error, :oversized_stl}
    end
  end

  defp parse_binary_triangles(_data, 0, acc), do: {:ok, Enum.uniq(acc)}

  defp parse_binary_triangles(
         <<_nx::little-float-32, _ny::little-float-32, _nz::little-float-32, v1x::little-float-32,
           v1y::little-float-32, v1z::little-float-32, v2x::little-float-32, v2y::little-float-32,
           v2z::little-float-32, v3x::little-float-32, v3y::little-float-32, v3z::little-float-32,
           _attr::binary-size(2), rest::binary>>,
         remaining,
         acc
       ) do
    vertices = [
      {v1x, v1y, v1z},
      {v2x, v2y, v2z},
      {v3x, v3y, v3z}
      | acc
    ]

    parse_binary_triangles(rest, remaining - 1, vertices)
  end

  # `float-32` doesn't match NaN or infinity, so a file that isn't really an
  # STL can fail to match above.
  defp parse_binary_triangles(_data, _remaining, _acc), do: {:error, :invalid_stl}

  # ASCII STL is whitespace-separated, so a facet may span any number of lines
  # or share one. The file is read as a stream of tokens and every token must
  # sit where the grammar puts it: one that doesn't is an error rather than
  # being skipped, since skipping could drop a whole facet.
  defp parse_ascii_stl(data) do
    data
    |> ascii_tokens()
    |> parse_solids([])
  end

  defp ascii_tokens(data) do
    data
    |> String.split("\n")
    |> Enum.with_index(1)
    |> Enum.flat_map(fn {line, line_number} ->
      for token <- String.split(line), do: {String.downcase(token), line_number}
    end)
  end

  defp parse_solids([], []), do: {:error, :no_vertices_found}
  defp parse_solids([], vertices), do: {:ok, Enum.uniq(vertices)}

  defp parse_solids([{"solid", line_number} | tokens], vertices) do
    with {:ok, tokens} <- skip_name(tokens, line_number) do
      parse_facets(tokens, vertices)
    end
  end

  defp parse_solids(tokens, _vertices), do: unexpected(tokens)

  defp parse_facets([{"facet", _line_number} | tokens], vertices) do
    with {:ok, facet_vertices, tokens} <- parse_facet(tokens) do
      parse_facets(tokens, facet_vertices ++ vertices)
    end
  end

  defp parse_facets([{"endsolid", line_number} | tokens], vertices) do
    with {:ok, tokens} <- skip_name(tokens, line_number) do
      parse_solids(tokens, vertices)
    end
  end

  defp parse_facets(tokens, _vertices), do: unexpected(tokens)

  defp parse_facet(tokens) do
    with {:ok, tokens} <- expect(tokens, "normal"),
         {:ok, tokens} <- skip_normal(tokens),
         {:ok, tokens} <- expect(tokens, "outer"),
         {:ok, tokens} <- expect(tokens, "loop"),
         {:ok, v1, tokens} <- parse_vertex(tokens),
         {:ok, v2, tokens} <- parse_vertex(tokens),
         {:ok, v3, tokens} <- parse_vertex(tokens),
         {:ok, tokens} <- expect(tokens, "endloop"),
         {:ok, tokens} <- expect(tokens, "endfacet") do
      {:ok, [v1, v2, v3], tokens}
    end
  end

  # A solid's name runs to the end of its `solid` or `endsolid` line. A name
  # holding `facet` or `vertex` is refused, since it is more likely geometry
  # written on the same line than a name, and skipping it would drop it.
  defp skip_name(tokens, line_number) do
    {name, tokens} = Enum.split_while(tokens, fn {_token, line} -> line == line_number end)

    case Enum.find(name, fn {token, _line} -> token in ["facet", "vertex"] end) do
      nil -> {:ok, tokens}
      geometry -> unexpected([geometry])
    end
  end

  defp skip_normal([_nx, _ny, _nz | tokens]), do: {:ok, tokens}
  defp skip_normal(_tokens), do: {:error, :truncated_stl}

  defp parse_vertex([{"vertex", line_number}, {x, _}, {y, _}, {z, _} | tokens]) do
    with {:ok, x} <- parse_coordinate(x),
         {:ok, y} <- parse_coordinate(y),
         {:ok, z} <- parse_coordinate(z) do
      {:ok, {x, y, z}, tokens}
    else
      :error -> {:error, {:malformed_vertex, line_number}}
    end
  end

  defp parse_vertex([{"vertex", _line_number} | _short]), do: {:error, :truncated_stl}
  defp parse_vertex(tokens), do: unexpected(tokens)

  defp expect([{keyword, _line_number} | tokens], keyword), do: {:ok, tokens}
  defp expect(tokens, _keyword), do: unexpected(tokens)

  defp unexpected([]), do: {:error, :truncated_stl}

  defp unexpected([{token, line_number} | _tokens]),
    do: {:error, {:unexpected_token, token, line_number}}

  defp parse_coordinate(string) do
    case Float.parse(string) do
      {coordinate, ""} -> {:ok, coordinate}
      _ -> :error
    end
  end

  # ============================================================================
  # Bounding Geometry Computation
  # ============================================================================

  defp compute_aabb(vertices) do
    {xs, ys, zs} =
      Enum.reduce(vertices, {[], [], []}, fn {x, y, z}, {xs, ys, zs} ->
        {[x | xs], [y | ys], [z | zs]}
      end)

    min_pt = Vec3.new(Enum.min(xs), Enum.min(ys), Enum.min(zs))
    max_pt = Vec3.new(Enum.max(xs), Enum.max(ys), Enum.max(zs))

    {min_pt, max_pt}
  end

  defp compute_bounding_sphere(vertices, {min_pt, max_pt}) do
    # Use Ritter's algorithm for a reasonable bounding sphere
    # Start with AABB centre, then expand to contain all points

    centre = Vec3.lerp(min_pt, max_pt, 0.5)

    # Find the maximum distance from centre to any vertex
    radius =
      vertices
      |> Enum.map(fn {x, y, z} ->
        vertex = Vec3.new(x, y, z)
        Vec3.distance(centre, vertex)
      end)
      |> Enum.max()

    {centre, radius}
  end

  # ============================================================================
  # Caching
  # ============================================================================

  defp get_cache_key(path) do
    # The modification time only has one-second resolution, so a file
    # rewritten within the same second is told apart by its size or inode.
    case File.stat(path, time: :posix) do
      {:ok, %{mtime: mtime, size: size, inode: inode}} ->
        {:ok, {path, mtime, size, inode}}

      {:error, reason} ->
        {:error, {:file_stat_error, reason}}
    end
  end
end
