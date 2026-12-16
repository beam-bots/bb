# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

if Code.ensure_loaded?(Igniter) do
  defmodule Mix.Tasks.Bb.Upgrade do
    @shortdoc "Reports what has to change by hand when upgrading BB"
    @moduledoc """
    #{@shortdoc}

    Run through `mix igniter.upgrade bb`, which passes the versions upgraded
    from and to. Only the checks for releases in that range run.

    Almost nothing BB changes between releases can be rewritten safely by a
    machine: the right fix depends on what the robot is meant to do. So this
    task changes no files. It reads the `.ex` and `.exs` files under
    `config/`, `lib/` and `test/`, warns about each place that needs a
    decision, and points at the upgrade guide, "How to Upgrade BB", for the
    changes that can't be found in source. A project with no robots gets the
    pointer and nothing else. Only those directories at the project root are
    read: an umbrella's apps under `apps/` aren't.

    ## 0.39.0

    In each module that does `use BB`, it warns about:

    - a `transmission` on a sensor that isn't inside a `joint` (a robot-level
      sensor, or one attached to a link), which now fails the compile;
    - every collision `box`, which is now checked at its declared size rather
      than twice it along each axis, so its dimensions need checking again;
    - every collision `mesh` whose `filename` is relative, or isn't written
      out literally, since a relative filename now resolves against the
      robot application's `priv` directory.

    In every file, it warns about each `cancel_timeout:` that isn't a literal
    integer from 1 to 4000, which a robot now refuses to start with, and each
    other mention of `:cancel_timeout`, whose value it can't check. It also
    warns about each call to `BB.Command.cancel` or `BB.Robot.Runtime.cancel`,
    written in full or through an alias (`Command`, `Robot.Runtime`,
    `Runtime`), since a cancelled command that doesn't stop in time is now
    killed without running its `terminate/2`. A `cancel` called after
    `import` isn't found.
    """

    use Igniter.Mix.Task

    @guide "https://hexdocs.pm/bb/upgrade-bb.html"
    @max_cancel_timeout 4_000
    @sources "{config,lib,test}/**/*.{ex,exs}"

    @impl Igniter.Mix.Task
    def info(_argv, _parent) do
      %Igniter.Mix.Task.Info{positional: [:from, :to]}
    end

    @impl Igniter.Mix.Task
    def igniter(igniter) do
      %{from: from, to: to} = igniter.args.positional
      upgrades = %{"0.39.0" => [&report_0_39_0/2]}

      Igniter.Upgrades.run(igniter, from, to, upgrades, custom_opts: igniter.args.options)
    end

    defp report_0_39_0(igniter, _opts) do
      sources = GlobEx.compile!(@sources)
      igniter = Igniter.include_glob(igniter, sources)

      # Under `mix igniter.upgrade` other packages' upgrade tasks share this
      # igniter, so it can hold sources they loaded from anywhere.
      findings =
        igniter.rewrite
        |> Rewrite.sources()
        |> Enum.filter(&GlobEx.match?(sources, &1.path))
        |> Enum.sort_by(& &1.path)
        |> Enum.flat_map(&findings_in/1)

      findings
      |> Enum.group_by(&elem(&1, 0), &Tuple.delete_at(&1, 0))
      |> Enum.sort()
      |> Enum.reduce(igniter, fn {kind, locations}, igniter ->
        Igniter.add_warning(igniter, warning(kind, locations))
      end)
      |> Igniter.add_notice("""
      bb 0.39.0 also changes behaviour that can't be found in source: reactive
      controllers, command events, parameter refusals and more. Read the upgrade
      guide before running the robot: #{@guide}
      """)
    end

    defp findings_in(source) do
      ast = Rewrite.Source.get(source, :quoted)

      ast
      |> robot_findings()
      |> Enum.concat(cancel_timeout_findings(ast))
      |> Enum.concat(cancel_call_findings(ast))
      |> Enum.map(&put_elem(&1, 1, "#{source.path}:#{elem(&1, 1)}"))
    end

    defp robot_findings(ast) do
      {_ast, findings} =
        Macro.prewalk(ast, [], fn
          {:defmodule, _meta, [_name, body]} = node, findings ->
            if robot?(body),
              do: {node, walk_robot(body, :off_joint, findings)},
              else: {node, findings}

          node, findings ->
            {node, findings}
        end)

      Enum.reverse(findings)
    end

    defp robot?(body) do
      [body]
      |> do_body()
      |> Enum.any?(&match?({:use, _meta, [{:__aliases__, _, [:BB]} | _]}, &1))
    end

    # Walks a robot module's DSL, remembering whether the current entity sits
    # inside a `joint` (where a sensor may have a transmission) and inside a
    # `collision` (where boxes and meshes change meaning).
    defp walk_robot({:joint, _meta, args}, place, findings) when is_list(args),
      do: walk_robot(args, joint_place(place), findings)

    defp walk_robot({:link, _meta, args}, place, findings) when is_list(args),
      do: walk_robot(args, link_place(place), findings)

    defp walk_robot({:collision, _meta, args}, _place, findings) when is_list(args),
      do: walk_robot(args, :collision, findings)

    defp walk_robot({:sensor, meta, args}, :off_joint, findings) when is_list(args) do
      findings =
        if Enum.any?(do_body(args), &match?({:transmission, _, _}, &1)),
          do: [{:sensor_transmission, meta[:line]} | findings],
          else: findings

      walk_robot(args, :off_joint, findings)
    end

    defp walk_robot({:box, meta, args}, :collision, findings) when is_list(args),
      do: [{:collision_box, meta[:line]} | findings]

    defp walk_robot({:mesh, meta, args}, :collision, findings) when is_list(args) do
      case mesh_filename(args) do
        {:ok, filename} when is_binary(filename) ->
          if Path.type(filename) == :absolute,
            do: findings,
            else: [{:relative_mesh, meta[:line], filename} | findings]

        _not_literal ->
          [{:computed_mesh, meta[:line]} | findings]
      end
    end

    defp walk_robot({:defmodule, _meta, _args}, _place, findings), do: findings

    defp walk_robot({form, _meta, args}, place, findings) when is_list(args),
      do: walk_robot(args, place, walk_robot(form, place, findings))

    defp walk_robot({left, right}, place, findings),
      do: walk_robot(right, place, walk_robot(left, place, findings))

    defp walk_robot(nodes, place, findings) when is_list(nodes),
      do: Enum.reduce(nodes, findings, &walk_robot(&1, place, &2))

    defp walk_robot(_leaf, _place, findings), do: findings

    defp joint_place(:collision), do: :collision
    defp joint_place(_place), do: :in_joint

    defp link_place(:collision), do: :collision
    defp link_place(_place), do: :off_joint

    # A mesh's filename as `{:ok, value}` when it's a literal, from either
    # `filename "..."` in its block or `filename: "..."` in its arguments.
    defp mesh_filename(args) do
      in_block =
        Enum.find_value(do_body(args), fn
          {:filename, _meta, [value]} -> literal(value)
          _statement -> nil
        end)

      in_block || Enum.find_value(args, &keyword_literal(&1, :filename)) || :error
    end

    defp cancel_timeout_findings(ast) do
      {_ast, findings} =
        Macro.prewalk(ast, [], fn
          {{:__block__, meta, [:cancel_timeout]}, value}, findings ->
            {value, cancel_timeout_finding(meta, value, findings)}

          {:__block__, meta, [:cancel_timeout]} = node, findings ->
            {node, [{:computed_cancel_timeout, meta[:line]} | findings]}

          node, findings ->
            {node, findings}
        end)

      Enum.reverse(findings)
    end

    # `Command.cancel` is taken to be `BB.Command` aliased: a warning only names
    # a place to look.
    defp cancel_call_findings(ast) do
      {_ast, findings} =
        Macro.prewalk(ast, [], fn
          {{:., _, [{:__aliases__, _, aliases}, :cancel]}, meta, _args} = node, findings
          when aliases in [
                 [:BB, :Command],
                 [:Command],
                 [:BB, :Robot, :Runtime],
                 [:Robot, :Runtime],
                 [:Runtime]
               ] ->
            {node, [{:command_cancel, meta[:line]} | findings]}

          node, findings ->
            {node, findings}
        end)

      Enum.reverse(findings)
    end

    defp cancel_timeout_finding(meta, value, findings) do
      case literal(value) do
        {:ok, timeout} when is_integer(timeout) and timeout in 1..@max_cancel_timeout ->
          findings

        {:ok, timeout} ->
          [{:bad_cancel_timeout, meta[:line], inspect(timeout)} | findings]

        :error ->
          [{:computed_cancel_timeout, meta[:line]} | findings]
      end
    end

    defp do_body(args) do
      Enum.find_value(args, [], fn
        [{{:__block__, _meta, [:do]}, body} | _rest] -> statements(body)
        _arg -> nil
      end)
    end

    defp statements({:__block__, _meta, statements}) when is_list(statements), do: statements
    defp statements(statement), do: [statement]

    defp keyword_literal(arg, key) when is_list(arg) do
      Enum.find_value(arg, fn
        {{:__block__, _meta, [^key]}, value} -> literal(value)
        _pair -> nil
      end)
    end

    defp keyword_literal(_arg, _key), do: nil

    defp literal({:__block__, _meta, [value]})
         when is_binary(value) or is_number(value) or is_atom(value),
         do: {:ok, value}

    defp literal(_value), do: :error

    defp warning(:bad_cancel_timeout, locations) do
      """
      bb 0.39.0 refuses to start a robot whose `:cancel_timeout` isn't a whole
      number of milliseconds from 1 to #{@max_cancel_timeout}; `:infinity` is no
      longer accepted. Change each of these that configures a BB robot:

      #{list(locations, fn [location, value] -> "#{location}: #{value}" end)}
      """
    end

    defp warning(:collision_box, locations) do
      """
      bb 0.39.0 checks a collision `box` at its declared size. It used to check it
      at twice that along each axis, so a robot can now get closer to itself
      before a collision check trips. Check each box's `x`, `y` and `z` again:
      they are full side lengths. If you halved them to make up for the old
      behaviour, double them, and use the collision checks' `margin:` option for
      a deliberate buffer:

      #{list(locations)}
      """
    end

    defp warning(:command_cancel, locations) do
      """
      bb 0.39.0 kills a command that hasn't stopped within 3000 milliseconds of
      `BB.Command.cancel/1`, or of `cancel/2`'s timeout, and one stopped with
      `BB.Robot.Runtime.cancel/1` after the robot's `:cancel_timeout`, where it
      used to wait for as long as the command took. A killed command's
      `terminate/2` and `result/1` don't run, so a command that makes its
      hardware safe in `terminate/2`, and takes longer than that, now skips it.
      Check the commands each of these cancels:

      #{list(locations)}
      """
    end

    defp warning(:computed_cancel_timeout, locations) do
      """
      bb 0.39.0 refuses to start a robot whose `:cancel_timeout` isn't a whole
      number of milliseconds from 1 to #{@max_cancel_timeout}; `:infinity` is no
      longer accepted. These set or read `:cancel_timeout` in a way that can't be
      checked without running the code. Make sure each value that reaches a BB
      robot is in range:

      #{list(locations)}
      """
    end

    defp warning(:computed_mesh, locations) do
      """
      bb 0.39.0 resolves a relative collision mesh `filename` against the priv
      directory of the robot's application, not the working directory, and a
      collision check raises `BB.Error.Invalid.CollisionMesh` when it can't load
      the file. These filenames aren't written out literally, so check that each
      is absolute or names a file under `priv/`:

      #{list(locations)}
      """
    end

    defp warning(:relative_mesh, locations) do
      """
      bb 0.39.0 resolves a relative collision mesh `filename` against the priv
      directory of the robot's application, not the working directory, and a
      collision check raises `BB.Error.Invalid.CollisionMesh` when it can't load
      the file. Move each of these under `priv/` and make the filename relative
      to it, or use an absolute path. A robot defined outside an application, in
      a notebook or a script, needs an absolute path, and a `package://` filename
      can't be loaded at all:

      #{list(locations, fn [location, filename] -> "#{location}: #{inspect(filename)}" end)}
      """
    end

    defp warning(:sensor_transmission, locations) do
      """
      bb 0.39.0 fails the compile on a `transmission` in a sensor that isn't
      inside a `joint`: a robot-level sensor, or one attached to a link. The
      block never had any effect. Remove it, or, if the transmission was meant
      to apply, move the sensor into the joint whose motion it measures:

      #{list(locations)}
      """
    end

    defp list(locations, format \\ fn [location] -> location end) do
      Enum.map_join(locations, "\n", &"    #{format.(Tuple.to_list(&1))}")
    end
  end
end
