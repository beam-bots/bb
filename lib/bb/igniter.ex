# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

if Code.ensure_loaded?(Igniter) do
  defmodule BB.Igniter do
    @moduledoc """
    Helpers for writing Igniter installers for BB add-on packages.

    Only available when `:igniter` is loaded.
    """

    alias Igniter.Code.Common
    alias Igniter.Code.Function
    alias Igniter.Project.Config

    @doc """
    Returns the robot module to operate on.

    Resolution order:

      1. The `--robot` option from `igniter.args.options` (parsed module name)
      2. `{AppPrefix}.Robot` (e.g. `MyApp.Robot`)

    Add `robot: :string` (and ideally `aliases: [r: :robot]`) to your task's
    schema to support the `--robot` flag.
    """
    @spec robot_module(Igniter.t()) :: module()
    def robot_module(igniter) do
      case Keyword.get(igniter.args.options, :robot) do
        nil -> Igniter.Project.Module.module_name(igniter, "Robot")
        name -> Igniter.Project.Module.parse(name)
      end
    end

    @doc """
    Adds a `controller` entry to the robot's `controllers do … end` section.

    `code` is the full DSL call as a string, e.g.

        controller :dynamixel, {BB.Servo.Robotis.Controller, port: ...}

    The section is created if it doesn't already exist. Idempotent on `name`:
    if a controller with the same name is already present, the igniter is
    returned unchanged.
    """
    @spec add_controller(Igniter.t(), module(), atom(), String.t()) :: Igniter.t()
    def add_controller(igniter, robot_module, name, code) do
      add_named_dsl_entity(igniter, robot_module, :controllers, :controller, name, code)
    end

    @doc """
    Adds a `bridge` entry to the robot's `parameters do … end` section.

    `code` is the full DSL call as a string, e.g.

        bridge :robotis_bridge, {BB.Servo.Robotis.Bridge, controller: :dynamixel}

    The section is created if it doesn't already exist. Idempotent on `name`.
    """
    @spec add_parameter_bridge(Igniter.t(), module(), atom(), String.t()) :: Igniter.t()
    def add_parameter_bridge(igniter, robot_module, name, code) do
      add_named_dsl_entity(igniter, robot_module, :parameters, :bridge, name, code)
    end

    @doc """
    Adds a nested `group` hierarchy to the robot's `parameters do … end` section.

    `group_path` is a list of atoms describing the path of nested groups to
    create, e.g. `[:config, :feetech]` produces:

        group :config do
          group :feetech do
            <body_code>
          end
        end

    `body_code` is the contents of the innermost group (typically one or more
    `param ...` declarations) as a string.

    The `parameters` section and intermediate groups are created as needed.
    Groups which already exist along the path are reused, so installers sharing
    a parent group (e.g. `[:config, :feetech]` and `[:config, :shoulder_pid]`)
    end up with a single `group :config`. Idempotent: if the full group path
    already exists, the body is not added a second time (so manually-edited
    param contents are preserved).
    """
    @spec add_param_group(Igniter.t(), module(), [atom(), ...], String.t()) :: Igniter.t()
    def add_param_group(igniter, robot_module, group_path, body_code)
        when is_list(group_path) and group_path != [] do
      Spark.Igniter.update_dsl(igniter, robot_module, [{:section, :parameters}], nil, fn zipper ->
        add_missing_groups(zipper, group_path, body_code)
      end)
    end

    @doc """
    Sets a default for a robot parameter in the application config and wires the
    robot's child spec to load its opts from the application environment.

    `param_path` is the path of the parameter within the robot's `params`, e.g.
    `[:config, :feetech, :device]`. The default is written to `config/config.exs`
    as a single leaf under `config <app>, <robot_module>, params: [...]`. Writing
    a leaf (rather than the whole opts list) lets independent installers each
    contribute their own defaults without clobbering one another.

    Pass `config_file: "runtime.exs"` to write runtime configuration instead.
    Values may be `{:code, ast}` for expressions that must be evaluated from the
    generated configuration file.

    The robot's child spec in the application module is rewritten to
    `{<robot_module>, Application.get_env(<app>, <robot_module>, [])}`. If the
    existing child opts are already a non-literal expression — e.g. a
    `robot_opts()` helper call inserted by a composing installer — they're left
    untouched so that switch logic is preserved.
    """
    @spec set_robot_param_default(
            Igniter.t(),
            module(),
            [atom(), ...],
            term(),
            Keyword.t()
          ) :: Igniter.t()
    def set_robot_param_default(igniter, robot_module, param_path, value, opts \\ [])
        when is_list(param_path) and param_path != [] do
      app_name = Igniter.Project.Application.app_name(igniter)
      config_file = Keyword.get(opts, :config_file, "config.exs")

      igniter
      |> Config.configure(
        config_file,
        app_name,
        [robot_module, :params | param_path],
        value
      )
      |> load_robot_opts_from_env(robot_module, app_name)
    end

    defp load_robot_opts_from_env(igniter, robot_module, app_name) do
      env_ast =
        Sourceror.parse_string!(
          "Application.get_env(#{inspect(app_name)}, #{inspect(robot_module)}, [])"
        )

      Igniter.Project.Application.add_new_child(igniter, {robot_module, {:code, env_ast}},
        opts_updater: fn zipper ->
          if literal_opts?(zipper) do
            {:ok, Sourceror.Zipper.replace(zipper, env_ast)}
          else
            {:ok, zipper}
          end
        end
      )
    end

    defp literal_opts?(zipper) do
      case Sourceror.Zipper.node(zipper) do
        list when is_list(list) -> true
        {:__block__, _, [list]} when is_list(list) -> true
        _ -> false
      end
    end

    @doc """
    Adds a `link` entry to the robot's `topology do … end` section.

    `body_code` is the DSL inside the link block as a string, e.g.

        visual do
          origin do z(~u(0.1 meter)) end
        end

        joint :shoulder do
          ...
        end

    The section is created if it doesn't already exist. Idempotent on `name`:
    if a top-level link with the same name is already present, the igniter is
    returned unchanged.
    """
    @spec add_topology_link(Igniter.t(), module(), atom(), String.t()) :: Igniter.t()
    def add_topology_link(igniter, robot_module, name, body_code) do
      code = "link :#{name} do\n#{indent(body_code)}\nend\n"
      add_named_dsl_entity(igniter, robot_module, :topology, :link, name, code)
    end

    @doc """
    Populates an existing empty `link` in the robot's topology with `body_code`.

    `link_path` is the chain of link names from the topology root down to the
    leaf to populate, e.g. `[:base_link]` or
    `[:base_link, :shoulder_link, :upper_arm_link]`.

    Idempotent: if the leaf link already has any DSL entities in its body,
    the igniter is returned unchanged so user customisations are preserved.
    If the leaf link is empty, or has no `do` block at all, `body_code` is
    inserted as its body.

    Returns the igniter unchanged if any link in `link_path` doesn't exist.
    """
    @spec populate_link(Igniter.t(), module(), [atom(), ...], String.t()) :: Igniter.t()
    def populate_link(igniter, robot_module, link_path, body_code)
        when is_list(link_path) and link_path != [] do
      Spark.Igniter.update_dsl(igniter, robot_module, [{:section, :topology}], nil, fn zipper ->
        maybe_insert_link_body(zipper, link_path, body_code)
      end)
    end

    defp maybe_insert_link_body(zipper, link_path, body_code) do
      case find_link(zipper, link_path) do
        {:ok, link_zipper} -> insert_if_empty(link_zipper, body_code)
        :error -> {:ok, zipper}
      end
    end

    defp insert_if_empty(link_zipper, body_code) do
      case move_to_own_do_block(link_zipper) do
        {:ok, body_zipper} ->
          if link_body_empty?(body_zipper) do
            {:ok, Common.add_code(body_zipper, body_code)}
          else
            {:ok, link_zipper}
          end

        :error ->
          {:ok, add_do_block(link_zipper, body_code)}
      end
    end

    defp wrap_in_groups([leaf], body_code) do
      "group :#{leaf} do\n#{indent(body_code)}\nend\n"
    end

    defp wrap_in_groups([name | rest], body_code) do
      "group :#{name} do\n#{indent(wrap_in_groups(rest, body_code))}\nend\n"
    end

    defp indent(text) do
      text
      |> String.split("\n")
      |> Enum.map_join("\n", fn
        "" -> ""
        line -> "  " <> line
      end)
    end

    defp add_named_dsl_entity(igniter, robot_module, section, entity, name, code) do
      Spark.Igniter.update_dsl(igniter, robot_module, [{:section, section}], nil, fn zipper ->
        case find_named_entity(zipper, entity, name) do
          {:ok, _entity_zipper} -> {:ok, zipper}
          :error -> {:ok, Common.add_code(zipper, code)}
        end
      end)
    end

    defp add_missing_groups(zipper, [name | rest] = group_path, body_code) do
      case find_named_entity(zipper, :group, name) do
        {:ok, group_zipper} -> add_to_existing_group(group_zipper, rest, body_code)
        :error -> {:ok, Common.add_code(zipper, wrap_in_groups(group_path, body_code))}
      end
    end

    defp add_to_existing_group(group_zipper, [], _body_code), do: {:ok, group_zipper}

    defp add_to_existing_group(group_zipper, rest, body_code) do
      case move_to_own_do_block(group_zipper) do
        {:ok, group_body} ->
          add_missing_groups(group_body, rest, body_code)

        :error ->
          {:ok, add_do_block(group_zipper, wrap_in_groups(rest, body_code))}
      end
    end

    # `Common.move_to_do_block/1` searches onwards from the node rather than
    # within it, so on a call without a `do` block it finds the next one in the
    # file (e.g. the `topology` section's).
    defp move_to_own_do_block(zipper) do
      case Sourceror.Zipper.node(zipper) do
        {_call, _meta, [_ | _] = args} ->
          if match?([{{:__block__, _, [:do]}, _} | _], List.last(args)),
            do: Common.move_to_do_block(zipper),
            else: :error

        _ ->
          :error
      end
    end

    # Sourceror has no helper for giving a call a `do` block, so borrow the
    # `do` keyword from a parsed template and append it to the call's arguments,
    # which keeps the call's existing options. Its `do`/`end` metadata comes too:
    # without it the block is rendered as a `do:` keyword argument.
    defp add_do_block(zipper, body_code) do
      {:template, template_meta, [do_block]} =
        Sourceror.parse_string!("template do\n#{indent(body_code)}\nend\n")

      Sourceror.Zipper.update(zipper, fn {call, meta, args} ->
        block_meta =
          meta
          |> Keyword.delete(:closing)
          |> Keyword.merge(Keyword.take(template_meta, [:do, :end]))

        {call, block_meta, args ++ [do_block]}
      end)
    end

    defp find_link(zipper, [name]), do: find_named_entity(zipper, :link, name)

    defp find_link(zipper, [name | rest]) do
      with {:ok, link_zipper} <- find_named_entity(zipper, :link, name),
           {:ok, body_zipper} <- move_to_own_do_block(link_zipper) do
        find_link(body_zipper, rest)
      end
    end

    defp find_named_entity(zipper, entity, name) do
      case Function.move_to_function_call_in_current_scope(
             zipper,
             entity,
             [1, 2, 3],
             &Function.argument_equals?(&1, 0, name)
           ) do
        {:ok, entity_zipper} -> {:ok, entity_zipper}
        _ -> :error
      end
    end

    defp link_body_empty?(body_zipper) do
      case Sourceror.Zipper.node(body_zipper) do
        nil -> true
        {:__block__, _, []} -> true
        {:__block__, _, [nil]} -> true
        _ -> false
      end
    end
  end
end
