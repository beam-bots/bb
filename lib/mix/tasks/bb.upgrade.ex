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
      robot application's `priv` directory;
    - every `command` flagged `disarm true` whose `handler` isn't
      `BB.Command.Disarm`, since a custom disarm command now runs the robot
      in its pre-disarm state and is killed if it overruns;
    - every `controller` that is a `BB.Controller.Threshold` or
      `BB.Controller.PatternMatch`, written in full or through an alias the
      module declares, since they now trip on readings they used to ignore
      and follow their parameters, and separately each one that now fails to
      start: a Threshold with a literal `min` above its literal `max`, or a
      literal `field` of `nil` or `[]`, and either with an `action` written
      as something other than a `command` or `handle_event` call.

    In every file, it warns about:

    - each `cancel_timeout:` that isn't a literal integer from 1 to 4000,
      which a robot now refuses to start with, and each other mention of
      `:cancel_timeout`, whose value it can't check;
    - each call to `BB.Command.cancel` or `BB.Robot.Runtime.cancel`, since a
      cancelled command that doesn't stop in time is now killed without
      running its `terminate/2`, and `BB.Robot.Runtime.cancel/1` no longer
      waits for it to stop;
    - each call to `BB.Server.ParamResolution.handle_change`,
      `BB.Transmission.Resolver.resolve_and_subscribe` or
      `BB.Transmission.Resolver.handle_change`, whose arguments or results
      have changed shape;
    - each module that does `use BB.Message` and defines its own `new!/2`,
      which the generated `new!/2` now replaces;
    - each `{:bb, :command_rejected, _, _, _}` tuple, since its reason can
      now be any term a driver replied.

    A remote call is found written in full or through any trailing part of
    its module's name (`Command.cancel`, `Robot.Runtime.cancel`,
    `Runtime.cancel`, `Resolver.handle_change` and so on). One made after
    `import` isn't found.

    ## 0.40.0

    In each module that mentions `BB.Loop`, in full or through an alias the
    module declares, it warns about each `handle_info/2` clause whose message
    is `:tick`, or a variable its guard compares with `:tick`, since a
    rate-clocked loop's ticks are now `{:timeout, ref, :tick}` and go to
    `BB.Loop.tick/2`.

    In every file, it warns about each call that hands `:tick` to the
    `handle_info/2` of one of those modules, such as a test driving its loop,
    since `BB.Loop.tick/2` ignores a tick that isn't from the loop's pending
    timer. The module is found through any trailing part of its name, as a
    remote call is above, or through an alias the calling module declares,
    `as:` included.

    In every file that names one of those modules, it warns about each
    `assert_receive`, `assert_received`, `refute_receive`, `refute_received`
    and `receive` clause matching a bare `:tick`, since a test waiting for
    the loop's own timer that way now times out, and one refuting it always
    passes.
    """

    use Igniter.Mix.Task

    @guide "https://hexdocs.pm/bb/upgrade-bb.html"
    @max_cancel_timeout 4_000
    @reactive_controllers [[:BB, :Controller, :PatternMatch], [:BB, :Controller, :Threshold]]
    @remote_calls [
      {[:BB, :Command], :cancel, :command_cancel},
      {[:BB, :Robot, :Runtime], :cancel, :command_cancel},
      {[:BB, :Server, :ParamResolution], :handle_change, :param_resolution_change},
      {[:BB, :Transmission, :Resolver], :handle_change, :transmission_resolver},
      {[:BB, :Transmission, :Resolver], :resolve_and_subscribe, :transmission_resolver}
    ]
    @sources "{config,lib,test}/**/*.{ex,exs}"

    @impl Igniter.Mix.Task
    def info(_argv, _parent) do
      %Igniter.Mix.Task.Info{positional: [:from, :to]}
    end

    @impl Igniter.Mix.Task
    def igniter(igniter) do
      %{from: from, to: to} = igniter.args.positional
      upgrades = %{"0.39.0" => [&report_0_39_0/2], "0.40.0" => [&report_0_40_0/2]}

      Igniter.Upgrades.run(igniter, from, to, upgrades, custom_opts: igniter.args.options)
    end

    defp report_0_39_0(igniter, _opts) do
      checks = [
        &robot_findings/1,
        &message_findings/1,
        &cancel_timeout_findings/1,
        &remote_call_findings/1,
        &command_rejected_findings/1
      ]

      {igniter, sources} = project_sources(igniter)

      igniter
      |> report(sources, checks)
      |> Igniter.add_notice("""
      bb 0.39.0 also changes behaviour that can't be found in source: reactive
      controllers, command events, parameter refusals and more. Read the upgrade
      guide before running the robot: #{@guide}
      """)
    end

    defp report_0_40_0(igniter, _opts) do
      {igniter, sources} = project_sources(igniter)

      loop_owners =
        Enum.flat_map(sources, &(&1 |> Rewrite.Source.get(:quoted) |> loop_owners()))

      checks = [&loop_tick_findings/1, &loop_tick_call_findings(&1, loop_owners)]

      igniter
      |> report(sources, checks)
      |> Igniter.add_notice("""
      bb 0.40.0 also makes changes the compiler reports, such as a `param()` in
      a component's options that names no parameter. Read the upgrade guide
      before running the robot: #{@guide}
      """)
    end

    defp project_sources(igniter) do
      glob = GlobEx.compile!(@sources)
      igniter = Igniter.include_glob(igniter, glob)

      # Under `mix igniter.upgrade` other packages' upgrade tasks share this
      # igniter, so it can hold sources they loaded from anywhere.
      sources =
        igniter.rewrite
        |> Rewrite.sources()
        |> Enum.filter(&GlobEx.match?(glob, &1.path))
        |> Enum.sort_by(& &1.path)

      {igniter, sources}
    end

    defp report(igniter, sources, checks) do
      sources
      |> Enum.flat_map(&findings_in(&1, checks))
      |> Enum.group_by(&elem(&1, 0), &Tuple.delete_at(&1, 0))
      |> Enum.sort()
      |> Enum.reduce(igniter, fn {kind, locations}, igniter ->
        Igniter.add_warning(igniter, warning(kind, locations))
      end)
    end

    defp findings_in(source, checks) do
      ast = Rewrite.Source.get(source, :quoted)

      checks
      |> Enum.flat_map(& &1.(ast))
      |> Enum.map(&put_elem(&1, 1, "#{source.path}:#{elem(&1, 1)}"))
    end

    defp robot_findings(ast) do
      {_ast, findings} =
        Macro.prewalk(ast, [], fn
          {:defmodule, _meta, [_name, body]} = node, findings ->
            if uses?(body, [:BB]),
              do: {node, body |> expand_aliases() |> walk_robot(:off_joint, findings)},
              else: {node, findings}

          node, findings ->
            {node, findings}
        end)

      Enum.reverse(findings)
    end

    defp message_findings(ast) do
      {_ast, findings} =
        Macro.prewalk(ast, [], fn
          {:defmodule, _meta, [_name, body]} = node, findings ->
            if uses?(body, [:BB, :Message]),
              do: {node, Enum.reduce(do_body([body]), findings, &message_new_finding/2)},
              else: {node, findings}

          node, findings ->
            {node, findings}
        end)

      Enum.reverse(findings)
    end

    defp message_new_finding({:def, meta, [{:when, _, [head | _guards]} | _body]}, findings),
      do: message_new_finding({:def, meta, [head]}, findings)

    defp message_new_finding({:def, meta, [{:new!, _, [_frame_id, _attrs]} | _body]}, findings),
      do: [{:message_new, meta[:line]} | findings]

    defp message_new_finding(_statement, findings), do: findings

    defp loop_tick_findings(ast) do
      ast
      |> loop_tick_handlers()
      |> Enum.flat_map(fn {_module, findings} -> findings end)
    end

    defp loop_owners(ast) do
      for {{:__aliases__, _meta, module}, [_finding | _]} <- loop_tick_handlers(ast), do: module
    end

    # A test of a loop's owner is found through any trailing part of the
    # owner's name, as remote calls are, once the test's aliases are
    # expanded, and wherever the owner is defined in the project.
    defp loop_tick_call_findings(ast, loop_owners) do
      ast = expand_module_aliases(ast)

      owner? = fn aliases ->
        Enum.any?(loop_owners, &(aliases == Enum.take(&1, -length(aliases))))
      end

      {_ast, {refers?, findings}} =
        Macro.prewalk(ast, {false, []}, fn node, {refers?, findings} ->
          {node,
           {refers? or owner_alias?(node, owner?), loop_tick_call_finding(node, findings, owner?)}}
        end)

      findings = Enum.reverse(findings)

      # A bare `:tick` is a common message, so a wait for one is only the
      # loop's in a file that names a loop owner.
      if refers?,
        do: findings,
        else: Enum.reject(findings, &match?({:loop_tick_wait, _line}, &1))
    end

    defp expand_module_aliases(ast) do
      Macro.prewalk(ast, fn
        {:defmodule, meta, [name, body]} -> {:defmodule, meta, [name, expand_aliases(body)]}
        node -> node
      end)
    end

    defp owner_alias?({:__aliases__, _meta, aliases}, owner?), do: owner?.(aliases)
    defp owner_alias?(_node, _owner?), do: false

    defp loop_tick_call_finding(
           {{:., _, [{:__aliases__, _, aliases}, :handle_info]}, meta,
            [{:__block__, _, [:tick]}, _state]},
           findings,
           owner?
         ) do
      if owner?.(aliases), do: [{:loop_tick_call, meta[:line]} | findings], else: findings
    end

    defp loop_tick_call_finding(
           {macro, meta, [{:__block__, _, [:tick]} | _timeout]},
           findings,
           _owner?
         )
         when macro in [:assert_receive, :assert_received, :refute_receive, :refute_received],
         do: [{:loop_tick_wait, meta[:line]} | findings]

    defp loop_tick_call_finding({:receive, _meta, [clauses]}, findings, _owner?) do
      clauses
      |> keyword_value(:do)
      |> List.wrap()
      |> Enum.reduce(findings, fn
        {:->, meta, [[{:__block__, _, [:tick]}], _body]}, findings ->
          [{:loop_tick_wait, meta[:line]} | findings]

        _clause, findings ->
          findings
      end)
    end

    defp loop_tick_call_finding(_node, findings, _owner?), do: findings

    defp loop_tick_handlers(ast) do
      {_ast, modules} =
        Macro.prewalk(ast, [], fn
          {:defmodule, _meta, [name, body]} = node, modules ->
            if mentions_loop?(body) do
              findings =
                [body] |> do_body() |> Enum.reduce([], &loop_tick_finding/2) |> Enum.reverse()

              {node, [{name, findings} | modules]}
            else
              {node, modules}
            end

          node, modules ->
            {node, modules}
        end)

      Enum.reverse(modules)
    end

    defp mentions_loop?(body) do
      {_body, found?} =
        body
        |> expand_aliases()
        |> Macro.prewalk(false, fn
          {:__aliases__, _meta, [:BB, :Loop]} = node, _found? -> {node, true}
          node, found? -> {node, found?}
        end)

      found?
    end

    defp loop_tick_finding(
           {:def, meta,
            [{:when, _, [{:handle_info, _, [{name, _, context}, _state]}, guards]} | _]},
           findings
         )
         when is_atom(name) and is_atom(context) do
      if compares_with_tick?(guards, name),
        do: [{:loop_tick, meta[:line]} | findings],
        else: findings
    end

    defp loop_tick_finding({:def, meta, [{:when, _, [head | _guards]} | _body]}, findings),
      do: loop_tick_finding({:def, meta, [head]}, findings)

    defp loop_tick_finding(
           {:def, meta, [{:handle_info, _, [{:__block__, _, [:tick]}, _state]} | _body]},
           findings
         ),
         do: [{:loop_tick, meta[:line]} | findings]

    defp loop_tick_finding(_statement, findings), do: findings

    defp compares_with_tick?(guards, name) do
      {_guards, found?} =
        Macro.prewalk(guards, false, fn
          {op, _, [{^name, _, context}, {:__block__, _, [:tick]}]} = node, _found?
          when op in [:==, :===] and is_atom(context) ->
            {node, true}

          {op, _, [{:__block__, _, [:tick]}, {^name, _, context}]} = node, _found?
          when op in [:==, :===] and is_atom(context) ->
            {node, true}

          node, found? ->
            {node, found?}
        end)

      found?
    end

    defp uses?(body, module) do
      [body]
      |> do_body()
      |> Enum.any?(&match?({:use, _meta, [{:__aliases__, _, ^module} | _]}, &1))
    end

    # Rewrites each alias the module declares at its top level to the module it
    # names, so the walk can compare entities' modules in full.
    defp expand_aliases(body) do
      aliases = [body] |> do_body() |> Enum.reduce(%{}, &declared_aliases/2)

      Macro.prewalk(body, fn
        {:__aliases__, meta, [name | rest]} when is_map_key(aliases, name) ->
          {:__aliases__, meta, Map.fetch!(aliases, name) ++ rest}

        node ->
          node
      end)
    end

    defp declared_aliases({:alias, _meta, [{:__aliases__, _, module}]}, aliases),
      do: Map.put(aliases, List.last(module), module)

    defp declared_aliases({:alias, _meta, [{:__aliases__, _, module}, opts]}, aliases) do
      case keyword_value(opts, :as) do
        {:__aliases__, _, [name]} -> Map.put(aliases, name, module)
        nil -> Map.put(aliases, List.last(module), module)
        _computed -> aliases
      end
    end

    defp declared_aliases(
           {:alias, _meta, [{{:., _, [{:__aliases__, _, base}, :{}]}, _, children}]},
           aliases
         ) do
      Enum.reduce(children, aliases, fn
        {:__aliases__, _, child}, aliases -> Map.put(aliases, List.last(child), base ++ child)
        _child, aliases -> aliases
      end)
    end

    defp declared_aliases(_statement, aliases), do: aliases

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

    defp walk_robot({:command, meta, args}, _place, findings) when is_list(args) do
      if custom_disarm_command?(args),
        do: [{:custom_disarm_command, meta[:line]} | findings],
        else: findings
    end

    defp walk_robot({:controller, meta, [_name, child_spec | _rest]}, _place, findings) do
      case controller_module(child_spec) do
        {module, options} when module in @reactive_controllers ->
          module
          |> reactive_controller_findings(options, meta[:line])
          |> Enum.concat([{:reactive_controller, meta[:line]} | findings])

        _other ->
          findings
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

    # A mesh's filename as `{:ok, value}` when it's a literal.
    defp mesh_filename(args) do
      case entity_option(args, :filename) do
        nil -> :error
        value -> literal(value)
      end
    end

    # An alias the robot doesn't declare is taken not to be `BB.Command.Disarm`:
    # a warning only names a place to look.
    defp custom_disarm_command?(args) do
      match?({:__block__, _, [true]}, entity_option(args, :disarm)) and
        not disarm_handler?(entity_option(args, :handler))
    end

    defp disarm_handler?({:__aliases__, _meta, [:BB, :Command, :Disarm]}), do: true
    defp disarm_handler?({:__block__, _meta, [{handler, _opts}]}), do: disarm_handler?(handler)
    defp disarm_handler?(_handler), do: false

    defp controller_module({:__block__, _meta, [{{:__aliases__, _, module}, options}]}),
      do: {module, options}

    defp controller_module({:__aliases__, _meta, module}), do: {module, []}
    defp controller_module(_child_spec), do: :error

    defp reactive_controller_findings(module, options, line) do
      threshold? = module == [:BB, :Controller, :Threshold]

      checks = [
        controller_action: not_an_action?(keyword_value(options, :action)),
        empty_threshold_field: threshold? and empty_field?(keyword_value(options, :field)),
        inverted_threshold: threshold? and inverted_band?(options)
      ]

      for {kind, true} <- checks, do: {kind, line}
    end

    defp empty_field?({:__block__, _meta, [field]}), do: field in [nil, []]
    defp empty_field?(_field), do: false

    defp inverted_band?(options) do
      with {:ok, min} <- number_literal(keyword_value(options, :min)),
           {:ok, max} <- number_literal(keyword_value(options, :max)) do
        min > max
      else
        :error -> false
      end
    end

    # Only a value that can't be an action struct is flagged: a variable, a
    # module attribute or another call may hold one.
    defp not_an_action?({:__block__, _meta, [value]})
         when is_atom(value) or is_number(value) or is_binary(value) or is_list(value) or
                (is_tuple(value) and tuple_size(value) == 2),
         do: true

    defp not_an_action?({form, _meta, _args}) when form in [:&, :__aliases__, :fn, :{}, :%{}],
      do: true

    defp not_an_action?(_action), do: false

    defp number_literal({:-, _meta, [{:__block__, _, [number]}]}) when is_number(number),
      do: {:ok, -number}

    defp number_literal({:__block__, _meta, [number]}) when is_number(number), do: {:ok, number}
    defp number_literal(_value), do: :error

    # An entity option's value, from either `key value` in its block or
    # `key: value` in its arguments.
    defp entity_option(args, key) do
      in_block =
        Enum.find_value(do_body(args), fn
          {^key, _meta, [value]} -> value
          _statement -> nil
        end)

      in_block || Enum.find_value(args, &keyword_value(&1, key))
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

    # `Command.cancel` is taken to be `BB.Command` aliased, and so on for any
    # trailing part of a module's name: a warning only names a place to look.
    defp remote_call_findings(ast) do
      {_ast, findings} =
        Macro.prewalk(ast, [], fn
          {{:., _, [{:__aliases__, _, aliases}, function]}, meta, _args} = node, findings ->
            case remote_call_kind(aliases, function) do
              nil -> {node, findings}
              kind -> {node, [{kind, meta[:line]} | findings]}
            end

          node, findings ->
            {node, findings}
        end)

      Enum.reverse(findings)
    end

    defp remote_call_kind(aliases, function) do
      Enum.find_value(@remote_calls, fn {module, called, kind} ->
        if called == function and aliases == Enum.take(module, -length(aliases)), do: kind
      end)
    end

    defp command_rejected_findings(ast) do
      {_ast, findings} =
        Macro.prewalk(ast, [], fn
          {:{}, meta,
           [{:__block__, _, [:bb]}, {:__block__, _, [:command_rejected]}, _actuator, _id, _reason]} =
              node,
          findings ->
            {node, [{:command_rejected, meta[:line]} | findings]}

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

    defp keyword_value({:__block__, _meta, [pairs]}, key) when is_list(pairs),
      do: keyword_value(pairs, key)

    defp keyword_value(pairs, key) when is_list(pairs) do
      Enum.find_value(pairs, fn
        {{:__block__, _meta, [^key]}, value} -> value
        _pair -> nil
      end)
    end

    defp keyword_value(_arg, _key), do: nil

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
      `BB.Command.cancel/1`, or of `BB.Command.cancel/2` by execution id, and
      one stopped with `BB.Robot.Runtime.cancel/1` after the robot's
      `:cancel_timeout`, where it used to wait for as long as the command took.
      A killed command's `terminate/2` and `result/1` don't run, so a command
      that makes its hardware safe in `terminate/2`, and takes longer than
      that, now skips it. `BB.Robot.Runtime.cancel/1` also returns as soon as
      it has asked the command to stop, where it used to return once the
      command had stopped, so a command started straight after it can be
      refused while the cancelled one is still stopping: wait for it first,
      with `BB.Command.await/2` or its final `BB.Command.Event`. Check the
      commands each of these cancels:

      #{list(locations)}
      """
    end

    defp warning(:command_rejected, locations) do
      """
      bb 0.39.0 passes a driver's refusal on in `{:bb, :command_rejected, ...}`
      as the driver gave it, so its reason can be any term, not only a
      `BB.Error`. Format it with `inspect/1` rather than `Exception.message/1`,
      which raises on anything that isn't an exception. A caller that sets
      `reply_on_reject?` now gets this message when the driver refuses a
      command too, where it used to hear only about the framework's refusals,
      so it must read its mailbox. Check each of these:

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

    defp warning(:controller_action, locations) do
      """
      bb 0.39.0 refuses to start a `BB.Controller.Threshold` or
      `BB.Controller.PatternMatch` whose `action` isn't a `command(...)` or
      `handle_event(...)` action, where it used to accept any term. The
      `action` of each of these is written as a literal, an alias or an
      anonymous function instead:

      #{list(locations)}
      """
    end

    defp warning(:custom_disarm_command, locations) do
      """
      bb 0.39.0 changes how a custom disarm command, one flagged `disarm true`
      with a handler of its own, runs:

        * While it runs, the robot is in its pre-disarm state,
          `:preparing_to_disarm` unless the `states` section's
          `pre_disarm_state` renames it. Only commands that list that state in
          `allowed_states` can start then, and `:*` doesn't include it, so add
          it to the commands its pre-disarm work runs. While the disarm
          command's category allows one command at a time, they must belong
          to another.
        * `BB.Safety.disarm/2` waits for the command's `timeout` plus 5 seconds,
          or 30 seconds if it has none, where it used to wait for ever. Then
          it kills it, latches the robot in `:error` and runs the robot's
          disarm callbacks. Give it a `timeout` that covers its work.
        * Its handler's `init/1` must not change the safety state: disarm in
          `handle_command/3`, through `BB.Safety.Controller.disarm/2`.
        * Do pre-disarm motion, such as parking, through those commands,
          which wait for the commands the disarm cancelled to stop, rather
          than by driving actuators from the handler, which nothing holds
          back.

      Check each of these:

      #{list(locations)}
      """
    end

    defp warning(:empty_threshold_field, locations) do
      """
      bb 0.39.0 refuses to start a `BB.Controller.Threshold` whose `field` is
      `nil` or `[]`, which made the whole payload the reading, and its
      restarts fail the same way until the robot latches `:error`. Name the
      field each of these checks:

      #{list(locations)}
      """
    end

    defp warning(:inverted_threshold, locations) do
      """
      bb 0.39.0 refuses to start a `BB.Controller.Threshold` whose `min` is
      above its `max`, which made every reading out of range, and its restarts
      fail the same way until the robot latches `:error`. Fix the bounds of
      each of these:

      #{list(locations)}
      """
    end

    defp warning(:loop_tick, locations) do
      """
      bb 0.40.0 delivers a rate-clocked `BB.Loop`'s ticks as
      `{:timeout, ref, :tick}`, where they used to be a bare `:tick`, and
      replaces `BB.Loop.tick/1` with `BB.Loop.tick/2`, which takes that whole
      message. It returns `:ignore` for a tick that isn't from the loop's
      pending timer, such as one that arrives after `BB.Loop.cancel/1`: keep
      the state you had. A `handle_info(:tick, ...)` clause no longer matches
      the loop's ticks, so the loop never steps, and a process with no
      catch-all clause crashes on its first tick. `BB.Loop.arm/1` now raises
      on a loop that is already armed. Update each of these:

      #{list(locations)}
      """
    end

    defp warning(:loop_tick_call, locations) do
      """
      bb 0.40.0's `BB.Loop.tick/2` ignores a tick on a loop that isn't armed,
      and one that isn't from the loop's pending timer, where `BB.Loop.tick/1`
      started a run on an unarmed loop. A test that hands `:tick` to a loop
      owner's `handle_info/2` no longer reaches its tick handler. Arm the loop
      and hand in its own tick instead,
      `handle_info({:timeout, loop.tick_ref, :tick}, %{state | loop: loop})`
      after `loop = BB.Loop.arm(loop)`. The tick re-arms the loop, so the
      timer the test pre-empted is ignored when it fires. Update each of
      these:

      #{list(locations)}
      """
    end

    defp warning(:loop_tick_wait, locations) do
      """
      bb 0.40.0 delivers a rate-clocked `BB.Loop`'s ticks as
      `{:timeout, ref, :tick}`, where they used to be a bare `:tick`. A test
      that waits for the loop's own timer with a bare `:tick` now times out,
      and one that refutes it always passes. Match
      `{:timeout, ^ref, :tick}` with the loop's `tick_ref` instead, or hand
      the owner its tick directly. Update each of these, in files that name a
      loop's owner:

      #{list(locations)}
      """
    end

    defp warning(:message_new, locations) do
      """
      bb 0.39.0's `use BB.Message` defines `new!/2`, which builds a
      `BB.Message` with the module as its payload. It runs in place of a
      payload module's own `new!/2`, which is never called. Delete each of
      these, and move anything it did that the generated one doesn't
      elsewhere:

      #{list(locations)}
      """
    end

    defp warning(:param_resolution_change, locations) do
      """
      bb 0.39.0 changes `BB.Server.ParamResolution.handle_change/4`. Its third
      argument is now the map of parameter values the server keeps, from
      `values/2`, rather than the raw options, and it returns
      `{:changed, values}` rather than `{:changed, resolved_opts}`: put the
      values back into the options with `substitute/2`. It also returns
      `:ignored` for a change that leaves the value as it was. Update each of
      these:

      #{list(locations)}
      """
    end

    defp warning(:reactive_controller, locations) do
      """
      bb 0.39.0 changes `BB.Controller.Threshold` and
      `BB.Controller.PatternMatch`. A Threshold now trips on a `nil` reading
      unless `allow_nil?: true`, where it used to ignore it, and on a reading
      that isn't a number, which it used to compare by term order, it runs
      its action and then crashes; readings that keep arriving like that crash
      it until the restarts escalate and the robot latches `:error`. Options
      that reference a parameter now follow it when it changes, where they
      used to keep the value the controller started with. Check each of
      these:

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

    defp warning(:transmission_resolver, locations) do
      """
      bb 0.39.0 changes `BB.Transmission.Resolver`.
      `resolve_and_subscribe/3` now returns
      `{transmission, subscriptions, values}`, where it returned
      `{transmission, subscriptions}`. `handle_change/6` is now
      `handle_change/7`: it takes the values after the subscriptions, returns
      `{:changed, transmission, values}`, and returns `:ignored` for a change
      that leaves the value as it was. Update each of these:

      #{list(locations)}
      """
    end

    defp list(locations, format \\ fn [location] -> location end) do
      Enum.map_join(locations, "\n", &"    #{format.(Tuple.to_list(&1))}")
    end
  end
end
