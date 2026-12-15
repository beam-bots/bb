# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Dsl.StateTransformer do
  @moduledoc """
  Collects state definitions and injects state-related functions.

  This transformer:
  - Collects all states defined in the `states` section
  - Adds any of `BB.Dsl.State.built_in/0` the robot didn't define itself
  - Rejects any state shadowing `BB.Dsl.State.reserved_names/0`
  - Adds the robot's pre-disarm state, rejecting a name that is already taken
  - Injects `__bb_states__/0`, `__bb_initial_state__/0` and
    `__bb_pre_disarm_state__/0` functions
  """
  use Spark.Dsl.Transformer

  alias BB.Dsl.State
  alias Spark.Dsl.{Extension, Transformer}
  alias Spark.Error.DslError

  # Names that already mean something else wherever a state is named or
  # reported: `:*` in `allowed_states`, `:armed` and `:executing` in
  # `BB.Robot.Runtime.state/1`, and the booleans and `nil` everywhere.
  @meaningful_names [nil, true, false, :*, :armed, :executing]

  @doc false
  @impl true
  def after?(BB.Dsl.DefaultNameTransformer), do: true
  def after?(_), do: false

  @doc false
  @impl true
  def before?(BB.Dsl.RobotTransformer), do: true
  def before?(_), do: false

  @doc false
  @impl true
  def transform(dsl) do
    user_states = user_states(dsl)
    states = collect_states(user_states)
    pre_disarm = State.pre_disarm_name(dsl)

    cond do
      reserved = Enum.find(user_states, &(&1.name in State.reserved_names())) ->
        {:error, reserved_state_error(dsl, reserved)}

      pre_disarm in State.reserved_names() or Enum.any?(states, &(&1.name == pre_disarm)) ->
        {:error, pre_disarm_taken_error(dsl, pre_disarm)}

      pre_disarm in @meaningful_names ->
        {:error, pre_disarm_meaningful_error(dsl, pre_disarm)}

      true ->
        inject_state_functions(dsl, states ++ [State.pre_disarm(pre_disarm)], pre_disarm)
    end
  end

  defp inject_state_functions(dsl, states, pre_disarm) do
    initial_state = get_initial_state(dsl)
    state_names = Enum.map(states, & &1.name)

    {:ok,
     Transformer.eval(
       dsl,
       [],
       quote do
         @doc false
         def __bb_states__, do: unquote(Macro.escape(states))

         @doc false
         def __bb_state_names__, do: unquote(state_names)

         @doc false
         def __bb_initial_state__, do: unquote(initial_state)

         @doc false
         def __bb_pre_disarm_state__, do: unquote(pre_disarm)
       end
     )}
  end

  defp pre_disarm_taken_error(dsl, name) do
    DslError.exception(
      module: Transformer.get_persisted(dsl, :module),
      path: [:states, :pre_disarm_state],
      message: """
      Cannot use #{inspect(name)} as the pre-disarm state: it is already a state.

      The pre-disarm state is the robot's alone: it is in it only while its
      disarm command runs, and no command can move it there. Pick a name that
      isn't declared in `states`, built in (#{Enum.map_join(State.built_in_names(), ", ", &inspect/1)})
      or reserved (#{Enum.map_join(State.reserved_names(), ", ", &inspect/1)}).
      """
    )
  end

  defp pre_disarm_meaningful_error(dsl, name) do
    DslError.exception(
      module: Transformer.get_persisted(dsl, :module),
      path: [:states, :pre_disarm_state],
      message: """
      Cannot use #{inspect(name)} as the pre-disarm state: it already means something else.

      #{Enum.map_join(@meaningful_names, ", ", &inspect/1)} can't name a state, because
      commands and code that read the robot's state would take it for something
      it isn't.
      """
    )
  end

  defp reserved_state_error(dsl, state) do
    DslError.exception(
      module: Transformer.get_persisted(dsl, :module),
      path: [:states, state.name],
      message: """
      Cannot define a state named #{inspect(state.name)}.

      #{inspect(state.name)} belongs to the safety system: `BB.Safety` puts the
      robot there, `BB.Robot.Runtime.state/1` reports it ahead of the
      operational state machine, and no command runs while the robot is in it.
      A state of your own by that name could never be observed or acted on.

      Reserved: #{Enum.map_join(State.reserved_names(), ", ", &inspect/1)}
      """
    )
  end

  defp user_states(dsl) do
    dsl
    |> Transformer.get_entities([:states])
    |> Enum.filter(&is_struct(&1, State))
  end

  defp collect_states(user_states) do
    declared = Enum.map(user_states, & &1.name)

    Enum.reject(State.built_in(), &(&1.name in declared)) ++ user_states
  end

  defp get_initial_state(dsl) do
    Extension.get_opt(dsl, [:states], :initial_state, :idle)
  end
end
