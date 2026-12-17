# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Dsl.ValidateStateRefsTransformer do
  @moduledoc """
  Validates that state references in commands are valid, failing the compile
  if one isn't.

  This transformer checks:
  - All states in `allowed_states` are defined in the `states` section, are
    one of `BB.Dsl.State.built_in/0`, or are the pre-disarm state
  - The `initial_state` setting references a defined state
  - Commands using `BB.Command.SetState` name a valid state with `to:`. A bare
    `BB.Command.SetState` handler names none, so it is rejected

  Only a disarm puts the robot in its pre-disarm state, so it isn't a valid
  `initial_state` or `SetState` target.

  It runs after `BB.Dsl.WildcardExpansionTransformer`, so `:*` has already been
  expanded to the states it stands for.
  """

  use Spark.Dsl.Transformer

  alias BB.Dsl.{Command, State}
  alias Spark.Dsl.{Extension, Transformer}
  alias Spark.Error.DslError

  @doc false
  @impl true
  def after?(BB.Dsl.WildcardExpansionTransformer), do: true
  def after?(_), do: false

  @doc false
  @impl true
  def before?(BB.Dsl.CommandTransformer), do: true
  def before?(BB.Dsl.RobotTransformer), do: true
  def before?(_), do: false

  @doc false
  @impl true
  def transform(dsl_state) do
    module = Transformer.get_persisted(dsl_state, :module)
    states = collect_state_names(dsl_state)
    runnable_states = states ++ [State.pre_disarm_name(dsl_state)]

    with :ok <- verify_initial_state(dsl_state, states, module),
         :ok <- verify_command_allowed_states(dsl_state, runnable_states, module),
         :ok <- verify_set_state_targets(dsl_state, states, module) do
      {:ok, dsl_state}
    end
  end

  defp collect_state_names(dsl_state) do
    user_states =
      dsl_state
      |> Transformer.get_entities([:states])
      |> Enum.filter(&is_struct(&1, State))
      |> Enum.map(& &1.name)

    Enum.uniq(State.built_in_names() ++ user_states)
  end

  defp verify_initial_state(dsl_state, valid_states, module) do
    initial_state = Extension.get_opt(dsl_state, [:states], :initial_state, :idle)

    if initial_state in valid_states do
      :ok
    else
      {:error,
       DslError.exception(
         module: module,
         path: [:states, :initial_state],
         message: """
         Invalid initial_state: #{inspect(initial_state)}

         Valid states: #{inspect(valid_states)}
         """
       )}
    end
  end

  defp verify_command_allowed_states(dsl_state, valid_states, module) do
    dsl_state
    |> Transformer.get_entities([:commands])
    |> Enum.filter(&is_struct(&1, Command))
    |> Enum.reduce_while(:ok, fn command, :ok ->
      invalid_states = command.allowed_states -- valid_states

      if invalid_states == [] do
        {:cont, :ok}
      else
        {:halt,
         {:error,
          DslError.exception(
            module: module,
            path: [:commands, command.name, :allowed_states],
            message: """
            Command #{inspect(command.name)} references undefined states: #{inspect(invalid_states)}

            Valid states: #{inspect(valid_states)}

            Use :* to allow a command to run in any state, or list specific states.
            """
          )}}
      end
    end)
  end

  defp verify_set_state_targets(dsl_state, valid_states, module) do
    dsl_state
    |> Transformer.get_entities([:commands])
    |> Enum.filter(&is_struct(&1, Command))
    |> Enum.reduce_while(:ok, fn command, :ok ->
      case command.handler do
        BB.Command.SetState ->
          verify_set_state_target(command, [], valid_states, module)

        {BB.Command.SetState, opts} ->
          verify_set_state_target(command, opts, valid_states, module)

        _ ->
          {:cont, :ok}
      end
    end)
  end

  defp verify_set_state_target(command, opts, valid_states, module) do
    case Keyword.get_values(opts, :to) do
      targets when targets in [[], [nil]] ->
        {:halt,
         {:error,
          DslError.exception(
            module: module,
            path: [:commands, command.name, :handler],
            message: """
            BB.Command.SetState requires a :to option specifying the target state.

            Example: {BB.Command.SetState, to: :recording}
            """
          )}}

      [target] ->
        if target in valid_states do
          {:cont, :ok}
        else
          {:halt,
           {:error,
            DslError.exception(
              module: module,
              path: [:commands, command.name, :handler],
              message: """
              BB.Command.SetState targets undefined state: #{inspect(target)}

              Valid states: #{inspect(valid_states)}
              """
            )}}
        end

      targets ->
        {:halt,
         {:error,
          DslError.exception(
            module: module,
            path: [:commands, command.name, :handler],
            message: """
            BB.Command.SetState takes a single :to option, got #{length(targets)}: #{inspect(targets)}

            The command would target the last one, so name only that.
            """
          )}}
    end
  end
end
