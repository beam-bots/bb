# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Dsl.PreDisarmStateTest do
  @moduledoc """
  The pre-disarm state: named by the `states` section's `pre_disarm_state`
  option, runnable only by commands that name it, and entered only by a disarm.

  Compiles via `Code.compile_string/1` so DSL errors can be asserted on rather
  than taking the test process down with them.
  """
  use ExUnit.Case, async: true

  alias BB.Dsl.Info
  alias Spark.Dsl.Extension

  defp compile_robot(prefix, body) do
    Code.compile_string("""
    defmodule #{prefix}#{System.unique_integer([:positive])} do
      use BB

      #{body}

      topology do
        link :base
      end
    end
    """)
  end

  defp robot(prefix, body) do
    [{robot, _} | _] = compile_robot(prefix, body)
    robot
  end

  defp allowed_states(robot, command_name) do
    robot
    |> Extension.get_entities([:commands])
    |> Enum.find(&(&1.name == command_name))
    |> Map.fetch!(:allowed_states)
  end

  test "is :preparing_to_disarm unless the robot names it" do
    robot = robot("BB.Dsl.PreDisarmStateTest.Default", "")

    assert Info.pre_disarm_state(robot) == :preparing_to_disarm
    assert :preparing_to_disarm in Info.state_names(robot)
  end

  test "can be named by the robot" do
    robot =
      robot("BB.Dsl.PreDisarmStateTest.Named", """
      states do
        pre_disarm_state :parking
      end
      """)

    assert Info.pre_disarm_state(robot) == :parking
    assert :parking in Info.state_names(robot)
    refute :preparing_to_disarm in Info.state_names(robot)
  end

  test "can be named in a command's allowed_states" do
    robot =
      robot("BB.Dsl.PreDisarmStateTest.Allowed", """
      commands do
        command :park do
          handler BB.Test.ImmediateSuccessCommand
          allowed_states [:idle, :preparing_to_disarm]
        end
      end
      """)

    assert :preparing_to_disarm in allowed_states(robot, :park)
  end

  test "isn't included in :*" do
    robot =
      robot("BB.Dsl.PreDisarmStateTest.Wildcard", """
      commands do
        command :anything do
          handler BB.Test.ImmediateSuccessCommand
          allowed_states :*
        end
      end
      """)

    assert :idle in allowed_states(robot, :anything)
    refute :preparing_to_disarm in allowed_states(robot, :anything)
  end

  for {kind, name, states} <- [
        {"a declared state", :parking, "state :parking"},
        {"a built-in state", :idle, ""},
        {"a reserved state", :disarming, ""}
      ] do
    test "can't be #{kind}" do
      assert_raise Spark.Error.DslError,
                   ~r/Cannot use #{inspect(unquote(name))} as the pre-disarm state/,
                   fn ->
                     compile_robot("BB.Dsl.PreDisarmStateTest.Taken", """
                     states do
                       pre_disarm_state #{inspect(unquote(name))}
                       #{unquote(states)}
                     end
                     """)
                   end
    end
  end

  for name <- [nil, true, :*, :armed, :executing] do
    test "can't be #{inspect(name)}" do
      assert_raise Spark.Error.DslError,
                   ~r/Cannot use #{Regex.escape(inspect(unquote(name)))} as the pre-disarm state: it already means something else/,
                   fn ->
                     compile_robot("BB.Dsl.PreDisarmStateTest.Meaningful", """
                     states do
                       pre_disarm_state #{inspect(unquote(name))}
                     end
                     """)
                   end
    end
  end

  test "isn't a valid initial state" do
    assert_raise Spark.Error.DslError, ~r/Invalid initial_state: :preparing_to_disarm/, fn ->
      compile_robot("BB.Dsl.PreDisarmStateTest.Initial", """
      states do
        initial_state :preparing_to_disarm
      end
      """)
    end
  end

  test "isn't a valid initial state under a name the robot gives it" do
    assert_raise Spark.Error.DslError, ~r/Invalid initial_state: :parking/, fn ->
      compile_robot("BB.Dsl.PreDisarmStateTest.InitialNamed", """
      states do
        pre_disarm_state :parking
        initial_state :parking
      end
      """)
    end
  end

  test "isn't a valid SetState target" do
    assert_raise Spark.Error.DslError,
                 ~r/targets undefined state: :preparing_to_disarm/,
                 fn ->
                   compile_robot("BB.Dsl.PreDisarmStateTest.SetState", """
                   commands do
                     command :enter do
                       handler {BB.Command.SetState, to: :preparing_to_disarm}
                       allowed_states [:idle]
                     end
                   end
                   """)
                 end
  end
end
