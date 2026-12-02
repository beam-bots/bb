# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule Mix.Tasks.Bb.AddRobotTest do
  use ExUnit.Case
  import Igniter.Test

  alias Igniter.Code.Function

  @moduletag :igniter

  test "creates a robot module with default name" do
    test_project()
    |> Igniter.compose_task("bb.add_robot")
    |> assert_creates("lib/test/robot.ex")
  end

  test "creates a robot module with custom name" do
    test_project()
    |> Igniter.compose_task("bb.add_robot", ["--robot", "Test.Robots.MainRobot"])
    |> assert_creates("lib/test/robots/main_robot.ex", """
    defmodule Test.Robots.MainRobot do
      use BB

      commands do
        command :arm do
          handler(BB.Command.Arm)
          allowed_states([:disarmed])
        end

        command :disarm do
          handler(BB.Command.Disarm)
          allowed_states([:idle])
        end
      end

      topology do
        link :base_link do
        end
      end
    end
    """)
  end

  test "adds robot to supervision tree" do
    igniter =
      test_project()
      |> Igniter.compose_task("bb.add_robot", ["--robot", "Test.MyRobot"])

    assert_creates(igniter, "lib/test/application.ex")

    {_, source} = Rewrite.source(igniter.rewrite, "lib/test/application.ex")
    assert source.content =~ "{Test.MyRobot, robot_opts()}"
    assert source.content =~ "defp robot_opts do"

    assert source.content =~ """
             defp robot_opts do
               opts = Application.get_env(:test, Test.MyRobot, [])

               if System.get_env("SIMULATE") do
                 Keyword.put(opts, :simulation, :kinematic)
               else
                 opts
               end
             end
           """
  end

  describe "generated robot_opts/0" do
    setup do
      on_exit(fn ->
        Application.delete_env(:test, Test.MyRobot)
        System.delete_env("SIMULATE")
      end)

      Application.put_env(:test, Test.MyRobot, params: [config: [bus: "i2c-1"]])

      %{robot_opts: generated_robot_opts_body()}
    end

    test "returns the configured options when not simulating", %{robot_opts: robot_opts} do
      System.delete_env("SIMULATE")

      assert {[params: [config: [bus: "i2c-1"]]], _} = Code.eval_string(robot_opts)
    end

    test "keeps the configured options and adds kinematic simulation under SIMULATE",
         %{robot_opts: robot_opts} do
      System.put_env("SIMULATE", "1")

      {opts, _} = Code.eval_string(robot_opts)

      assert opts[:params] == [config: [bus: "i2c-1"]]
      assert opts[:simulation] == :kinematic
    end
  end

  test "can add multiple robots" do
    test_project()
    |> Igniter.compose_task("bb.add_robot", ["--robot", "Test.Robot1"])
    |> apply_igniter!()
    |> Igniter.compose_task("bb.add_robot", ["--robot", "Test.Robot2"])
    |> assert_creates("lib/test/robot2.ex")
  end

  test "running twice for the same robot is a no-op (no `File already exists` issue)" do
    igniter =
      test_project()
      |> Igniter.compose_task("bb.add_robot")
      |> apply_igniter!()
      |> Igniter.compose_task("bb.add_robot")

    assert igniter.issues == [],
           "expected no issues on a re-run, got: #{inspect(igniter.issues)}"

    assert_unchanged(igniter)
  end

  defp generated_robot_opts_body do
    igniter =
      test_project()
      |> Igniter.compose_task("bb.add_robot", ["--robot", "Test.MyRobot"])

    {_, source} = Rewrite.source(igniter.rewrite, "lib/test/application.ex")

    {:ok, body} =
      source.content
      |> Sourceror.parse_string!()
      |> Sourceror.Zipper.zip()
      |> Function.move_to_defp(:robot_opts, 0)

    body |> Sourceror.Zipper.node() |> Sourceror.to_string()
  end
end
