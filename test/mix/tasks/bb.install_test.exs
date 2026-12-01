# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule Mix.Tasks.Bb.InstallTest do
  use ExUnit.Case
  import Igniter.Test

  @moduletag :igniter

  setup do
    previous_shell = Mix.shell()
    Mix.shell(Mix.Shell.Process)
    on_exit(fn -> Mix.shell(previous_shell) end)
  end

  test "creates a robot module with default name" do
    test_project()
    |> Igniter.compose_task("bb.install", ["--yes"])
    |> assert_creates("lib/test/robot.ex", """
    defmodule Test.Robot do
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

  test "adds the robot to the supervision tree" do
    igniter =
      test_project()
      |> Igniter.compose_task("bb.install", ["--yes"])

    assert_creates(igniter, "lib/test/application.ex")

    {_, source} = Rewrite.source(igniter.rewrite, "lib/test/application.ex")
    assert source.content =~ "{Test.Robot, robot_opts()}"
    assert source.content =~ "defp robot_opts do"
    assert source.content =~ "Application.get_env(:test, Test.Robot, [])"
  end

  test "adds bb to formatter imports" do
    test_project()
    |> Igniter.compose_task("bb.install", ["--yes"])
    |> assert_has_patch(".formatter.exs", """
    + |  import_deps: [:bb]
    """)
  end

  test "installation is idempotent" do
    test_project()
    |> Igniter.compose_task("bb.install", ["--yes"])
    |> apply_igniter!()
    |> Igniter.compose_task("bb.install", ["--yes"])
    |> assert_unchanged()
  end

  test "configures the chosen Nx backend in runtime.exs" do
    igniter =
      test_project()
      |> Igniter.compose_task("bb.install", ["--backend", "exla"])

    {_, runtime} = Rewrite.source(igniter.rewrite, "config/runtime.exs")
    assert runtime.content =~ "config :nx, default_backend: EXLA.Backend"

    {_, mix} = Rewrite.source(igniter.rewrite, "mix.exs")
    assert mix.content =~ ~r/\{:exla, "~> [0-9.]+"\}/
  end

  test "passes --yes through to bb.add_nx_backend, which picks EXLA without prompting" do
    igniter =
      test_project()
      |> Igniter.compose_task("bb.install", ["--yes"])

    refute_received {:mix_shell, :prompt, _}

    {_, runtime} = Rewrite.source(igniter.rewrite, "config/runtime.exs")
    assert runtime.content =~ "config :nx, default_backend: EXLA.Backend"
  end

  test "passes --backend through to bb.add_nx_backend alongside --yes" do
    igniter =
      test_project()
      |> Igniter.compose_task("bb.install", ["--yes", "--backend", "binary"])

    {_, mix} = Rewrite.source(igniter.rewrite, "mix.exs")
    refute mix.content =~ ":exla"
  end
end
