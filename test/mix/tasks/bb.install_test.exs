# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule Mix.Tasks.Bb.InstallTest do
  use ExUnit.Case
  use Mimic
  import Igniter.Test

  @moduletag :igniter

  setup do
    previous_shell = Mix.shell()
    Mix.shell(Mix.Shell.Process)
    on_exit(fn -> Mix.shell(previous_shell) end)
  end

  # `import_deps: [:bb]` resolves through `Mix.Project.deps_paths/0`, and bb
  # isn't a dependency of itself, so point it at this checkout so the
  # generated project formats with bb's exported `locals_without_parens`.
  setup do
    stub(Mix.Project, :deps_paths, fn ->
      Mix.Project
      |> call_original(:deps_paths, [])
      |> Map.put(:bb, File.cwd!())
    end)

    :ok
  end

  test "creates a robot module formatted with bb's formatter rules" do
    test_project()
    |> Igniter.compose_task("bb.install")
    |> assert_creates("lib/test/robot.ex", """
    defmodule Test.Robot do
      use BB

      commands do
        command :arm do
          handler BB.Command.Arm
          allowed_states [:disarmed]
        end

        command :disarm do
          handler BB.Command.Disarm
          allowed_states [:idle]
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
      |> Igniter.compose_task("bb.install")

    assert_creates(igniter, "lib/test/application.ex")

    {_, source} = Rewrite.source(igniter.rewrite, "lib/test/application.ex")
    assert source.content =~ "{Test.Robot, robot_opts()}"
    assert source.content =~ "defp robot_opts do"
    assert source.content =~ "Application.get_env(:test, Test.Robot, [])"
  end

  test "adds bb to formatter imports" do
    test_project()
    |> Igniter.compose_task("bb.install")
    |> assert_has_patch(".formatter.exs", """
    + |  import_deps: [:bb]
    """)
  end

  test "installation is idempotent" do
    test_project()
    |> Igniter.compose_task("bb.install")
    |> apply_igniter!()
    |> Igniter.compose_task("bb.install")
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

  test "with --yes keeps the binary backend" do
    igniter =
      test_project()
      |> Igniter.compose_task("bb.install", ["--yes"])

    {_, mix} = Rewrite.source(igniter.rewrite, "mix.exs")
    refute mix.content =~ ":exla"

    case Rewrite.source(igniter.rewrite, "config/runtime.exs") do
      {:ok, runtime} -> refute runtime.content =~ "default_backend"
      {:error, _} -> :ok
    end
  end

  test "with --yes and --backend exla installs EXLA" do
    igniter =
      test_project()
      |> Igniter.compose_task("bb.install", ["--yes", "--backend", "exla"])

    {_, runtime} = Rewrite.source(igniter.rewrite, "config/runtime.exs")
    assert runtime.content =~ "config :nx, default_backend: EXLA.Backend"

    {_, mix} = Rewrite.source(igniter.rewrite, "mix.exs")
    assert mix.content =~ ~r/\{:exla, "~> [0-9.]+"\}/
  end

  describe "flags given to bb.add_nx_backend" do
    setup do
      test_pid = self()

      expect(Mix.Tasks.Bb.AddNxBackend, :igniter, fn igniter ->
        send(test_pid, {:add_nx_backend_options, igniter.args.options})
        call_original(Mix.Tasks.Bb.AddNxBackend, :igniter, [igniter])
      end)

      :ok
    end

    test "include --yes" do
      test_project()
      |> Igniter.compose_task("bb.install", ["--yes"])

      assert_received {:add_nx_backend_options, options}
      assert options[:yes]
    end

    test "include --backend alongside --yes" do
      test_project()
      |> Igniter.compose_task("bb.install", ["--yes", "--backend", "binary"])

      assert_received {:add_nx_backend_options, options}
      assert options[:yes]
      assert options[:backend] == "binary"
    end
  end
end
