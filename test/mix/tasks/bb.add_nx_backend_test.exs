# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule Mix.Tasks.Bb.AddNxBackendTest do
  use ExUnit.Case
  use Mimic
  import Igniter.Test

  @moduletag :igniter

  setup do
    previous_shell = Mix.shell()
    Mix.shell(Mix.Shell.Process)
    on_exit(fn -> Mix.shell(previous_shell) end)
  end

  defp assert_dep_added(igniter, package) do
    {_, source} = Rewrite.source(igniter.rewrite, "mix.exs")

    assert source.content =~ ~r/\{:#{package}, "~> [0-9.]+"\}/,
           "expected mix.exs to declare a :#{package} dependency, got:\n#{source.content}"
  end

  describe "--backend exla" do
    test "adds the exla dep" do
      test_project()
      |> Igniter.compose_task("bb.add_nx_backend", ["--backend", "exla"])
      |> assert_dep_added("exla")
    end

    test "writes the default_backend config to runtime.exs" do
      igniter =
        test_project()
        |> Igniter.compose_task("bb.add_nx_backend", ["--backend", "exla"])

      {_, source} = Rewrite.source(igniter.rewrite, "config/runtime.exs")
      assert source.content =~ "config :nx, default_backend: EXLA.Backend"
    end

    test "does not write to config.exs (compile-time backend would crash BB transformers)" do
      igniter =
        test_project()
        |> Igniter.compose_task("bb.add_nx_backend", ["--backend", "exla"])

      case Rewrite.source(igniter.rewrite, "config/config.exs") do
        {:ok, source} -> refute source.content =~ "default_backend"
        {:error, _} -> :ok
      end
    end
  end

  describe "--backend torchx" do
    test "adds the torchx dep" do
      test_project()
      |> Igniter.compose_task("bb.add_nx_backend", ["--backend", "torchx"])
      |> assert_dep_added("torchx")
    end

    test "writes the default_backend config to runtime.exs" do
      igniter =
        test_project()
        |> Igniter.compose_task("bb.add_nx_backend", ["--backend", "torchx"])

      {_, source} = Rewrite.source(igniter.rewrite, "config/runtime.exs")
      assert source.content =~ "config :nx, default_backend: Torchx.Backend"
    end
  end

  describe "--backend eigen" do
    test "adds the nx_eigen dep" do
      test_project()
      |> Igniter.compose_task("bb.add_nx_backend", ["--backend", "eigen"])
      |> assert_dep_added("nx_eigen")
    end

    test "writes the default_backend config to runtime.exs" do
      igniter =
        test_project()
        |> Igniter.compose_task("bb.add_nx_backend", ["--backend", "eigen"])

      {_, source} = Rewrite.source(igniter.rewrite, "config/runtime.exs")
      assert source.content =~ "config :nx, default_backend: NxEigen.Backend"
    end
  end

  describe "--backend binary" do
    test "does not add any dep or config" do
      test_project()
      |> Igniter.compose_task("bb.add_nx_backend", ["--backend", "binary"])
      |> assert_unchanged()
    end
  end

  # Outside `Igniter.Test` there is no `test_mode?` assign, so only `--yes`
  # stops the prompt. The config files are supplied so that, with test mode
  # off, Igniter doesn't fall back to reading this repository's own config.
  # Igniter also forces `--yes` when stdin isn't a terminal (as under
  # `mix check`), so pretend it is one.
  defp outside_test_mode do
    stub(Igniter.Mix.Task, :tty?, fn -> true end)

    test_project(
      files: %{
        "config/config.exs" => "import Config\n",
        "config/runtime.exs" => "import Config\n"
      }
    )
    |> Igniter.assign(:test_mode?, false)
  end

  defp assert_binary_backend_kept(igniter) do
    igniter
    |> assert_unchanged()
    |> assert_has_notice(&(&1 =~ "mix bb.add_nx_backend --backend exla"))
  end

  describe "non-interactive default" do
    test "with --yes keeps the binary backend without prompting" do
      outside_test_mode()
      |> Igniter.compose_task("bb.add_nx_backend", ["--yes"])
      |> assert_binary_backend_kept()

      refute_received {:mix_shell, :prompt, _}
    end

    test "under Igniter.Test keeps the binary backend without prompting" do
      test_project()
      |> Igniter.compose_task("bb.add_nx_backend", [])
      |> assert_binary_backend_kept()

      refute_received {:mix_shell, :prompt, _}
    end
  end

  describe "interactive" do
    test "without --yes or --backend, prompts for the backend" do
      send(self(), {:mix_shell_input, :prompt, "2"})

      igniter =
        outside_test_mode()
        |> Igniter.compose_task("bb.add_nx_backend", [])

      assert_received {:mix_shell, :prompt, ["Which Nx backend would you like to use?" <> _]}
      assert_dep_added(igniter, "nx_eigen")
    end

    test "accepting the prompt's default keeps the binary backend" do
      send(self(), {:mix_shell_input, :prompt, ""})

      outside_test_mode()
      |> Igniter.compose_task("bb.add_nx_backend", [])
      |> assert_binary_backend_kept()

      assert_received {:mix_shell, :prompt, ["Which Nx backend would you like to use?" <> _]}
    end
  end

  describe "skipping" do
    test "skips when :nx is already configured in runtime.exs" do
      test_project(
        files: %{
          "config/runtime.exs" => """
          import Config

          config :nx, default_backend: Some.Other.Backend
          """
        }
      )
      |> Igniter.compose_task("bb.add_nx_backend", ["--backend", "exla"])
      |> assert_unchanged()
    end

    test "skips when :nx is already configured in config.exs" do
      test_project(
        files: %{
          "config/config.exs" => """
          import Config

          config :nx, default_backend: Some.Other.Backend
          """
        }
      )
      |> Igniter.compose_task("bb.add_nx_backend", ["--backend", "exla"])
      |> assert_unchanged()
    end

    test "skips when :exla is already a dep" do
      project = test_project()

      mix_exs =
        project.rewrite
        |> Rewrite.source!("mix.exs")
        |> Rewrite.Source.get(:content)
        |> String.replace(
          ~r/(defp deps do\s*\n\s*\[)/,
          "\\1\n      {:exla, \"~> 0.10\"},"
        )

      test_project(files: %{"mix.exs" => mix_exs})
      |> Igniter.compose_task("bb.add_nx_backend", ["--backend", "torchx"])
      |> assert_unchanged()
    end

    test "skips when :torchx is already a dep" do
      project = test_project()

      mix_exs =
        project.rewrite
        |> Rewrite.source!("mix.exs")
        |> Rewrite.Source.get(:content)
        |> String.replace(
          ~r/(defp deps do\s*\n\s*\[)/,
          "\\1\n      {:torchx, \"~> 0.10\"},"
        )

      test_project(files: %{"mix.exs" => mix_exs})
      |> Igniter.compose_task("bb.add_nx_backend", ["--backend", "exla"])
      |> assert_unchanged()
    end

    test "skips when :nx_eigen is already a dep" do
      project = test_project()

      mix_exs =
        project.rewrite
        |> Rewrite.source!("mix.exs")
        |> Rewrite.Source.get(:content)
        |> String.replace(
          ~r/(defp deps do\s*\n\s*\[)/,
          "\\1\n      {:nx_eigen, \"~> 0.1\"},"
        )

      test_project(files: %{"mix.exs" => mix_exs})
      |> Igniter.compose_task("bb.add_nx_backend", ["--backend", "exla"])
      |> assert_unchanged()
    end
  end

  describe "idempotency" do
    test "running twice does not duplicate the dep or config" do
      test_project()
      |> Igniter.compose_task("bb.add_nx_backend", ["--backend", "exla"])
      |> apply_igniter!()
      |> Igniter.compose_task("bb.add_nx_backend", ["--backend", "exla"])
      |> assert_unchanged()
    end
  end

  describe "invalid input" do
    test "raises on unknown backend value" do
      assert_raise Mix.Error, ~r/Unknown Nx backend/, fn ->
        test_project()
        |> Igniter.compose_task("bb.add_nx_backend", ["--backend", "tensorflow"])
      end
    end
  end
end
