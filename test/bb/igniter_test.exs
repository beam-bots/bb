# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.IgniterTest do
  use ExUnit.Case
  import Igniter.Test

  @moduletag :igniter

  defp project_with_robot do
    test_project()
    |> Igniter.compose_task("bb.install")
    |> apply_igniter!()
  end

  defp robot_source(igniter) do
    igniter.rewrite
    |> Rewrite.source!("lib/test/robot.ex")
    |> Rewrite.Source.get(:content)
  end

  describe "robot_module/1" do
    test "defaults to {AppPrefix}.Robot when --robot is not given" do
      igniter = put_options(test_project(), [])
      assert BB.Igniter.robot_module(igniter) == Test.Robot
    end

    test "parses --robot when provided" do
      igniter = put_options(test_project(), robot: "MyApp.Arms.Left")
      assert BB.Igniter.robot_module(igniter) == MyApp.Arms.Left
    end
  end

  describe "add_controller/4" do
    test "adds a controller entry to the controllers section" do
      controller = "controller :my_controller, {SomeApp.Controller, port: \"/dev/ttyUSB0\"}\n"

      project_with_robot()
      |> BB.Igniter.add_controller(Test.Robot, :my_controller, controller)
      |> assert_has_patch("lib/test/robot.ex", """
      + |  controllers do
      + |    controller(:my_controller, {SomeApp.Controller, port: "/dev/ttyUSB0"})
      + |  end
      """)
    end

    test "is idempotent on controller name" do
      controller = "controller :my_controller, {SomeApp.Controller, port: \"/dev/ttyUSB0\"}\n"

      project_with_robot()
      |> BB.Igniter.add_controller(Test.Robot, :my_controller, controller)
      |> apply_igniter!()
      |> BB.Igniter.add_controller(Test.Robot, :my_controller, controller)
      |> assert_unchanged()
    end
  end

  describe "add_parameter_bridge/4" do
    test "adds a bridge entry to the parameters section" do
      bridge = "bridge :my_bridge, {SomeApp.Bridge, controller: :my_controller}\n"

      project_with_robot()
      |> BB.Igniter.add_parameter_bridge(Test.Robot, :my_bridge, bridge)
      |> assert_has_patch("lib/test/robot.ex", """
      + |  parameters do
      + |    bridge(:my_bridge, {SomeApp.Bridge, controller: :my_controller})
      + |  end
      """)
    end

    test "is idempotent on bridge name" do
      bridge = "bridge :my_bridge, {SomeApp.Bridge, controller: :my_controller}\n"

      project_with_robot()
      |> BB.Igniter.add_parameter_bridge(Test.Robot, :my_bridge, bridge)
      |> apply_igniter!()
      |> BB.Igniter.add_parameter_bridge(Test.Robot, :my_bridge, bridge)
      |> assert_unchanged()
    end
  end

  describe "add_param_group/4" do
    test "wraps the body in the requested nested groups" do
      project_with_robot()
      |> BB.Igniter.add_param_group(
        Test.Robot,
        [:config, :widget],
        "param :speed, type: :integer, default: 100\n"
      )
      |> assert_has_patch("lib/test/robot.ex", """
      + |  parameters do
      + |    group :config do
      + |      group :widget do
      + |        param(:speed, type: :integer, default: 100)
      + |      end
      + |    end
      + |  end
      """)
    end

    test "is idempotent on the full group path" do
      body = "param :speed, type: :integer, default: 100\n"

      project_with_robot()
      |> BB.Igniter.add_param_group(Test.Robot, [:config, :widget], body)
      |> apply_igniter!()
      |> BB.Igniter.add_param_group(Test.Robot, [:config, :widget], body)
      |> assert_unchanged()
    end

    test "adds sibling groups under a single shared parent" do
      igniter =
        project_with_robot()
        |> BB.Igniter.add_param_group(Test.Robot, [:config, :a], "param :x, type: :float\n")
        |> apply_igniter!()
        |> BB.Igniter.add_param_group(Test.Robot, [:config, :b], "param :y, type: :float\n")
        |> apply_igniter!()

      assert robot_source(igniter) =~ """
               parameters do
                 group :config do
                   group :a do
                     param(:x, type: :float)
                   end

                   group :b do
                     param(:y, type: :float)
                   end
                 end
               end
             """
    end

    test "adds the missing groups inside an existing hand-written parent group" do
      robot = """
      defmodule Test.Robot do
        use BB

        parameters do
          group :config do
            param :existing, type: :float, default: 1.0
          end
        end

        topology do
          link :base_link
        end
      end
      """

      igniter =
        test_project(files: %{"lib/test/robot.ex" => robot})
        |> BB.Igniter.add_param_group(
          Test.Robot,
          [:config, :widget],
          "param :speed, type: :float\n"
        )
        |> apply_igniter!()

      assert robot_source(igniter) =~ """
               parameters do
                 group :config do
                   param(:existing, type: :float, default: 1.0)

                   group :widget do
                     param(:speed, type: :float)
                   end
                 end
               end
             """
    end

    test "gives an existing parent group without a do block one, keeping its options" do
      robot = """
      defmodule Test.Robot do
        use BB

        parameters do
          group :config, doc: "Hardware configuration"
        end

        topology do
          link :base_link
        end
      end
      """

      igniter =
        test_project(files: %{"lib/test/robot.ex" => robot})
        |> BB.Igniter.add_param_group(
          Test.Robot,
          [:config, :widget],
          "param :speed, type: :float\n"
        )
        |> apply_igniter!()

      assert robot_source(igniter) =~ """
               parameters do
                 group :config, doc: "Hardware configuration" do
                   group :widget do
                     param(:speed, type: :float)
                   end
                 end
               end
             """
    end

    test "gives an existing bare parent group a do block" do
      robot = """
      defmodule Test.Robot do
        use BB

        parameters do
          group :config
        end

        topology do
          link :base_link
        end
      end
      """

      igniter =
        test_project(files: %{"lib/test/robot.ex" => robot})
        |> BB.Igniter.add_param_group(
          Test.Robot,
          [:config, :widget],
          "param :speed, type: :float\n"
        )
        |> apply_igniter!()

      assert robot_source(igniter) =~ """
               parameters do
                 group :config do
                   group :widget do
                     param(:speed, type: :float)
                   end
                 end
               end
             """
    end
  end

  describe "set_robot_param_default" do
    test "writes the default as a config leaf under the robot module" do
      project_with_robot()
      |> BB.Igniter.set_robot_param_default(Test.Robot, [:config, :widget, :speed], 100)
      |> assert_creates("config/config.exs", """
      import Config
      config :test, Test.Robot, params: [config: [widget: [speed: 100]]]
      """)
    end

    test "writes runtime code to a custom config file" do
      device = Sourceror.parse_string!(~s|System.get_env("WIDGET_DEVICE", "/dev/widget0")|)

      project_with_robot()
      |> BB.Igniter.set_robot_param_default(
        Test.Robot,
        [:config, :widget, :device],
        {:code, device},
        config_file: "runtime.exs"
      )
      |> assert_creates("config/runtime.exs", """
      import Config

      config :test, Test.Robot,
        params: [config: [widget: [device: System.get_env("WIDGET_DEVICE", "/dev/widget0")]]]
      """)
    end

    test "rewrites a literal robot child spec to read from the application env" do
      project_with_robot()
      |> reset_child_opts_to_literal()
      |> apply_igniter!()
      |> BB.Igniter.set_robot_param_default(Test.Robot, [:config, :widget, :speed], 100)
      |> assert_has_patch("lib/test/application.ex", ~s'''
      + |    children = [{Test.Robot, Application.get_env(:test, Test.Robot, [])}]
      ''')
    end

    test "leaves independent defaults from separate calls side by side" do
      project_with_robot()
      |> BB.Igniter.set_robot_param_default(Test.Robot, [:config, :widget, :speed], 100)
      |> apply_igniter!()
      |> BB.Igniter.set_robot_param_default(Test.Robot, [:config, :gadget, :size], 5)
      |> assert_has_patch("config/config.exs", """
      + |config :test, Test.Robot, params: [config: [widget: [speed: 100], gadget: [size: 5]]]
      """)
    end

    test "does not clobber non-literal child opts (e.g. a robot_opts/0 call)" do
      project_with_robot()
      |> set_child_opts_to_call()
      |> apply_igniter!()
      |> BB.Igniter.set_robot_param_default(Test.Robot, [:config, :widget, :speed], 100)
      |> assert_unchanged("lib/test/application.ex")
    end

    test "is idempotent" do
      project_with_robot()
      |> BB.Igniter.set_robot_param_default(Test.Robot, [:config, :widget, :speed], 100)
      |> apply_igniter!()
      |> BB.Igniter.set_robot_param_default(Test.Robot, [:config, :widget, :speed], 100)
      |> assert_unchanged()
    end
  end

  describe "add_topology_link/4" do
    test "adds a new named link with the given body to the topology section" do
      body = "joint :shoulder do\n  type(:revolute)\nend\n"

      project_with_robot()
      |> BB.Igniter.add_topology_link(Test.Robot, :pedestal, body)
      |> assert_has_patch("lib/test/robot.ex", """
      + |    link :pedestal do
      + |      joint :shoulder do
      + |        type(:revolute)
      + |      end
      + |    end
      """)
    end

    test "is idempotent on link name" do
      body = "joint :shoulder do\n  type(:revolute)\nend\n"

      project_with_robot()
      |> BB.Igniter.add_topology_link(Test.Robot, :pedestal, body)
      |> apply_igniter!()
      |> BB.Igniter.add_topology_link(Test.Robot, :pedestal, body)
      |> assert_unchanged()
    end
  end

  describe "populate_link/4" do
    test "fills in an existing empty link's body" do
      body = "joint :shoulder do\n  type(:revolute)\nend\n"

      project_with_robot()
      |> BB.Igniter.populate_link(Test.Robot, [:base_link], body)
      |> assert_has_patch("lib/test/robot.ex", """
      + |      joint :shoulder do
      + |        type(:revolute)
      + |      end
      """)
    end

    test "is a no-op if the leaf link is already populated" do
      first_body = "joint :shoulder do\n  type(:revolute)\nend\n"
      second_body = "joint :elbow do\n  type(:revolute)\nend\n"

      project_with_robot()
      |> BB.Igniter.populate_link(Test.Robot, [:base_link], first_body)
      |> apply_igniter!()
      |> BB.Igniter.populate_link(Test.Robot, [:base_link], second_body)
      |> assert_unchanged()
    end

    test "is a no-op if the link path doesn't exist" do
      body = "joint :shoulder do\n  type(:revolute)\nend\n"

      project_with_robot()
      |> BB.Igniter.populate_link(Test.Robot, [:nonexistent_link], body)
      |> assert_unchanged()
    end

    test "gives a leaf link without a do block one" do
      robot = """
      defmodule Test.Robot do
        use BB

        topology do
          link :base_link
        end

        commands do
          command :noop do
            handler SomeHandler
          end
        end
      end
      """

      igniter =
        test_project(files: %{"lib/test/robot.ex" => robot})
        |> BB.Igniter.populate_link(
          Test.Robot,
          [:base_link],
          "joint :shoulder do\n  type(:revolute)\nend\n"
        )
        |> apply_igniter!()

      assert robot_source(igniter) =~ """
               topology do
                 link :base_link do
                   joint :shoulder do
                     type(:revolute)
                   end
                 end
               end
             """
    end
  end

  defp put_options(igniter, options) do
    %{igniter | args: %{igniter.args | options: options}}
  end

  defp set_child_opts_to_call(igniter) do
    Igniter.Project.Application.add_new_child(igniter, {Test.Robot, []},
      opts_updater: fn zipper ->
        {:ok, Sourceror.Zipper.replace(zipper, Sourceror.parse_string!("robot_opts()"))}
      end
    )
  end

  defp reset_child_opts_to_literal(igniter) do
    Igniter.Project.Application.add_new_child(igniter, {Test.Robot, []},
      opts_updater: fn zipper ->
        {:ok, Sourceror.Zipper.replace(zipper, Sourceror.parse_string!("[]"))}
      end
    )
  end
end
