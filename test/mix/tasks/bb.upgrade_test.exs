# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule Mix.Tasks.Bb.UpgradeTest do
  use ExUnit.Case
  import Igniter.Test

  @moduletag :igniter

  @robot_file "lib/test/robot.ex"

  defp robot(body) do
    """
    defmodule Test.Robot do
      use BB

    #{body}
    end
    """
  end

  defp upgrade(files, from \\ "0.38.1", to \\ "0.39.0") do
    test_project(files: files)
    |> Igniter.compose_task("bb.upgrade", [from, to])
  end

  defp warnings_matching(igniter, pattern), do: Enum.filter(igniter.warnings, &(&1 =~ pattern))

  describe "0.39.0" do
    test "changes no files, and points at the upgrade guide, in a project with no robots" do
      igniter = upgrade(%{})

      assert_unchanged(igniter)
      assert igniter.warnings == []
      assert_has_notice(igniter, &(&1 =~ "https://hexdocs.pm/bb/upgrade-bb.html"))
    end

    test "doesn't run when upgrading from 0.39.0 or later" do
      source =
        robot("""
          topology do
            link :base do
              collision do
                box do
                end
              end
            end
          end
        """)

      igniter = upgrade(%{@robot_file => source}, "0.39.0", "0.39.1")

      assert_unchanged(igniter)

      assert igniter.warnings == []
      assert igniter.notices == []
    end

    test "flags a transmission on a robot-level sensor" do
      source =
        robot("""
          sensors do
            sensor :gps, Gps do
              transmission do
                reduction 2
              end
            end
          end
        """)

      igniter = upgrade(%{@robot_file => source})

      assert_unchanged(igniter)
      assert [warning] = warnings_matching(igniter, "isn't\ninside a `joint`")
      assert warning =~ "lib/test/robot.ex:5\n"
    end

    test "flags a transmission on a link-level sensor, including links under joints" do
      source =
        robot("""
          topology do
            link :base do
              sensor :imu, Imu do
                transmission do
                  reduction 2
                end
              end

              joint :shoulder do
                sensor :encoder, Encoder do
                  transmission do
                    reduction 1
                  end
                end

                link :arm do
                  sensor :camera, {Camera, rate: 10} do
                    transmission do
                      reversed? true
                    end
                  end
                end
              end
            end
          end
        """)

      assert [warning] = warnings_matching(upgrade(%{@robot_file => source}), "joint")
      assert warning =~ "lib/test/robot.ex:6\n"
      assert warning =~ "lib/test/robot.ex:20\n"
      refute warning =~ "lib/test/robot.ex:13\n"
    end

    test "leaves sensors without a transmission, and actuators, alone" do
      source =
        robot("""
          sensors do
            sensor :gps, Gps
          end

          topology do
            link :base do
              sensor :imu, Imu

              joint :shoulder do
                actuator :servo, Servo do
                  transmission do
                    reduction 2
                  end
                end
              end
            end
          end
        """)

      assert upgrade(%{@robot_file => source}).warnings == []
    end

    test "flags every collision box, and no visual one" do
      source =
        robot("""
          topology do
            link :base do
              visual do
                box do
                  x ~u(1 meter)
                  y ~u(1 meter)
                  z ~u(1 meter)
                end
              end

              collision do
                box do
                  x ~u(1 meter)
                  y ~u(1 meter)
                  z ~u(1 meter)
                end
              end
            end
          end
        """)

      igniter = upgrade(%{@robot_file => source})

      assert_unchanged(igniter)
      assert [warning] = warnings_matching(igniter, "collision `box`")
      assert warning =~ "lib/test/robot.ex:15\n"
      refute warning =~ "lib/test/robot.ex:7\n"
    end

    test "flags relative and computed collision mesh filenames, and no absolute or visual ones" do
      source =
        robot("""
          topology do
            link :base do
              visual do
                mesh do
                  filename "meshes/visual.stl"
                end
              end

              collision do
                mesh do
                  filename "meshes/base.stl"
                end
              end

              joint :shoulder do
                link :arm do
                  collision do
                    mesh filename: "package://arm/meshes/arm.stl"
                  end
                end

                link :hand do
                  collision do
                    mesh do
                      filename "/opt/meshes/hand.stl"
                    end
                  end
                end

                link :finger do
                  collision do
                    mesh do
                      filename Path.join(@meshes, "finger.stl")
                    end
                  end
                end
              end
            end
          end
        """)

      igniter = upgrade(%{@robot_file => source})

      assert [relative] = warnings_matching(igniter, "Move each of these under `priv/`")
      assert relative =~ ~s|lib/test/robot.ex:13: "meshes/base.stl"|
      assert relative =~ ~s|lib/test/robot.ex:21: "package://arm/meshes/arm.stl"|
      refute relative =~ "visual.stl"
      refute relative =~ "hand.stl"

      assert [computed] = warnings_matching(igniter, "aren't written out literally")
      assert computed =~ "lib/test/robot.ex:35\n"
    end

    test "only checks the DSL of modules that use BB" do
      source = """
      defmodule Test.NotARobot do
        def topology do
          link :base do
            collision do
              box do
              end
            end
          end
        end
      end
      """

      assert upgrade(%{"lib/test/not_a_robot.ex" => source}).warnings == []
    end

    test "flags each call to `BB.Command.cancel`, aliased or not" do
      source = """
      defmodule Test.Stopper do
        alias BB.Command

        def stop(pid), do: BB.Command.cancel(pid)
        def stop(robot, id), do: Command.cancel(robot, id)
        def stop_soon(pid), do: BB.Command.cancel(pid, 10_000)
        def other(pid), do: GenServer.stop(pid)
      end
      """

      igniter = upgrade(%{"lib/test/stopper.ex" => source})

      assert_unchanged(igniter)
      assert [warning] = warnings_matching(igniter, "`terminate/2`")
      assert warning =~ "lib/test/stopper.ex:4\n"
      assert warning =~ "lib/test/stopper.ex:5\n"
      assert warning =~ "lib/test/stopper.ex:6\n"
      refute warning =~ "lib/test/stopper.ex:7\n"
    end

    test "flags each call to `BB.Robot.Runtime.cancel`, aliased or not" do
      source = """
      defmodule Test.Stopper do
        alias BB.Robot
        alias BB.Robot.Runtime

        def stop(robot), do: BB.Robot.Runtime.cancel(robot)
        def stop_aliased(robot), do: Runtime.cancel(robot)
        def stop_robot(robot), do: Robot.Runtime.cancel(robot)
        def other(robot), do: Runtime.executing?(robot)
      end
      """

      igniter = upgrade(%{"lib/test/stopper.ex" => source})

      assert_unchanged(igniter)
      assert [warning] = warnings_matching(igniter, "`terminate/2`")
      assert warning =~ "lib/test/stopper.ex:5\n"
      assert warning =~ "lib/test/stopper.ex:6\n"
      assert warning =~ "lib/test/stopper.ex:7\n"
      refute warning =~ "lib/test/stopper.ex:8\n"
    end

    test "ignores files outside config, lib and test that another task has loaded" do
      source =
        robot("""
          topology do
            link :base do
              collision do
                box do
                end
              end
            end
          end
        """)

      igniter =
        test_project(files: %{"scripts/robot.exs" => source})
        |> Igniter.include_glob("scripts/*.exs")
        |> Igniter.compose_task("bb.upgrade", ["0.38.1", "0.39.0"])

      assert igniter.warnings == []
    end

    test "flags each cancel_timeout that isn't a literal integer from 1 to 4000" do
      config = """
      import Config

      config :test, Test.Robot, cancel_timeout: :infinity
      config :test, Test.OtherRobot, cancel_timeout: 4_001
      config :test, Test.ThirdRobot, cancel_timeout: 4_000
      config :test, Test.FourthRobot, cancel_timeout: 0
      """

      application = """
      defmodule Test.Application do
        def children(timeout) do
          [
            {Test.Robot, cancel_timeout: timeout},
            {Test.OtherRobot, Keyword.put([], :cancel_timeout, 100)},
            {Test.ThirdRobot, cancel_timeout: 1}
          ]
        end
      end
      """

      igniter =
        upgrade(%{"config/config.exs" => config, "lib/test/application.ex" => application})

      assert_unchanged(igniter)

      assert [bad] = warnings_matching(igniter, "Change each of these")
      assert bad =~ "config/config.exs:3: :infinity\n"
      assert bad =~ "config/config.exs:4: 4001\n"
      assert bad =~ "config/config.exs:6: 0\n"
      refute bad =~ "config/config.exs:5:"

      assert [computed] = warnings_matching(igniter, "can't be\nchecked without running the code")
      assert computed =~ "lib/test/application.ex:4\n"
      assert computed =~ "lib/test/application.ex:5\n"
      refute computed =~ "lib/test/application.ex:6\n"
    end
  end
end
