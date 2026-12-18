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

    test "flags each disarm command with a handler other than `BB.Command.Disarm`" do
      source = """
      defmodule Test.Robot do
        use BB
        alias BB.Command.Disarm, as: StandardDisarm

        commands do
          command :park_and_disarm do
            handler Test.ParkAndDisarm
            disarm true
            timeout 10_000
          end

          command :aliased_disarm, handler: Disarm, disarm: true

          command :tuple_disarm do
            handler {Test.ParkAndDisarm, speed: 1}
            disarm(true)
          end

          command :disarm do
            handler BB.Command.Disarm
            disarm true
          end

          command :standard_disarm do
            handler StandardDisarm
            disarm true
          end

          command :standard_tuple do
            handler {BB.Command.Disarm, []}
            disarm true
          end

          command :park do
            handler Test.Park
            allowed_states [:idle]
          end

          command :not_disarm do
            handler Test.Park
            disarm false
          end
        end
      end
      """

      igniter = upgrade(%{@robot_file => source})

      assert_unchanged(igniter)
      assert [warning] = warnings_matching(igniter, "custom disarm command")
      assert warning =~ "lib/test/robot.ex:6\n"
      assert warning =~ "lib/test/robot.ex:12\n"
      assert warning =~ "lib/test/robot.ex:14\n"
      refute warning =~ "lib/test/robot.ex:19\n"
      refute warning =~ "lib/test/robot.ex:24\n"
      refute warning =~ "lib/test/robot.ex:29\n"
      refute warning =~ "lib/test/robot.ex:34\n"
      refute warning =~ "lib/test/robot.ex:39\n"
    end

    test "flags each Threshold and PatternMatch controller, in full or through a declared alias" do
      source = """
      defmodule Test.Robot do
        use BB
        alias BB.Controller
        alias BB.Controller.{PatternMatch, Threshold}

        controllers do
          controller :over_current, {BB.Controller.Threshold,
            topic: [:sensor, :servo], field: :current, max: 1.5, action: command(:disarm)}

          controller :under_voltage, {Threshold,
            topic: [:sensor, :battery], field: :voltage, min: 10.0, action: command(:disarm)}

          controller :collision, {PatternMatch,
            topic: [:sensor, :proximity], match: &Test.Checks.close?/1,
            action: handle_event(&Test.Alerts.collision/2)}

          controller :tilt, {Controller.PatternMatch,
            topic: [:sensor, :imu], match: &Test.Checks.tilted?/1, action: command(:stop, speed: 0)}

          controller :pid, {Test.Pid, gain: 1.0}
          controller :watchdog, Test.Watchdog
        end
      end
      """

      igniter = upgrade(%{@robot_file => source})

      assert_unchanged(igniter)
      assert [warning] = warnings_matching(igniter, "now trips on a `nil` reading")
      assert warning =~ "lib/test/robot.ex:7\n"
      assert warning =~ "lib/test/robot.ex:10\n"
      assert warning =~ "lib/test/robot.ex:13\n"
      assert warning =~ "lib/test/robot.ex:17\n"
      refute warning =~ "lib/test/robot.ex:20\n"
      refute warning =~ "lib/test/robot.ex:21\n"

      assert warnings_matching(igniter, "refuses to start") == []
    end

    test "doesn't take an undeclared alias for a reactive controller" do
      source =
        robot("""
          controllers do
            controller :limit, {Threshold, topic: [:sensor], field: :x, max: 1.0, action: :stop}
          end
        """)

      assert upgrade(%{@robot_file => source}).warnings == []
    end

    test "takes an alias declared with options other than `as:` for a reactive controller" do
      source = """
      defmodule Test.Robot do
        use BB
        alias BB.Controller.Threshold, warn: false

        controllers do
          controller :limit, {Threshold,
            topic: [:sensor], field: :x, max: 1.0, action: command(:disarm)}
        end
      end
      """

      igniter = upgrade(%{@robot_file => source})

      assert [warning] = warnings_matching(igniter, "now trips on a `nil` reading")
      assert warning =~ "lib/test/robot.ex:6\n"
    end

    test "flags reactive controllers that now refuse to start" do
      source =
        robot("""
          controllers do
            controller :inverted, {BB.Controller.Threshold,
              topic: [:sensor], field: :x, min: 2.0, max: 1.0, action: command(:disarm)}

            controller :inverted_negative, {BB.Controller.Threshold,
              topic: [:sensor], field: :x, min: -1.0, max: -2.0, action: command(:disarm)}

            controller :in_order, {BB.Controller.Threshold,
              topic: [:sensor], field: :x, min: -1.0, max: 1.0, action: command(:disarm)}

            controller :computed, {BB.Controller.Threshold,
              topic: [:sensor], field: :x, min: @min, max: 1.0, action: command(:disarm)}

            controller :nil_field, {BB.Controller.Threshold,
              topic: [:sensor], field: nil, max: 1.0, action: command(:disarm)}

            controller :empty_field, {BB.Controller.Threshold,
              topic: [:sensor], field: [], max: 1.0, action: command(:disarm)}

            controller :atom_action, {BB.Controller.Threshold,
              topic: [:sensor], field: :x, max: 1.0, action: :disarm}

            controller :fn_action, {BB.Controller.PatternMatch,
              topic: [:sensor], match: &Test.Checks.close?/1, action: fn _msg, _ctx -> :ok end}

            controller :tuple_action, {BB.Controller.PatternMatch,
              topic: [:sensor], match: &Test.Checks.close?/1, action: {:command, :disarm}}

            controller :attribute_action, {BB.Controller.PatternMatch,
              topic: [:sensor], match: &Test.Checks.close?/1, action: @action}

            controller :variable_action, {BB.Controller.PatternMatch,
              topic: [:sensor], match: &Test.Checks.close?/1, action: action}

            controller :pid, {Test.Pid, field: nil, min: 2.0, max: 1.0, action: :disarm}
          end
        """)

      igniter = upgrade(%{@robot_file => source})

      assert_unchanged(igniter)

      assert [inverted] = warnings_matching(igniter, "whose `min` is\nabove its `max`")
      assert inverted =~ "lib/test/robot.ex:5\n"
      assert inverted =~ "lib/test/robot.ex:8\n"
      refute inverted =~ "lib/test/robot.ex:11\n"
      refute inverted =~ "lib/test/robot.ex:14\n"
      refute inverted =~ "lib/test/robot.ex:38\n"

      assert [field] = warnings_matching(igniter, "whose `field` is\n`nil` or `[]`")
      assert field =~ "lib/test/robot.ex:17\n"
      assert field =~ "lib/test/robot.ex:20\n"
      refute field =~ "lib/test/robot.ex:5\n"
      refute field =~ "lib/test/robot.ex:38\n"

      assert [action] = warnings_matching(igniter, "anonymous function instead")
      assert action =~ "lib/test/robot.ex:23\n"
      assert action =~ "lib/test/robot.ex:26\n"
      assert action =~ "lib/test/robot.ex:29\n"
      refute action =~ "lib/test/robot.ex:5\n"
      refute action =~ "lib/test/robot.ex:32\n"
      refute action =~ "lib/test/robot.ex:35\n"
      refute action =~ "lib/test/robot.ex:38\n"
    end

    test "flags a `use BB.Message` module that defines its own `new!/2`" do
      source = """
      defmodule Test.Message.Reading do
        use BB.Message, schema: [value: [type: :float, required: true]]

        defstruct [:value]

        def new!(frame_id, attrs) when is_list(attrs), do: BB.Message.new!(__MODULE__, frame_id, attrs)
        def new!(frame_id), do: new!(frame_id, value: 0.0)
      end

      defmodule Test.Message.Plain do
        use BB.Message, schema: [value: [type: :float, required: true]]

        defstruct [:value]

        def new!(frame_id, attrs, _opts), do: new!(frame_id, attrs)
      end

      defmodule Test.NotAMessage do
        def new!(frame_id, attrs), do: {frame_id, attrs}
      end
      """

      igniter = upgrade(%{"lib/test/messages.ex" => source})

      assert_unchanged(igniter)
      assert [warning] = warnings_matching(igniter, "defines `new!/2`")
      assert warning =~ "lib/test/messages.ex:6\n"
      refute warning =~ "lib/test/messages.ex:7\n"
      refute warning =~ "lib/test/messages.ex:15\n"
      refute warning =~ "lib/test/messages.ex:19\n"
    end

    test "flags each `{:bb, :command_rejected, ...}` tuple" do
      source = """
      defmodule Test.Driver do
        require Logger

        def handle_info({:bb, :command_rejected, name, _id, error}, state) do
          Logger.error("\#{name}: \#{Exception.message(error)}")
          {:noreply, state}
        end

        def await(ref) do
          receive do
            {:bb, :command_rejected, :servo, ^ref, error} -> {:error, error}
            {:bb, :command_accepted, :servo, ^ref, _} -> :ok
            {:bb, :command_rejected, :servo} -> :short
          end
        end
      end
      """

      igniter = upgrade(%{"lib/test/driver.ex" => source})

      assert_unchanged(igniter)
      assert [warning] = warnings_matching(igniter, "`Exception.message/1`")
      assert warning =~ "lib/test/driver.ex:4\n"
      assert warning =~ "lib/test/driver.ex:11\n"
      refute warning =~ "lib/test/driver.ex:12\n"
      refute warning =~ "lib/test/driver.ex:13\n"
    end

    test "flags each call to the changed parameter resolution helpers, aliased or not" do
      source = """
      defmodule Test.Server do
        alias BB.Server.ParamResolution
        alias BB.Transmission.Resolver

        def init(robot, opts) do
          {transmission, subs} = BB.Transmission.Resolver.resolve_and_subscribe(robot, :sensor, :x)
          {_subs, resolved} = ParamResolution.resolve_and_subscribe(opts, robot)
          {transmission, subs, resolved}
        end

        def change(path, state) do
          ParamResolution.handle_change(path, state.subs, state.opts, state.robot)
          BB.Server.ParamResolution.handle_change(path, state.subs, state.opts, state.robot)
          Resolver.handle_change(path, state.transmission, state.subs, state.robot, :sensor, :x)
          Resolver.resolve(state.robot, :sensor, :x)
        end
      end
      """

      igniter = upgrade(%{"lib/test/server.ex" => source})

      assert_unchanged(igniter)

      assert [param_resolution] =
               warnings_matching(igniter, "`BB.Server.ParamResolution.handle_change/4`")

      assert param_resolution =~ "lib/test/server.ex:12\n"
      assert param_resolution =~ "lib/test/server.ex:13\n"
      refute param_resolution =~ "lib/test/server.ex:7\n"

      assert [resolver] = warnings_matching(igniter, "`BB.Transmission.Resolver`")
      assert resolver =~ "lib/test/server.ex:6\n"
      assert resolver =~ "lib/test/server.ex:14\n"
      refute resolver =~ "lib/test/server.ex:15\n"
    end
  end

  describe "0.40.0" do
    defp upgrade_to_0_40_0(files), do: upgrade(files, "0.39.0", "0.40.0")

    test "changes no files, and points at the upgrade guide, in a project with no loops" do
      igniter = upgrade_to_0_40_0(%{})

      assert_unchanged(igniter)
      assert igniter.warnings == []
      assert_has_notice(igniter, &(&1 =~ "https://hexdocs.pm/bb/upgrade-bb.html"))
    end

    test "flags each `handle_info(:tick, ...)` in a module that uses `BB.Loop`" do
      source = """
      defmodule Test.Controller do
        use BB.Controller

        def init(opts), do: {:ok, %{loop: BB.Loop.new(opts[:bb], clock: {:rate, 10})}}

        def handle_info(:tick, %{paused?: true} = state), do: {:noreply, state}

        def handle_info(:tick, state) when is_map(state) do
          {_dt, _skipped, loop} = BB.Loop.tick(state.loop)
          {:noreply, %{state | loop: loop}}
        end

        def handle_info({:tick, _at}, state), do: {:noreply, state}
        def handle_info(:other, state), do: {:noreply, state}
      end
      """

      igniter = upgrade_to_0_40_0(%{"lib/test/controller.ex" => source})

      assert_unchanged(igniter)
      assert [warning] = warnings_matching(igniter, "`BB.Loop.tick/2`")
      assert warning =~ "lib/test/controller.ex:6\n"
      assert warning =~ "lib/test/controller.ex:8\n"
      refute warning =~ "lib/test/controller.ex:13\n"
      refute warning =~ "lib/test/controller.ex:14\n"
    end

    test "finds `BB.Loop` through an alias the module declares" do
      source = """
      defmodule Test.Sensor do
        alias BB.{Loop, Message}

        def handle_info(:tick, state) do
          {_dt, _skipped, loop} = Loop.tick(state.loop)
          {:noreply, %{state | loop: loop}}
        end
      end
      """

      igniter = upgrade_to_0_40_0(%{"lib/test/sensor.ex" => source})

      assert [warning] = warnings_matching(igniter, "`BB.Loop.tick/2`")
      assert warning =~ "lib/test/sensor.ex:4\n"
    end

    test "flags a `handle_info/2` whose guard compares its message with `:tick`" do
      source = """
      defmodule Test.Hub do
        def handle_info(tick, %{loop: nil} = state)
            when tick == :tick
            when is_tuple(tick) and elem(tick, 0) == :tick do
          {:noreply, state}
        end

        def handle_info(message, state) when :tick === message do
          {_dt, _skipped, loop} = BB.Loop.tick(state.loop)
          {:noreply, %{state | loop: loop}}
        end

        def handle_info(message, state) when is_tuple(message), do: {:noreply, state}
      end
      """

      igniter = upgrade_to_0_40_0(%{"lib/test/hub.ex" => source})

      assert [warning] = warnings_matching(igniter, "`BB.Loop.tick/2`")
      assert warning =~ "lib/test/hub.ex:2\n"
      assert warning =~ "lib/test/hub.ex:8\n"
      refute warning =~ "lib/test/hub.ex:13\n"
    end

    test "flags each call that hands `:tick` to a loop owner's `handle_info/2`" do
      owner = """
      defmodule Test.Servo.Controller do
        def handle_info(:tick, state) do
          {_dt, _skipped, loop} = BB.Loop.tick(state.loop)
          {:noreply, %{state | loop: loop}}
        end
      end
      """

      blinker = """
      defmodule Test.Blinker do
        def handle_info(:tick, state), do: {:noreply, state}
      end
      """

      test = """
      defmodule Test.Servo.ControllerTest do
        use ExUnit.Case
        alias Test.Servo.Controller

        test "steps" do
          assert {:noreply, _state} = Controller.handle_info(:tick, %{})
          Test.Servo.Controller.handle_info(:tick, %{})
          Test.Blinker.handle_info(:tick, %{})
          Controller.handle_info(:other, %{})
        end
      end
      """

      igniter =
        upgrade_to_0_40_0(%{
          "lib/test/servo/controller.ex" => owner,
          "lib/test/blinker.ex" => blinker,
          "test/test/servo/controller_test.exs" => test
        })

      assert_unchanged(igniter)
      assert [warning] = warnings_matching(igniter, "no longer reaches its tick handler")
      assert warning =~ "test/test/servo/controller_test.exs:6\n"
      assert warning =~ "test/test/servo/controller_test.exs:7\n"
      refute warning =~ "test/test/servo/controller_test.exs:8\n"
      refute warning =~ "test/test/servo/controller_test.exs:9\n"
    end

    test "finds a loop owner a test names through an `as:` alias" do
      owner = """
      defmodule Test.Sensor.Imu do
        def handle_info(:tick, state) do
          {_dt, _skipped, loop} = BB.Loop.tick(state.loop)
          {:noreply, %{state | loop: loop}}
        end
      end
      """

      test = """
      defmodule Test.Sensor.ImuTest do
        use ExUnit.Case
        alias Test.Sensor.Imu, as: Sensor

        test "steps" do
          Sensor.handle_info(:tick, %{})
        end
      end
      """

      igniter =
        upgrade_to_0_40_0(%{
          "lib/test/sensor/imu.ex" => owner,
          "test/test/sensor/imu_test.exs" => test
        })

      assert [warning] = warnings_matching(igniter, "no longer reaches its tick handler")
      assert warning =~ "test/test/sensor/imu_test.exs:6\n"
    end

    test "flags each wait for a bare `:tick` in a file that refers to a loop owner" do
      owner = """
      defmodule Test.Sensor.Imu do
        def handle_info(:tick, state) do
          {_dt, _skipped, loop} = BB.Loop.tick(state.loop)
          {:noreply, %{state | loop: loop}}
        end
      end
      """

      test = """
      defmodule Test.Sensor.ImuTest do
        use ExUnit.Case
        alias Test.Sensor.Imu, as: Sensor

        test "ticks" do
          start_supervised!({Sensor, []})
          assert_receive :tick, 50
          assert_received :tick
          refute_received :tick

          receive do
            :tick -> :ok
          end

          assert_receive {:timeout, _ref, :tick}
        end
      end
      """

      unrelated = """
      defmodule Test.BlinkerTest do
        use ExUnit.Case

        test "blinks" do
          assert_receive :tick
        end
      end
      """

      igniter =
        upgrade_to_0_40_0(%{
          "lib/test/sensor/imu.ex" => owner,
          "test/test/sensor/imu_test.exs" => test,
          "test/test/blinker_test.exs" => unrelated
        })

      assert_unchanged(igniter)
      assert [warning] = warnings_matching(igniter, "with a bare `:tick` now times out")
      assert warning =~ "test/test/sensor/imu_test.exs:7\n"
      assert warning =~ "test/test/sensor/imu_test.exs:8\n"
      assert warning =~ "test/test/sensor/imu_test.exs:9\n"
      assert warning =~ "test/test/sensor/imu_test.exs:12\n"
      refute warning =~ "test/test/sensor/imu_test.exs:15\n"
      refute warning =~ "test/test/blinker_test.exs"
    end

    test "leaves `:tick` handlers in modules that don't use `BB.Loop` alone" do
      source = """
      defmodule Test.Blinker do
        use GenServer

        def init(state) do
          Process.send_after(self(), :tick, 100)
          {:ok, state}
        end

        def handle_info(:tick, state), do: {:noreply, state}
      end
      """

      igniter = upgrade_to_0_40_0(%{"lib/test/blinker.ex" => source})

      assert warnings_matching(igniter, "`BB.Loop.tick/2`") == []
    end

    test "doesn't run when upgrading to 0.39.0" do
      source = """
      defmodule Test.Controller do
        def handle_info(:tick, state) do
          {_dt, _skipped, loop} = BB.Loop.tick(state.loop)
          {:noreply, %{state | loop: loop}}
        end
      end
      """

      igniter = upgrade(%{"lib/test/controller.ex" => source})

      assert warnings_matching(igniter, "`BB.Loop.tick/2`") == []
    end
  end
end
