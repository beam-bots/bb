# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Dsl.Verifiers.ValidateChildSpecsTest do
  # Verifier errors arrive as compile warnings on stderr. `capture_io(:stderr, …)`
  # redirects a named process, so a robot compiled by another test running
  # alongside would land in the captured output.
  use ExUnit.Case, async: false

  import ExUnit.CaptureIO

  # A bare GenServer that does NOT declare any BB component behaviour. The
  # verifier should refuse to wire this in as a sensor / actuator / etc.
  defmodule NotAComponent do
    @moduledoc false
    use GenServer

    @impl GenServer
    def init(opts), do: {:ok, opts}
  end

  describe "behaviour enforcement" do
    test "actuator module without @behaviour BB.Actuator raises DslError" do
      assert_raise Spark.Error.DslError, ~r/must implement the BB\.Actuator behaviour/, fn ->
        defmodule ActuatorBadRobot do
          @moduledoc false
          use BB

          topology do
            link :base do
              joint :shoulder do
                type :revolute

                limit do
                  effort(~u(10 newton_meter))
                  velocity(~u(180 degree_per_second))
                end

                actuator :motor, BB.Dsl.Verifiers.ValidateChildSpecsTest.NotAComponent

                link :arm
              end
            end
          end
        end
      end
    end

    test "link sensor module without @behaviour BB.Sensor raises DslError" do
      assert_raise Spark.Error.DslError, ~r/must implement the BB\.Sensor behaviour/, fn ->
        defmodule SensorBadRobot do
          @moduledoc false
          use BB

          topology do
            link :base do
              sensor :imu, BB.Dsl.Verifiers.ValidateChildSpecsTest.NotAComponent
            end
          end
        end
      end
    end

    test "robot-level controller without @behaviour BB.Controller raises DslError" do
      assert_raise Spark.Error.DslError, ~r/must implement the BB\.Controller behaviour/, fn ->
        defmodule ControllerBadRobot do
          @moduledoc false
          use BB

          controllers do
            controller(:bad, BB.Dsl.Verifiers.ValidateChildSpecsTest.NotAComponent)
          end

          topology do
            link :base
          end
        end
      end
    end

    test "command handler without @behaviour BB.Command raises DslError" do
      assert_raise Spark.Error.DslError, ~r/must implement the BB\.Command behaviour/, fn ->
        defmodule CommandBadRobot do
          @moduledoc false
          use BB

          commands do
            command :reach do
              handler BB.Dsl.Verifiers.ValidateChildSpecsTest.NotAComponent
            end
          end

          topology do
            link :base
          end
        end
      end
    end
  end

  describe "missing modules" do
    test "a command handler that doesn't exist is reported, naming the command" do
      message = compile_warning(command_robot("MyApp.Nope"))

      assert message =~ "Module MyApp.Nope does not exist"
      assert message =~ "commands -> reach"
    end

    test "an actuator that doesn't exist is reported, naming the actuator" do
      message =
        compile_warning("""
        topology do
          link :base do
            joint :shoulder do
              type :revolute

              limit do
                effort(~u(10 newton_meter))
                velocity(~u(180 degree_per_second))
              end

              actuator :motor, MyApp.NoSuchServo

              link :arm
            end
          end
        end
        """)

      assert message =~ "Module MyApp.NoSuchServo does not exist"
      assert message =~ "actuator -> motor"
    end
  end

  describe "command handler options" do
    test "options the handler's schema doesn't accept are reported" do
      message = compile_warning(command_robot("{BB.Test.ImmediateSuccessCommand, speed: 1}"))

      assert message =~ "Invalid options for BB.Test.ImmediateSuccessCommand"
      assert message =~ "commands -> reach"
    end
  end

  defp command_robot(handler) do
    """
    commands do
      command :reach do
        handler #{handler}
      end
    end

    topology do
      link :base
    end
    """
  end

  defp compile_warning(body) do
    capture_io(:stderr, fn ->
      Code.compile_string("""
      defmodule ValidateChildSpecsRobot#{System.unique_integer([:positive])} do
        use BB

        #{body}
      end
      """)
    end)
  end
end
