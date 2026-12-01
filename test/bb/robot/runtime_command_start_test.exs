# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Robot.RuntimeCommandStartTest do
  # Each robot here has a handler the verifier warns about at compile time.
  # `capture_io(:stderr, …)` keeps that warning out of the test output, but it
  # redirects a named process, so it would also swallow the output of a robot
  # compiled by another test running alongside.
  use ExUnit.Case, async: false

  import ExUnit.CaptureIO

  alias BB.Error.Invalid.Command, as: InvalidCommandError
  alias BB.Error.State.CommandCrashed
  alias BB.Robot.Runtime

  test "a handler that doesn't exist is an error result, not a runtime crash" do
    robot = start_robot("MyApp.Nope")

    assert {:error, %CommandCrashed{command: MyApp.Nope} = error} =
             Runtime.execute(robot, :reach, %{})

    assert Exception.message(error) =~ "MyApp.Nope.options_schema/0 is undefined"
    assert Runtime.operational_state(robot) == :idle
  end

  test "handler options its schema rejects are an error result, not a runtime crash" do
    robot = start_robot("{BB.Test.ImmediateSuccessCommand, speed: 1}")

    assert {:error, %InvalidCommandError{command: :reach} = error} =
             Runtime.execute(robot, :reach, %{})

    assert Exception.message(error) =~ "its handler failed to start"
    assert Exception.message(error) =~ "speed"
    assert Runtime.operational_state(robot) == :idle
  end

  defp start_robot(handler) do
    robot = Module.concat(__MODULE__, "Robot#{System.unique_integer([:positive])}")

    capture_io(:stderr, fn ->
      Code.compile_string("""
      defmodule #{inspect(robot)} do
        use BB

        commands do
          command :reach do
            handler #{handler}
          end
        end

        topology do
          link :base_link
        end
      end
      """)
    end)

    start_supervised!(robot)
    :ok = BB.Safety.arm(robot)
    robot
  end
end
