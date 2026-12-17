# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Safety.DisarmDuringArmTest do
  @moduledoc """
  An arm command can take a while - homing, say - and the robot is still
  `:disarmed` while it runs. A disarm requested in that window has to win:
  the command must not go on to arm the robot afterwards.
  """
  use ExUnit.Case, async: false

  defmodule GatedArmHandler do
    @moduledoc """
    Tells the test process stored under `{__MODULE__, robot}` in
    `:persistent_term` that it has started, then waits for `:release` before
    arming - standing in for an arm command that homes the robot first.
    """
    use BB.Command

    alias BB.Safety.Controller

    @impl BB.Command
    def handle_command(_goal, context, state) do
      test = :persistent_term.get({__MODULE__, context.robot_module})
      send(test, {:arming, self()})

      receive do
        :release -> :ok
      end

      case Controller.arm(context.robot_module) do
        :ok -> {:stop, :normal, %{state | result: {:ok, :armed}, next_state: :idle}}
        {:error, reason} -> {:stop, :normal, %{state | result: {:error, reason}}}
      end
    end

    @impl BB.Command
    def result(%{result: {:ok, value}, next_state: next_state}),
      do: {:ok, value, next_state: next_state}

    def result(%{result: result}), do: result
  end

  defmodule DirectDisarmRobot do
    @moduledoc false
    use BB
    import BB.Unit

    commands do
      command :home_and_arm do
        handler BB.Safety.DisarmDuringArmTest.GatedArmHandler
        arm true
        allowed_states [:disarmed]
      end
    end

    topology do
      link :base do
        joint :joint1 do
          type :revolute
          actuator :servo, BB.Test.MockActuator

          limit do
            effort(~u(10 newton_meter))
            velocity(~u(100 degree_per_second))
          end

          link :child
        end
      end
    end
  end

  defmodule DisarmCommandRobot do
    @moduledoc false
    use BB
    import BB.Unit

    commands do
      command :home_and_arm do
        handler BB.Safety.DisarmDuringArmTest.GatedArmHandler
        arm true
        allowed_states [:disarmed]
      end

      command :disarm do
        handler BB.Command.Disarm
        allowed_states [:idle]
      end
    end

    topology do
      link :base do
        joint :joint1 do
          type :revolute
          actuator :servo, BB.Test.MockActuator

          limit do
            effort(~u(10 newton_meter))
            velocity(~u(100 degree_per_second))
          end

          link :child
        end
      end
    end
  end

  # An upper bound on the arm command starting, which must happen.
  @command_start_timeout 5_000

  describe "a disarm requested while an arm command is running" do
    test "stops that command arming the robot" do
      start_robot(DirectDisarmRobot)

      arming = Task.async(fn -> BB.Safety.arm(DirectDisarmRobot) end)
      assert_receive {:arming, command}, @command_start_timeout

      assert {:error, :already_disarmed} = BB.Safety.disarm(DirectDisarmRobot)
      send(command, :release)

      assert {:error, :disarm_requested} = Task.await(arming)
      assert BB.Safety.state(DirectDisarmRobot) == :disarmed
    end

    test "stops that command arming the robot when disarming is routed through a command" do
      start_robot(DisarmCommandRobot)

      arming = Task.async(fn -> BB.Safety.arm(DisarmCommandRobot) end)
      assert_receive {:arming, command}, @command_start_timeout

      # The robot's disarm command is not allowed while `:disarmed`, so the
      # request falls back to the safety controller, which reports the robot
      # already disarmed - but it must still stop the arm.
      assert {:error, :already_disarmed} = BB.Safety.disarm(DisarmCommandRobot)
      send(command, :release)

      assert {:error, :disarm_requested} = Task.await(arming)
      assert BB.Safety.state(DisarmCommandRobot) == :disarmed
    end

    test "stops that command arming the robot when the robot's disarm command is refused" do
      start_robot(DisarmCommandRobot)

      arming = Task.async(fn -> BB.Safety.arm(DisarmCommandRobot) end)
      assert_receive {:arming, command}, @command_start_timeout

      assert {:error, %BB.Error.State.NotAllowed{current_state: :disarmed}} =
               DisarmCommandRobot.disarm()

      send(command, :release)

      assert {:error, :disarm_requested} = Task.await(arming)
      assert BB.Safety.state(DisarmCommandRobot) == :disarmed
    end
  end

  describe "a disarm requested before an arm command starts" do
    test "does not stop it arming the robot" do
      start_robot(DirectDisarmRobot)

      assert {:error, :already_disarmed} = BB.Safety.disarm(DirectDisarmRobot)

      arming = Task.async(fn -> BB.Safety.arm(DirectDisarmRobot) end)
      assert_receive {:arming, command}, @command_start_timeout
      send(command, :release)

      assert :ok = Task.await(arming)
      assert BB.Safety.state(DirectDisarmRobot) == :armed
    end
  end

  defp start_robot(robot) do
    :persistent_term.put({GatedArmHandler, robot}, self())
    on_exit(fn -> :persistent_term.erase({GatedArmHandler, robot}) end)
    start_supervised!(robot)
  end
end
