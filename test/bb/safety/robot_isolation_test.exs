# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Safety.RobotIsolationTest do
  @moduledoc """
  Each robot has its own safety controller, so one robot's disarm - however
  long its callbacks take - cannot hold up arming, disarming or starting
  another robot.
  """
  use ExUnit.Case, async: false

  defmodule HeldRobot do
    @moduledoc false
    use BB
    import BB.Unit

    topology do
      link :base do
        joint :joint1 do
          type :revolute
          actuator :held, {BB.Test.FailingActuator, fail_mode: :gated}

          limit do
            effort(~u(10 newton_meter))
            velocity(~u(100 degree_per_second))
          end

          link :child
        end
      end
    end
  end

  defmodule OtherRobot do
    @moduledoc false
    use BB
    import BB.Unit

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

  setup do
    :persistent_term.put({BB.Test.FailingActuator, HeldRobot}, self())
    on_exit(fn -> :persistent_term.erase({BB.Test.FailingActuator, HeldRobot}) end)

    start_supervised!(HeldRobot)
    :ok = BB.Safety.arm(HeldRobot)
    :ok
  end

  test "a robot whose disarm is held does not hold up another robot" do
    held_disarm = Task.async(fn -> BB.Safety.disarm(HeldRobot, timeout: 60_000) end)
    assert_receive {:disarming, held_callback}, 5_000

    start_supervised!(OtherRobot)
    assert :ok = BB.Safety.arm(OtherRobot)
    assert :ok = BB.Safety.disarm(OtherRobot)

    assert BB.Safety.state(HeldRobot) == :disarming

    send(held_callback, :release)
    assert :ok = Task.await(held_disarm)
  end
end
