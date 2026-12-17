# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Parameter.QueuedRefusalTest do
  @moduledoc """
  A component that refuses the newest of several changes queued behind each
  other has the parameter put back to the value it is running on, not to the
  value the change before it replaced.
  """
  use ExUnit.Case, async: false

  alias BB.Message
  alias BB.Parameter
  alias BB.Parameter.Changed
  alias BB.Parameter.Rejected
  alias BB.Robot.Runtime
  alias BB.Robot.State, as: RobotState

  defmodule Robot do
    @moduledoc false
    use BB

    parameters do
      group :queued do
        param :sensor_speed, type: :integer, default: 50
        param :sensor_reduction, type: :float, default: 50.0
        param :actuator_speed, type: :integer, default: 50
        param :actuator_reduction, type: :float, default: 50.0
      end
    end

    topology do
      link :base do
        joint :shoulder do
          type :revolute

          limit do
            effort(~u(10 newton_meter))
            velocity(~u(180 degree_per_second))
          end

          sensor :encoder,
                 {BB.Test.Refusing.Sensor,
                  speed: param([:queued, :sensor_speed]),
                  refuse: [75, 100],
                  refuse_profile_change: true} do
            transmission do
              reduction(param([:queued, :sensor_reduction]))
            end
          end

          actuator :motor,
                   {BB.Test.Refusing.Actuator,
                    speed: param([:queued, :actuator_speed]),
                    refuse: [75, 100],
                    refuse_profile_change: true} do
            transmission do
              reduction(param([:queued, :actuator_reduction]))
            end
          end

          link :arm
        end
      end
    end
  end

  setup do
    start_supervised!(Robot)
    BB.subscribe(Robot, [:param_rejected])
    :ok
  end

  for {name, kind, path, accepted, queued} <- [
        {:encoder, "option", [:queued, :sensor_speed], 50, [75, 100]},
        {:encoder, "transmission", [:queued, :sensor_reduction], 50.0, [75.0, 100.0]},
        {:motor, "option", [:queued, :actuator_speed], 50, [75, 100]},
        {:motor, "transmission", [:queued, :actuator_reduction], 50.0, [75.0, 100.0]}
      ] do
    test "#{name} refusing queued #{kind} changes has the value it accepted put back" do
      path = unquote(path)
      accepted = unquote(accepted)
      [middle, newest] = unquote(queued)
      pid = BB.Process.whereis(Robot, unquote(name))
      runtime = GenServer.whereis(Runtime.via(Robot))
      before = :sys.get_state(pid)

      :ok = :sys.suspend(pid)
      :ok = Parameter.set(Robot, path, middle)
      :ok = Parameter.set(Robot, path, newest)
      :ok = :sys.resume(pid)

      # The component sees the newest value in the store, so that is the one
      # it refuses, whichever change it was handling.
      assert_receive {:bb, [:param_rejected | ^path], %Message{payload: %Rejected{} = rejected}}
      assert rejected.value == newest

      # The first call returns once the component has worked through both
      # queued changes, by which time the runtime has published its revert to
      # the component. The second takes the revert, and the runtime then
      # handles anything the component refused in it.
      :sys.get_state(pid)
      after_revert = :sys.get_state(pid)
      :sys.get_state(runtime)

      assert Parameter.get(Robot, path) == {:ok, accepted}
      assert after_revert.transmission == before.transmission
      assert after_revert.param_values == before.param_values
      assert after_revert.transmission.reduction == 50.0
      assert after_revert.user_state.speed == 50
    end

    test "#{name} refusing a #{kind} change has the value it accepted put back, not the one the change replaced" do
      path = unquote(path)
      accepted = unquote(accepted)
      [middle, refused] = unquote(queued)
      pid = BB.Process.whereis(Robot, unquote(name))
      BB.subscribe(Robot, [:param | path])

      # A refused revert is never put back again, so the store keeps a value
      # the component refused, and the next change replaces that one.
      :ok = RobotState.set_parameter(Runtime.get_robot_state(Robot), path, refused)

      BB.publish(
        Robot,
        [:param | path],
        Message.new!(Changed, :parameter,
          path: path,
          old_value: accepted,
          new_value: refused,
          source: :rejected
        )
      )

      assert_receive {:bb, [:param_rejected | ^path],
                      %Message{payload: %Rejected{value: ^refused}}}

      :ok = Parameter.set(Robot, path, middle)

      assert_receive {:bb, [:param_rejected | ^path],
                      %Message{payload: %Rejected{value: ^middle}}}

      assert_receive {:bb, [:param | ^path],
                      %Message{
                        payload: %Changed{
                          source: :rejected,
                          old_value: ^middle,
                          new_value: put_back
                        }
                      }}

      assert put_back == accepted
      assert Parameter.get(Robot, path) == {:ok, accepted}
      assert :sys.get_state(pid).user_state.speed == 50
    end
  end
end
