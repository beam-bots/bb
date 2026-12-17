# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Parameter.TransmissionRefusalTest do
  @moduledoc """
  A sensor or actuator refusing a change to its joint's transmission keeps
  running on the transmission it had, and the runtime puts the parameter back.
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
      group :tx do
        param :sensor_reduction, type: :float, default: 50.0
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

          sensor :encoder, {BB.Test.Refusing.Sensor, speed: 1, refuse_profile_change: true} do
            transmission do
              reduction(param([:tx, :sensor_reduction]))
            end
          end

          actuator :motor, {BB.Test.Refusing.Actuator, speed: 1, refuse_profile_change: true} do
            transmission do
              reduction(param([:tx, :actuator_reduction]))
            end
          end

          link :arm
        end
      end
    end
  end

  setup do
    start_supervised!(Robot)
    BB.subscribe(Robot, [:param])
    BB.subscribe(Robot, [:param_rejected])
    :ok
  end

  for {name, path, profile_key} <- [
        {:encoder, [:tx, :sensor_reduction], :sensor_profile},
        {:motor, [:tx, :actuator_reduction], :motor_profile}
      ] do
    describe "#{name} refusing a transmission change" do
      test "has the parameter put back to its old value" do
        path = unquote(path)
        name = unquote(name)

        :ok = Parameter.set(Robot, path, 100.0)

        assert_receive {:bb, [:param_rejected | ^path],
                        %Message{payload: %Rejected{value: 100.0, component: component}}}

        assert List.last(component) == name

        assert_receive {:bb, [:param | ^path],
                        %Message{
                          payload: %Changed{source: :rejected, old_value: 100.0, new_value: 50.0}
                        }}

        assert :sys.get_state(BB.Process.whereis(Robot, name)).transmission.reduction == 50.0
        assert Parameter.get(Robot, path) == {:ok, 50.0}
      end

      test "keeps the transmission it had" do
        path = unquote(path)
        pid = BB.Process.whereis(Robot, unquote(name))
        before = :sys.get_state(pid)

        # A refused revert is never put back again, so the refused value stays
        # in the store and the server can be inspected while it is there.
        :ok = RobotState.set_parameter(Runtime.get_robot_state(Robot), path, 100.0)

        BB.publish(
          Robot,
          [:param | path],
          Message.new!(Changed, :parameter,
            path: path,
            old_value: 50.0,
            new_value: 100.0,
            source: :rejected
          )
        )

        assert_receive {:bb, [:param_rejected | ^path],
                        %Message{payload: %Rejected{value: 100.0}}}

        state = :sys.get_state(pid)
        assert state.transmission == before.transmission
        assert state.transmission.reduction == 50.0

        assert Keyword.fetch!(state.resolved_opts, unquote(profile_key)) ==
                 Keyword.fetch!(before.resolved_opts, unquote(profile_key))
      end
    end
  end
end
