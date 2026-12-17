# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Transmission.ResolverTest do
  use ExUnit.Case, async: false
  import BB.Unit

  alias BB.Message
  alias BB.Parameter
  alias BB.Parameter.Changed
  alias BB.Robot.Runtime
  alias BB.Robot.State, as: RobotState
  alias BB.Transmission.Resolver

  @reduction [:tx, :reduction]
  @offset [:tx, :offset]

  defmodule Robot do
    @moduledoc false
    use BB

    parameters do
      group :tx do
        param :reduction, type: :float, default: 50.0
        param :offset, type: {:unit, :degree}, default: ~u(0 degree)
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

          actuator :motor, BB.Test.RecordingActuator do
            transmission do
              reduction(param([:tx, :reduction]))
              offset(param([:tx, :offset]))
            end
          end

          link :arm
        end
      end
    end
  end

  setup do
    start_supervised!(Robot)
    :ok
  end

  test "a robot with a parameterised transmission starts and resolves it from the store" do
    assert Resolver.resolve(Robot, :actuator, :motor).reduction == 50.0
  end

  test "follows the parameter when it changes" do
    BB.subscribe(Robot, [:param, :tx, :reduction])
    :ok = Parameter.set(Robot, @reduction, 100.0)

    assert_receive {:bb, _, %Message{payload: %Changed{new_value: 100.0}}}
    assert Resolver.resolve(Robot, :actuator, :motor).reduction == 100.0

    pid = BB.Process.whereis(Robot, :motor)
    assert :sys.get_state(pid).transmission.reduction == 100.0
  end

  test "keeps the raw values the server's transmission was resolved from" do
    state = :sys.get_state(BB.Process.whereis(Robot, :motor))

    assert state.transmission_values == %{@reduction => 50.0, @offset => ~u(0 degree)}
  end

  test "doesn't take a refused value still in the store when another field changes" do
    state = :sys.get_state(BB.Process.whereis(Robot, :motor))
    robot_state = Runtime.get_robot_state(Robot)
    :ok = RobotState.set_parameter(robot_state, @reduction, 100.0)
    :ok = RobotState.set_parameter(robot_state, @offset, ~u(90 degree))

    assert {:changed, transmission, values} =
             Resolver.handle_change(
               @offset,
               state.transmission,
               state.transmission_subscriptions,
               state.transmission_values,
               Robot,
               :actuator,
               :motor
             )

    assert values == %{@reduction => 50.0, @offset => ~u(90 degree)}
    assert transmission.reduction == 50.0
    assert_in_delta transmission.offset, :math.pi() / 2, 1.0e-9
  end

  test "ignores a change to the value the server already has" do
    state = :sys.get_state(BB.Process.whereis(Robot, :motor))

    assert :ignored ==
             Resolver.handle_change(
               @reduction,
               state.transmission,
               state.transmission_subscriptions,
               state.transmission_values,
               Robot,
               :actuator,
               :motor
             )
  end
end
