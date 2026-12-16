# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Transmission.ResolverTest do
  use ExUnit.Case, async: false

  alias BB.Message
  alias BB.Parameter
  alias BB.Parameter.Changed
  alias BB.Transmission.Resolver

  defmodule Robot do
    @moduledoc false
    use BB

    parameters do
      group :tx do
        param :reduction, type: :float, default: 50.0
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
    :ok = Parameter.set(Robot, [:tx, :reduction], 100.0)

    assert_receive {:bb, _, %Message{payload: %Changed{new_value: 100.0}}}
    assert Resolver.resolve(Robot, :actuator, :motor).reduction == 100.0

    pid = BB.Process.whereis(Robot, :motor)
    assert :sys.get_state(pid).transmission.reduction == 100.0
  end
end
