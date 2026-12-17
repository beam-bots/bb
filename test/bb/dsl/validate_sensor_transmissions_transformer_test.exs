# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Dsl.ValidateSensorTransmissionsTransformerTest do
  use ExUnit.Case, async: true

  alias Spark.Error.DslError

  test "accepts a transmission on a joint-attached sensor" do
    defmodule JointSensorTransmission do
      use BB

      topology do
        link :base do
          joint :shoulder do
            type :revolute

            limit do
              effort(~u(10 newton_meter))
              velocity(~u(180 degree_per_second))
            end

            sensor :encoder, Encoder do
              transmission do
                reduction 2.0
              end
            end

            link :arm
          end
        end
      end
    end

    assert JointSensorTransmission.robot().sensors[:encoder].transmission.reduction == 2.0
  end

  test "rejects a transmission on a robot-level sensor" do
    error =
      assert_raise DslError, fn ->
        defmodule RobotSensorTransmission do
          use BB

          sensors do
            sensor :overhead, MySensor do
              transmission do
                reduction 2.0
              end
            end
          end

          topology do
            link :base
          end
        end
      end

    assert error.path == [:sensors, :overhead, :transmission]

    assert error.message =~
             "`:overhead` declares a `transmission`, but it isn't attached to a joint"
  end

  test "rejects a transmission on a link-level sensor" do
    error =
      assert_raise DslError, fn ->
        defmodule LinkSensorTransmission do
          use BB

          topology do
            link :base do
              sensor :imu, MySensor do
                transmission do
                  reversed? true
                end
              end
            end
          end
        end
      end

    assert error.path == [:topology, :link, :base, :sensor, :imu, :transmission]
    assert error.message =~ "`:imu` declares a `transmission`, but it isn't attached to a joint"
  end

  test "rejects a transmission on a sensor on a link nested under a joint" do
    error =
      assert_raise DslError, fn ->
        defmodule NestedLinkSensorTransmission do
          use BB

          topology do
            link :base do
              joint :shoulder do
                type :revolute

                limit do
                  effort(~u(10 newton_meter))
                  velocity(~u(180 degree_per_second))
                end

                sensor :encoder, Encoder do
                  transmission do
                    reduction 2.0
                  end
                end

                link :arm do
                  sensor :camera, MySensor do
                    transmission do
                      reduction 2.0
                    end
                  end
                end
              end
            end
          end
        end
      end

    assert error.path == [
             :topology,
             :link,
             :base,
             :joint,
             :shoulder,
             :link,
             :arm,
             :sensor,
             :camera,
             :transmission
           ]
  end
end
