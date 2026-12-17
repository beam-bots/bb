# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.SensorTest do
  use ExUnit.Case, async: true
  alias BB.Dsl.{Info, Link, Sensor}
  alias BB.Robot.Builder
  alias BB.Sensor.SensorProfile

  describe "robot-level sensor" do
    defmodule RobotLevelSensorRobot do
      @moduledoc false
      use BB

      sensors do
        sensor :camera, MySensor
      end

      topology do
        link :base_link do
        end
      end
    end

    test "sensor defined at robot level" do
      sensors = Info.sensors(RobotLevelSensorRobot)
      sensor = Enum.find(sensors, &is_struct(&1, Sensor))
      assert sensor.name == :camera
      assert sensor.child_spec == MySensor
    end

    test "robot-level sensor is in the robot struct, attached to the robot" do
      assert %{name: :camera, attached_to: :robot, transmission: nil} =
               RobotLevelSensorRobot.robot().sensors[:camera]
    end
  end

  describe "link-level sensor" do
    defmodule LinkSensorRobot do
      @moduledoc false
      use BB

      topology do
        link :base_link do
          sensor :imu, {MySensor, frequency: 100}
        end
      end
    end

    test "sensor attached to link with module and args" do
      [link] = Info.topology(LinkSensorRobot)
      [sensor] = link.sensors
      assert is_struct(sensor, Sensor)
      assert sensor.name == :imu
      assert sensor.child_spec == {MySensor, [frequency: 100]}
    end
  end

  describe "multiple sensors" do
    defmodule MultipleSensorsRobot do
      @moduledoc false
      use BB

      sensors do
        sensor :camera, CameraSensor
      end

      topology do
        link :base_link do
          sensor :imu, ImuSensor
          sensor :gps, {GpsSensor, port: "/dev/ttyUSB0"}
        end
      end
    end

    test "multiple sensors on a single link" do
      entities = Info.topology(MultipleSensorsRobot)
      [link] = Enum.filter(entities, &is_struct(&1, Link))
      assert length(link.sensors) == 2
    end

    test "sensors at both link and robot level" do
      robot_sensors = Info.sensors(MultipleSensorsRobot)
      assert length(robot_sensors) == 1
      assert hd(robot_sensors).name == :camera
    end
  end

  describe "nested link sensors" do
    defmodule NestedLinkSensorRobot do
      @moduledoc false
      use BB

      topology do
        link :base_link do
          sensor :base_sensor, BaseSensor

          joint :joint1 do
            type :fixed

            link :child_link do
              sensor :child_sensor, ChildSensor
            end
          end
        end
      end
    end

    test "sensors in nested links" do
      [base_link] = Info.topology(NestedLinkSensorRobot)
      assert length(base_link.sensors) == 1
      assert hd(base_link.sensors).name == :base_sensor

      [joint] = base_link.joints
      child_link = joint.link
      assert length(child_link.sensors) == 1
      assert hd(child_link.sensors).name == :child_sensor
    end
  end

  describe "joint-level sensor" do
    defmodule JointSensorRobot do
      @moduledoc false
      use BB

      topology do
        link :base_link do
          joint :shoulder do
            type :revolute

            sensor :encoder, {Encoder, bus: :i2c1}

            limit do
              effort(~u(10 newton_meter))
              velocity(~u(100 degree_per_second))
            end

            link :arm do
            end
          end
        end
      end
    end

    test "sensor attached to joint" do
      [link] = Info.topology(JointSensorRobot)
      [joint] = link.joints
      [sensor] = joint.sensors
      assert is_struct(sensor, Sensor)
      assert sensor.name == :encoder
      assert sensor.child_spec == {Encoder, [bus: :i2c1]}
    end
  end

  describe "sensors on links, joints, and robot" do
    defmodule MixedSensorsRobot do
      @moduledoc false
      use BB

      sensors do
        sensor :robot_sensor, RobotSensor
      end

      topology do
        link :base_link do
          sensor :link_sensor, LinkSensor

          joint :shoulder do
            type :revolute

            sensor :joint_sensor, JointSensor

            limit do
              effort(~u(10 newton_meter))
              velocity(~u(100 degree_per_second))
            end

            link :arm do
            end
          end
        end
      end
    end

    test "sensors at all levels" do
      entities = Info.topology(MixedSensorsRobot)
      [link] = Enum.filter(entities, &is_struct(&1, Link))
      [robot_sensor] = Info.sensors(MixedSensorsRobot)

      assert robot_sensor.name == :robot_sensor
      assert length(link.sensors) == 1
      assert hd(link.sensors).name == :link_sensor

      [joint] = link.joints
      assert length(joint.sensors) == 1
      assert hd(joint.sensors).name == :joint_sensor
    end

    test "the robot struct holds sensors at every level" do
      assert %{
               robot_sensor: %{name: :robot_sensor, attached_to: :robot, transmission: nil},
               link_sensor: %{name: :link_sensor, attached_to: {:link, :base_link}},
               joint_sensor: %{name: :joint_sensor, attached_to: {:joint, :shoulder}}
             } = MixedSensorsRobot.robot().sensors

      assert map_size(MixedSensorsRobot.robot().sensors) == 3
    end

    test "building from the module agrees with the compiled robot" do
      assert Builder.build(MixedSensorsRobot) == MixedSensorsRobot.robot()
    end
  end

  describe "a running robot-level sensor" do
    defmodule ProfileReportingSensor do
      @moduledoc false
      use BB.Sensor

      @impl BB.Sensor
      def init(opts) do
        bb = Keyword.fetch!(opts, :bb)
        send(:persistent_term.get({__MODULE__, bb.robot}), {:profile, opts[:sensor_profile]})
        {:ok, %{bb: bb}}
      end
    end

    defmodule ProfileReportingRobot do
      @moduledoc false
      use BB

      sensors do
        sensor :overhead, ProfileReportingSensor
      end

      topology do
        link :base_link
      end
    end

    setup do
      :persistent_term.put({ProfileReportingSensor, ProfileReportingRobot}, self())
      on_exit(fn -> :persistent_term.erase({ProfileReportingSensor, ProfileReportingRobot}) end)
    end

    test "has no joint and no transmission" do
      assert %{attached_to: :robot} = ProfileReportingRobot.robot().sensors[:overhead]

      start_supervised!(ProfileReportingRobot)

      assert_receive {:profile, %SensorProfile{joint_name: nil, transmission: nil}}
    end

    test "publishes joint state in its own frame, untransformed" do
      start_supervised!(ProfileReportingRobot)
      assert_receive {:profile, _profile}
      BB.subscribe(ProfileReportingRobot, [:sensor, :overhead])

      :ok = BB.Sensor.publish_joint_state(ProfileReportingRobot, [:overhead], positions: [1.5])

      assert_receive {:bb, [:sensor, :overhead],
                      %BB.Message{
                        frame_id: :overhead,
                        payload: %{names: [:overhead], positions: [1.5]}
                      }}
    end
  end
end
