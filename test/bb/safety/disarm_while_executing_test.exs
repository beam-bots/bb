# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Safety.DisarmWhileExecutingTest.Waits do
  @moduledoc false
  use BB.Command

  @impl BB.Command
  def handle_command(_goal, _context, state), do: {:noreply, state}

  @impl BB.Command
  def result(_state), do: {:ok, :done}
end

defmodule BB.Safety.DisarmWhileExecutingTest.IgnoresDisarm do
  @moduledoc false
  use BB.Command

  @impl BB.Command
  def handle_command(_goal, _context, state), do: {:noreply, state}

  @impl BB.Command
  def handle_safety_state_change(_new_state, state), do: {:continue, state}

  @impl BB.Command
  def result(_state), do: {:ok, :done}
end

defmodule BB.Safety.DisarmWhileExecutingTest.Records do
  @moduledoc false
  use BB.Command

  @impl BB.Command
  def handle_command(_goal, _context, state), do: {:stop, :normal, state}

  @impl BB.Command
  def result(_state), do: {:ok, :recording, next_state: :recording}
end

defmodule BB.Safety.DisarmWhileExecutingTest.CannotStart do
  @moduledoc false
  use BB.Command

  @impl BB.Command
  def init(_opts), do: {:stop, :broken}

  @impl BB.Command
  def handle_command(_goal, _context, state), do: {:stop, :normal, state}

  @impl BB.Command
  def result(_state), do: {:ok, :disarmed}
end

defmodule BB.Safety.DisarmWhileExecutingTest do
  @moduledoc """
  A disarm must happen whatever the robot is doing: it cancels every running
  command and disarms, and if its command can't start, the hardware is
  disarmed directly.
  """
  use ExUnit.Case, async: true

  import ExUnit.CaptureLog

  alias BB.Robot.Runtime
  alias BB.StateMachine.Transition

  # An upper bound on a reactive controller's disarm finishing, which must happen.
  @disarm_timeout 5_000

  defmodule Robot do
    @moduledoc false
    use BB
    import BB.Unit

    alias BB.Safety.DisarmWhileExecutingTest.{IgnoresDisarm, Records, Waits}

    states do
      state :recording
    end

    commands do
      category :background do
        concurrency_limit 1
      end

      command :arm do
        handler BB.Command.Arm
        allowed_states [:disarmed]
      end

      command :disarm do
        handler BB.Command.Disarm
        allowed_states [:idle]
      end

      command :wait do
        handler Waits
        allowed_states [:idle, :recording]
      end

      command :hum do
        handler Waits
        category :background
      end

      command :stubborn do
        handler IgnoresDisarm
        category :background
      end

      command :record do
        handler Records
      end
    end

    controllers do
      controller :trip,
                 {BB.Controller.PatternMatch,
                  topic: [:sensor, :trip],
                  match: fn _message -> true end,
                  action: command(:disarm)}
    end

    topology do
      link :base do
        joint :j1 do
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

  defmodule BrokenDisarmRobot do
    @moduledoc false
    use BB
    import BB.Unit

    alias BB.Safety.DisarmWhileExecutingTest.CannotStart

    commands do
      command :arm do
        handler BB.Command.Arm
        allowed_states [:disarmed]
      end

      command :disarm do
        handler CannotStart
        disarm true
        allowed_states [:idle]
      end
    end

    controllers do
      controller :trip,
                 {BB.Controller.PatternMatch,
                  topic: [:sensor, :trip],
                  match: fn _message -> true end,
                  action: command(:disarm)}
    end

    topology do
      link :base do
        joint :j1 do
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

  describe "BB.Safety.disarm/1" do
    setup do
      start_supervised!(Robot)
      :ok = BB.Safety.arm(Robot)
      :ok
    end

    test "cancels a command running in the disarm command's own category" do
      command = start_command(Robot.wait())

      assert :ok = BB.Safety.disarm(Robot)
      assert BB.Safety.state(Robot) == :disarmed
      assert_receive {:DOWN, _, :process, ^command, _}
    end

    test "cancels commands running in other categories" do
      waiting = start_command(Robot.wait())
      humming = start_command(Robot.hum())

      assert :ok = BB.Safety.disarm(Robot)
      assert BB.Safety.state(Robot) == :disarmed
      assert_receive {:DOWN, _, :process, ^waiting, _}
      assert_receive {:DOWN, _, :process, ^humming, _}
    end

    test "cancels a command that would keep running through the disarm" do
      command = start_command(Robot.stubborn())

      assert :ok = BB.Safety.disarm(Robot)
      assert BB.Safety.state(Robot) == :disarmed
      assert_receive {:DOWN, _, :process, ^command, _}
    end

    test "disarms from a state the disarm command doesn't list" do
      {:ok, recording} = Robot.record()
      assert {:ok, :recording, next_state: :recording} = BB.Command.await(recording)
      assert Runtime.operational_state(Robot) == :recording

      command = start_command(Robot.wait())

      assert :ok = BB.Safety.disarm(Robot)
      assert BB.Safety.state(Robot) == :disarmed
      assert_receive {:DOWN, _, :process, ^command, _}
    end
  end

  describe "the generated disarm function" do
    setup do
      start_supervised!(Robot)
      :ok = BB.Safety.arm(Robot)
      :ok
    end

    test "starts while another command is running" do
      command = start_command(Robot.wait())

      assert {:ok, disarm} = Robot.disarm()
      assert {:ok, :disarmed, next_state: :disarmed} = BB.Command.await(disarm)
      assert BB.Safety.state(Robot) == :disarmed
      assert_receive {:DOWN, _, :process, ^command, _}
    end
  end

  describe "the generated disarm function, from a state the disarm command doesn't list" do
    setup do
      start_supervised!(Robot)
      :ok = BB.Safety.arm(Robot)
      :ok
    end

    test "starts" do
      {:ok, recording} = Robot.record()
      assert {:ok, :recording, next_state: :recording} = BB.Command.await(recording)
      assert Runtime.operational_state(Robot) == :recording

      assert {:ok, disarm} = Robot.disarm()
      assert {:ok, :disarmed, next_state: :disarmed} = BB.Command.await(disarm)
      assert BB.Safety.state(Robot) == :disarmed
    end
  end

  describe "a reactive controller's command(:disarm)" do
    setup do
      start_supervised!(Robot)
      :ok = BB.Safety.arm(Robot)
      :ok
    end

    test "disarms while a command is running" do
      command = start_command(Robot.wait())
      BB.subscribe(Robot, [:state_machine])

      BB.publish(Robot, [:sensor, :trip], trip_message())

      assert_receive {:bb, [:state_machine], %BB.Message{payload: %Transition{to: :disarmed}}},
                     @disarm_timeout

      assert BB.Safety.state(Robot) == :disarmed
      assert_receive {:DOWN, _, :process, ^command, _}
    end
  end

  describe "a disarm command that can't start" do
    setup do
      start_supervised!(BrokenDisarmRobot)
      :ok = BB.Safety.arm(BrokenDisarmRobot)
      :ok
    end

    test "is replaced by a direct disarm, and says so" do
      log =
        capture_log(fn ->
          assert :ok = BB.Safety.disarm(BrokenDisarmRobot)
        end)

      assert BB.Safety.state(BrokenDisarmRobot) == :disarmed
      assert log =~ "could not start"
    end

    test "is replaced by a direct disarm when a reactive controller trips" do
      BB.subscribe(BrokenDisarmRobot, [:state_machine])

      capture_log(fn ->
        BB.publish(BrokenDisarmRobot, [:sensor, :trip], trip_message())

        assert_receive {:bb, [:state_machine], %BB.Message{payload: %Transition{to: :disarmed}}},
                       @disarm_timeout
      end)

      assert BB.Safety.state(BrokenDisarmRobot) == :disarmed
    end
  end

  defp start_command({:ok, pid}) do
    Process.monitor(pid)
    pid
  end

  defp trip_message do
    BB.Message.new!(BB.Message.Sensor.Range, :trip,
      radiation_type: :ultrasound,
      field_of_view: 0.1,
      min_range: 0.0,
      max_range: 1.0,
      range: 0.5
    )
  end
end
