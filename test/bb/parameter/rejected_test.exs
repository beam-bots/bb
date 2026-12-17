# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Parameter.RejectedTest do
  use ExUnit.Case, async: true

  alias BB.Error.Invalid.Parameter.Rejected, as: RejectedError
  alias BB.Error.Severity
  alias BB.Message
  alias BB.Parameter
  alias BB.Parameter.Changed
  alias BB.Parameter.Rejected
  alias BB.Parameter.Store.Dets
  alias BB.Robot.Runtime

  @path [:motion, :speed]

  defmodule Robot do
    @moduledoc false
    use BB

    parameters do
      group :motion do
        param :speed, type: :integer, default: 1
      end
    end

    topology do
      link :base_link do
      end
    end
  end

  defmodule PersistedRobot do
    @moduledoc false
    use BB

    @store_path Path.join(
                  System.tmp_dir!(),
                  "bb_parameter_rejected_#{System.unique_integer([:positive])}.dets"
                )

    def store_path, do: @store_path

    settings do
      parameter_store {BB.Parameter.Store.Dets, path: @store_path}
    end

    parameters do
      group :motion do
        param :speed, type: :integer, default: 1
      end
    end

    topology do
      link :base_link do
      end
    end
  end

  describe "Runtime.reject_parameter/3" do
    setup do
      start_supervised!(Robot)
      BB.subscribe(Robot, [:param | @path])
      BB.subscribe(Robot, [:param_rejected | @path])
      :ok
    end

    test "publishes the refusal and puts the value the component kept back" do
      :ok = Parameter.set(Robot, @path, 5)
      assert_receive {:bb, _, %Message{payload: %Changed{new_value: 5}}}

      rejected = rejected(5)
      :ok = Runtime.reject_parameter(Robot, rejected, {:revert, 1})

      assert_receive {:bb, [:param_rejected | @path], %Message{payload: ^rejected}}

      assert_receive {:bb, [:param | @path],
                      %Message{
                        payload: %Changed{old_value: 5, new_value: 1, source: :rejected}
                      }}

      assert Parameter.get(Robot, @path) == {:ok, 1}
    end

    test "leaves a value set after the refused one alone" do
      :ok = Parameter.set(Robot, @path, 5)
      :ok = Parameter.set(Robot, @path, 7)

      :ok = Runtime.reject_parameter(Robot, rejected(5), {:revert, 1})
      assert_receive {:bb, [:param_rejected | @path], %Message{payload: %Rejected{value: 5}}}

      assert Parameter.get(Robot, @path) == {:ok, 7}
      refute_received {:bb, _, %Message{payload: %Changed{source: :rejected}}}
    end

    test "publishes without reverting when told to keep the value" do
      :ok = Parameter.set(Robot, @path, 5)

      :ok = Runtime.reject_parameter(Robot, rejected(5), :keep)
      assert_receive {:bb, [:param_rejected | @path], %Message{payload: %Rejected{value: 5}}}

      assert Parameter.get(Robot, @path) == {:ok, 5}
      refute_received {:bb, _, %Message{payload: %Changed{source: :rejected}}}
    end
  end

  describe "a reverted value in the parameter store" do
    test "is the value put back, not the refused one" do
      path = PersistedRobot.store_path()
      on_exit(fn -> File.rm(path) end)

      # Subscribing links this process to the robot's PubSub registry, which
      # exits with `:shutdown` when the robot stops.
      Process.flag(:trap_exit, true)

      start_supervised!(PersistedRobot)
      BB.subscribe(PersistedRobot, [:param | @path])

      :ok = Parameter.set(PersistedRobot, @path, 5)
      :ok = Runtime.reject_parameter(PersistedRobot, rejected(5), {:revert, 1})
      assert_receive {:bb, _, %Message{payload: %Changed{source: :rejected, new_value: 1}}}

      :ok = stop_supervised(PersistedRobot)

      {:ok, store} = Dets.init(PersistedRobot, path: path)
      assert {:ok, params} = Dets.load(store)
      :ok = Dets.close(store)

      assert {@path, 1} in params
    end
  end

  describe "BB.Error.Invalid.Parameter.Rejected" do
    test "is a warning, since the component keeps running" do
      assert Severity.severity(rejected(5).error) == :warning
    end

    test "carries an exception reason's message" do
      error =
        RejectedError.exception(
          param_path: @path,
          value: -1,
          component: [:base_link, :camera],
          reason: ArgumentError.exception("width must be positive")
        )

      assert Exception.message(error) ==
               "Component base_link.camera refused -1 for parameter motion.speed: " <>
                 "width must be positive"
    end

    test "names a command by its handler module" do
      error =
        RejectedError.exception(
          param_path: @path,
          value: 5,
          component: BB.Test.AsyncCommand,
          reason: :unsupported
        )

      assert Exception.message(error) ==
               "Command BB.Test.AsyncCommand refused 5 for parameter motion.speed: :unsupported"
    end
  end

  defp rejected(value) do
    error =
      RejectedError.exception(
        param_path: @path,
        value: value,
        component: [:base_link, :sensor],
        reason: :unsupported
      )

    %Rejected{path: @path, value: value, component: [:base_link, :sensor], error: error}
  end
end
