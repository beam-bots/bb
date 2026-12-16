# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Controller.PatternMatchTest.Proximity do
  @moduledoc false
  defstruct [:distance]

  use BB.Message, schema: [distance: [type: :float, required: true]]
end

defmodule BB.Controller.PatternMatchTest.Contact do
  @moduledoc false
  defstruct [:distance]

  use BB.Message, schema: [distance: [type: :float, required: true]]
end

defmodule BB.Controller.PatternMatchTest.Notify do
  @moduledoc false

  def too_close?(message), do: message.payload.distance < 0.05

  def triggered(message, context) do
    pid = :persistent_term.get({__MODULE__, context.robot_module})
    send(pid, {:triggered, message.payload})
  end
end

defmodule BB.Controller.PatternMatchTest do
  use ExUnit.Case, async: true

  alias BB.Controller.Action
  alias BB.Controller.PatternMatch

  defmodule TestRobot do
    @moduledoc false

    def robot, do: %BB.Robot{}

    def disarm(_goal) do
      send(self(), :disarm_called)
      {:ok, :disarmed}
    end

    def test_action(_goal) do
      send(self(), :action_triggered)
      {:ok, :done}
    end
  end

  defp build_state(opts) do
    defaults = [
      bb: %{robot: TestRobot, path: [:controller, :test]},
      topic: [:sensor, :test],
      match: fn _msg -> true end,
      action: Action.command(:disarm),
      cooldown_ms: 1000
    ]

    %{
      opts: Keyword.merge(defaults, opts),
      last_triggered: :never
    }
  end

  defp build_message(payload) do
    %BB.Message{
      monotonic_time: System.monotonic_time(:nanosecond),
      wall_time: System.system_time(:nanosecond),
      node: Node.self(),
      frame_id: :sensor,
      payload: payload
    }
  end

  describe "handle_info/2 with matching message" do
    test "triggers action when match returns true" do
      state =
        build_state(
          match: fn msg -> msg.payload.distance < 0.1 end,
          action: Action.command(:disarm),
          cooldown_ms: 0
        )

      msg = build_message(%{distance: 0.05})

      {:noreply, _new_state} = PatternMatch.handle_info({:bb, [:sensor, :test], msg}, state)

      assert_received :disarm_called
    end

    test "does not trigger action when match returns false" do
      state =
        build_state(
          match: fn msg -> msg.payload.distance < 0.1 end,
          action: Action.command(:disarm),
          cooldown_ms: 0
        )

      msg = build_message(%{distance: 0.5})

      {:noreply, _new_state} = PatternMatch.handle_info({:bb, [:sensor, :test], msg}, state)

      refute_received :disarm_called
    end

    test "updates last_triggered timestamp after triggering" do
      state = build_state(match: fn _msg -> true end, cooldown_ms: 0)

      assert state.last_triggered == :never

      msg = build_message(%{})

      {:noreply, new_state} = PatternMatch.handle_info({:bb, [:sensor, :test], msg}, state)

      assert is_integer(new_state.last_triggered)
    end

    test "calls callback action with message and context" do
      test_pid = self()

      callback = fn msg, ctx ->
        send(test_pid, {:callback_called, msg, ctx})
        :ok
      end

      state =
        build_state(
          match: fn _msg -> true end,
          action: Action.handle_event(callback),
          cooldown_ms: 0
        )

      msg = build_message(%{value: 42})

      {:noreply, _new_state} = PatternMatch.handle_info({:bb, [:sensor, :test], msg}, state)

      assert_receive {:callback_called, ^msg, context}
      assert context.robot_module == TestRobot
      assert context.controller_name == :test
    end
  end

  describe "cooldown behaviour" do
    test "respects cooldown between triggers" do
      state =
        build_state(
          match: fn _msg -> true end,
          action: Action.command(:test_action),
          cooldown_ms: :timer.minutes(1)
        )

      msg = build_message(%{})

      {:noreply, state} = PatternMatch.handle_info({:bb, [:sensor, :test], msg}, state)
      assert_received :action_triggered

      {:noreply, _state} = PatternMatch.handle_info({:bb, [:sensor, :test], msg}, state)
      refute_received :action_triggered
    end

    test "triggers again after cooldown elapsed" do
      state =
        build_state(
          match: fn _msg -> true end,
          action: Action.command(:test_action),
          cooldown_ms: :timer.minutes(1)
        )

      msg = build_message(%{})

      {:noreply, state} = PatternMatch.handle_info({:bb, [:sensor, :test], msg}, state)
      assert_received :action_triggered

      state = %{state | last_triggered: state.last_triggered - :timer.minutes(1)}

      {:noreply, _state} = PatternMatch.handle_info({:bb, [:sensor, :test], msg}, state)
      assert_received :action_triggered
    end
  end

  describe "options_schema/0" do
    test "rejects an action that is neither a command nor a callback" do
      opts = Keyword.put(build_state([]).opts, :action, :disarm)

      assert {:error, %Spark.Options.ValidationError{key: :action}} =
               Spark.Options.validate(opts, PatternMatch.options_schema())
    end
  end

  describe "handle_options/2" do
    test "replaces the options and keeps the last trigger" do
      state = %{build_state(cooldown_ms: :timer.minutes(1)) | last_triggered: 1234}
      new_opts = Keyword.put(state.opts, :cooldown_ms, 0)

      assert {:ok, %{opts: ^new_opts, last_triggered: 1234}} =
               PatternMatch.handle_options(new_opts, state)
    end
  end

  describe "handle_info/2 with non-BB messages" do
    test "ignores non-BB messages" do
      state = build_state([])

      {:noreply, new_state} = PatternMatch.handle_info(:some_other_message, state)

      assert new_state == state
    end
  end

  describe "message_types" do
    alias BB.Controller.PatternMatchTest.{Contact, Notify, Proximity}

    defmodule Robot do
      @moduledoc false
      use BB

      alias BB.Controller.PatternMatchTest.{Notify, Proximity}

      controllers do
        controller :collision,
                   {BB.Controller.PatternMatch,
                    topic: [:sensor, :proximity],
                    message_types: [Proximity],
                    match: &Notify.too_close?/1,
                    cooldown_ms: 0,
                    action: handle_event(&Notify.triggered/2)}
      end

      topology do
        link :base do
        end
      end
    end

    setup do
      :persistent_term.put({Notify, Robot}, self())
      on_exit(fn -> :persistent_term.erase({Notify, Robot}) end)
      start_supervised!(Robot)
      :ok
    end

    test "only hands the predicate the listed payload types" do
      BB.publish(
        Robot,
        [:sensor, :proximity],
        BB.Message.new!(Contact, :proximity, distance: 0.01)
      )

      :sys.get_state(BB.Process.whereis(Robot, :collision))
      refute_received {:triggered, _}

      BB.publish(
        Robot,
        [:sensor, :proximity],
        BB.Message.new!(Proximity, :proximity, distance: 0.01)
      )

      assert_receive {:triggered, %Proximity{distance: 0.01}}
    end
  end

  describe "a parameter-backed option" do
    alias BB.Controller.PatternMatchTest.{Notify, Proximity}

    defmodule ParamRobot do
      @moduledoc false
      use BB

      alias BB.Controller.PatternMatchTest.{Notify, Proximity}

      parameters do
        group :collision do
          param :cooldown_ms, type: :integer, default: :timer.minutes(1)
        end
      end

      controllers do
        controller :collision,
                   {BB.Controller.PatternMatch,
                    topic: [:sensor, :proximity],
                    message_types: [Proximity],
                    match: &Notify.too_close?/1,
                    cooldown_ms: param([:collision, :cooldown_ms]),
                    action: handle_event(&Notify.triggered/2)}
      end

      topology do
        link :base do
        end
      end
    end

    setup do
      :persistent_term.put({Notify, ParamRobot}, self())
      on_exit(fn -> :persistent_term.erase({Notify, ParamRobot}) end)
      start_supervised!(ParamRobot)
      :ok
    end

    test "follows a change to cooldown_ms" do
      controller = BB.Process.whereis(ParamRobot, :collision)
      too_close = BB.Message.new!(Proximity, :proximity, distance: 0.01)

      BB.publish(ParamRobot, [:sensor, :proximity], too_close)
      assert_receive {:triggered, %Proximity{distance: 0.01}}

      BB.publish(ParamRobot, [:sensor, :proximity], too_close)
      :sys.get_state(controller)
      refute_received {:triggered, _}

      :ok = BB.Parameter.set(ParamRobot, [:collision, :cooldown_ms], 0)
      :sys.get_state(controller)

      BB.publish(ParamRobot, [:sensor, :proximity], too_close)
      assert_receive {:triggered, %Proximity{distance: 0.01}}
    end
  end
end
