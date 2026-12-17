# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.MessageTest.Span do
  @moduledoc false
  defstruct [:low, :high]

  use BB.Message,
    schema: [
      low: [type: :integer, required: true],
      high: [type: :integer, required: true]
    ]

  @impl BB.Message
  def validate(%{low: low, high: high}) when low <= high, do: :ok

  def validate(span),
    do: {:error, ArgumentError.exception("#{span.low} is above #{span.high}")}
end

defmodule BB.MessageTest do
  use ExUnit.Case, async: true

  alias BB.Math.Quaternion
  alias BB.Math.Vec3
  alias BB.Message
  alias BB.Message.Geometry.Pose
  alias BB.MessageTest.Span

  describe "Message envelope" do
    test "new/3 creates a message with timing, origin, frame_id, and payload" do
      {:ok, msg} = Pose.new(:base_link, Vec3.new(1, 2, 3), Quaternion.identity())

      assert %Message{} = msg
      assert is_integer(msg.monotonic_time)
      assert is_integer(msg.wall_time)
      assert msg.node == Node.self()
      assert msg.frame_id == :base_link
      assert %Pose{} = msg.payload
    end

    test "new!/3 raises on validation error" do
      assert_raise Spark.Options.ValidationError, fn ->
        Message.new!(Pose, :base_link, position: "invalid")
      end
    end

    test "a payload's new!/2 returns the message new/2 would" do
      msg = Span.new!(:base_link, low: 1, high: 2)
      {:ok, expected} = Span.new(:base_link, low: 1, high: 2)

      assert %Message{frame_id: :base_link, node: node} = msg
      assert node == Node.self()
      assert msg.payload == expected.payload
    end

    test "a payload's new!/2 raises on a schema error" do
      assert_raise Spark.Options.ValidationError, fn ->
        Span.new!(:base_link, low: 1)
      end
    end

    test "schema/1 returns the payload schema" do
      {:ok, msg} = Pose.new(:test, Vec3.zero(), Quaternion.identity())
      schema = Message.schema(msg)
      assert %Spark.Options{} = schema
    end
  end

  describe "when the reading was taken" do
    test "new/4 stamps the times it is given" do
      {:ok, msg} =
        Message.new(Span, :base_link, [low: 1, high: 2],
          monotonic_time: -42,
          wall_time: 1_700_000_000_000_000_000
        )

      assert msg.monotonic_time == -42
      assert msg.wall_time == 1_700_000_000_000_000_000
    end

    test "a time left out defaults to now" do
      before = System.monotonic_time(:nanosecond)
      {:ok, msg} = Message.new(Span, :base_link, [low: 1, high: 2], wall_time: 7)

      assert msg.wall_time == 7
      assert msg.monotonic_time >= before
    end

    test "a time that isn't an integer is refused" do
      assert {:error, %Spark.Options.ValidationError{key: :monotonic_time}} =
               Message.new(Span, :base_link, [low: 1, high: 2], monotonic_time: 1.5)
    end
  end

  describe "checks across fields" do
    test "a payload's validate/1 is applied" do
      assert {:ok, %Message{payload: %Span{low: 1, high: 2}}} =
               Span.new(:base_link, low: 1, high: 2)

      assert {:error, %ArgumentError{message: "3 is above 2"}} =
               Message.new(Span, :base_link, low: 3, high: 2)
    end

    test "new!/4 raises what validate/1 returns" do
      assert_raise ArgumentError, "3 is above 2", fn ->
        Message.new!(Span, :base_link, low: 3, high: 2)
      end
    end

    test "a payload's new!/2 raises what validate/1 returns" do
      assert_raise ArgumentError, "3 is above 2", fn ->
        Span.new!(:base_link, low: 3, high: 2)
      end
    end

    test "validate/1 is not called on a payload that failed its schema" do
      assert {:error, %Spark.Options.ValidationError{key: :high}} =
               Message.new(Span, :base_link, low: 3)
    end
  end
end
