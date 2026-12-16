# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Dsl.ParamRefTest do
  use ExUnit.Case, async: true

  alias BB.Dsl.ParamRef
  alias BB.Unit.Option

  describe "param/1" do
    test "creates a ParamRef struct with the given path" do
      ref = ParamRef.param([:motion, :max_speed])

      assert %ParamRef{path: [:motion, :max_speed]} = ref
    end

    test "expected_unit_type is nil by default" do
      ref = ParamRef.param([:some, :param])

      assert ref.expected_unit_type == nil
    end
  end

  describe "unit option validation" do
    test "accepts ParamRef and sets expected_unit_type" do
      ref = ParamRef.param([:motion, :max_speed])

      {:ok, validated} = Option.validate(ref, compatible: :meter)

      assert validated.expected_unit_type == :meter
      assert validated.path == [:motion, :max_speed]
    end

    test "preserves ParamRef path through validation" do
      ref = ParamRef.param([:limits, :shoulder, :effort])

      {:ok, validated} = Option.validate(ref, compatible: :newton_meter)

      assert validated.path == [:limits, :shoulder, :effort]
    end

    test "accepts ParamRef without compatible option" do
      ref = ParamRef.param([:some, :param])

      {:ok, validated} = Option.validate(ref, [])

      assert validated.expected_unit_type == nil
    end
  end

  describe "compile-time validation" do
    defp compile_robot(prefix, parameters, limit) do
      Code.compile_string("""
      defmodule #{prefix}#{System.unique_integer([:positive])} do
        use BB
        import BB.Unit

        #{parameters}

        topology do
          link :base do
            joint :shoulder do
              type :revolute

              limit do
                #{limit}
              end

              link :arm
            end
          end
        end
      end
      """)
    end

    @parameters """
    parameters do
      group :motion do
        param :max_effort, type: {:unit, :newton_meter}, default: ~u(10 newton_meter)
        param :max_velocity, type: {:unit, :radian_per_second}, default: ~u(2 radian_per_second)
        param :gain, type: :float, default: 1.0
      end
    end
    """

    test "accepts a reference to a unit parameter" do
      [{robot, _} | _] =
        compile_robot("BB.Dsl.ParamRefTest.Valid", @parameters, """
        effort(param([:motion, :max_effort]))
        velocity(param([:motion, :max_velocity]))
        """)

      assert robot.robot().joints.shoulder
    end

    test "rejects a reference to a parameter that doesn't exist" do
      error =
        assert_raise Spark.Error.DslError, fn ->
          compile_robot("BB.Dsl.ParamRefTest.Missing", @parameters, """
          effort(param([:motion, :max_efort]))
          velocity(param([:motion, :max_velocity]))
          """)
        end

      assert error.message =~ "Parameter reference param([:motion, :max_efort]) does not exist"
      assert error.message =~ "[:motion, :max_effort]"
      assert error.path == [:link, :base, :joint, :shoulder, :limit, :effort]
    end

    test "rejects an acceleration reference to a parameter that doesn't exist" do
      error =
        assert_raise Spark.Error.DslError, fn ->
          compile_robot("BB.Dsl.ParamRefTest.MissingAcceleration", @parameters, """
          effort(param([:motion, :max_effort]))
          velocity(param([:motion, :max_velocity]))
          acceleration(param([:motion, :missing]))
          """)
        end

      assert error.message =~ "Parameter reference param([:motion, :missing]) does not exist"
      assert error.path == [:link, :base, :joint, :shoulder, :limit, :acceleration]
    end

    test "rejects a reference when no parameters are defined" do
      assert_raise Spark.Error.DslError, ~r/Available parameters: \(none defined\)/, fn ->
        compile_robot("BB.Dsl.ParamRefTest.NoParameters", "", """
        effort(param([:motion, :max_effort]))
        velocity(~u(2 radian_per_second))
        """)
      end
    end

    test "rejects a non-unit parameter in a unit field" do
      assert_raise Spark.Error.DslError,
                   ~r/Parameter param\(\[:motion, :gain\]\) is not a unit type/,
                   fn ->
                     compile_robot("BB.Dsl.ParamRefTest.NotAUnit", @parameters, """
                     effort(param([:motion, :gain]))
                     velocity(param([:motion, :max_velocity]))
                     """)
                   end
    end
  end
end
