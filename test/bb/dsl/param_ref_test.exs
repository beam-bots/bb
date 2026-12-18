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

  describe "compile-time validation of child-spec options" do
    @child_spec_locations [
      controller: [:controllers, :controller, :child_spec, :speed],
      command: [:commands, :command, :handler, :speed],
      robot_sensor: [:sensors, :robot_sensor, :child_spec, :speed],
      robot_sensor_estimator: [
        :sensors,
        :robot_sensor,
        :estimator,
        :robot_sensor_estimator,
        :child_spec,
        :speed
      ],
      link_sensor: [:link, :base, :sensor, :link_sensor, :child_spec, :speed],
      link_sensor_estimator: [
        :link,
        :base,
        :sensor,
        :link_sensor,
        :estimator,
        :link_sensor_estimator,
        :child_spec,
        :speed
      ],
      link_estimator: [:link, :base, :estimator, :link_estimator, :child_spec, :speed],
      joint_sensor: [:link, :base, :joint, :shoulder, :sensor, :joint_sensor, :child_spec, :speed],
      joint_actuator: [
        :link,
        :base,
        :joint,
        :shoulder,
        :actuator,
        :joint_actuator,
        :child_spec,
        :speed
      ],
      nested_link_sensor: [
        :link,
        :base,
        :joint,
        :shoulder,
        :link,
        :arm,
        :sensor,
        :nested_link_sensor,
        :child_spec,
        :speed
      ]
    ]

    defp compile_components_robot(prefix, misspelt_location) do
      speed = fn location ->
        if location == misspelt_location,
          do: "param([:tuning, :sped])",
          else: "param([:tuning, :speed])"
      end

      Code.compile_string("""
      defmodule #{prefix}#{System.unique_integer([:positive])} do
        use BB

        parameters do
          group :tuning do
            param :speed, type: :integer, default: 1
          end
        end

        sensors do
          sensor :robot_sensor, {BB.Test.Refusing.Sensor, speed: #{speed.(:robot_sensor)}} do
            estimator :robot_sensor_estimator,
                      {BB.Test.Refusing.Estimator, speed: #{speed.(:robot_sensor_estimator)}}
          end
        end

        topology do
          link :base do
            sensor :link_sensor, {BB.Test.Refusing.Sensor, speed: #{speed.(:link_sensor)}} do
              estimator :link_sensor_estimator,
                        {BB.Test.Refusing.Estimator, speed: #{speed.(:link_sensor_estimator)}}
            end

            estimator :link_estimator,
                      {BB.Test.Refusing.Estimator, speed: #{speed.(:link_estimator)}} do
              input :link_sensor, [:sensor, :base, :link_sensor]
            end

            joint :shoulder do
              type :revolute

              limit do
                effort(~u(10 newton_meter))
                velocity(~u(180 degree_per_second))
              end

              sensor :joint_sensor, {BB.Test.Refusing.Sensor, speed: #{speed.(:joint_sensor)}}

              actuator :joint_actuator,
                       {BB.Test.Refusing.Actuator, speed: #{speed.(:joint_actuator)}}

              link :arm do
                sensor :nested_link_sensor,
                       {BB.Test.Refusing.Sensor, speed: #{speed.(:nested_link_sensor)}}
              end
            end
          end
        end

        controllers do
          controller :controller, {BB.Test.Refusing.Controller, speed: #{speed.(:controller)}}
        end

        commands do
          command :command do
            handler {BB.Test.Refusing.Command, speed: #{speed.(:command)}}
          end
        end
      end
      """)
    end

    test "accepts references to parameters that exist" do
      [{robot, _} | _] = compile_components_robot("BB.Dsl.ParamRefTest.ValidOptions", nil)

      assert robot.robot().actuators.joint_actuator
    end

    for {location, dsl_path} <- @child_spec_locations do
      test "rejects a reference to a parameter that doesn't exist in a #{location}'s options" do
        error =
          assert_raise Spark.Error.DslError, fn ->
            compile_components_robot(
              "BB.Dsl.ParamRefTest.MissingOption",
              unquote(location)
            )
          end

        assert error.message =~ "Parameter reference param([:tuning, :sped]) does not exist"
        assert error.message =~ "[:tuning, :speed]"
        assert error.path == unquote(dsl_path)
      end
    end
  end

  defmodule AddController do
    @moduledoc false
    use Spark.Dsl.Transformer

    alias Spark.Dsl.Transformer

    @impl true
    def before?(BB.Dsl.SupervisorTransformer), do: true
    def before?(BB.Dsl.UniquenessTransformer), do: true
    def before?(_), do: false

    @impl true
    def transform(dsl_state) do
      controller =
        Transformer.build_entity!(BB.Dsl, [:controllers], :controller,
          name: :added,
          child_spec: {BB.Test.Refusing.Controller, speed: %ParamRef{path: [:tuning, :sped]}}
        )

      {:ok, Transformer.add_entity(dsl_state, [:controllers], controller)}
    end
  end

  defmodule AddsController do
    @moduledoc false
    use Spark.Dsl.Extension, transformers: [AddController]
  end

  defmodule CheckAddedRef do
    @moduledoc false
    use Spark.Dsl.Transformer

    alias Spark.Error.DslError

    @impl true
    def after?(BB.Dsl.ParameterTransformer), do: true
    def after?(_), do: false

    @impl true
    def transform(dsl_state) do
      {:error,
       DslError.exception(
         module: Spark.Dsl.Transformer.get_persisted(dsl_state, :module),
         path: [:added],
         message: "the added controller's speed isn't a parameter"
       )}
    end
  end

  defmodule AddsAndValidatesController do
    @moduledoc false
    use Spark.Dsl.Extension, transformers: [AddController, CheckAddedRef]
  end

  describe "compile-time validation of options in components an extension adds" do
    defp compile_extended_robot(prefix, extension) do
      Code.compile_string("""
      defmodule #{prefix}#{System.unique_integer([:positive])} do
        use BB, extensions: [#{inspect(extension)}]

        parameters do
          group :tuning do
            param :speed, type: :integer, default: 1
          end
        end

        topology do
          link :base
        end
      end
      """)
    end

    test "rejects a reference to a parameter that doesn't exist, whatever order the extension declares" do
      error =
        assert_raise Spark.Error.DslError, fn ->
          compile_extended_robot("BB.Dsl.ParamRefTest.ExtensionAdded", AddsController)
        end

      assert error.message =~ "Parameter reference param([:tuning, :sped]) does not exist"
      assert error.path == [:controllers, :added, :child_spec, :speed]
    end

    test "checks after every extension transformer, whichever extension is listed first" do
      extension_transformers = AddsAndValidatesController.transformers()

      for transformers <- [
            BB.Dsl.transformers() ++ extension_transformers,
            extension_transformers ++ BB.Dsl.transformers()
          ] do
        assert transformers |> Spark.Dsl.Transformer.sort() |> List.last() ==
                 BB.Dsl.ValidateParamRefsTransformer
      end
    end

    test "lets the extension report its own reference first" do
      error =
        assert_raise Spark.Error.DslError, fn ->
          compile_extended_robot(
            "BB.Dsl.ParamRefTest.ExtensionValidated",
            AddsAndValidatesController
          )
        end

      assert error.message =~ "the added controller's speed isn't a parameter"
    end
  end
end
