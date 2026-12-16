# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Dsl.GeometryTest do
  @moduledoc """
  Collision checks treat geometry dimensions as extents, so a negative one
  would make a shape that nothing collides with.
  """
  use ExUnit.Case, async: true

  @negative_geometries [
    "box do x(~u(-0.1 meter)); y(~u(0.1 meter)); z(~u(0.1 meter)) end",
    "box do x(~u(0.1 meter)); y(~u(-0.1 meter)); z(~u(0.1 meter)) end",
    "box do x(~u(0.1 meter)); y(~u(0.1 meter)); z(~u(-0.1 meter)) end",
    "sphere do radius(~u(-0.1 meter)) end",
    "cylinder do radius(~u(-0.1 meter)); height(~u(0.1 meter)) end",
    "cylinder do radius(~u(0.1 meter)); height(~u(-0.1 meter)) end",
    "capsule do radius(~u(-0.1 meter)); height(~u(0.1 meter)) end",
    "capsule do radius(~u(0.1 meter)); height(~u(-0.1 meter)) end"
  ]

  for section <- ["collision", "visual"], geometry <- @negative_geometries do
    test "rejects a negative dimension in #{section} geometry `#{geometry}`" do
      assert_raise Spark.Error.DslError, ~r/greater than or equal to 0 meter/, fn ->
        compile_robot(unquote(section), unquote(geometry))
      end
    end
  end

  test "accepts zero and positive dimensions" do
    assert [_ | _] =
             compile_robot("collision", """
             box do x(~u(0 meter)); y(~u(0.1 meter)); z(~u(0.2 meter)) end
             """)
  end

  defp compile_robot(section, geometry) do
    module = Module.concat(__MODULE__, "Robot#{System.unique_integer([:positive])}")

    Code.compile_string("""
    defmodule #{inspect(module)} do
      use BB

      topology do
        link :base do
          #{section} do
            #{geometry}
          end
        end
      end
    end
    """)
  end
end
