# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Dsl.ParamRef do
  @moduledoc """
  A reference to a parameter for use in DSL fields.

  Instead of providing a literal unit value in the DSL, users can reference
  a parameter that will be resolved at runtime. This enables runtime-adjustable
  configuration for values that would otherwise be compile-time constants.

  ## Usage

  ```elixir
  parameters do
    group :motion do
      param :max_effort, type: {:unit, :newton_meter}, default: ~u(10 newton_meter)
    end
  end

  topology do
    link :base do
      joint :shoulder do
        limit do
          effort(param([:motion, :max_effort]))
        end
      end
    end
  end
  ```

  A reference can also be given as an option to a component, or to a command
  handler:

  ```elixir
  controllers do
    controller :position, {MyController, gain: param([:control, :gain])}
  end
  ```

  The `param/1` function creates a reference that:
  - Fails the compile if the parameter isn't declared in the `parameters`
    section, including one a component registers at runtime with
    `BB.Parameter.register/3`
  - Is resolved at robot startup to get the current parameter value
  - Subscribes to parameter changes to keep the robot struct, or the
    component's options, updated

  An option is resolved only when its value is the reference itself, not a
  reference nested inside a list, map or tuple. Bridge options are passed to
  the bridge as written and never resolved.
  `BB.Dsl.ValidateParamRefsTransformer` does the compile-time check, and an
  extension that adds components with references in their options has to run
  its transformer before that one.
  """

  defstruct [:path, :expected_unit_type]

  @type t :: %__MODULE__{
          path: [atom()],
          expected_unit_type: atom() | nil
        }

  @doc """
  Create a parameter reference for DSL fields.

  The path should match a parameter defined in the `parameters` section of
  the robot DSL.

  ## Examples

      param([:motion, :max_speed])
      param([:limits, :shoulder, :effort])
  """
  @spec param([atom()]) :: t()
  def param([_ | _] = path) do
    %__MODULE__{path: path}
  end
end
