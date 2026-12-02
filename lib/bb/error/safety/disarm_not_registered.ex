# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Error.Safety.DisarmNotRegistered do
  @moduledoc """
  Arming was refused because running components implement `disarm/1` but have
  not registered it.

  Nothing calls a component's `disarm/1` unless the component registered it
  with `BB.Safety.register/2`, so arming would leave that hardware with no way
  to be made safe. `components` lists each one's path and callback module.
  """
  use BB.Error,
    class: :safety,
    fields: [:robot, :components]

  defimpl BB.Error.Severity do
    def severity(_), do: :critical
  end

  def message(%{robot: robot, components: components}) do
    listed =
      Enum.map_join(components, ", ", fn {path, module} ->
        "#{Enum.join(path, ".")} (#{inspect(module)})"
      end)

    "Cannot arm #{inspect(robot)}: #{listed} implement disarm/1 but have not " <>
      "registered with BB.Safety.register/2, so they would never be disarmed."
  end
end
