# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Error.Invalid.Parameter.Rejected do
  @moduledoc """
  A component refused a parameter value.

  The value passed the parameter's declared schema, but the component that
  uses it can't take it: its `handle_options/2` or `init/1` returned
  `{:error, reason}`, or the value failed its `options_schema/0`. A running
  component keeps the value it had, and one refusing the values it is started
  with goes back to its parameters' declared defaults, so this is a warning.
  A component that refuses the defaults too stops, as any component failing
  to start does.

  `reason` is whatever the component gave - often an exception, such as the
  `Spark.Options.ValidationError` from a failed `options_schema/0`.
  """
  use BB.Error,
    class: :invalid,
    fields: [:param_path, :value, :component, :reason]

  @type t :: %__MODULE__{
          param_path: [atom()],
          value: term(),
          component: [atom()] | module(),
          reason: term()
        }

  defimpl BB.Error.Severity do
    def severity(_), do: :warning
  end

  def message(%{param_path: param_path, value: value, component: component, reason: reason}) do
    "#{format_component(component)} refused #{inspect(value)} for parameter " <>
      "#{Enum.join(param_path, ".")}: #{format_reason(reason)}"
  end

  defp format_component(path) when is_list(path), do: "Component #{Enum.join(path, ".")}"
  defp format_component(module), do: "Command #{inspect(module)}"

  defp format_reason(reason) when is_exception(reason), do: Exception.message(reason)
  defp format_reason(reason), do: inspect(reason)
end
