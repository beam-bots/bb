# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Error.Invalid.Reading do
  @moduledoc """
  A reading a limit can't be checked against.

  Raised by `BB.Controller.Threshold` when the field it monitors holds something
  other than a number or `nil`, such as `:error`, a string, a list or a map, or
  when a nested `:field`'s path runs through something other than a map or
  `nil`. It means either the publisher reports failed reads as something other than `nil`,
  or `:field` points at the wrong part of the message. The controller fires its
  action, as for a trip, then crashes rather than comparing the value by term
  order.
  """
  use BB.Error,
    class: :invalid,
    fields: [:controller, :field, :value]

  @typedoc """
  `:controller` is the controller's DSL name and `:field` its `:field` option.
  `:value` is what was found in place of a number, or of a map along a nested
  path.
  """
  @type t :: %__MODULE__{
          controller: atom(),
          field: atom() | [atom()],
          value: term()
        }

  defimpl BB.Error.Severity do
    def severity(_), do: :error
  end

  def message(%{controller: controller, field: field, value: value}) do
    "Controller #{inspect(controller)} can't read a number or nil from field " <>
      "#{inspect(field)}: found #{inspect(value)}"
  end
end
