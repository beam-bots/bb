# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.MessageTypesReferenceTest do
  use ExUnit.Case, async: true

  @reference "documentation/reference/message-types.md"
  @expected_shape """
  Each payload section in #{@reference} is expected to look like:

      ### Name
      **Module:** `BB.Some.Module`
      | Field | Type | Required | Description |
      |-------|------|----------|-------------|
      | `field` | `type` | Yes | What it is, with its unit |

  Only the first table after the **Module:** line is read.
  """

  setup_all do
    %{payloads: payload_modules(), sections: documented_sections()}
  end

  test "every message payload in lib/ has a section", %{payloads: payloads, sections: sections} do
    missing = Enum.reject(payloads, &Map.has_key?(sections, &1))

    assert missing == [],
           "No section in #{@reference} for:\n" <>
             Enum.map_join(missing, "\n", &"  #{inspect(&1)}\n#{expected_rows(&1)}") <>
             "\n\n" <> @expected_shape
  end

  test "every section names a message payload in lib/", %{payloads: payloads, sections: sections} do
    stale = sections |> Map.keys() |> Enum.reject(&(&1 in payloads)) |> Enum.sort()

    assert stale == [],
           "Sections in #{@reference} name modules that aren't message payloads in lib/: " <>
             inspect(stale)
  end

  test "every section's fields and Required column match the schema",
       %{payloads: payloads, sections: sections} do
    drifted =
      for module <- payloads,
          rows = Map.get(sections, module),
          rows != nil,
          documented_fields(rows) != schema_fields(module),
          do: "  #{inspect(module)}: expected\n#{expected_rows(module)}"

    assert drifted == [],
           "Sections in #{@reference} have drifted from their schemas:\n" <>
             Enum.join(drifted, "\n") <> "\n\n" <> @expected_shape
  end

  test "every documented field has a description", %{sections: sections} do
    undescribed =
      for {module, rows} <- sections,
          %{field: field, description: ""} <- rows,
          do: "#{inspect(module)}.#{field}"

    assert undescribed == [], "Fields with no description: #{Enum.join(undescribed, ", ")}"
  end

  defp payload_modules do
    {:ok, modules} = :application.get_key(:bb, :modules)

    payloads =
      modules
      |> Enum.filter(&message_payload_in_lib?/1)
      |> Enum.sort()

    assert payloads != [], "found no BB.Message payloads in :bb's modules"
    payloads
  end

  defp message_payload_in_lib?(module) do
    Code.ensure_loaded!(module)
    behaviours = Keyword.get_values(module.module_info(:attributes), :behaviour) |> List.flatten()
    source = module.module_info(:compile) |> Keyword.get(:source, ~c"") |> to_string()

    BB.Message in behaviours and
      String.starts_with?(Path.relative_to_cwd(source), "lib/")
  end

  defp documented_sections do
    @reference
    |> File.read!()
    |> String.split(~r/^### /m)
    |> Enum.flat_map(&parse_section/1)
    |> Map.new()
  end

  defp parse_section(section) do
    case Regex.run(~r/^\*\*Module:\*\* `([^`]+)`$(.*)/ms, section) do
      [_, module, after_module] -> [{Module.concat([module]), first_table_rows(after_module)}]
      nil -> []
    end
  end

  defp first_table_rows(text) do
    text
    |> String.split("\n")
    |> Enum.drop_while(&(not String.starts_with?(&1, "|")))
    |> Enum.take_while(&String.starts_with?(&1, "|"))
    |> Enum.flat_map(&parse_row/1)
  end

  defp parse_row(line) do
    case line |> String.split(~r/(?<!\\)\|/) |> Enum.map(&String.trim/1) do
      ["", "`" <> field, _type, required, description, ""] ->
        [
          %{
            field: field |> String.trim_trailing("`") |> String.to_atom(),
            required: required,
            description: description
          }
        ]

      _header_or_separator ->
        []
    end
  end

  defp documented_fields(rows), do: rows |> Enum.map(&{&1.field, &1.required}) |> Enum.sort()

  defp schema_fields(module) do
    module.schema().schema
    |> Enum.map(fn {field, opts} -> {field, if(opts[:required], do: "Yes", else: "No")} end)
    |> Enum.sort()
  end

  defp expected_rows(module) do
    Enum.map_join(module.schema().schema, "\n", fn {field, opts} ->
      "    | `#{field}` | ... | #{if opts[:required], do: "Yes", else: "No"} | #{opts[:doc]} |"
    end)
  end
end
