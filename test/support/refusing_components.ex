# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Test.Refusing do
  @moduledoc false

  # Test doubles for each component behaviour that refuse parameter values.
  #
  # Options, all static except `speed`, `gain` and `reduction`:
  #
  #   * `speed`, `gain` - the values under test
  #   * `reduction` - carried but never checked, so a component off a joint
  #     can take a joint transmission's parameter
  #   * `refuse` - `speed` values `handle_options/2` and `init/1` refuse
  #   * `stop_on` - `speed` values `handle_options/2` stops on, as
  #     `bb_sensor_bmi323` does to restart with new options
  #   * `refuse_profile_change` - whether `handle_options/2` refuses a change
  #     to the `:sensor_profile` or `:motor_profile` it is running on, which
  #     follows the joint's transmission
  #   * `refuse_profile` - a predicate on the `:sensor_profile` or
  #     `:motor_profile` that `init/1` refuses when it returns `true`
  #
  # The state records every `speed` the double has run on, newest first, in
  # `speeds`.

  @schema [
    speed: [type: :integer, required: true],
    gain: [type: :pos_integer, default: 1],
    reduction: [type: :float],
    refuse: [type: {:list, :integer}, default: []],
    stop_on: [type: {:list, :integer}, default: []],
    refuse_profile_change: [type: :boolean, default: false],
    refuse_profile: [type: {:fun, 1}]
  ]

  def schema, do: @schema

  def init(opts) do
    speed = Keyword.fetch!(opts, :speed)
    refuse_profile? = Keyword.get(opts, :refuse_profile, fn _profile -> false end)

    if speed in Keyword.fetch!(opts, :refuse) or refuse_profile?.(profile(opts)) do
      {:error, :unsupported}
    else
      {:ok,
       %{
         speed: speed,
         gain: Keyword.fetch!(opts, :gain),
         profile: profile(opts),
         speeds: [speed]
       }}
    end
  end

  def handle_options(opts, state) do
    speed = Keyword.fetch!(opts, :speed)

    cond do
      speed in Keyword.fetch!(opts, :stop_on) ->
        {:stop, :reconfigure}

      speed in Keyword.fetch!(opts, :refuse) ->
        {:error, :unsupported}

      Keyword.fetch!(opts, :refuse_profile_change) and profile(opts) != state.profile ->
        {:error, :unsupported}

      true ->
        {:ok,
         %{
           state
           | speed: speed,
             gain: Keyword.fetch!(opts, :gain),
             profile: profile(opts),
             speeds: [speed | state.speeds]
         }}
    end
  end

  defp profile(opts), do: opts[:sensor_profile] || opts[:motor_profile]
end

defmodule BB.Test.Refusing.Sensor do
  @moduledoc false
  alias BB.Test.Refusing

  use BB.Sensor, options_schema: Refusing.schema()

  @impl BB.Sensor
  defdelegate init(opts), to: Refusing

  @impl BB.Sensor
  defdelegate handle_options(opts, state), to: Refusing
end

defmodule BB.Test.Refusing.Actuator do
  @moduledoc false
  alias BB.Test.Refusing

  use BB.Actuator, options_schema: Refusing.schema()

  @impl BB.Actuator
  def init(opts) do
    bb = Keyword.fetch!(opts, :bb)
    BB.Safety.register(__MODULE__, robot: bb.robot, path: bb.path, opts: [])
    Refusing.init(opts)
  end

  @impl BB.Actuator
  defdelegate handle_options(opts, state), to: Refusing

  @impl BB.Actuator
  def disarm(_opts), do: :ok

  @impl BB.Actuator
  def capabilities(_opts), do: [:position_feedback]

  @impl BB.Actuator
  def handle_command(_message, state), do: {:noreply, state}
end

defmodule BB.Test.Refusing.Controller do
  @moduledoc false
  alias BB.Test.Refusing

  use BB.Controller, options_schema: Refusing.schema()

  @impl BB.Controller
  defdelegate init(opts), to: Refusing

  @impl BB.Controller
  defdelegate handle_options(opts, state), to: Refusing
end

defmodule BB.Test.Refusing.Estimator do
  @moduledoc false
  alias BB.Test.Refusing

  use BB.Estimator, options_schema: Refusing.schema()

  @impl BB.Estimator
  defdelegate init(opts), to: Refusing

  @impl BB.Estimator
  defdelegate handle_options(opts, state), to: Refusing

  @impl BB.Estimator
  def handle_input(_input, state), do: {:noreply, state}
end

defmodule BB.Test.Refusing.Command do
  @moduledoc false
  alias BB.Test.Refusing

  use BB.Command, options_schema: Refusing.schema()

  @impl BB.Command
  defdelegate init(opts), to: Refusing

  @impl BB.Command
  defdelegate handle_options(opts, state), to: Refusing

  @impl BB.Command
  def handle_command(_goal, _context, state), do: {:noreply, state}

  @impl BB.Command
  def result(_state), do: {:ok, :done}
end
