# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

# Actuator modules named for the DSL tests that declare them. Like
# `BB.Test.MockActuator`, each claims `:position_feedback`, so a fixture whose
# subject isn't position feedback doesn't trip
# `BB.Dsl.Verifiers.ValidatePositionFeedback`. Each registers its no-op
# `disarm/1`, since arming refuses an actuator that hasn't.

defmodule ActuatorFixture do
  @moduledoc false

  def init(module, opts) do
    bb = Keyword.fetch!(opts, :bb)
    BB.Safety.register(module, robot: bb.robot, path: bb.path)
    {:ok, %{bb: bb}}
  end
end

defmodule ServoMotor do
  @moduledoc false
  use BB.Actuator,
    options_schema: [
      pwm_pin: [type: :pos_integer, required: false],
      frequency: [type: :pos_integer, required: false]
    ]

  @impl BB.Actuator
  def disarm(_opts), do: :ok

  @impl BB.Actuator
  def capabilities(_opts), do: [:position_feedback]

  @impl BB.Actuator
  def init(opts), do: ActuatorFixture.init(__MODULE__, opts)

  @impl BB.Actuator
  def handle_command(_message, state), do: {:noreply, state}
end

defmodule MainMotor do
  @moduledoc false
  use BB.Actuator

  @impl BB.Actuator
  def disarm(_opts), do: :ok

  @impl BB.Actuator
  def capabilities(_opts), do: [:position_feedback]

  @impl BB.Actuator
  def init(opts), do: ActuatorFixture.init(__MODULE__, opts)

  @impl BB.Actuator
  def handle_command(_message, state), do: {:noreply, state}
end

defmodule BrakeActuator do
  @moduledoc false
  use BB.Actuator, options_schema: [pin: [type: :pos_integer, required: false]]

  @impl BB.Actuator
  def disarm(_opts), do: :ok

  @impl BB.Actuator
  def capabilities(_opts), do: [:position_feedback]

  @impl BB.Actuator
  def init(opts), do: ActuatorFixture.init(__MODULE__, opts)

  @impl BB.Actuator
  def handle_command(_message, state), do: {:noreply, state}
end

defmodule ShoulderMotor do
  @moduledoc false
  use BB.Actuator

  @impl BB.Actuator
  def disarm(_opts), do: :ok

  @impl BB.Actuator
  def capabilities(_opts), do: [:position_feedback]

  @impl BB.Actuator
  def init(opts), do: ActuatorFixture.init(__MODULE__, opts)

  @impl BB.Actuator
  def handle_command(_message, state), do: {:noreply, state}
end

defmodule ElbowMotor do
  @moduledoc false
  use BB.Actuator

  @impl BB.Actuator
  def disarm(_opts), do: :ok

  @impl BB.Actuator
  def capabilities(_opts), do: [:position_feedback]

  @impl BB.Actuator
  def init(opts), do: ActuatorFixture.init(__MODULE__, opts)

  @impl BB.Actuator
  def handle_command(_message, state), do: {:noreply, state}
end

defmodule MyMotor do
  @moduledoc false
  use BB.Actuator

  @impl BB.Actuator
  def disarm(_opts), do: :ok

  @impl BB.Actuator
  def capabilities(_opts), do: [:position_feedback]

  @impl BB.Actuator
  def init(opts), do: ActuatorFixture.init(__MODULE__, opts)

  @impl BB.Actuator
  def handle_command(_message, state), do: {:noreply, state}
end

defmodule TestActuator do
  @moduledoc false
  use BB.Actuator,
    options_schema: [
      pin: [type: :pos_integer, required: false],
      pwm_frequency: [type: :pos_integer, required: false]
    ]

  @impl BB.Actuator
  def disarm(_opts), do: :ok

  @impl BB.Actuator
  def capabilities(_opts), do: [:position_feedback]

  @impl BB.Actuator
  def init(opts), do: ActuatorFixture.init(__MODULE__, opts)

  @impl BB.Actuator
  def handle_command(_message, state), do: {:noreply, state}
end
