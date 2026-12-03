# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Safety.DisarmOnStop do
  @moduledoc """
  Disarms a robot before its hardware is stopped.

  The last child of `BB.Supervisor`, so the first one it stops - whether the
  robot is being stopped or its supervisor is restarting everything after a
  process the hardware depends on. As it stops, it asks the robot's
  `BB.Safety.Controller` to disarm, which happens while the topology and every
  hardware-facing process are still running. The controller then expects the
  topology to stop, rather than taking it for a hardware failure.

  A topology supervisor that exhausts its restart budget stops by itself, and
  is not restarted, so this process is not stopped with it: the controller
  still sees that as a failure.
  """
  use GenServer

  alias BB.Safety.Controller

  @doc false
  def child_spec(robot_module) do
    %{
      id: __MODULE__,
      start: {__MODULE__, :start_link, [robot_module]},
      shutdown: Controller.child_spec(robot_module).shutdown
    }
  end

  @doc false
  def start_link(robot_module), do: GenServer.start_link(__MODULE__, robot_module)

  @impl GenServer
  def init(robot_module) do
    # So that being stopped by the supervisor runs `terminate/2`.
    Process.flag(:trap_exit, true)
    {:ok, robot_module}
  end

  @impl GenServer
  def terminate(_reason, robot_module), do: Controller.hardware_stopping(robot_module)
end
