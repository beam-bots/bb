# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Controller.Action do
  @moduledoc """
  Action builders and executor for reactive controllers.

  Provides two action types:
  - `Command` - invokes a robot command
  - `Callback` - calls an arbitrary function with the message and context

  ## DSL Builders

  These functions are imported into the controller entity scope:

      controller :over_current, {BB.Controller.Threshold,
        topic: [:sensor, :dynamixel],
        message_types: [BB.Servo.Robotis.Message.ServoStatus],
        field: :current,
        max: 1.21,
        action: command(:disarm)
      }

      controller :collision, {BB.Controller.PatternMatch,
        topic: [:sensor, :proximity],
        message_types: [MyRobot.Message.Proximity],
        match: fn msg -> msg.payload.distance < 0.05 end,
        action: handle_event(&MyRobot.Alerts.collision/2)
      }

  `handle_event/1` needs a remote capture such as `&MyRobot.Alerts.collision/2`,
  defined in a module of your own:

      defmodule MyRobot.Alerts do
        require Logger

        def collision(_msg, ctx) do
          Logger.warning("[\#{ctx.controller_name}] Collision detected")
        end
      end

  An anonymous function such as `handle_event(fn msg, ctx -> ... end)` fails to
  compile with "cannot escape #Function". `handle_event/1` runs while the robot
  module compiles, and the struct it builds is stored in the module, which can't
  hold an anonymous function. A `:match` predicate is different: it is an option
  value, which the DSL turns into a function on the robot module, so an inline
  `fn` works there.
  """

  alias BB.Controller.Action.{Callback, Command, Context}

  defmodule Command do
    @moduledoc "Action that invokes a robot command."
    defstruct [:command, args: []]

    @type t :: %__MODULE__{
            command: atom(),
            args: keyword()
          }
  end

  defmodule Callback do
    @moduledoc "Action that calls an arbitrary function."
    defstruct [:handler]

    @type t :: %__MODULE__{
            handler: (BB.Message.t(), Context.t() -> any())
          }
  end

  defmodule Context do
    @moduledoc """
    Context provided to action callbacks.

    Contains references to the robot module, static topology, dynamic state,
    and the controller name that triggered the action.
    """
    defstruct [:robot_module, :robot, :robot_state, :controller_name]

    @type t :: %__MODULE__{
            robot_module: module(),
            robot: BB.Robot.t(),
            robot_state: BB.Robot.Runtime.robot_state(),
            controller_name: atom()
          }
  end

  @type t :: Command.t() | Callback.t()

  @doc """
  Build a command action that invokes the named robot command.

  ## Examples

      command(:disarm)
      command(:move_to, target: pose)
  """
  @spec command(atom()) :: Command.t()
  def command(name) when is_atom(name), do: %Command{command: name}

  @spec command(atom(), keyword()) :: Command.t()
  def command(name, args) when is_atom(name) and is_list(args),
    do: %Command{command: name, args: args}

  @doc """
  Build a callback action that calls the given function.

  The function receives the triggering message and a context struct. In the
  DSL it must be a remote capture, because the struct this builds is stored in
  the robot module, which can't hold an anonymous function.

  ## Examples

      handle_event(&MyRobot.Alerts.log/2)
  """
  @spec handle_event((BB.Message.t(), Context.t() -> any())) :: Callback.t()
  def handle_event(fun) when is_function(fun, 2), do: %Callback{handler: fun}

  @doc """
  Execute an action with the given message and context.

  A command action naming the robot's `disarm`-flagged command disarms through
  `BB.Safety.disarm/1`, so it is forced through even if the command can't
  start. That runs in a task under the robot's task supervisor, so the
  controller carries on handling messages while the robot disarms. A trigger
  while an earlier one's disarm is still running is ignored. Its `args` are
  not used.
  """
  @spec execute(t(), BB.Message.t(), Context.t()) :: any()
  def execute(%Command{command: cmd, args: args}, _message, %Context{robot_module: robot}) do
    if disarm_command?(robot, cmd) do
      Task.Supervisor.start_child(BB.Process.via(robot, BB.TaskSupervisor), fn ->
        disarm_unless_disarming(robot)
      end)
    else
      apply(robot, cmd, [Map.new(args)])
    end
  end

  def execute(%Callback{handler: fun}, message, %Context{} = context) do
    fun.(message, context)
  end

  # The registration is held for the task's lifetime, so reactive disarms
  # can't pile up behind one that is still running.
  defp disarm_unless_disarming(robot) do
    case Registry.register(BB.Process.registry_name(robot), {__MODULE__, :disarm}, nil) do
      {:ok, _owner} -> BB.Safety.disarm(robot)
      {:error, {:already_registered, _pid}} -> :ok
    end
  end

  defp disarm_command?(robot, command) do
    function_exported?(robot, :__bb_disarm_command__, 0) and
      robot.__bb_disarm_command__() == command
  end
end
