# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Command do
  @moduledoc """
  Behaviour for implementing robot commands.

  Commands are short-lived GenServers that can react to safety state changes
  and other messages during execution. The `handle_command/3` callback is the
  entry point, returning GenServer-style tuples.

  ## Example

      defmodule NavigateToPose do
        use BB.Command

        @impl BB.Command
        def handle_command(%{target_pose: pose}, context, state) do
          # Subscribe to position updates
          BB.PubSub.subscribe(context.robot_module, [:sensor, :position])

          # Start navigation
          send_navigation_command(pose)

          {:noreply, %{state | target: pose}}
        end

        @impl BB.Command
        def handle_info({:bb, [:sensor, :position], msg}, state) do
          if close_enough?(msg.payload.position, state.target) do
            {:stop, :normal, %{state | final_pose: msg.payload.position}}
          else
            {:noreply, state}
          end
        end

        @impl BB.Command
        def result(state) do
          {:ok, %{final_pose: state.final_pose}}
        end
      end

  ## State Transitions

  By default, when a command completes successfully, the robot transitions to
  `:idle`. Commands can override this by returning a `next_state` option from
  `result/1`:

      def result(state) do
        {:ok, :armed, next_state: :idle}
      end

  This is useful for commands like `Arm` and `Disarm` that need to control
  the robot's state machine.

  ## Execution Model

  Commands run as supervised GenServers spawned by the Runtime. The caller
  receives the command's pid and can use `BB.Command.await/2` or
  `BB.Command.yield/2` to get the result.

  ## Safety Handling

  Commands automatically subscribe to safety state changes. When the robot
  begins disarming, `handle_safety_state_change/2` is called. The default
  implementation stops the command with `:disarmed` reason. Override this
  callback to implement graceful shutdown or to continue execution during
  safety transitions.

  ## Parameterised Options

  Commands can receive options via child_spec format in the DSL:

      commands do
        command :move_joint do
          handler {MyMoveJointCommand, max_velocity: param([:motion, :max_velocity])}
        end
      end

  ParamRefs are resolved before `init/1` is called. When parameters change,
  `handle_options/2` is called with the new resolved options, and can refuse
  them by returning `{:error, reason}` - see `c:handle_options/2`.
  """

  alias BB.Command.Context
  alias BB.Command.ResultCache
  alias BB.Robot.Runtime

  # Below the default `GenServer.call/3` timeout, so a command that cancels
  # others still gets its answer within its caller's call to
  # `BB.Robot.Runtime.execute/3`. The maximum leaves a second of that call
  # for a killed command's exit to arrive and the new command to start.
  @default_cancel_timeout 3_000
  @max_cancel_timeout 4_000

  @type execution_id :: reference()
  @type goal :: map()
  @type result :: term()
  @type state :: term()
  @type options :: [next_state: BB.Robot.Runtime.robot_state()]

  @typedoc """
  What a finished command hands back to its awaiting callers.

  `BB.Command.Server` validates `c:result/1` against this before anything
  downstream sees it, so no other shape reaches a caller or the runtime.
  """
  @type outcome :: {:ok, result()} | {:ok, result(), options()} | {:error, term()}

  @doc """
  Initialise the command state.

  Called when the command server starts. Receives resolved options including:
  - `:bb` - Map with `:robot` (robot module)
  - `:goal` - The command goal (arguments)
  - `:context` - The command context

  The default implementation returns `{:ok, Map.new(opts)}`.

  Return `{:error, reason}` to refuse the parameter values the options were
  resolved from, before touching any hardware. The refusal is reported as one
  from `c:handle_options/2` is, every option taken from a parameter is put
  back to the parameter's declared default, and `init/1` is called once more
  with the defaults. Parameters the robot's topology reads - a joint
  transmission or limit, say - are reported too but never put back, because
  every other component depends on them. The command stops if the defaults
  are refused too, or if no parameter could be put back. Return
  `{:stop, reason}` for anything else, such as hardware that can't be
  reached. See "Refusing a value" in `BB.Parameter`.

  The defaults may be less conservative than the refused values - a higher
  speed or effort limit than the one stored - so give a parameter that limits
  the hardware a conservative default.
  """
  @callback init(opts :: keyword()) :: {:ok, state()} | {:error, term()} | {:stop, term()}

  @doc """
  Execute the command with the given goal.

  Called via `handle_continue(:execute)` immediately after `init/1`. This is
  the main entry point for command execution.

  The handler can:
  - Return `{:noreply, state}` to continue running (waiting for messages)
  - Return `{:stop, reason, state}` to complete immediately

  For commands that complete immediately, simply return `{:stop, :normal, state}`
  with the result stored in state.
  """
  @callback handle_command(goal(), Context.t(), state()) ::
              {:noreply, state()}
              | {:noreply, state(), timeout() | :hibernate | {:continue, term()}}
              | {:stop, term(), state()}

  @doc """
  Extract the result when the command completes.

  Called in `terminate/2` to get the result to return to awaiting callers.

  ## Return Values

  - `{:ok, result}` - Command succeeded, robot transitions to `:idle`
  - `{:ok, result, options}` - Command succeeded with options:
    - `next_state: state` - Robot transitions to specified state instead of `:idle`
  - `{:error, reason}` - Command failed, robot transitions to `:idle`

  Returning anything else breaks the contract. The value is discarded and
  callers receive `{:error, %BB.Error.Invalid.CommandResult{}}` naming the
  handler, rather than the malformed value reaching the runtime.
  """
  @callback result(state()) :: outcome()

  @doc """
  Handle safety state changes.

  Called when the robot's safety state transitions to `:disarming`, `:disarmed`,
  or `:error`. The default implementation stops the command with `:disarmed`
  reason.

  Return `{:continue, state}` to keep the command running during safety
  transitions (use with care).
  """
  @callback handle_safety_state_change(
              new_state :: :disarming | :disarmed | :error,
              state()
            ) ::
              {:continue, state()}
              | {:stop, term(), state()}

  @doc """
  Handle parameter changes.

  Called when a parameter that this command depends on changes. The new
  resolved options are passed in. The default implementation returns
  `{:ok, state}` unchanged.

  Return:

  - `{:ok, new_state}` to accept the new options.
  - `{:error, reason}` to refuse them. The command keeps running on its previous
    options and state, and the runtime puts the parameter back to the value
    the command kept and publishes `BB.Parameter.Rejected`. Leave the hardware
    exactly as it was: refusing after applying part of a change is a bug.
    Prefer a `BB.Error` for `reason`.
  - `{:stop, reason}` to shut down.

  Don't refuse a change that makes the hardware safer, such as a lower speed or
  effort limit: refusing keeps the old, less safe value in force. Stop instead.
  See "Refusing a value" in `BB.Parameter`.
  """
  @callback handle_options(new_opts :: keyword(), state()) ::
              {:ok, state()}
              | {:error, term()}
              | {:stop, term()}

  @doc """
  Handle synchronous calls.

  Standard GenServer callback. The default implementation returns
  `{:reply, {:error, :not_implemented}, state}`.
  """
  @callback handle_call(request :: term(), from :: GenServer.from(), state()) ::
              {:reply, term(), state()}
              | {:reply, term(), state(), timeout() | :hibernate | {:continue, term()}}
              | {:noreply, state()}
              | {:noreply, state(), timeout() | :hibernate | {:continue, term()}}
              | {:stop, term(), state()}
              | {:stop, term(), term(), state()}

  @doc """
  Handle asynchronous casts.

  Standard GenServer callback. The default implementation returns
  `{:noreply, state}`.
  """
  @callback handle_cast(request :: term(), state()) ::
              {:noreply, state()}
              | {:noreply, state(), timeout() | :hibernate | {:continue, term()}}
              | {:stop, term(), state()}

  @doc """
  Handle other messages.

  Standard GenServer callback. The default implementation returns
  `{:noreply, state}`.
  """
  @callback handle_info(msg :: term(), state()) ::
              {:noreply, state()}
              | {:noreply, state(), timeout() | :hibernate | {:continue, term()}}
              | {:stop, term(), state()}

  @doc """
  Handle continue instructions.

  Standard GenServer callback. The default implementation returns
  `{:noreply, state}`.
  """
  @callback handle_continue(continue :: term(), state()) ::
              {:noreply, state()}
              | {:noreply, state(), timeout() | :hibernate | {:continue, term()}}
              | {:stop, term(), state()}

  @doc """
  Clean up when the command terminates.

  Standard GenServer callback. Called after the result has been extracted
  and sent to awaiting callers.
  """
  @callback terminate(reason :: term(), state()) :: term()

  @doc """
  Define the options schema for this command.

  Optional. If defined, options passed to the command handler will be
  validated against this schema.
  """
  @callback options_schema() :: Spark.Options.t()

  @doc """
  Await the command result, blocking until completion or timeout.

  Uses `GenServer.call` internally, so standard timeout semantics apply.
  If the command crashes, returns `{:error, {:command_failed, reason}}`.

  ## Examples

      {:ok, cmd} = MyRobot.navigate(target: pose)
      {:ok, result} = BB.Command.await(cmd)

      # With custom timeout
      {:ok, result} = BB.Command.await(cmd, 30_000)
  """
  @spec await(pid(), timeout()) :: outcome()
  def await(pid, timeout \\ 5000) do
    GenServer.call(pid, :await, timeout)
  catch
    :exit, {:noproc, _} ->
      # Process already terminated - check the result cache
      case ResultCache.fetch(pid) do
        {:ok, result} -> result
        :error -> {:error, {:command_failed, :noproc}}
      end

    :exit, {:timeout, _} ->
      {:error, {:command_failed, :timeout}}

    :exit, {reason, _} ->
      # Process terminated during call - check the result cache
      case ResultCache.fetch(pid) do
        {:ok, result} -> result
        :error -> {:error, {:command_failed, reason}}
      end
  end

  @doc """
  Non-blocking check for command completion.

  Returns `nil` if the command is still running (timeout), otherwise returns
  the result. Use this for polling-style waiting.

  ## Examples

      {:ok, cmd} = MyRobot.navigate(target: pose)

      case BB.Command.yield(cmd, 100) do
        nil -> IO.puts("Still running...")
        {:ok, result} -> IO.puts("Done!")
        {:error, reason} -> IO.puts("Failed: \#{inspect(reason)}")
      end
  """
  @spec yield(pid(), timeout()) :: outcome() | nil
  def yield(pid, timeout \\ 0) do
    GenServer.call(pid, :await, timeout)
  catch
    :exit, {:timeout, _} ->
      nil

    :exit, {:noproc, _} ->
      # Process already terminated - check the result cache
      case ResultCache.fetch(pid) do
        {:ok, result} -> result
        :error -> {:error, {:command_failed, :noproc}}
      end

    :exit, {reason, _} ->
      # Process terminated during call - check the result cache
      case ResultCache.fetch(pid) do
        {:ok, result} -> result
        :error -> {:error, {:command_failed, reason}}
      end
  end

  @doc """
  Cancel a running command.

  Stops the command server with a `{:shutdown, :cancelled}` reason. This is a
  graceful stop (no crash report), while still being distinguishable from a
  normal completion. The command's `terminate/2` still runs, so awaiting callers
  receive whatever `result/1` returns.

  A command that hasn't stopped within #{@default_cancel_timeout} milliseconds,
  because it is blocked inside a callback, is killed. Its `terminate/2` and
  `result/1` don't run then, and awaiting callers get
  `{:error, {:command_failed, :killed}}`. See `cancel/2` for a different
  timeout.
  """
  @spec cancel(pid()) :: :ok
  def cancel(pid), do: cancel(pid, @default_cancel_timeout)

  @doc false
  @spec default_cancel_timeout() :: pos_integer()
  def default_cancel_timeout, do: @default_cancel_timeout

  @doc false
  @spec max_cancel_timeout() :: pos_integer()
  def max_cancel_timeout, do: @max_cancel_timeout

  @doc """
  Cancel a running command, by its pid with a timeout, or by its execution id.

  `cancel(pid, timeout)` behaves as `cancel/1`, but kills the command if it
  hasn't stopped within `timeout` milliseconds, which may be `:infinity`.

  `cancel(robot_module, execution_id)` cancels the command running under that
  execution id. The execution id is the one reported by `list/1` and carried
  in the `[:command, name, execution_id]` PubSub path, so a process that did
  not start the command can still stop it. The encoded form from
  `encode_execution_id/1` is accepted too, for surfaces that round-trip the id
  through JSON or markup. It returns `{:error, :not_found}` if no command is
  running under that id.
  """
  @spec cancel(pid(), timeout()) :: :ok
  @spec cancel(module(), execution_id() | String.t()) :: :ok | {:error, :not_found}
  def cancel(pid, timeout) when is_pid(pid), do: stop(pid, {:shutdown, :cancelled}, timeout)

  def cancel(robot_module, execution_id) when is_atom(robot_module) do
    case whereis(robot_module, execution_id) do
      :undefined -> {:error, :not_found}
      pid -> cancel(pid)
    end
  end

  @doc false
  @spec stop(pid(), term(), timeout()) :: :ok
  def stop(pid, reason, timeout) do
    GenServer.stop(pid, reason, timeout)
  catch
    :exit, {:timeout, _} ->
      Process.exit(pid, :kill)
      :ok

    # `:proc_lib.stop/3` raises this rather than timing out when the time runs
    # out just as the command acknowledges the stop.
    :error, :timeout_value ->
      Process.exit(pid, :kill)
      :ok

    :exit, {:calling_self, _} = reason ->
      exit(reason)

    # Any other exit means the command stopped by itself before it could be
    # cancelled.
    :exit, _ ->
      :ok
  end

  @doc """
  Look up a running command's pid by its execution id.

  Accepts either the id itself or its encoded form. Returns `:undefined` if the
  command has already finished.
  """
  @spec whereis(module(), execution_id() | String.t()) :: pid() | :undefined
  def whereis(robot_module, execution_id) when is_reference(execution_id) do
    case BB.Process.whereis(robot_module, registry_key(execution_id)) do
      pid when is_pid(pid) -> if Process.alive?(pid), do: pid, else: :undefined
      :undefined -> :undefined
    end
  end

  def whereis(robot_module, encoded) when is_binary(encoded) do
    case fetch_execution_id(robot_module, encoded) do
      {:ok, execution_id} -> whereis(robot_module, execution_id)
      :error -> :undefined
    end
  end

  @doc """
  Render an execution id as a string.

  Execution ids are references, which don't survive a trip through JSON, a URL
  or a DOM attribute. Encode them on the way out and hand the result back to
  `whereis/2` or `cancel/2` on the way in.
  """
  @spec encode_execution_id(execution_id()) :: String.t()
  def encode_execution_id(execution_id) when is_reference(execution_id),
    do: inspect(execution_id)

  @doc """
  Resolve an encoded execution id back to the id of a running command.

  Matches against the commands currently running on `robot_module`, so an id
  belonging to a finished command resolves to `:error` rather than a reference
  that can never be found.
  """
  @spec fetch_execution_id(module(), String.t()) :: {:ok, execution_id()} | :error
  def fetch_execution_id(robot_module, encoded) when is_binary(encoded) do
    robot_module
    |> list()
    |> Enum.find_value(:error, fn %{execution_id: execution_id} ->
      if encode_execution_id(execution_id) == encoded, do: {:ok, execution_id}
    end)
  end

  @doc """
  List every command currently running on a robot.

  Reads the robot's registry directly, so the listing does not depend on the
  runtime being responsive.

  Each entry is a map of `:name`, `:execution_id`, `:pid`, `:category` and
  `:started_at`.
  """
  @spec list(module()) :: [
          %{
            name: atom(),
            execution_id: execution_id(),
            pid: pid(),
            category: atom(),
            started_at: DateTime.t()
          }
        ]
  def list(robot_module) do
    robot_module
    |> BB.Process.registry_name()
    |> Registry.select([
      {{registry_key(:"$1"), :"$2", :"$3"}, [], [{{:"$1", :"$2", :"$3"}}]}
    ])
    # A registry entry outlives its process by however long the registry takes
    # to handle the DOWN, so drop the ones already gone rather than offering a
    # caller a pid it can't do anything with.
    |> Enum.filter(fn {_execution_id, pid, _meta} -> Process.alive?(pid) end)
    |> Enum.map(fn {execution_id, pid, meta} ->
      Map.merge(meta, %{execution_id: execution_id, pid: pid})
    end)
  end

  @doc false
  @spec registry_key(execution_id() | atom()) :: {:command, execution_id() | atom()}
  def registry_key(execution_id), do: {:command, execution_id}

  @doc """
  Transition to a new operational state during command execution.

  This function allows a command to change the robot's operational state
  mid-execution. This is useful for multi-phase commands where different
  phases require different contexts.

  ## Arguments

  - `context` - The command context (passed to `handle_command/3`)
  - `target_state` - The state to transition to (must be defined in DSL)

  ## Returns

  - `:ok` - Transition successful
  - `{:error, reason}` - Transition failed

  ## Example

      def handle_command(_goal, context, state) do
        # Start in processing state
        :ok = BB.Command.transition_state(context, :processing)
        # Do work...
        send(self(), :start_phase_two)
        {:noreply, state}
      end

      def handle_info(:start_phase_two, context, state) do
        # Move to finalising state
        :ok = BB.Command.transition_state(context, :finalising)
        # Do more work...
        {:stop, :normal, state}
      end

  """
  @spec transition_state(Context.t(), atom()) :: :ok | {:error, term()}
  def transition_state(%Context{} = context, target_state) when is_atom(target_state) do
    Runtime.transition_operational_state(
      context.robot_module,
      context.execution_id,
      target_state
    )
  end

  alias BB.Component.OptionsSchema

  @doc false
  defmacro __using__(opts) do
    schema_opts = opts[:options_schema]

    quote do
      @behaviour BB.Command

      @impl BB.Command
      def init(opts) do
        state =
          opts
          |> Map.new()
          |> Map.put_new(:result, nil)
          |> Map.put_new(:next_state, nil)

        {:ok, state}
      end

      @impl BB.Command
      def handle_safety_state_change(_new_state, state) do
        {:stop, {:shutdown, :disarmed}, state}
      end

      @impl BB.Command
      def handle_options(_new_opts, state), do: {:ok, state}

      @impl BB.Command
      def handle_call(_request, _from, state) do
        {:reply, {:error, :not_implemented}, state}
      end

      @impl BB.Command
      def handle_cast(_request, state), do: {:noreply, state}

      @impl BB.Command
      def handle_info(_msg, state), do: {:noreply, state}

      @impl BB.Command
      def handle_continue(_continue, state), do: {:noreply, state}

      @impl BB.Command
      def terminate(_reason, _state), do: :ok

      defoverridable init: 1,
                     handle_safety_state_change: 2,
                     handle_options: 2,
                     handle_call: 3,
                     handle_cast: 2,
                     handle_info: 2,
                     handle_continue: 2,
                     terminate: 2

      unquote(OptionsSchema.inject(BB.Command, schema_opts))
    end
  end
end
