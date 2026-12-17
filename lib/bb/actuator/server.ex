# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Actuator.Server do
  @moduledoc """
  Wrapper GenServer for actuator callback modules.

  This module manages the lifecycle of user-defined actuator modules, handling:
  - Parameter reference resolution at startup
  - Subscription to parameter changes
  - Subscription to the actuator's own command topic
  - Delegation of GenServer callbacks to user module

  User modules implement the `BB.Actuator` behaviour and define callbacks.
  This server wraps them, providing the actual GenServer implementation.

  ## The inbound command pipeline

  Commands reach an actuator by three transports - published to
  `[:actuator | path]`, cast via `BB.Process.cast/3`, or called via
  `BB.Process.call/4`. All three converge here and pass through the same
  checks before the driver sees them:

  1. The actuator must accept the payload — see
     `c:BB.Actuator.command_payloads/1`. A driver is never handed a command it
     didn't declare, so it can't be crashed by one it has no clause for.
  2. The robot must be armed.
  3. The command must carry the current arm epoch — see `BB.Safety.epoch/1`.
     `BB.Actuator`'s send functions stamp it; a command built by hand and
     delivered straight to an actuator carries none and is refused. This is
     what stops a command outliving the arming session that authorised it,
     which the armed check alone cannot see.
  4. The payload is translated from joint-space into motor-space using the
     joint's transmission.

  The driver then receives it in `c:BB.Actuator.handle_command/2`, and its
  reply is routed back to whichever transport delivered the command. Messages
  from topics the driver subscribed to itself are not part of this pipeline -
  they reach `c:BB.Actuator.handle_info/2` untouched.

  ## Reporting a refusal

  Only the call transport can answer its caller directly. A cast may name a
  process to be told about a refusal, which `BB.Actuator`'s
  `reply_on_reject?: true` uses: the command arrives as
  `{:command, message, reply_to}`, and a refusal sends

      {:bb, :command_rejected, actuator_name, command_id, error}

  to `reply_to`. That covers both a refusal by the checks above and the
  driver's own: a `{:reply, {:error, reason}, state}` reply from
  `c:BB.Actuator.handle_command/2` (or its four-element form) is reported with
  `reason` as `error`, exactly as the driver gave it. A driver that accepts a
  command and fails later, or that stops the server, is not reported here.
  `nil` there means nobody is listening, which is the case for every published
  command - the topic has no one caller to answer.
  """

  use GenServer

  require Logger

  alias BB.Actuator.MotorProfile
  alias BB.Component.OptionsSchema
  alias BB.Error.State.NotArmed
  alias BB.Error.State.StaleEpoch
  alias BB.Error.State.UnsupportedCommand
  alias BB.Message
  alias BB.Parameter.Changed, as: ParameterChanged
  alias BB.Robot
  alias BB.Safety
  alias BB.Server.ParamResolution
  alias BB.Transmission
  alias BB.Transmission.Resolver, as: TransmissionResolver

  @framework_keys [:bb, :motor_profile]

  defstruct [
    :callback_module,
    :resolved_opts,
    :raw_opts,
    :param_subscriptions,
    :param_values,
    :command_topic,
    :command_payloads,
    :transmission,
    :transmission_subscriptions,
    :transmission_values,
    :joint,
    :joint_name,
    :actuator_name,
    :bb,
    :user_state
  ]

  @type t :: %__MODULE__{
          callback_module: module(),
          resolved_opts: keyword(),
          raw_opts: keyword(),
          param_subscriptions: ParamResolution.subscriptions(),
          param_values: ParamResolution.values(),
          command_topic: [atom()],
          command_payloads: [module()],
          transmission: Transmission.t() | nil,
          transmission_subscriptions: TransmissionResolver.subscriptions(),
          transmission_values: TransmissionResolver.values(),
          joint: map() | nil,
          joint_name: atom() | nil,
          actuator_name: atom() | nil,
          bb: %{robot: module(), path: [atom()]},
          user_state: term()
        }

  @typep transport :: :call | :cast | :pubsub

  @doc false
  def start_link(init_arg) do
    GenServer.start_link(__MODULE__, init_arg)
  end

  @doc false
  def start_link(init_arg, opts) do
    GenServer.start_link(__MODULE__, init_arg, opts)
  end

  @impl GenServer
  def init(init_arg) do
    callback_module = Keyword.fetch!(init_arg, :__callback_module__)
    raw_opts = Keyword.delete(init_arg, :__callback_module__)
    bb = Keyword.fetch!(raw_opts, :bb)

    {param_subscriptions, resolved_opts} =
      ParamResolution.resolve_and_subscribe(raw_opts, bb.robot)

    param_values = ParamResolution.values(param_subscriptions, resolved_opts)

    command_topic = [:actuator | bb.path]

    actuator_name = List.last(bb.path)
    {joint, joint_name} = joint_for_actuator(bb)

    {transmission, transmission_subscriptions, transmission_values} =
      if actuator_name do
        TransmissionResolver.resolve_and_subscribe(bb.robot, :actuator, actuator_name)
      else
        {nil, %{}, %{}}
      end

    base = %__MODULE__{
      callback_module: callback_module,
      raw_opts: raw_opts,
      param_subscriptions: param_subscriptions,
      command_topic: command_topic,
      transmission: transmission,
      transmission_subscriptions: transmission_subscriptions,
      transmission_values: transmission_values,
      joint: joint,
      joint_name: joint_name,
      actuator_name: actuator_name,
      bb: bb
    }

    ParamResolution.init_with_fallback(
      bb.robot,
      bb.path,
      param_subscriptions,
      Map.merge(transmission_values, param_values),
      &start(base, &1)
    )
  end

  defp joint_for_actuator(%{robot: robot_module, path: path}) do
    actuator_name = List.last(path)
    robot = robot_module.robot()

    with %{joint: joint_name} <- Map.get(robot.actuators, actuator_name),
         {:ok, joint} <- Robot.get_joint(robot, joint_name) do
      {joint, joint_name}
    else
      _ -> {nil, nil}
    end
  end

  @impl GenServer
  def handle_info({:bb, [:param | param_path], %{payload: %ParameterChanged{} = changed}}, state) do
    transmission_result =
      TransmissionResolver.handle_change(
        param_path,
        state.transmission,
        state.transmission_subscriptions,
        state.transmission_values,
        state.bb.robot,
        :actuator,
        state.actuator_name
      )

    param_result =
      ParamResolution.handle_change(
        param_path,
        state.param_subscriptions,
        state.param_values,
        state.bb.robot
      )

    case {transmission_result, param_result} do
      {:ignored, :ignored} ->
        {:noreply, state}

      _ ->
        apply_change(
          state,
          changed,
          changed_or(transmission_result, {state.transmission, state.transmission_values}),
          changed_or(param_result, state.param_values)
        )
    end
  end

  def handle_info(
        {:bb, topic, %Message{} = message} = msg,
        %__MODULE__{command_topic: topic} = state
      ) do
    if command?(message, state) do
      dispatch_command(message, :pubsub, nil, state)
    else
      delegate_handle_info(msg, state)
    end
  end

  def handle_info(msg, state), do: delegate_handle_info(msg, state)

  defp delegate_handle_info(msg, state) do
    case state.callback_module.handle_info(msg, state.user_state) do
      {:noreply, new_user_state} ->
        {:noreply, %{state | user_state: new_user_state}}

      {:noreply, new_user_state, timeout_or_continue} ->
        {:noreply, %{state | user_state: new_user_state}, timeout_or_continue}

      {:stop, reason, new_user_state} ->
        {:stop, reason, %{state | user_state: new_user_state}}
    end
  end

  @impl GenServer
  def handle_call({:command, %Message{} = message}, _from, state) do
    dispatch_command(message, :call, nil, state)
  end

  def handle_call({:command, _other}, _from, state) do
    {:reply, {:error, :not_a_command}, state}
  end

  def handle_call(request, from, state), do: delegate_handle_call(request, from, state)

  defp delegate_handle_call(request, from, state) do
    case state.callback_module.handle_call(request, from, state.user_state) do
      {:reply, reply, new_user_state} ->
        {:reply, reply, %{state | user_state: new_user_state}}

      {:reply, reply, new_user_state, timeout_or_continue} ->
        {:reply, reply, %{state | user_state: new_user_state}, timeout_or_continue}

      {:noreply, new_user_state} ->
        {:noreply, %{state | user_state: new_user_state}}

      {:noreply, new_user_state, timeout_or_continue} ->
        {:noreply, %{state | user_state: new_user_state}, timeout_or_continue}

      {:stop, reason, new_user_state} ->
        {:stop, reason, %{state | user_state: new_user_state}}

      {:stop, reason, reply, new_user_state} ->
        {:stop, reason, reply, %{state | user_state: new_user_state}}
    end
  end

  # The reply target rides in the tuple rather than in the message, because a
  # published command arrives as a bare `%Message{}` with no tuple to put it in
  # — and a caller's pid in the envelope would go to every subscriber, not just
  # to the caller.
  @impl GenServer
  def handle_cast({:command, %Message{} = message, reply_to}, state)
      when is_pid(reply_to) or is_nil(reply_to) do
    dispatch_command(message, :cast, reply_to, state)
  end

  def handle_cast(request, state), do: delegate_handle_cast(request, state)

  defp delegate_handle_cast(request, state) do
    case state.callback_module.handle_cast(request, state.user_state) do
      {:noreply, new_user_state} ->
        {:noreply, %{state | user_state: new_user_state}}

      {:noreply, new_user_state, timeout_or_continue} ->
        {:noreply, %{state | user_state: new_user_state}, timeout_or_continue}

      {:stop, reason, new_user_state} ->
        {:stop, reason, %{state | user_state: new_user_state}}
    end
  end

  # Only payloads this actuator accepts are commands. Anything else on the topic
  # is somebody else's traffic and belongs to the driver's `handle_info/2`.
  @spec command?(Message.t(), t()) :: boolean()
  defp command?(%Message{payload: %payload_module{}}, state),
    do: payload_module in state.command_payloads

  @spec dispatch_command(Message.t(), transport(), pid() | nil, t()) :: term()
  defp dispatch_command(message, transport, reply_to, state) do
    case authorise(message, state) do
      :ok ->
        message
        |> Transmission.apply_to_command(state.transmission)
        |> delegate_handle_command(transport, reply_to, state)

      {:error, reason, error} ->
        refuse(message, reason, error, transport, reply_to, state)
    end
  end

  # The arm check runs before the epoch check, and the order matters for what
  # the caller is told. A disarmed robot has no epoch at all, so every command
  # aimed at one is also epoch-invalid; reporting that first would answer a
  # disarmed robot with a stale-epoch error and bury the simpler, actionable
  # cause. Checking armed first means a stale epoch is only ever reported when
  # the robot really is armed — which is the interesting case, because it says
  # the command outlived the session that authorised it.
  defp authorise(%Message{} = message, state) do
    with :ok <- authorise_supported(message, state),
         :ok <- authorise_armed(message, state) do
      authorise_epoch(message, state)
    end
  end

  defp authorise_supported(%Message{payload: %payload_module{}}, state) do
    if payload_module in state.command_payloads do
      :ok
    else
      {:error, :unsupported_command,
       UnsupportedCommand.exception(
         robot: state.bb.robot,
         actuator: state.actuator_name,
         command: payload_module,
         supported: state.command_payloads
       )}
    end
  end

  defp authorise_armed(%Message{payload: %payload_module{}}, state) do
    if Safety.armed?(state.bb.robot) do
      :ok
    else
      {:error, :disarmed,
       NotArmed.exception(
         robot: state.bb.robot,
         actuator: state.actuator_name,
         command: payload_module
       )}
    end
  end

  defp authorise_epoch(%Message{payload: %payload_module{}, arm_epoch: epoch}, state) do
    case Safety.epoch(state.bb.robot) do
      {:ok, ^epoch} when is_integer(epoch) ->
        :ok

      current ->
        {:error, :stale_epoch,
         StaleEpoch.exception(
           robot: state.bb.robot,
           actuator: state.actuator_name,
           command: payload_module,
           epoch: epoch,
           current_epoch: current_epoch(current)
         )}
    end
  end

  defp current_epoch({:ok, epoch}), do: epoch
  defp current_epoch(:error), do: nil

  defp refuse(message, reason, error, transport, reply_to, state) do
    Logger.warning(
      "Actuator #{inspect(state.actuator_name)} on #{inspect(state.bb.robot)} refused " <>
        "#{inspect(message.payload.__struct__)} delivered by #{transport}: " <>
        Exception.message(error)
    )

    :telemetry.execute(
      [:bb, :actuator, :rejected],
      %{count: 1},
      %{
        robot: state.bb.robot,
        actuator: state.actuator_name,
        transport: transport,
        payload_module: message.payload.__struct__,
        reason: reason
      }
    )

    notify_rejection(reply_to, message, error, state)

    command_reply(transport, {:error, error}, state)
  end

  # Every refusal `authorise/2` can produce comes through here, so an
  # unsupported payload, a disarmed robot and a stale arm epoch are all
  # reported alike — the last of these being the one the cast transport could
  # never see before. So does a driver's `{:error, reason}` reply, whose reason
  # is passed on as the driver gave it, the same as the call transport does.
  @spec notify_rejection(pid() | nil, Message.t(), term(), t()) :: :ok
  defp notify_rejection(nil, _message, _error, _state), do: :ok

  defp notify_rejection(reply_to, message, error, state) when is_pid(reply_to) do
    command_id = Map.get(message.payload, :command_id)
    send(reply_to, {:bb, :command_rejected, state.actuator_name, command_id, error})
    :ok
  end

  defp delegate_handle_command(message, transport, reply_to, state) do
    case state.callback_module.handle_command(message, state.user_state) do
      {:reply, reply, new_user_state} ->
        notify_driver_refusal(reply, reply_to, message, state)
        command_reply(transport, reply, %{state | user_state: new_user_state})

      {:reply, reply, new_user_state, timeout_or_continue} ->
        notify_driver_refusal(reply, reply_to, message, state)

        command_reply(
          transport,
          reply,
          %{state | user_state: new_user_state},
          timeout_or_continue
        )

      {:noreply, new_user_state} ->
        command_reply(transport, {:ok, :accepted}, %{state | user_state: new_user_state})

      {:noreply, new_user_state, timeout_or_continue} ->
        command_reply(
          transport,
          {:ok, :accepted},
          %{state | user_state: new_user_state},
          timeout_or_continue
        )

      {:stop, reason, new_user_state} ->
        {:stop, reason, %{state | user_state: new_user_state}}
    end
  end

  # Published and called commands carry no `reply_to`, so only a cast whose
  # caller asked for `reply_on_reject?` hears about a driver's refusal here —
  # the call transport gets the same error as its reply instead.
  @spec notify_driver_refusal(term(), pid() | nil, Message.t(), t()) :: :ok
  defp notify_driver_refusal({:error, error}, reply_to, message, state),
    do: notify_rejection(reply_to, message, error, state)

  defp notify_driver_refusal(_reply, _reply_to, _message, _state), do: :ok

  # Only the synchronous transport can put the reply itself anywhere; the
  # others are fire-and-forget and the server is answering
  # `handle_cast`/`handle_info`. A refusal reaches a cast's caller through
  # `notify_rejection/4` instead.
  defp command_reply(transport, reply, state, timeout_or_continue \\ nil)
  defp command_reply(:call, reply, state, nil), do: {:reply, reply, state}

  defp command_reply(:call, reply, state, timeout_or_continue),
    do: {:reply, reply, state, timeout_or_continue}

  defp command_reply(_transport, _reply, state, nil), do: {:noreply, state}

  defp command_reply(_transport, _reply, state, timeout_or_continue),
    do: {:noreply, state, timeout_or_continue}

  @impl GenServer
  def handle_continue(continue_arg, state) do
    case state.callback_module.handle_continue(continue_arg, state.user_state) do
      {:noreply, new_user_state} ->
        {:noreply, %{state | user_state: new_user_state}}

      {:noreply, new_user_state, timeout_or_continue} ->
        {:noreply, %{state | user_state: new_user_state}, timeout_or_continue}

      {:stop, reason, new_user_state} ->
        {:stop, reason, %{state | user_state: new_user_state}}
    end
  end

  @impl GenServer
  def terminate(reason, state) do
    state.callback_module.terminate(reason, state.user_state)
  end

  defp start(base, values) do
    param_values = Map.take(values, Map.keys(base.param_subscriptions))

    resolved_opts =
      base.raw_opts
      |> ParamResolution.substitute(param_values)
      |> Keyword.put(:motor_profile, MotorProfile.from_joint(base.joint, base.transmission))

    with {:ok, resolved_opts} <-
           OptionsSchema.validate(base.callback_module, resolved_opts, @framework_keys) do
      # Asked after validation, because a driver may derive its accepted
      # payloads from its own options. The same list gates every transport,
      # so narrowing holds for cast and call too, not just the published path.
      #
      command_payloads = base.callback_module.command_payloads(resolved_opts)

      BB.PubSub.subscribe(base.bb.robot, base.command_topic, message_types: command_payloads)

      state = %{
        base
        | resolved_opts: resolved_opts,
          param_values: param_values,
          command_payloads: command_payloads
      }

      case base.callback_module.init(resolved_opts) do
        {:ok, user_state} ->
          {:ok, %{state | user_state: user_state}}

        {:ok, user_state, timeout_or_continue} ->
          {:ok, %{state | user_state: user_state}, timeout_or_continue}

        {:error, reason} ->
          # Starting again on other options may accept other payloads.
          BB.PubSub.unsubscribe(base.bb.robot, base.command_topic)
          {:error, reason}

        {:stop, reason} ->
          {:stop, reason}

        :ignore ->
          :ignore
      end
    end
  end

  defp changed_or({:changed, transmission, values}, _current), do: {transmission, values}
  defp changed_or({:changed, value}, _current), do: value
  defp changed_or(:ignored, current), do: current

  # The transmission and parameter values only reach the state once the
  # actuator has accepted them, so a refusal leaves it running on what it had.
  defp apply_change(state, changed, {transmission, transmission_values}, param_values) do
    new_resolved =
      state.raw_opts
      |> ParamResolution.substitute(param_values)
      |> Keyword.put(:motor_profile, MotorProfile.from_joint(state.joint, transmission))

    with {:ok, new_resolved} <-
           OptionsSchema.validate(state.callback_module, new_resolved, @framework_keys),
         {:ok, new_user_state} <-
           state.callback_module.handle_options(new_resolved, state.user_state) do
      {:noreply,
       %{
         state
         | resolved_opts: new_resolved,
           param_values: param_values,
           transmission: transmission,
           transmission_values: transmission_values,
           user_state: new_user_state
       }}
    else
      {:stop, reason} ->
        {:stop, reason, state}

      {:error, reason} ->
        ParamResolution.reject(
          state.bb.robot,
          state.bb.path,
          changed,
          Map.merge(state.transmission_values, state.param_values),
          Map.merge(transmission_values, param_values),
          reason
        )

        {:noreply, state}
    end
  end
end
