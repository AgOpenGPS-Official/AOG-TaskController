# AOG-TaskController — Concurrency Model

Read this before adding a callback (a `TaskControllerServer` override, a VT event listener, a raw
PGN callback) or touching state that one reads or writes. The threading here is easy to get wrong
by guessing, and a wrong guess has already sent work in the wrong direction once.

## The threads

| Thread | Started by | Runs |
|---|---|---|
| **main** | the loop in `main.cpp` | `Application::update()`: the UDP socket, `tcServer->update()` and so every `MyTCServer` override, TECU / speed / NMEA `update()`, `vtClient->update()`, application-scheduled sends, VT strings |
| **stack update** | `CANHardwareInterface::start()` in `Application::setup_can_hardware()` | `CANNetworkManager::CANNetwork.update()`: address claims, TP/ETP, transmitting queued frames, and every PGN callback, called inline as each frame is processed |
| **stack receive** | `CANHardwareInterface`, one per CAN channel | Reads frames from the driver into a bounded queue and wakes the update thread |
| **log writer** | the first `log()` call (`async_log.cpp`) | Writes queued log lines to `std::cout` (and the `--log2file` copy) |

Application code runs on main, with two small exceptions on the stack threads: the VT event
listeners, which only store the event for main (the button listener only logs), and the stack log
sink `CustomLogger::sink_CAN_stack_log`, which only writes to the thread-safe `async_log::stream()`.

## Which thread runs a callback

- **`TaskControllerServer` overrides (`MyTCServer`): main.** For Process Data and Working Set Master
  messages the stack update thread only calls `TaskControllerServer::store_rx_message`, which queues
  the message. `TaskControllerServer::update()` drains that queue and calls the overrides
  (`activate_object_pool`, `on_value_command`, ...). The library never calls `update()` itself; its
  only caller is `Application::update()`. The server's language-command interface is the exception:
  the stack handles that PGN inline on the stack update thread, with no override involved.
- **VT event listeners: stack update thread.** `VirtualTerminalClient::process_rx_message` is a PGN
  callback and calls the soft-key, button and numeric-value dispatchers inline, so the three
  listeners in `setup_vt_client()` run there, as the frame is processed. The soft-key and
  numeric-value listeners only store the event under `vtEventsMutex`: the last soft key, and the
  latest value of each config checkbox. `process_vt_events()` handles them on main from
  `update_vt_client()`, and drops a soft key that arrives while the VT is disconnected. A new
  listener that touches app state does the same.
- **Raw PGN callbacks** (`add_global_parameter_group_number_callback`,
  `add_any_control_function_parameter_group_number_callback`): the stack update thread, the only
  thread that calls `CANNetwork.update()`. The start-up wait loops only sleep and poll
  `get_address_valid()`; do not call `CANNetwork.update()` from main.
- **AOG UDP packets: main.** `handle_incoming_packets()` runs inside `Application::update()`.

For a new callback, find where it is registered. A PGN callback runs inline on the stack update
thread. If the library only queues the message and handles it in an `update()` that the app calls
from main, it runs on main. Read the code, not the comments around it.

## What's protected today

- **`MyTCServer::clients` / `uploadedPools` and the section-control fields**: guarded by `MyTCServer::clientsMutex` (recursive,
  since these methods call each other, e.g. `update_section_states()` → `send_section_setpoint_states()`).
  Only main takes it today. It stays for a host that calls these methods from another thread; it
  does not cover the inherited `TaskControllerServer` methods or objects shared through the pools. A new method that reads or writes `clients` takes it at the top,
  like the others. `get_clients()` returns a copy, so the result stays valid after the lock is
  released.
- **`Settings`**: every accessor takes `settingsMutex`. Saves hold that mutex across the disk
  write; they all run on main.
- **Hydrated DDOP snapshot state** (`ClientState`'s shadow values, `MyTCServer::pendingHydration`) —
  also guarded by `clientsMutex`. `on_value_command()` records values; `begin_hydration_snapshot()`
  and `poll_hydration_snapshot()` run from `Application::update()`. The snapshot wait is polled,
  never blocked on: `tcServer->update()` runs in the same main loop, and blocking it would stall the
  responses being waited for. `poll_hydration_snapshot()` copies what it needs and writes files
  after releasing the lock. The VT button listener only sets an `std::atomic<bool>`.

## What's *not* protected yet: known gaps

- **`vtClient` is used from both threads with no lock.** Main calls `update()`, the string sends and
  the update helper. The stack update thread runs `process_rx_message`, which updates the client's
  state as each VT message arrives. `vtUpdateHelper` is the same: main calls `set_numeric_value`
  while the helper's own numeric-value listener reads those cached values on the stack update thread
  and sends a reply. If a crash points into `isobus::VirtualTerminalClient` or its update helper, or
  correlates with VT activity rather than DDOP upload, look here first.
- **Some stack interfaces are shared the same way.** The speed and NMEA 2000 interfaces add received
  messages to their lists on the stack update thread, and main prunes those lists in `update()`.
  `ControlFunctionFunctionalities` sets transmit flags from request callbacks while main processes
  them in `update()`. None of these is locked.

## Also worth knowing: `get_object_by_index()` can return null

Unrelated to threading, but found while investigating a real crash report ("usually happens right
after DDOP loading"): `isobus::DeviceDescriptorObjectPool::get_object_by_index()` can return
`nullptr` for an index within `[0, size())` — most likely a symptom of a partially- or
incorrectly-parsed pool (e.g. a multi-chunk DDOP transfer). Two call sites in this file already
null-checked it; the rest didn't and were fixed alongside the mutex work above. **Any new call to
`get_object_by_index()` must null-check the result before dereferencing.**
