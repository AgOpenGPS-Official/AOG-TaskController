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

Application code runs on main, with three small exceptions on the stack threads: the VT event
listeners, which only store the event for main, the raw PGN callbacks, which only store a value in
an atomic or log, and the stack log sink `CustomLogger::sink_CAN_stack_log`, which only writes to
the thread-safe `async_log::stream()`.

## Which thread runs a callback

- **`TaskControllerServer` overrides (`MyTCServer`): main.** For Process Data and Working Set Master
  messages the stack update thread only calls `TaskControllerServer::store_rx_message`, which queues
  the message. `TaskControllerServer::update()` drains that queue and calls the overrides
  (`activate_object_pool`, `on_value_command`, ...). The library never calls `update()` itself; its
  only caller is `Application::update()`. The server's own language-command interface is not used, see below.
- **VT event listeners: stack update thread.** `VirtualTerminalClient::process_rx_message` is a PGN
  callback and calls the soft-key, button and numeric-value dispatchers inline, so the three
  listeners in `setup_vt_client()` run there, as the frame is processed. They only store the event
  under `vtEventsMutex` (the button listener also logs it): released soft keys and buttons in order,
  every Settings key activation with its time, and the latest value of each config checkbox.
  `process_vt_events()` handles them on main from `update_vt_client()`: values first, then the
  Settings activations, then the other keys, so in one batch a Settings hold is decided before a page
  change queued with it. It drops the keys that arrive while the VT is disconnected. A new listener
  that touches app state does the same.
- **Raw PGN callbacks** (`add_global_parameter_group_number_callback`,
  `add_any_control_function_parameter_group_number_callback`): the stack update thread, the only
  thread that calls `CANNetwork.update()`. The start-up wait loops only sleep and poll
  `get_address_valid()`; do not call `CANNetwork.update()` from main. `on_tractor_speed` (PGN 65096 and
  65097) only stores the speed in an atomic in `DeveloperMode`; main takes it in `update_developer_mode()`.
  `on_address_claim` keeps the NAME that last claimed each address, for this thread only. With it
  `on_language_command` checks that a message is from our VT, and stores it under `languageMutex`; main takes it in
  `update_vt_language()`. The app's language-command interface takes no message itself, it only sends the setup we give it.
  Main hands a new setup back under the same mutex, and `apply_language` (a listener of the stack's periodic update, on the
  same thread) gives it to the interface. That thread also answers requests, so no answer has half of a setup.
  `on_control_function_state` (the stack's control function state callback) runs on the same thread; when the VT comes
  online it, under the same mutex, tells main and drops the former VT's message and a report that waits.
- **AOG UDP packets: main.** `handle_incoming_packets()` runs inside `Application::update()`.

For a new callback, find where it is registered. A PGN callback runs inline on the stack update
thread. If the library only queues the message and handles it in an `update()` that the app calls
from main, it runs on main. Read the code, not the comments around it.

## What's protected today

- **`MyTCServer::clients` / `uploadedPools`, the section-control fields and `taskTotals`**: guarded by `MyTCServer::clientsMutex` (recursive,
  since these methods call each other, e.g. `update_section_states()` → `send_section_setpoint_states()`).
  Only main takes it today. It stays for a host that calls these methods from another thread; it
  does not cover the inherited `TaskControllerServer` methods or objects shared through the pools. A new method that reads or writes `clients` takes it at the top,
  like the others. `get_clients()` returns a copy, so the result stays valid after the lock is
  released. Saving the task totals holds it across the disk write, once a minute and when a field
  closes, on main.
- **`Settings`**: every accessor takes `settingsMutex`. Saves hold that mutex across the disk
  write; they all run on main.

- **`OtherTecuMonitor`** (`tecu_coexistence.hpp`/`.cpp`) — `on_frame()` (frame-received event) and its
  PGN 65033 callback run on the background thread, `refresh()` and the queries on the main thread. The
  per-address and per-message flags are atomics; the facility map is under its own mutex. It lives as long
  as `Application` because the stack calls global PGN callbacks from a copy of the list, so one can still run
  once after `remove_global_parameter_group_number_callback()` returns.
- **Rebuilding the TECU at runtime** (`Application::teardown_tecu()`, when stepping down to a secondary Tractor
  ECU) destroys `TractorFacilities`, `SpeedMessagesInterface`, `NMEA2000MessageInterface` and the functionalities
  object before `deactivate_control_function()`. The PGN request protocol and the "any control function"
  callbacks are invoked under the same locks their removal takes, so they cannot run against a destroyed
  object. `TractorFacilities`' PGN 65032 callback may still run once after removal, and it can send PGN
  65033. So `teardown_tecu()` calls `shutdown()`, after which the callback returns at once, and keeps the
  shut-down object alive in `retiredTractorFacilities` until the next teardown. `TractorFacilities::providedFacilities` is under its own mutex
  (set on the main thread, read when answering a PGN 65033 request).
- **`TractorFacilities::timeDateActive`** — atomic: set on the main thread from the TECU plan, read on the
  background thread when answering a request for PGN 65033 or PGN 65254.

## What's *not* protected yet: known gaps

- **`vtClient` is used from both threads with no lock.** Main calls `update()`, the string sends and
  the update helper. The stack update thread runs `process_rx_message`, which updates the client's
  state as each VT message arrives. `vtUpdateHelper` is the same: main calls `set_numeric_value`
  while the helper's own numeric-value listener reads those cached values on the stack update thread
  and sends a reply. If a crash points into `isobus::VirtualTerminalClient` or its update helper, or
  correlates with VT activity rather than DDOP upload, look here first.
- **Some stack interfaces are shared the same way.** The speed and NMEA 2000 interfaces add received
  messages to their lists on the stack update thread, and main prunes those lists in `update()`.
  Those lists aren't locked. The position listeners in `app.cpp` only store an atomic timestamp. `DiagnosticProtocol`, and its `ControlFunctionFunctionalities`, set atomic
  transmit flags from request callbacks on the stack update thread, and main processes them in
  `update()`; the diagnostic trouble codes and the waiting requests are locked.

## Also worth knowing: `get_object_by_index()` can return null

Unrelated to threading, but found while investigating a real crash report ("usually happens right
after DDOP loading"): `isobus::DeviceDescriptorObjectPool::get_object_by_index()` can return
`nullptr` for an index within `[0, size())` — most likely a symptom of a partially- or
incorrectly-parsed pool (e.g. a multi-chunk DDOP transfer). Two call sites in this file already
null-checked it; the rest didn't and were fixed alongside the mutex work above. **Any new call to
`get_object_by_index()` must null-check the result before dereferencing.**
