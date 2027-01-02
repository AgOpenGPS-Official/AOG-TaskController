# AOG-TaskController 🚜

This is an experimental project to control sections of an ISOBUS implement using AgOpenGPS. It is based on the [AgIsoStack++](https://github.com/Open-Agriculture/AgIsoStack-plus-plus) library.

AOG-TaskController joins the ISOBUS as its own device and takes over the Task Controller role. You turn off the terminal's built-in TC (section control) in the terminal's own settings. The terminal stays on the bus as the VT, so the implement's operator screens keep working as before.

![ISOBUS + AgOpenGPS: replacing the TC](resources/isobus_agopen_tc_en.svg)

## Documentation

- [docs/LINUX_DAEMON.md](docs/LINUX_DAEMON.md) — running AOG-TaskController as a headless Linux service (Raspberry Pi, x86 SBCs, generic Linux). Install, systemd, CAN setup, troubleshooting.
- [docs/PROTOCOL.md](docs/PROTOCOL.md) — UDP wire protocol, PGN reference, settings/CLI, ISOBUS overview, and Python/C# example clients. Read this if you are writing an AgIO / AgValonia / third-party client.

## How to run the project

After installing the desired release of AOG-TaskController, you can run it directly through AgOpenGPS itself:

1. Turn off the Task Controller (section control) on your ISOBUS terminal, so the implement connects to AOG-TaskController instead. Where this setting is depends on the terminal.
2. Open AgIO.
3. Go to the `Settings` tab.
4. Click on the `ISOBUS` tab.
5. Select the CAN adapter and channel you want to use.
6. Click on the `connect` button.

![how-to](resources/agopengps-howto.png)

## Supported CAN adapters

AgIO passes the adapter and channel to AOG-TaskController as `--can_adapter=<name> --can_channel=<channel>`. You can also start AOG-TaskController by hand with these options.

| `--can_adapter` | Hardware | `--can_channel` | Platforms |
| --- | --- | --- | --- |
| `peak-pcan` | PEAK-System PCAN-USB | Channel number, 1 to 16 | Windows |
| `innomaker-usb2can` | InnoMaker USB2CAN | Channel number, 1 to 2 | Windows |
| `rusoku-toucan` | Rusoku TouCAN | Channel number | Windows |
| `sys-tec-usb2can` | SYS TEC USB-CANmodul | Channel number | Windows |
| `candlelight` (or `gs_usb`) | candleLight / gs_usb firmware adapters | Adapter number, 1 = the first one found | Windows |
| `proemion` | Proemion CANlink Wi-Fi CAN devices | The device's IP address or host name, with an optional `:port` | Windows, Linux |
| `kvaser` | Kvaser CAN interfaces, through the Kvaser driver's CANlib | Channel number, 1 = CANlib channel 0. The Kvaser driver must be installed. | Windows (on Linux, use `socketcan`) |
| `socketcan` | Any SocketCAN interface | Interface name, default `can0` | Linux |

### Proemion CANlink

The `proemion` adapter talks to a Proemion CANlink device over TCP, so it needs no driver on the PC. The PC and the device must be on the same network, for example the device's own Wi-Fi.

- `--can_channel` is the device's IP address or host name, for example `192.168.1.1`. Without a port, port 30000 is used. To use another port, add it after a colon, for example `192.168.1.1:30002`.
- AOG-TaskController sets the device's CAN bus to 250 kbit/s, the ISOBUS bit rate, when it connects.

```bash
AOG-TaskController --can_adapter=proemion --can_channel=192.168.1.1
```

## Raising tickets

Open %APPDATA% folder in explorer.
Zip all the folders (sometimes we need the ddop found in the subfolders) and the logs.
Attach them to the ticket.

## How to package the project

To package the project, you need to have the following tools installed:

- [CMake](https://cmake.org/download/)
- [C++ build tools](https://visualstudio.microsoft.com/visual-cpp-build-tools/)

Then, you can run the following commands:

```bash
mkdir build
cmake -S . -B build -DBUILD_EXAMPLES=OFF -DCMAKE_POLICY_VERSION_MINIMUM="3.16" -DBUILD_TESTING=OFF -Wno-dev
cmake --build build --config Release --target package
```

The installer will be generated in the `build` directory.

## Configuration

AOG-TaskController reads its configuration from a `settings.json` file located in:

- **Windows:** `%APPDATA%\AOG-TaskController\settings.json`
- **Linux:** `$XDG_CONFIG_HOME/AOG-TaskController/settings.json`, or `~/.config/AOG-TaskController/settings.json`
- **macOS:** `~/Library/Application Support/AOG-TaskController/settings.json`

### Available Settings

| Key | Type | Default | Description |
|---|---|---|---|
| `subnet` | `int[3]` | `[192, 168, 5]` | LAN prefix used to select the AOG-facing NIC and broadcast address. |
| `tecuEnabled` | `bool` | `true` | `true`: AOG is the tractor's Tractor ECU (address 240), and steps back if the tractor turns out to have one. `false`: use when the tractor already has a TECU; AOG then only adds what it lacks, such as ground-based speed from GNSS (ISO 11783-9 §4.4.2.1). A change made from the VT takes effect after restart. |
| `nmeaSendEnabled` | `bool` | `true` | Enables cyclic NMEA2000 position and COG/SOG transmission (not while the tractor's TECU sends it). |
| `aogHeartbeatEnabled` | `bool` | `true` | Sends the 100 ms zero-section heartbeat when no implement is connected. Disable for AgOpenGPS versions before v6.8.2 beta 5. |
| `vtEnabled` | `bool` | `true` | Enables the ISOBUS Virtual Terminal UI. |
| `sectionControlOnConnect` | `bool` | `true` | Switches section control on 2 s after an implement connects, as if AOG's SC button was pressed. |
| `sectionControlOnFieldOpen` | `bool` | `true` | Switches section control on when AOG opens a field (a new field name, PGN 0xF3; with AOG versions that do not send the field name, section states, PGN 229, starting after a gap of more than 2 s), as if AOG's SC button was pressed. |
| `announceTcGeo` | `bool` | `false` | Announces TC-GEO without position-based control (TC version option bit 1, and TC-GEO in PGN 64654, no polygon maps): the TC sends the rate setpoints from RateController. Some implements only take rates from a TC that announces it. Takes effect after restart. |
| `tcVersion` | `integer` | `3` | Task Controller version code, from `0` through `4`; `3` is Second Edition Draft. |
| `tcNumber` | `integer` | `1` | Task Controller number, `1`–`32` (ISO 11783-10: the TC NAME's function instance + 1). Set `2` or higher when the tractor already has a TC, so implements can tell the two apart; the TC then asks for CAN address 210 instead of 247, which it could lose to that TC. `0` uses the number of the last start, or the first one no other TC on the bus has when that is taken, which adds about 1.4 s to startup. When a TC with our number comes on the bus later, another number is saved for the next start. Can also be set on the Settings page on the VT. Takes effect after restart. |
| `lastAutomaticTcNumber` | `integer` | `0` | Written by the program: the number `tcNumber` `0` tries first at the next start. `0`: none yet. |
| `tecuNumber` | `integer` | `0` | Tractor ECU number, `1`–`32` (the TECU NAME's function instance + 1). `0` picks it from `tecuEnabled` and the other Tractor ECUs on the bus. `1` is the primary, `2` or higher a secondary that only adds what lower-numbered Tractor ECUs lack; `tecuEnabled` then no longer matters. A number another Tractor ECU has already falls back to automatic. Can also be set on the Settings page on the VT. Takes effect after restart. |
| `tcAddresses` | `object` | `{}` | Written by the program: the CAN address the TC last had with each TC number, which it claims first at the next start. Without one, TC number 1 asks for 247 and the others for 210. Some VTs reject our pages when the address of a TC number changes; another `tcNumber` helps then. |
| `languageCode` | `string` | `"en"` | Two-character language code advertised on ISOBUS. |
| `countryCode` | `string` | `"US"` | Two-character country code advertised on ISOBUS. Empty = not specified. |
| `languageFormats` | `int[4]` | `[80, 3, 0, 0]` | Bytes 3 to 6 of the Language Command: decimal symbol and time format, date format, units. |

`languageCode`, `countryCode` and `languageFormats` are taken from the connected VT and stored when they change, so a hand edit lasts only until a VT with another setup connects.

### Example `settings.json`

```json
{
  "subnet": [192, 168, 5],
  "tecuEnabled": true,
  "nmeaSendEnabled": true,
  "aogHeartbeatEnabled": true,
  "vtEnabled": true,
  "tcVersion": 3,
  "tcNumber": 1,
  "tecuNumber": 0,
  "languageCode": "en",
  "countryCode": "US",
  "languageFormats": [80, 3, 0, 0]
}
```

### Virtual Terminal compatibility

The VT object pool is embedded in the executable and automatically scales from its authored 480-pixel data mask and 80-pixel softkey designator to the connected terminal. It uses six virtual navigation softkeys, seven while RateController is connected. A VT with fewer physical keys must support softkey paging. The smallest supported data mask is 400 pixels: on a smaller one, some text is cut off.

The application logs the detected VT version, screen size, softkey dimensions, and virtual/physical softkey counts. If a detected VT does not connect within 30 seconds, check those values and clear the terminal's stored/cached object pools before retrying.

## Importing tasks from farm management software

AOG-TaskController can take in the ISOXML task file (the `TASKDATA` folder) your farm management software exports. You then pick on the VT which of its tasks your work belongs to. It can't send the finished work back to the office as a file yet.

1. Export the tasks as ISOXML, and unzip the export if it is a `.zip`.
2. Copy the `TASKDATA` folder into `office/import/`, next to `settings.json`. On Windows that is `%APPDATA%\AOG-TaskController\office\import\`. AOG-TaskController makes this folder when it runs. Copy the whole folder, not only the files in it.
3. Close the field in AgOpenGPS.
4. On the VT, open Task and press Import. The line above the button then says `Imported:` with the number of tasks, `Not imported:` with the reason, or `Already imported` if nothing in it changed.
5. Open the field in AgOpenGPS and work as usual. If the file has tasks for that field, the VT's events and the Home page say so. Press Task, then Task list, and pick one.

You can also pick later: the work since the field was opened moves into the task with its totals, while the field is open and after you closed it, until you open another field. To change a wrong pick, pick another task. "No office task" takes the work out again. The list shows the tasks for the open field first and all others below. The next time you open the field, the task goes on until you press "Finish task" or import a new file.

If Import is grey, the line above it says why: a field is open, or no `TASKDATA` folder was found. A zip, loose files in `office/import/`, or a `TASKDATA` folder inside another folder are ignored.

Wait until the copy is finished before you press Import. AOG-TaskController can't tell when a map file is missing or cut short, so an interrupted copy may be taken in as it is. If that happens, copy the whole folder again.

The files have to be copied on the PC that runs AOG-TaskController: a VT can't open files. A new file replaces the one before, and AOG-TaskController never deletes either of them. The limits and all the messages are under "Task files" in [docs/PROTOCOL.md](docs/PROTOCOL.md).

## Task Controller Capabilities

- **ISO 11783-10 Version:** 2 (Second Edition)
- **Maximum Booms:** 1
- **Maximum Sections:** 64 (supports both individual sections and zone-based control)
- **Section Control:** Generation 1 (TC-SC) with support for DDI 160/161/290
- **Track Control:** Level 1 — negotiates the level with the implement (DDI 505/506) and switches its track control on and off (DDI 515) together with AgOpenGPS's Auto command
- **Totals:** collects each implement's totals per AgOpenGPS field, sets them back when the field is opened again, and exports them as ISOXML in `TASKDATA/TASKDATA.XML` next to `settings.json`. Needs an AgOpenGPS version that sends the field name. To take it to farm management software, close the field, wait about 15 seconds for the final totals, then copy the whole `TASKDATA` folder to the root of a USB stick

### Guidance data sent to implements

Sent to any implement whose device description declares the DDI as settable.

- **GNSS quality (DDI 514):** AgOpenGPS's GPS fix quality, every 250 ms.
- **Guidance track (DDI 507-513):** the current track number, the tracks to its left and right, the track spacing, a reference line ID that is unique across fields, and the deviation from the guidance line, every 250 ms while AgOpenGPS has an active track.

## Contributing

Please keep pull requests small and focused on one change. A PR that fixes one bug or adds one
capability is much faster to review (and to revert, if needed) than one that bundles several
unrelated changes together — if you find yourself fixing more than one thing, consider splitting
the work into separate PRs instead.

Before committing it's better to run these commands: (requires the LLVM project to be installed)
 ```powershell
git ls-files | Select-String '\.(c|cc|cpp|cxx|h|hh|hpp|hxx|proto)$' | ForEach-Object {
    clang-format -i $_.ToString()
}
```

Install cmake-format with: 
```powershell
python -m pip install --upgrade pip
pip install cmake-format pyyaml
```
Then execute with:
```powershell
Get-ChildItem -Recurse -Filter CMakeLists.txt | ForEach-Object {
    python -m cmakelang.format -i $_.FullName
}
```
