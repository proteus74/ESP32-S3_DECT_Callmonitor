# ESP32-S3 DECT Callmonitor

An ESP32-S3 that joins your DECT phone system as a handset and shows who is calling, without any DECT chip.

The firmware drives the ESP32-S3's own Wi-Fi radio as a software-defined radio (SDR) in the 1.9 GHz DECT band. It
registers to a DECT base station like a normal cordless handset (GAP / CAT-iq), stays reachable, and when a call comes
in it reads the caller's number and name. On a **CrowPanel 3.5"** display board it becomes a desk clock and caller
display:

- a large clock, set automatically from the base's date and time;
- on an incoming call: a ringing bell, the caller's name and number (name from the base or a local phonebook);
- missed calls: a red badge with the count on the clock and a list with date and time;
- a touch menu for settings, the phonebook (on-screen keyboard) and pairing / unpairing;
- a guided pairing assistant on first start.

It cannot take calls: there is no voice path and no encryption. It is a call monitor, not a phone.

Tested against an AVM FRITZ!Box as the base station.

> **Radio regulations:** this firmware transmits in the DECT band (1880–1900 MHz EU) with hardware that is not
> certified for it. It transmits only briefly: to register, to update its location (at start and once a day) and
> while a call for it is ringing. Use it at low power (default `txgain 12`), at short range and only with your own
> base station. You are responsible for complying with your local regulations.

## Features

| Feature | Status |
|---|---|
| Find bases, sync to the beacon, track it, crystal correction | ✅ |
| Register to a base (ACCESS-RIGHTS, key allocation with the PIN, DSAA authentication) | ✅ FRITZ!Box |
| Location registration (LOCATE, TPUI assignment) | ✅ FRITZ!Box |
| Unpair at the base (ACCESS-RIGHTS-TERMINATE) | ✅ FRITZ!Box |
| Detect incoming calls (paging) and answer the page | ✅ FRITZ!Box |
| Caller number and name (CC-SETUP, CC-INFO with CAT-iq caller name) | ✅ FRITZ!Box |
| Ring until the caller hangs up (CC-ALERTING, CC-RELEASE) | ✅ FRITZ!Box |
| Date and time from the base ({FACILITY} <<TIME-DATE>>) | ✅ FRITZ!Box |
| Missed call notification ({FACILITY} <<EVENTS-NOTIFICATION>>) | ✅ FRITZ!Box |
| CrowPanel 3.5" display UI with touch | ✅ |
| Accept a call, voice, encryption (DSC), outgoing calls | ❌ not implemented |

## Hardware

- **Elecrow CrowPanel 3.5"** (ESP32-S3-WROOM-1-N16R8, ILI9488 480×320 on the 16-bit i80 bus, FT6236 touch). Console
  on UART0 through the CH340 USB port (115200 baud). This is the full call monitor.
- or any **ESP32-S3 board** (tested with 16 MB flash). No display: everything goes to the serial console
  (USB-Serial-JTAG).
- The built-in 2.4 GHz antenna is enough for a few metres to the base.

## Build and flash

Requires **ESP-IDF v6.1** (target `esp32s3`). No component manager, no external dependencies.

**CrowPanel 3.5"** (separate build directory `build-crowpanel35/`):

```powershell
tools\build.ps1 -Board crowpanel35 -Port COM9     # build and flash; without -Port: build only
```

```sh
idf.py -B build-crowpanel35 -D SDKCONFIG=build-crowpanel35/sdkconfig \
       -D "SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.defaults.crowpanel35" -p /dev/ttyUSB0 build flash
```

**Board without display:**

```powershell
tools\build.ps1 -Port COM23
```

```sh
idf.py set-target esp32s3      # first time only
idf.py -p /dev/ttyACM0 build flash monitor
```

## First start: pairing

The handset mode starts on its own at every boot.

1. Not paired yet, the display shows **"Pair with your base"**.
2. Start registration on your base. FRITZ!Box: hold the DECT button until the LED flashes, or
   *Telephony → Telephony Devices → Configure New Device → DECT telephone*.
3. The device registers with the base's PIN (default `0000`; *Change* on the screen, or `reg <pin>` on the console).
4. "Paired!", then the clock. Date and time arrive from the base within a few seconds.

To unpair: tap the clock → *Pair with base* → *Unpair*. The base removes the handset, and the pairing assistant
starts again.

## Using the display

- **Clock:** time and date (format selectable). Top right a small link symbol, red with a message while the base is
  out of reach.
- **Incoming call:** a swinging bell in the base's ring cadence, the caller's name and number, the ringing time. If
  the base does not send a name, the local phonebook is used. Back to the clock when the caller hangs up or another
  handset answers.
- **Missed calls:** a call nobody answered (not one taken by another handset) puts a red badge with the count on the
  clock. Tap it for the list: who called, and when. Tap a number that is not in the phonebook to add it.
- **Menu** (tap the clock): *Missed calls*, *Settings* (date format, 12/24-hour time, phonebook), *Pair with base*.

## Serial console

115200 baud, any terminal (`idf.py monitor`), or `tools/dect_cli.py` for scripting:

```
python tools/dect_cli.py -p COM9 -t 30 "v 1" "stat"
```

Handset mode commands (the device starts in this mode; `stop` returns to the shell):

| Command | Function |
|---|---|
| `reg [pin]` | Register (transmits): waits until the base opens registration. |
| `locate` | Location registration (transmits); the base sends date and time afterwards. |
| `unpair` | Remove this handset at the base, then forget the registration. |
| `pb`, `pb add <number> <name>`, `pb del <number>` | Display phonebook. |
| `answer on\|off` | Answer pages and show the caller (default on). `off`: only `RING`, nothing is sent. |
| `hangup` | Reject a ringing call. |
| `time [YYYY-MM-DD HH:MM[:SS]]` | Show or set the clock (normally set by the base). |
| `stat` | Status: base, carrier, slot, beacon statistics, timing. |
| `v <0-2>` | Log detail: 0 calls only, 1 protocol, 2 everything. |
| `txgain <0-17>` | Transmit power step (default 12). |

Shell commands (`dect>`): `scan`, `pscan`, `bursts`, `listen`, `raw` (receiver diagnostics), `gain`, `band eu|us`,
`keys`, `forget`, `ipei`, `pp [rfpi|auto]`, `reset`. An unknown command prints the list.

Typical log of a call:

```
RING: incoming call
CALLER: number 01701234567, name not sent
CALL: ringing until the caller hangs up ('hangup' rejects it)
CALLER: number 01701234567, name "Erika Mustermann" (update)
CALL: ended by the base after 14 s (the caller hung up or another phone answered; release reason 00)
MISSED: 01701234567 "Erika Mustermann" (the base counts 1)
```

## How it works

- **Radio:** `esp_sdr` tunes the ESP32-S3's Wi-Fi PHY to the DECT carriers, captures raw I/Q and transmits GFSK
  bursts through the TX DAC, timed to the base's frame with sub-microsecond accuracy.
- **DECT stack** (`components/dect_phy`): receiver (sync, demodulation, A/B field, CRC), MAC (beacon tails, paging,
  bearer setup), DLC (LAPC class A), NWK on the handset side (`dect_nwk_pt.c`: access rights, DSAA authentication,
  locate, page response, call control, facility).
- **What the FRITZ!Box needs:** the handset announces CAT-iq capabilities in <<TERMINAL-CAPABILITY>>. Only then does
  the base send date and time after LOCATE-ACCEPT, the caller name in CC-INFO, and missed-call notifications.
- **Missed calls:** after an unanswered call the base sends {FACILITY} with <<EVENTS-NOTIFICATION>> (event type 1,
  "missed call", with the count of unread ones), on paging. The device answers the page, reads the event and matches
  it with the call it just saw ringing.

## Project layout

```
├── main/
│   ├── app_main.c        console shell, receiver diagnostics, NVS storage
│   ├── pp_mac.c          handset MAC: search, sync, bearers, paging, call / time / missed-call handling
│   ├── radio_tx.c        GFSK burst generation and timed transmit
│   ├── ui.c              display UI (clock, call, missed calls, menu, phonebook, pairing)
│   ├── lcd_crowpanel35.c ILI9488 driver (esp_lcd i80)
│   └── touch_crowpanel35.c  FT6236 touch driver
├── components/
│   ├── dect_phy/         DECT PHY, MAC, DLC, NWK, DSAA
│   ├── esp_sdr/          ESP32-S3 Wi-Fi radio as SDR
│   └── sdr_os/           timing base, console, OS helpers
├── third_party/esp-sdr/  RX tuning tables
└── tools/                build script, console client, font generator
```

## Credits

This project builds on:

- **[ESP-DECT/esp-dect](https://github.com/ESP-DECT/esp-dect)**: a DECT base station (FP) on the ESP32-S3. This
  repository is its counterpart, a handset (PP). The SDR, PHY and DECT protocol layers come from there.
- **[NoModem](https://github.com/jonathanmuller/NoModem)**: LTE on the ESP32's Wi-Fi radio, the origin of the idea and
  of the SDR layers (`esp_sdr`, `sdr_os`).
- **[ESPARGOS esp-sdr](https://github.com/ESPARGOS/esp-sdr)**: RX tuning tables (`third_party/esp-sdr`).

## Licence

AGPL-3.0-or-later as a whole. `sdr_os` is AGPL-3.0 from NoModem (`LICENSE.NoModem-AGPL`); `esp_sdr` and
`third_party/esp-sdr` are GPL-3.0 (`third_party/esp-sdr/LICENSE`); the other files are GPL-3.0-or-later or
AGPL-3.0-or-later as their SPDX headers say.

FRITZ!Box is a trademark of AVM GmbH. This project is not affiliated with AVM, Elecrow or Espressif.
