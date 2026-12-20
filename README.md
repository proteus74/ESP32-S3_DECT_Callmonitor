# ESP32-S3 DECT-Handgerät (PP) – Testfirmware

Ein ESP32-S3 arbeitet hier als DECT-Mobilteil (PP, *Portable Part*). Die Firmware nutzt das WLAN-Funkteil des
ESP32-S3 als SDR, empfängt das Signal einer DECT-Basis im 1,9-GHz-Band und kann sich an ihr anmelden (Access
Rights und Location Registration nach GAP). Danach bleibt es erreichbar: Ruft jemand an, zeigt die Konsole
Rufnummer und Name des Anrufers. Getestet ist das mit einer FRITZ!Box.

Bedient wird es über Kommandos an der seriellen Konsole, Ergebnisse stehen im Log. Auf dem **CrowPanel 3,5"**
(ESP32-S3 mit Display) läuft es zusätzlich als Uhr: Die Uhrzeit kommt von der Basis, bei einem Anruf zeigt das
Display Name und Rufnummer unter einer schwingenden Glocke (siehe [Display](#display-crowpanel-35)).

Die Firmware ist das Gegenstück zu [ESP-DECT/esp-dect](https://github.com/ESP-DECT/esp-dect): Das Projekt baut
eine Basisstation (FP), dieses hier ein Handgerät. Die PHY- und SDR-Schichten stammen von dort.

> **Achtung, Funkrecht:** Die Firmware sendet im DECT-Band (1880–1900 MHz) mit Hardware, die dafür keine Zulassung
> hat. Sie sendet bei `reg` und `locate`, beim Start und einmal am Tag zur Standortanmeldung (holt die Uhrzeit),
> ohne gespeicherte Anmeldung zur Anmeldung, sobald eine Basis ihren Anmeldemodus öffnet, und bei einem Anruf für
> dieses Gerät, solange er klingelt (abschaltbar mit `answer off`). Nutze sie nur mit kleiner Sendeleistung
> (Standard `txgain 12`) und nur mit der eigenen Basis.

## Stand

| Funktion | Status |
|---|---|
| Basen finden (RFPI, Carrier, Slot, Frequenzversatz) | ✅ |
| Auf die Basis synchronisieren, Beacon verfolgen, Quarzkorrektur | ✅ |
| Systeminfo lesen (Qt: SSI, Carrierliste, Scan-Carrier, Fähigkeiten, „Anmeldung offen“) | ✅ |
| Traffic-Bearer aufbauen (Access Request → Bearer Confirm) | ✅ |
| DLC LAPC Klasse A (Senden und Empfangen, Quittungen, Wiederholungen) | ✅ |
| Anmeldung: ACCESS-RIGHTS mit Schlüsselvergabe (UAK aus PIN), PARK | ✅ an FRITZ!Box getestet |
| Standortanmeldung: LOCATE mit Authentifizierung, TPUI-Zuweisung | ✅ an FRITZ!Box getestet |
| Erreichbar bleiben: Paging mithören, Anruf erkennen (RING) | ✅ an FRITZ!Box getestet |
| Anrufer anzeigen: LCE-PAGE-RESPONSE → CC-SETUP (Rufnummer, Name) | ✅ an FRITZ!Box getestet |
| Klingeln lassen (CC-ALERTING, Anrufer hört Freizeichen) bis er auflegt (CC-RELEASE), Abweisen mit `hangup` | ✅ an FRITZ!Box getestet (`hangup` noch nicht) |
| CC-INFO: Anzeigetext (MULTI-DISPLAY), Klingelsignal (SIGNAL) | ✅ an FRITZ!Box getestet |
| Uhrzeit von der Basis: {FACILITY} <<TIME-DATE>> nach LOCATE-ACCEPT (mit CAT-iq-Terminal-Capability) | ✅ an FRITZ!Box getestet |
| Display CrowPanel 3,5": Uhr, Anrufer mit Glocke | ✅ |
| Anruf annehmen, Verschlüsselung (DSC), Sprache, selbst anrufen | ❌ noch nicht |

## Hardware

- ESP32-S3-Board mit USB (Konsole über USB-Serial-JTAG); getestet mit 16 MB Flash und 8 MB PSRAM
- oder **Elecrow CrowPanel 3,5"** (ESP32-S3-WROOM-1-N16R8, ILI9488 480×320 am 16-Bit-i80-Bus). Die Konsole läuft
  dort über UART0 und den CH340 am USB-Anschluss (115200 Baud).
- Antenne: die eingebaute 2,4-GHz-Antenne reicht über ein paar Meter. Dicht neben der Basis den Empfang leiser
  stellen (siehe `gain`)

## Projektaufbau

```
ESP32_S3_DECT/
├── CMakeLists.txt          Projektdatei (ESP-IDF, MINIMAL_BUILD, ohne Component Manager)
├── sdkconfig.defaults      Funk- und Systemeinstellungen (240 MHz, 1 kHz Tick, PHY-Kalibrierung, Konsole, WDT)
├── sdkconfig.defaults.crowpanel35   Zusatz fürs CrowPanel: Display an, Konsole auf UART0
├── partitions.csv          Partitionstabelle
├── main/
│   ├── app_main.c          Konsole/Shell, Scanner (scan, pscan, bursts, listen, raw), NVS-Speicher, Kommando „pp“
│   ├── pp_mac.c/.h         Handgerät-MAC: Suche, Synchronisation, Bearer-Aufbau, T-MUX, DLC/NWK-Anbindung
│   ├── radio_tx.c/.h       Erzeugt den GFSK-Burst und sendet ihn zeitgenau über die SDR-TX-Session
│   ├── Kconfig.projbuild   Option DECT_PANEL_CROWPANEL_35
│   ├── ui.c/.h             Display-Oberfläche: Uhr, Anrufer, Glocke (eigene Task auf Core 0)
│   ├── ui_none.c           Leere UI für Boards ohne Display
│   ├── ui_fonts.h          Schriften (4 bpp, Latin-1), erzeugt von tools/make-fonts.ps1
│   └── lcd_crowpanel35.c, lcd.h   ILI9488-Treiber (esp_lcd i80, DMA, Hintergrundlicht per LEDC)
├── components/
│   ├── dect_phy/           DECT-Protokollstack
│   │   ├── dect_rx.c         Empfänger: Sync-Suche, Demodulation, A-/B-Feld, CRCs
│   │   ├── dect_gfsk.c       Modulator
│   │   ├── dect_mac.c        A-Feld-Header, Tails (Nt, Qt, Mt), SSI-Parser
│   │   ├── dect_dlc.c        LAPC Klasse A, CS-Segmente, Prüfsumme mit LSIG
│   │   ├── dect_auth.c       DSAA (A11/A12/A21/A22, B1), PIN → AC
│   │   ├── dect_nwk.c        NWK-Hilfen (FP-Seite, aus der Referenz)
│   │   └── dect_nwk_pt.c     NWK der PT-Seite: Access Rights, Key Allocation, Authentifizierung, Locate,
│   │                         Page Response, CC-SETUP (Rufnummer, Name), CC-ALERTING, CC-INFO, CC-RELEASE,
│   │                         TIME-DATE
│   ├── esp_sdr/            ESP32-S3-WLAN-Funkteil als SDR (RX-Spans, TX-DAC, PLL/Fast-Lock, Quarzkorrektur)
│   └── sdr_os/             Zyklenzeitbasis, Konsole, kleine OS-Hilfen
├── third_party/esp-sdr/    Tuning-Tabellen (siehe UPSTREAM.txt)
└── tools/
    ├── dect_cli.py         Sendet Kommandos an die Konsole und gibt die Ausgabe aus (pyserial)
    ├── build.ps1           Baut (und flasht) eine Board-Variante
    └── make-fonts.ps1      Erzeugt main/ui_fonts.h aus Windows-Schriften (Segoe UI)
```

Die NVS-Partition (Namespace `dectpp`) speichert die Anmeldung und die eigene Kennung:

- `ipui`: eigene IPUI (Typ N, 5 Byte). Fehlt sie, wird sie aus der MAC-Adresse gebildet (EMC `1dec`).
- `reg`: RFPI der Basis, UAK, PARK, Location Area und TPUI.

## Build und Flash

Voraussetzung: ESP-IDF **v6.1** (Ziel `esp32s3`).

**Linux/macOS**

```sh
. $IDF_PATH/export.sh
idf.py set-target esp32s3        # nur beim ersten Mal
idf.py -p /dev/ttyACM0 build flash monitor
```

**Windows (PowerShell)**

```powershell
. C:\Espressif\tools\Microsoft.v6.1.PowerShell_profile.ps1
python "$env:IDF_PATH\tools\idf.py" -p COM23 build flash
```

`sdkconfig` entsteht beim ersten Build aus `sdkconfig.defaults`. Hast du dort etwas geändert, `sdkconfig` löschen
und neu bauen.

**CrowPanel 3,5"** (eigenes Build-Verzeichnis `build-crowpanel35/` mit eigener `sdkconfig`):

```powershell
tools\build.ps1 -Board crowpanel35 -Port COM9     # bauen und flashen; ohne -Port nur bauen
tools\build.ps1 -Port COM23                        # Board ohne Display, wie oben
```

Unter Linux/macOS dasselbe von Hand:

```sh
idf.py -B build-crowpanel35 -D SDKCONFIG=build-crowpanel35/sdkconfig \
       -D "SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.defaults.crowpanel35" -p /dev/ttyUSB0 build flash
```

Nach dem Start meldet die Konsole:

```
dect_pp (DECT handset test firmware)
dect_pp: ready. 'scan' lists the bases in range, 'pp' starts the handset, 'help' for commands.
dect>
```

Der Handgerät-Modus startet sofort von selbst (wie `pp`), `stop` führt zur Shell. Ist eine Anmeldung gespeichert,
meldet sich das Gerät per LOCATE an der Basis an (sie schickt dabei Datum und Uhrzeit). Ist keine gespeichert,
nimmt es die stärkste Basis und meldet sich an (PIN `0000`), sobald sie ihren Anmeldemodus öffnet; schlägt das
fehl, versucht es es nach 10 s wieder. Zum Neuanmelden: `stop`, `forget`, `reset`, dann an der Basis den
Anmeldemodus starten.

```
dect_pp: registered to RFPI 0295d9b948: handset mode starts ('stop' leaves it)
pp: handset IPUI 01dec129d4, tx gain 12, P32 wave 948 us; stored registration: yes
pp: waiting for calls: RING and the caller show here ('v 1' shows the protocol)
search: pass 0, looking for the base
lock: base RFPI 0295d9b948 on carrier 3 (1892160 kHz), 39 dB, cfo -25.4 kHz
```

## Konsole bedienen

Jedes Terminal mit 115200 Baud funktioniert, z. B. `idf.py monitor`. Einfacher zum Skripten ist
`tools/dect_cli.py` (braucht `pip install pyserial`):

```
python tools/dect_cli.py -p COM23 [-t Sekunden] [-u Regex] Kommando|@N ...
```

- Jedes Argument ist ein Konsolenkommando. `@N` wartet N Sekunden, die Ausgabe läuft dabei weiter.
- `-t`: so lange nach dem letzten Kommando weiterlesen (Standard 5 s).
- `-u`: früher aufhören, sobald eine Zeile auf den Regex passt.
- Das Skript setzt DTR/RTS nicht, das Board startet beim Verbinden also nicht neu.

Beispiel: `python tools/dect_cli.py -p COM23 -t 40 "gain 50" "scan 20"`

Ein unbekanntes Kommando (z. B. `help`) gibt die Kommandoliste aus.

## Kommandos an der Shell (`dect>`)

### Empfang und Diagnose

| Kommando | Funktion |
|---|---|
| `scan [captures]` | Sucht auf allen Carriern nach DECT-Basen (Standard 20 lückenlose 2,88-ms-Aufnahmen pro Carrier). Gibt pro Carrier Sync-Treffer und gültige FP-A-Felder aus, danach pro Basis RFPI, Carrier, Slot, Pakete, Pegel, Frequenzversatz und I/Q-Lage. |
| `pscan [rounds]` | Misst nur die Energie, ohne zu decodieren: pro Carrier Rauschboden und stärkstes 52-µs-Stück über alle Slots (5 Spans je Runde, Standard 2). `CLIPPING` heißt, dass der Empfänger übersteuert. Zeigt, ob überhaupt etwas sendet. |
| `bursts <carrier> [spans]` | Analysiert die Bursts auf einem Carrier (Standard 10 Spans): Lage im 10-ms-Rahmen, Länge, Pegel, mittlere Frequenz und Streuung. Ein DECT-Burst ist ≈ 368 µs lang (kurz ≈ 83 µs), kommt alle 10 ms an derselben Stelle und liegt bei ≈ −2000 kHz (LO 2 MHz über dem Carrier). `(cut)` heißt, dass der Burst am Rand der Aufnahme abgeschnitten ist. |
| `listen <carrier> [captures]` | Gibt jedes empfangene Paket auf einem Carrier aus: FP/PP, CRC, Rahmenphase/Slot, Pegel, Frequenzversatz, Korrelation, B-Feld und decodiertes A-Feld. |
| `raw <carrier>` | Rohleistungsprofil einer Aufnahme (pro 120 µs), DC-Anteil und Spitzenwert (Vollaussteuerung 511). |
| `xtal` | Stellt die Quarzkorrektur nach der stärksten Basis aus dem letzten `scan` ein (braucht mindestens 5 Pakete). |
| `authtest` | Selbsttest der DSAA-Algorithmen gegen EN 300 175-7, Anhang K. |

### Einstellungen

| Kommando | Funktion |
|---|---|
| `gain <n>` | RX-Verstärkung, 0 … 63; `-1` = AGC. Standard 50 (passt bis wenige Meter von der Basis). **Dicht an der Basis (< 1 m) 40–50**, sonst übersteuert der Empfänger und der Decoder findet nichts; für weit entfernte Basen `gain 63`. |
| `txgain <0-17>` | Sendeleistungsstufe für das nächste `pp`. Standard 12 (bei 8 nahm die FRITZ!Box nur etwa jeden zweiten Access Request an). |
| `ppb <n>` | Quarzkorrektur in ppb, von Hand. `pp` stellt sie nach 100 Beacons selbst ein. |
| `band eu\|us` | Frequenzband: EU (10 Carrier, 1881,792–1897,344 MHz) oder US/DECT 6.0. |
| `iq auto\|normal\|swapped` | I/Q-Lage. Standard `normal` (am S3 gemessen). |
| `reset` | Neustart. |

### Kennung und gespeicherte Anmeldung

| Kommando | Funktion |
|---|---|
| `keys` | Zeigt die eigene IPUI/IPEI und die gespeicherte Anmeldung (RFPI, PARK, TPUI, UAK). |
| `forget` | Löscht die gespeicherte Anmeldung. Die Basis kennt das Gerät weiterhin; dort löschst du es separat. |
| `ipei <10 Hex-Ziffern>` | Setzt eine eigene IPEI (EMC + PSN) statt der aus der MAC-Adresse abgeleiteten. Gilt ab dem nächsten `pp`. |

### Handgerät-Modus

| Kommando | Funktion |
|---|---|
| `pp` | Startet den Handgerät-Modus mit der Basis, an der das Gerät angemeldet ist, sonst mit der stärksten Basis. |
| `pp auto` | Nimmt immer die stärkste Basis. |
| `pp <rfpi>` | Nimmt die Basis mit dieser RFPI (10 Hex-Ziffern, z. B. `pp 0295d9b948`). |
| `pp <rfpi\|auto> <txgain>` | Wie oben, mit eigener Sendeleistung. |

`pp` sucht die Basis, synchronisiert sich auf ihren Beacon und verfolgt ihn. Die Konsole nimmt dann die
folgenden Kommandos an; `stop` kehrt zur Shell zurück.

| Kommando im `pp`-Modus | Funktion |
|---|---|
| `reg [pin] [ies=<hex>]` | **Anmeldung (sendet!).** Wartet, bis die Basis „registration OPEN“ meldet, baut dann einen Bearer auf und durchläuft ACCESS-RIGHTS → KEY-ALLOCATE → AUTHENTICATION → ACCESS-RIGHTS-ACCEPT und danach automatisch LOCATE. Die PIN ist meist `0000`. ACCESS-RIGHTS-REQUEST und LOCATE-REQUEST tragen eine <<TERMINAL-CAPABILITY>> (GAP, NG-DECT Teil 3: `6309149502000000000086`); `ies=<hex>` ersetzt sie durch eigene Informationselemente (`ies=` leer: keine). |
| `locate [a\|a0\|d]` | **Standortanmeldung (sendet!)** mit der gespeicherten Anmeldung; die Basis prüft dabei den UAK. Kennung zum Testen: `a` zugewiesene TPUI als PMID mit LSIG daraus (so antwortet das Gerät auf Anrufe), `a0` dieselbe mit LSIG 0, `d` Default-PMID (Standard). |
| `answer on\|off` | Auf Anrufe antworten und den Anrufer anzeigen (Standard `on`). Bei `off` erscheint nur `RING`, das Gerät sendet nicht. |
| `hangup` | Klingelt ein Anruf: abweisen (`CC-RELEASE`). Sonst: laufenden Bearer abbauen. |
| `time [YYYY-MM-DD HH:MM[:SS]]` | Zeigt die Uhr bzw. stellt sie von Hand. Normal stellt sie sich selbst: Die Basis schickt Datum und Uhrzeit nach jeder Standortanmeldung (beim Start und einmal am Tag), das Log zeigt dann `TIME: …`. |
| `stat` | Status: Zustand, RFPI/Carrier/Slot/Rahmennummer, Anmeldung offen/zu, Beacons ok/verpasst, Pegel, Frequenzversatz, Timingfehler, Takt gegenüber der Basis, Scan-Prüfung, TX-Statistik, gesehene Pages nach Länge. Ab `v 1` alle 10 s von selbst. |
| `v <0-2>` | Log-Detail: 0 (Standard) nur Lock, RING, Anrufer und Ergebnisse von `reg`/`locate`; 1 Protokoll (Pages, Bearer, DLC-Frames, NWK-Nachrichten, Statistik alle 10 s, erneutes Einrasten); 2 alles (auch jeder Beacon). |
| `txgain <0-17>` | Sendeleistung sofort ändern. |
| `txadv <cycles>` | Sendet früher, in CPU-Zyklen (240 = 1 µs). Standard 480. |
| `slot <0-11\|-1>` | Bevorzugtes Slotpaar k/k+12 für den Bearer; `-1` = automatisch. |
| `stop` | Handgerät-Modus beenden. |

Läuft der Bearer, endet er von selbst: 1,5 s nach dem Ende der Prozedur, nach spätestens 30 s, wenn die Basis
ihn freigibt oder nach 50 verpassten Paketen. Danach steht im Log eine Zeile `RESULT: …`. Eine erfolgreiche
Anmeldung wird sofort in den Flash geschrieben.

## Beispiel: Anmeldung an der FRITZ!Box

**1. Basis finden.** Das Board steht nah an der FRITZ!Box, daher Gain 50 (Ausgabe beispielhaft):

```
dect> gain 50
dect> scan 20
scan: EU band, 20 captures of 2.88 ms per carrier, gain 50
  ...
scan: 1 base(s)
  RFPI 0295d9b948  carrier 5  slot 4  pkts 12  power 37.0 dB  cfo -34.4 kHz (-18.21 ppm)  iq normal
```

Ohne Mobilteil sendet die FRITZ!Box oft nur im Anmeldemodus. Findet `scan` nichts, prüfst du mit `pscan`, ob
überhaupt etwas sendet. Zeigt es `CLIPPING`, den Gain senken.

**2. Handgerät starten und Anmeldung vormerken.** `reg` darfst du schon jetzt eingeben; es wartet, bis die Basis
die Anmeldung freigibt:

```
dect> pp 0295d9b948
dect> v 1
> reg 0000
reg: queued (PIN 0000, 0 extra IE octets), starts once locked to the base
lock: base RFPI 0295d9b948 on carrier 6 (1886976 kHz), 38 dB, cfo -32.8 kHz
f61 qt: SSI slot 8 carrier 6 pscn 3 rfcars 3ff (10 carriers) nr 0 txs 0
f107 xtal: cfo -31.6 kHz -> crystal correction 0 -> 16760 ppb (0)
```

Oder als Einzeiler, der bis zum Ergebnis läuft (höchstens 5 min):

```
python tools/dect_cli.py -p COM23 -t 300 -u "RESULT:" "gain 50" "pp 0295d9b948" "v 1" "reg 0000"
```

**3. FRITZ!Box in den Anmeldemodus bringen:** an der Box die DECT-Taste lang drücken oder in der
Oberfläche *Telefonie → Telefoniegeräte → Neues Gerät einrichten → DECT-Telefon*. Das Fenster ist nur kurz offen.
Sobald die Basis es meldet, beginnt die Anmeldung:

```
f125 qt: base capabilities fp 84990 hl ce08: registration OPEN, GAP, cipher
f125 setup: access rights (registration), slot pair 2/14 on carrier 6, PMID e29d4, registration OPEN
f136 setup: BEARER CONFIRMED (attempt 1, scan phase +0)
f136 nwk -> ACCESS-RIGHTS-REQUEST 0544050780a801dec129d40a03014800
f136 dlc -> frame 910001b7b5                       (leerer I-Frame mit NLF: baut die Verbindung auf)
f140 dlc <- frame 91210154f7                       (RR der Basis)
f166 nwk <- KEY-ALLOCATE alloc 01 88
f166 nwk -> AUTHENTICATION-REQUEST (RES1) ...
f188 nwk <- AUTHENTICATION-REPLY res2 6a0f3c6c MATCHES (expected 6a0f3c6c)
f188 nwk: key allocation done, UAK 946d0aad...
f200 nwk <- ACCESS-RIGHTS-ACCEPT ...
f200 nwk: REGISTERED, PARK a0a50295d9b948, with a UAK
f200 nwk -> LOCATE-REQUEST ...
f230 nwk <- AUTHENTICATION-REQUEST auth 01 18 18
f230 nwk -> AUTHENTICATION-REPLY 85410d0420118104
f248 nwk <- LOCATE-ACCEPT 85550505a094001101070164
f248 nwk: assigned TPUI a094001101
f248 nwk: LOCATED (location registration done)
f269 qt: base capabilities fp 84990 hl ce00: registration closed, GAP, cipher
f407 bearer: released after 271 frames; ... I-frames out 6 retx 0; nwk rx 5 tx 5 unknown 0, state: done
RESULT: registration: registered YES, located YES
keys: registration saved to flash
```

**4. Prüfen:**

```
> stop
dect> keys
keys: our IPUI 01dec129d4 (IPEI: EMC 1dec, PSN 129d4)
keys: registered to RFPI 0295d9b948, PARK a0a50295d9b948, TPUI a094001101, UAK 946d0aad...
```

Die FRITZ!Box listet jetzt unter *Telefonie → Telefoniegeräte* ein neues DECT-Mobilteil. Ab jetzt startet das
Board nach jedem Einschalten selbst im Handgerät-Modus und wartet auf Anrufe (nächster Abschnitt).

**Neu anmelden:** das Mobilteil in der FRITZ!Box löschen, dann `forget` und das Ganze von vorn.

## Anrufe: Wer ruft an?

Im Handgerät-Modus hört das Board den Beacon der Basis mit. Kommt ein Anruf für dieses Mobilteil, ruft die Basis es
über Paging (kurze Page mit der zugewiesenen TPUI). Das Board antwortet darauf:

1. Bearer aufbauen, mit der zugewiesenen TPUI als PMID (LSIG aus der TPUI).
2. `LCE-PAGE-RESPONSE` (IPUI + PARK) gleich im ersten LAPC-I-Frame senden.
3. Die Basis schickt `CC-SETUP` mit Rufnummer und Name des Anrufers.
4. Das Board gibt beides aus und antwortet mit `CC-ALERTING`: Das Mobilteil „klingelt“, der Anrufer hört das
   Freizeichen. Der Bearer bleibt stehen (höchstens 5 min).
5. Legt der Anrufer auf (oder nimmt ein anderes Telefon ab), schickt die Basis `CC-RELEASE`. Das Board bestätigt mit
   `CC-RELEASE-COM` und meldet das Ende. `hangup` weist den klingelnden Anruf selbst ab (`CC-RELEASE`).

Bis zur Anzeige des Anrufers vergeht etwa eine Sekunde. Die Konsole zeigt im Standard (`v 0`):

```
RING: incoming call
CALLER: number 01701234567, name "Erika Mustermann"
CALL: ringing until the caller hangs up ('hangup' rejects it)
DISPLAY: FB | Erika Mustermann | 01701234567
CALL: ended by the base after 14 s (the caller hung up or another phone answered; release reason 00)
```

`DISPLAY:` ist der Text, den die Basis dem Mobilteil zum Anzeigen schickt (`CC-INFO` mit `<<MULTI-DISPLAY>>`).
Zeilenumbrüche stehen als ` | `, Steuerzeichen (Anzeige löschen, Cursor) fallen weg. Er erscheint, sobald er sich
ändert.

- Unterdrückte Rufnummer (CLIR): `number withheld`.
- Ohne Rufnummer oder Name: `not sent`.
- Umlaute im Namen kommen als UTF-8 heraus.
- Scheitert die Antwort, versucht das Board es erneut: bei jeder neuen Page und bis zu dreimal innerhalb von 10 s
  nach der letzten (die FRITZ!Box ruft nach einer gescheiterten Antwort nicht immer wieder, etwa wenn sie
  zwischendurch ihren Beacon verlegt hat). Klappt nichts, kommt `RING: ended, caller not received (…)`.

Annehmen kann das Board den Anruf nicht (keine Verschlüsselung, keine Sprache). Mit `answer off` zeigt es nur
`RING` und sendet nichts.

Mit `v 1` siehst du den Ablauf im Detail:

```
f18624 page: answering (try 1, assigned PMID, LSIG from it)
f18634 setup: BEARER CONFIRMED (attempt 1, scan phase +0)
f18634 bearer: PMID 01101, LSIG 1101 (assigned PMID, LSIG from it), first I-frame with the message
f18634 nwk -> LCE-PAGE-RESPONSE 0071050780a801dec129d40607a0a50295d9b948
f18647 dlc <- frame 91210145f6
f18671 nwk <- CC-SETUP ti 0 0305050780a801dec129d40607a0a50295d9b948e080e44f6c0d0180…
f18671 nwk -> CC-ALERTING (ringing) 8301
f18693 nwk <- AUTHENTICATION-REQUEST auth 01 18 18
f18693 nwk -> AUTHENTICATION-REPLY 85410d04…
f18699 nwk <- CC-INFO 037be448
f18699 nwk: signal 48: alerting on, continuous
f18721 nwk <- CC-INFO 037b28210c0a0a46420a0d…
f18721 nwk: display "FB | Erika Mustermann | 01701234567"
f18729 nwk <- CIPHER-REQUEST 054c19028198
f18729 nwk -> CIPHER-REJECT (no cipher implemented) 854f
f19381 nwk <- CC-RELEASE 034de200                            (Anrufer hat aufgelegt, release reason 00)
f19381 nwk -> CC-RELEASE-COM 835a
```

Während des Klingelns authentifiziert die FRITZ!Box das Mobilteil (mit dem UAK) und will verschlüsseln. Die Firmware
lehnt die Verschlüsselung ab; die Box klingelt trotzdem weiter. Den Klingeltakt gibt die Box per `<<SIGNAL>>` vor:
`48` (alerting on, continuous) und `4f` (alerting off) im Wechsel, etwa 1 s an, 4 s aus.

Was die FRITZ!Box verlangt (gemessen):

- Kennung: Nach der TPUI-Zuweisung zählt nur die TPUI als PMID mit LSIG = deren untere 16 Bit. Mit der Default-PMID
  quittiert die Box zwar, ordnet die Verbindung aber nicht dem Anruf zu; mit LSIG 0 verwirft sie die Frames.
- `LCE-PAGE-RESPONSE` muss im ersten (NLF-)I-Frame stehen. Ein leerer erster I-Frame wie bei der Anmeldung lässt
  die Box die Verbindung abbauen.
- Im Rahmen des Bearer Confirm kein CS-Segment senden, die Box verwirft es dort.

## Uhrzeit von der Basis

Nach TS 102 527-3 (CAT-iq 2.0), Abschnitt 7.4.2, schickt die Basis Datum und Uhrzeit in einem `{FACILITY}` (CISS) mit
`<<TIME-DATE>>`. Die FRITZ!Box tut das direkt nach `LOCATE-ACCEPT`, aber nur, wenn das Mobilteil im
`LOCATE-REQUEST` per `<<TERMINAL-CAPABILITY>>` NG-DECT Teil 3 angibt (ohne kam nichts):

```
nwk -> LOCATE-REQUEST 0554…0701646309149502000000000086
nwk <- LOCATE-ACCEPT 85550505a094001103070164
nwk <- FACILITY 64622308c026122017432604
nwk: time/date 2026-12-20 17:43:26, zone +60 min
TIME: 2026-12-20 17:43:26 (from the base)
```

`23 08 c0 26 12 20 17 43 26 04`: Uhrzeit und Datum (`c0`), alles BCD, Zeitzone in Viertelstunden (`04` = +1 h).
Die Uhrzeit ist schon Ortszeit; die Firmware stellt damit die Systemuhr. Weil der Quarz des ESP32 driftet, meldet
sie sich einmal am Tag neu an (LOCATE) und holt die Zeit erneut.

## Display (CrowPanel 3,5")

- **Ruhe:** große Uhr (HH:MM), darunter Wochentag und Datum, unten eine Statuszeile („Suche die Basis …“,
  „Verbunden mit der Basis“, „Basis in Anmeldemodus bringen (PIN 0000)“, „Angemeldet an der Basis“). Bis die
  Basis die Uhrzeit geschickt hat, steht dort `--:--`.
- **Anruf:** sobald der `CC-SETUP` da ist: Name (falls übertragen) und Rufnummer, „Rufnummer unterdrückt“ oder
  „Unbekannt“; darüber eine goldene Glocke, die im Takt der Basis schwingt (`<<SIGNAL>>` alerting on) und in den
  Pausen still steht; unten die Klingeldauer.
- **Aufgelegt:** Die Basis gibt den Anruf frei (`CC-RELEASE`), das Display zeigt wieder die Uhr.

Umlaute in Namen kommen an (die Basis sendet Latin-1, die Firmware wandelt nach UTF-8 und fürs Display zurück).
Zu lange Namen werden kleiner gesetzt und notfalls mit „…“ gekürzt.

Speicher: Der Empfänger braucht einen zusammenhängenden Block von 47 KB internem RAM. Das Display rendert daher
direkt in den DMA-Puffer des Treibers und zeichnet die Glocke ohne Bitmap; die UI-Task startet erst nach dem Funkteil.
PSRAM bleibt aus.

Schriften neu erzeugen (Windows, System.Drawing): `tools\make-fonts.ps1` → `main/ui_fonts.h`.

## Fehlersuche

| Symptom | Ursache / Abhilfe |
|---|---|
| `scan` findet nichts, `pscan` zeigt `CLIPPING` oder ≈ +38 dB auf vielen Carriern | Empfänger übersteuert, die Basis ist zu nah: `gain 40` … `50`. |
| `scan` findet nichts, `pscan` zeigt nur ≈ +2 dB | Basis sendet nicht. Ohne angemeldetes Mobilteil sendet die FRITZ!Box oft nur im Anmeldemodus. |
| Es wird eine andere Basis gefunden (Nachbar) | `pp <rfpi>` mit der RFPI der eigenen Basis. |
| `registration closed` | Anmeldemodus an der Basis (wieder) starten; `reg` wartet darauf. |
| `no bearer confirm from the base` | Zu weit weg oder Timing: `txgain` leicht erhöhen, `slot <k>` probieren, `txadv` anpassen. |
| Bearer steht, aber `frames in 0` und die Basis gibt nach ~3 s frei | Basis hat den LAPC-Frame verworfen. Prüfen, ob der erste Frame `91 00 01 …` lautet (leerer I-Frame mit NLF). |
| `beacons ok` niedrig in `stat` | Gain anpassen, Board näher an die Basis; die Quarzkorrektur greift erst nach 100 Beacons. |
| Anruf, aber kein `RING` | Läuft `pp` und ist die Basis eingerastet (`stat`)? Ist die Anmeldung noch gültig (`locate a` → `located YES`)? |
| Display zeigt `--:--` | Die Basis hat (noch) keine Uhrzeit geschickt: `v 1`, `locate a`, auf `FACILITY` achten; notfalls `time 2026-12-20 17:45`. |
| `start failed (-12)` | Kein Speicherblock für den Empfänger frei (die Meldung nennt den größten). Statische Puffer im internen RAM sparen. |
| `RING`, dann `caller not received` | Mit `v 1` nachsehen: `no bearer confirm` → `txgain` erhöhen bzw. Board umstellen; Bearer steht, aber kein `CC-SETUP` → Kennung prüfen (`locate a`). |

## Lizenz und Herkunft

Die Schichten `esp_sdr`, `sdr_os` und `dect_phy` sowie `radio_tx` stammen aus
[ESP-DECT/esp-dect](https://github.com/ESP-DECT/esp-dect) und NoModem/ESPARGOS (siehe `LICENSE.NoModem-AGPL`,
`third_party/esp-sdr/LICENSE`, `UPSTREAM.txt` und die SPDX-Header der Dateien). Für eigene Änderungen und
Weitergabe gelten diese Lizenzen (AGPL-3.0 bzw. GPL-3.0).

Neu oder geändert gegenüber dem Original: `main/pp_mac.c`, `main/app_main.c` (Handgerät-Shell, `pscan`, `bursts`),
`components/dect_phy/dect_nwk_pt.c`, die PT-Betriebsart in `dect_dlc.c` (Verbindungsaufbau mit leerem NLF-I-Frame
oder mit der ersten Nachricht darin) und die korrigierte Bitlage der Qt-SSI in `dect_mac.c` (EN 300 175-3).
