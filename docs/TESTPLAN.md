# Prüfliste – LPC1115-Emulator auf RP2350

Strukturierte Test-Checkliste zum Verifizieren **aller** Emulator-Funktionen
auf echter Hardware (Pi Pico 2 / RP2350). Abhaken, was funktioniert; Notizen
in die letzte Spalte.

> **Stand (2026-11):** Auf Hardware getestet ist der KNX-Kernpfad auf dem
> **Selfbus IO-8x fused** mit **RP2354A (Stepping A2)**: Selfbus-Bootloader
> per XMODEM hochgeladen, MSA-App mit dem Selfbus-Updater über den KNX-Bus
> geflasht und mit SB-Project parametrisiert; Parameter überleben einen
> Reset, der I²C-Sensor der MSA läuft über die Bridge. Die damit abgedeckten Punkte
> sind unten mit „IO-8x“ abgehakt. Alles andere ist build-/statisch
> verifiziert, aber nicht auf Hardware getestet. Der **virtuelle NCN5130**
> ist weiterhin **ungetestet** (Abschnitt N).

**Voraussetzungen / Material**

- Pi Pico 2 (RP2350A) mit aufgespieltem `build/emulator.uf2`.
- Terminalprogramm (Tera Term / PuTTY / `picocom`), 115200 8N1 für die CLI.
- USB-TTL-Adapter für die emulierte LPC-uart0 (Default GP0=TX/GP1=RX),
  eingestellt auf **19200 8N1** (für die Selbsttests).
- LED + Vorwiderstand, ein paar Jumperkabel, ggf. Poti für den ADC-Test.
- Selbsttest-HEX aus [../test/selftest](../test/selftest) gebaut.
- Optional: KNX-/SWD-Hardware für die fortgeschrittenen Abschnitte.

Legende: ⬜ offen · ✅ ok · ❌ Fehler

---

## A — Inbetriebnahme & USB

| # | Test | Schritte | Erwartung | Status |
|---|------|----------|-----------|:------:|
| A1 | UF2-Flash | Board im BOOTSEL anstecken, `emulator.uf2` kopieren | Board re-enumeriert | ⬜ |
| A2 | CDC-Ports | Geräte-Manager / `ls /dev/ttyACM*` | bis zu 4 serielle Ports (CLI, GDB, Serial-Adapter, ISP) je nach `*_enable`, Default alle 4 | ⬜ |
| A3 | MSC-Volume | Datei-Explorer | Laufwerk `LPC1115EMU` (FAT12) mit `HELP.HTM` + `CONFIG.INI` sichtbar | ⬜ |
| A4 | CLI-Prompt | Terminal an CLI-CDC, Enter | `emu>`-Prompt | ⬜ |
| A5 | Status-LED | ohne geladene Firmware | Onboard-LED (GP25) ~1 Hz Heartbeat | ⬜ |

## B — CLI-Grundfunktionen

| # | Test | Schritte | Erwartung | Status |
|---|------|----------|-----------|:------:|
| B1 | Hilfe | `help` | Befehlsliste inkl. `xmodem`, `erase`, `cfg …` | ⬜ |
| B2 | Version | `version` | `LPC1115-Emu  RP2350  SDK=2.2.0` | ⬜ |
| B3 | Status | `status` (oder `stats`) | Zustand, Zähler, GDB-Status, `USB-CDC:`-Zuordnung, `PIO used:` | ⬜ |
| B5 | HELP.HTM | `HELP.HTM` vom Laufwerk im Browser öffnen | Kurzanleitung wird angezeigt | ⬜ |
| B6 | CONFIG.INI-Referenz | `CONFIG.INI` vom Laufwerk öffnen | aktive Zeilen = aktueller Zustand (inkl. `pin.*`), Optionen auskommentiert | ⬜ |
| B4 | Reset | `reset` | Neustart, erneuter Prompt | ⬜ |

## C — Firmware-Upload (alle Wege)

| # | Test | Schritte | Erwartung | Status |
|---|------|----------|-----------|:------:|
| C1 | USB-MSC | `t1_blink.hex` als `BOOT.HEX` aufs Volume, auswerfen | LED an GP9 blinkt (Autostart); HEX verschwindet danach vom Laufwerk | ⬜ |
| C2 | CLI-Upload (Prüfsumme) | `upload`, dann `.hex` per XMODEM (Checksum-Modus) senden | `[upload] ok …` | ⬜ |
| C3 | `info` | nach C2 `info` | Reset-Vektor/Stack/Size plausibel | ⬜ |
| C4 | XMODEM-1K | `upload`, dann `.hex` per XMODEM-1K senden (Tera Term/`sx -k`) | `[upload] ok …` | ⬜ |
| C5 | GDB-Load | `arm-none-eabi-gdb`, `target extended-remote <GDB-CDC>`, `load` | Übertragung ohne Fehler | ⬜ |
| C6 | Run/Halt | `run` … `halt` … `run` | State wechselt Running/Halted (LED) | ⬜ |

## D — Konfiguration & Pinmap

| # | Test | Schritte | Erwartung | Status |
|---|------|----------|-----------|:------:|
| D1 | Pinmap zeigen | `pinmap show` | Tabelle LPC-Pin → RP-GPIO | ⬜ |
| D2 | Wert setzen | `cfg set isp_baud 57600`, `cfg get isp_baud`, `isp` | Wert zurückgelesen und live wirksam | ⬜ |
| D3 | Persistenz | `cfg save`, `reboot`, `cfg get isp_baud` | Wert überlebt Neustart | ⬜ |
| D3b | Unbekannter Key | `cfg set foo 1` | `err: unbekannter Schluessel` | ⬜ |
| D4 | CONFIG.INI | `CONFIG.INI` mit `pin.0_7=25` aufs Volume, auswerfen, `pinmap show` | Mapping übernommen | ⬜ |
| D5 | Pinmap-Reset | `pinmap reset`, `pinmap show` | Pinmap leer (keine Default-Belegung) | ⬜ |

## E — Peripherie mit Selbsttest-Firmware

Jeweils HEX laden (Weg aus Abschnitt C) und `run`.

| # | Test | HEX | Erwartung | Status |
|---|------|-----|-----------|:------:|
| E1 | GPIO-Ausgang | `t1_blink.hex` | LED an GP9 blinkt ~2 Hz | ⬜ |
| E2 | UART TX/RX | `t2_uart_echo.hex` | Begrüßung + Echo (Großbuchst.) auf uart0 @19200 | ⬜ |
| E3 | Timer-IRQ + NVIC | `t3_timer_irq.hex` | GP9 1 Hz, `tick=N` zählt hoch | ⬜ |
| E4 | ADC | `t4_adc_uart.hex` (+ `cfg set adc_bridge_en 1`, `cfg save`, `reset`) | `adc0=NNN` folgt Spannung an GP26 | ⬜ |
| E5 | GPIO-Eingang | `t5_gpio_input.hex` | GP3-Pegel erscheint auf GP9, `in=0/1` | ⬜ |
| E6 | IAP/Flash | `t6_iap_flash.hex` | `IAP ok` + `VERIFY ok` | ⬜ |
| E7 | IAP-Persistenz | nach E6 `reset` (NICHT neu laden), `run` | Inhalt bleibt, `VERIFY ok` | ⬜ |

## F — Weitere Peripherie (eigene Firmware / Realapps)

| # | Test | Vorgehen | Erwartung | Status |
|---|------|----------|-----------|:------:|
| F1 | SSP/SPI-Loopback | SSP0 ohne Bridge/NCN5130 senden, RX lesen | RX == TX (Loopback-Modell) | ⬜ |
| F2 | I²C-Bridge | `i2c on <inst 0\|1> <sda> <scl> [hz]`, `reset`, echten Slave anschließen | Slave antwortet (ACK/Daten) | ✅ (IO-8x, 2026-11), MSA mit Sensor |
| F3 | WWDT-Reset | Firmware mit WDT ohne Feed | Guest-Reset (LED), RP2350 bleibt aktiv | ⬜ |
| F4 | GPIO-IRQ | Firmware mit `attachInterrupt` (PIOINTn), Flanke an gemapptem GPIO | PIOINTn_IRQHandler feuert | ⬜ |
| F4b | Start-Logik | STARTERP0/APRP0 fuer PIO0_x setzen, Flanke anlegen | IRQ 0..11 feuert, STARTSRP0 gesetzt | ⬜ |
| F5 | WFI-Wakeup | `cfg set wfi_pin_wakeup on`, Firmware mit `__WFI()` | Pin-Flanke weckt Guest (opt-in) | ⬜ |
| F6 | BOD | Firmware setzt `BODRSTENA` | echte RP2350-POWMAN-BOD aktiv | ⬜ |

## G — Debugging

| # | Test | Schritte | Erwartung | Status |
|---|------|----------|-----------|:------:|
| G1 | GDB-Stub aktiv | `gdb on`, `status` | `GDB=on` | ⬜ |
| G2 | GDB verbinden | `gdb` an die GDB-CDC, `target extended-remote …` | Verbindung steht | ⬜ |
| G3 | Halt/Register | `monitor`/`Ctrl-C`, `info registers` | r0-r15/xPSR plausibel | ⬜ |
| G4 | Breakpoint | `b main`/`b <addr>`, `c` | hält am Breakpoint | ⬜ |
| G5 | Single-Step | `si` / `s` | genau ein Schritt | ⬜ |
| G6 | Speicher | `x/16xb 0x10000000` | RAM-Dump | ⬜ |
| G7 | SWD-Target | `swd start 14 15`, OpenOCD `lpc11xx.cfg` | DPIDR `0x0BB11477`, AHB-AP `0x04770031` | ⬜ |
| G8 | SWD-Mem | OpenOCD `mdw 0x10000000` | liest Guest-RAM | ⬜ |

| G9 | GDB mit ELF | `gdb on`, `arm-none-eabi-gdb fw.elf`, `target remote <gdb-port>` | Halt, `bt` mit Symbolen, LPC-Adressen | ⬜ |
| G10 | Breakpoint | `break <zeile>`, `continue` (2×), `set var …`, `detach` | Treffer, Variable geschrieben, Gast läuft weiter | ⬜ |

## H — Serielle Schnittstellen (`cdc` / `uart`)

| # | Test | Schritte | Erwartung | Status |
|---|------|----------|-----------|:------:|
| H1 | Konverter starten | `cdc start 4 5` | `ok`, `cdc status` zeigt `active TX=GP4 RX=GP5` | ⬜ |
| H2 | Durchgriff | GP4/GP5 an externe Gegenstelle, Terminal an Serial-Adapter-CDC | Daten bidirektional | ⬜ |
| H3 | Baudwechsel | Terminal-Baud ändern, `cdc status` | neue Baudrate übernommen | ⬜ |
| H4 | Konverter stoppen | `cdc stop`, `cdc status` | `cdc-bridge=off` | ⬜ |
| H5 | LPC-UART0-Pads | `uart pins 0 1`, `uart status` | `HW-Pads TX=GP0 RX=GP1` | ⬜ |
| H6 | LPC-UART0 virtuell | `uart cdc on`, `uart status` | `Serial-CDC-virtuell=on`; Gast-`printf` erscheint am Serial-Adapter-Port | ⬜ |

## H2 — USB-Schnittstellen abschaltbar (`*_enable`)

| # | Test | Schritte | Erwartung | Status |
|---|------|----------|-----------|:------:|
| U1 | GDB-CDC aus | `cli_enable=on`, `gdb_enable=off` in CONFIG.INI, auswerfen, Reset | ein COM-Port weniger; `status` zeigt `\| aus: GDB` | ⬜ |
| U2 | Serial-CDC aus | `serial_enable=off`, Reset | Serial-Adapter-Port verschwindet; `cdc start` wirkungslos | ⬜ |
| U3 | CLI aus | `cli_enable=off`, Reset | CLI-Port weg; Autostart/GDB/MSC laufen weiter (Bedienung über CONFIG.INI) | ⬜ |
| U4 | Alles wieder an | alle `*_enable=on`, Reset | 4 COM-Ports + MSC wieder da | ⬜ |
| U5 | ISP-CDC aus | `isp_enable=off`, Reset | ISP-Port verschwindet; `stats` zeigt `\| aus: ISP` | ⬜ |

## H3 — ISP-Bootloader

| # | Test | Schritte | Erwartung | Status |
|---|------|----------|-----------|:------:|
| P1 | FlashMagic über ISP-CDC | LPC1115/303, ISP-Port, „Use DTR and RTS“, Erase + Program HEX | Programmierung ok, Gast startet danach | ⬜ |
| P2 | Autosync | FlashMagic ohne DTR/RTS-Option, „Read Device Signature“ | Part-ID 0x00050080, `isp` zeigt aktiv | ⬜ |
| P3 | lpc21isp | `lpc21isp -control x.hex <isp-port> 115200 12000` | „Download Finished“, Gast läuft | ⬜ |
| P4 | Verify | FlashMagic „Verify“ nach P1 | keine Abweichung | ⬜ |
| P5 | Persistenz | nach P1 Power-Cycle, `info` | neue Firmware aktiv | ⬜ |
| P6 | RESET-Pin | `pinmap set 0_0 <gp>`, `resetpin on`, Pin auf GND | `[RESET] … Gast im Reset`, Freigabe startet neu | ⬜ |
| P7 | ISP-Pin | `isp pins on`, P0_1 low, RESET-Puls | `[ISP] aktiv ueber UART0-Pads`, FlashMagic über USB-Seriell-Adapter an `uart pins` | ⬜ |
| P8 | Autobaud | P7 mit 9600 / 57600 / 115200 | `[ISP] Autobaud: <baud>` passend | ⬜ |
| P9 | P0_0 als GPIO | Firmware setzt IOCON_RESET_PIO0_0 auf PIO | Pin low löst keinen Reset mehr aus | ⬜ |
| P10 | CRP | Firmware mit CRP1 an 0x2FC, `R 0 4` per ISP | Antwort 19 (Leseschutz) | ⬜ |

## I — PIO Edge-Capture

| # | Test | Schritte | Erwartung | Status |
|---|------|----------|-----------|:------:|
| I1 | Capture-Trace | Rechtecksignal an Pin, `pio capture <pin> <n>` | plausible Flankenabstände | ⬜ |
| I2 | KNX-TX-Pulse | Brücke Match-Pin→freier Pin, Gast sendet, `pio capture <freier Pin> 20` | 34–35 µs breite Pulse | ✅ (TPUART2-Emu, 2026-09-29) |
| I3 | Virtuelles Bus-Echo | Brücke TX→RX-Pin, `tcap.1=<RX>`, `gpio <RX> inv` | sblib sieht eigenes Echo | ⬜ (Kollisionserkennung bricht ab, s. Status) |

## J — Zweistufiger Boot + Auto-Descriptor (Phase 3)

Beispiel-HEX aus [../examples](../examples).

| # | Test | Schritte | Erwartung | Status |
|---|------|----------|-----------|:------:|
| J1 | Slot leeren | `erase` | Slot leer (`info` → kein Image) | ⬜ |
| J2 | App-Adresse | `cfg set app_start 0x3000`, `cfg set autodesc on`, `cfg save` | gesetzt | ⬜ |
| J3 | Bootloader laden | `upload` → `bootloader_…hex` | additiv geschrieben | ⬜ |
| J4 | App laden | `upload` → `in16-bim112_flashstart_0x3000_…hex` | additiv, BL bleibt erhalten | ⬜ |
| J5 | Descriptor-Log | `run` | `[EMU] Boot-Descriptor erzeugt @… start=0x3000 …` | ⬜ |
| J6 | App startet | nach J5 | BL springt in App (KNX-Verhalten) | ⬜ |
| J7 | Re-Descriptor-Schutz | gültige App erneut `run` | bestehender Descriptor bleibt (kein Überschreiben) | ⬜ |

## K — Additiver Merge & Erase (Phase 3)

| # | Test | Schritte | Erwartung | Status |
|---|------|----------|-----------|:------:|
| K1 | Merge | nach J: zweites `upload` einer Datei in anderem Sektor | beide Bereiche vorhanden | ⬜ |
| K2 | Kein Auto-Erase | App laden ohne vorheriges `erase` | BL **nicht** gelöscht | ⬜ |
| K3 | Explizit löschen | `erase`, `info` | Slot leer | ⬜ |
| K4 | CONFIG.INI-Erase | `flash_erase=on` + neue `BOOT.HEX`, auswerfen | Slot vorher geleert | ⬜ |

## L — KNX / Selfbus-Realfirmware (fortgeschritten)

| # | Test | Schritte | Erwartung | Status |
|---|------|----------|-----------|:------:|
| L1 | Realapp laden | Selfbus-App (z. B. MSA, `in16-bim112`) laden, KNX-Pins mappen, `run` | App läuft, kein Fault | ✅ (IO-8x, 2026-11) |
| L2 | KNX-RX | TP-UART/Transceiver an Bus-Pins, ETS/knxd/SB-Project | Telegramme werden empfangen | ✅ (IO-8x, 2026-11) |
| L3 | KNX-TX | Schaltbefehl senden / Download mit SB-Project | Gerät reagiert / sendet (LL-ACK, Antworten) | ✅ (IO-8x, 2026-11) |
| L3b | Parametrierung | Selfbus-App mit SB-Project/ETS vollständig parametrieren | Download ohne Abbruch | ✅ (IO-8x, 2026-11) |
| L4 | EEPROM-Persist | Parameter via ETS/SB-Project schreiben, `reset` | Parameter überleben | ✅ (IO-8x, 2026-11) |
| L5 | OTA-Update | App mit dem Selfbus-Updater per KNX in den emulierten BL programmieren | neue App startet (Handover) | ✅ (IO-8x, 2026-11) |

| L6 | Bootloader per XMODEM | `erase`, `upload` → Selfbus-Bootloader ≥ v1.20 | Bootloader startet, wartet auf Updater | ✅ (IO-8x, 2026-11) |

## M — Fehleranzeige & Robustheit

| # | Test | Schritte | Erwartung | Status |
|---|------|----------|-----------|:------:|
| M1 | Fault hält an | Firmware mit provoziertem Fehler `run` | `State=Faulted`, LED flackert, **kein** Board-Reset, CLI weiter bedienbar | ⬜ |
| M2 | FAULT.TXT | nach M1 Laufwerk öffnen | `FAULT.TXT` mit `[FAULT]`-Block (Typ, CFSR/HFSR, Register, `instr@PC`) | ⬜ |
| M3 | Recovery | nach M1 `reset` bzw. neue `BOOT.HEX` | Gast läuft wieder / neue Firmware startet | ⬜ |
| M4 | NVIC_SystemReset | Firmware ruft `NVIC_SystemReset()` (z. B. Selfbus-Neustart) | nur Gast startet neu, USB/CLI bleiben, kein Board-Reset | ⬜ |
| M5 | Reflash bei Betrieb | während `Running` neue `BOOT.HEX` aufspielen (MSC oder `upload`) | läuft sauber durch (Gast wird gestoppt/neu gestartet), kein Hang | ⬜ |
| M6 | IRQ-Dauerlauf | interruptgetriebene Firmware (Timer/KNX) mehrere Minuten laufen lassen | keine Faults durch IRQ-Rückkehr; Zähler steigen | ⬜ |
| M7 | Re-Eject ohne Änderung | Laufwerk ohne Schreibzugriff erneut auswerfen | **kein** erneutes Laden/Neustart (Inhalts-Hash-Dedup) | ⬜ |
| M8 | CLI-Änderung bleibt | `pinmap set …`, `cfg save`, dann Laufwerk auswerfen | CLI-Änderung wird **nicht** durch stale CONFIG.INI überschrieben | ⬜ |

## N — Virtueller NCN5130 (ungetestet)

Selbsttest-Firmware: [../test/ncn5130_test](../test/ncn5130_test/README.md).

| # | Test | Schritte | Erwartung | Status |
|---|------|----------|-----------|:------:|
| N1 | Aktivieren | `ncn on 0`, `ncn status` | NCN aktiv an SSP0 | ⬜ |
| N2 | Selbsttest | `ncntest.hex` laden, `run`, `dbg` | Bytes wie in den Testbezeichnungen (Datenblatt Fig. 44–55) | ⬜ |
| N3 | Loopback | `ncn loopback on`, N2 wiederholen | gesendete Frames erscheinen als Empfangsframes | ⬜ |
| N4 | Realer KNX-Bus | NCN-Pins an Bus-Transceiver, Telegramm senden/empfangen | Frames auf dem Bus / beim Gast | ⬜ |

---

## Fehlerbilder (Kurzreferenz)

| Symptom | Wahrscheinliche Ursache |
|---------|--------------------------|
| Selbsttest-UART stumm | Terminal nicht 19200 8N1 oder falscher Port (uart0 ≠ CDC#0) |
| `run` → HardFault (LED flackert) | Stack-Top außerhalb 0x10000000–0x10001FFF — Details in `FAULT.TXT` / seriellem `[FAULT]`-Block |
| Zweite App ersetzt BL nicht | Laden ist **additiv** – vor Vollersatz `erase` |
| BL springt nicht in App | `app_start` ≠ `applicationFirstAddress`, oder `autodesc=off` |
| `upload` „kein XMODEM-Sender erkannt" | Transfer nicht binnen 30 s gestartet, falscher Port |
| ADC konstant ~512 | ADC-Bridge nicht aktiv (`adc_bridge_en=1`) |

Details: [USERGUIDE.md](USERGUIDE.md) · [TECHNICAL.md](TECHNICAL.md) ·
Selbsttests: [../test/selftest/README.md](../test/selftest/README.md)
