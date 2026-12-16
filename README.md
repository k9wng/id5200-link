# ID-5200 Link

A TinyPICO (ESP32) adapter that lets iPhone packet apps (RadioMail, aprs.fi, etc.) use the **Icom ID-5200's built-in KISS TNC**. It is derived from [B.B. Link](https://github.com/islandmagic/bb-link) (GPLv3).

```
iPhone app ──BLE KISS service──> TinyPICO ──Bluetooth Classic SPP──> ID-5200 KISS TNC
```

The ID-5200 sends KISS over Bluetooth Classic SPP. iOS apps can only use BLE devices that offer the standard BLE KISS service (`00000001-ba2a-46c9-ae49-01b0961f68bb`). The TinyPICO speaks both and passes the bytes through.

**Status (v0.5.0, 2026-12-16):** tested on a TinyPICO V3 (ESP32-PICO-D4), an ID-5200, and an iPhone running APRSSwift and RadioMail. Auto-pairing, reconnecting after a reboot, KISS TX/RX, telling APRS apps from packet apps, setting 144.390 for APRS apps, and restoring the radio when they disconnect all work. A RadioMail connection to a station has not been completed yet: the radio transmitted the connect requests, but the station did not answer.

## How it differs from B.B. Link

| | B.B. Link (Kenwood) | ID-5200 Link |
|---|---|---|
| Rig control / auto-QSY | Yes (Kenwood `FQ`/`TN` commands) | **Yes, using Icom CI-V over the same Bluetooth link.** See *Rig control* below. |
| Radio discovery | Kenwood class-of-device | Bluetooth name starting `ICOM BT` |
| Pairing | Needs the B.B. Link Configurator app | **Automatic** on first boot. The Configurator app still works but is optional. |
| BLE OTA updates | Yes | Disabled, so the Configurator can't flash Kenwood firmware over this one. Update over USB. |

## Radio setup (ID-5200)

Menu paths come from the ID-5200 advanced manual (KISS section, around pp. 193–194).

1. `MENU > KISS > KISS Set`
   - **KISS Interface** → `Bluetooth`
   - **Data Speed** → `1200` for most APRS/Winlink VHF packet (the default is 9600)
   - **Data Band** → **B**. The firmware assumes band B is the data band (`KISS_DATA_BAND` in `Bridge.h`).
2. `MENU > SET > Bluetooth Set > Data Device Set > Serialport Function` → `CI-V (Echo Back OFF)`. This is needed for rig control, and KISS works with it too.
3. Make sure `DV GW > Gateway Select` is **not** set to "External Gateway (Bluetooth)". KISS over Bluetooth is disabled in that mode.
4. You don't need to tune band B or turn KISS on yourself. The adapter does both when an app connects (see *Rig control*).

## Flashing the TinyPICO

1. Install Arduino IDE 2.x.
2. Settings → Additional board manager URLs:
   `https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json`
3. Boards Manager: install **esp32 by Espressif Systems, version 2.0.17** (B.B. Link was tested on 2.0.15). **Don't use 3.x.**
4. Library Manager: install **TinyPICO Helper Library**, **ArduinoQueue**, and **ArduinoLog**.
5. Open `id5200-link/id5200-link.ino`. Select board **UM TinyPICO** and keep the default partition scheme, as B.B. Link does. If the upload fails with "Sketch too big", switch to **Huge APP**.
6. Upload, then open Serial Monitor at 115200 baud to watch the log.

Build check: with esp32 core 2.0.17 and FQBN `esp32:esp32:tinypico`, the sketch compiles with no errors and uses 92% of program storage. On an Apple Silicon Mac, core 2.0.x's `esptool` is an Intel binary, so install Rosetta first (`softwareupdate --install-rosetta`). Without it the build fails with "exit status 126 / Bad CPU type".

## Pairing with the radio (one time)

1. On the radio, open `MENU > SET > Bluetooth Set > Pairing Reception` (discoverable mode).
2. Power on the TinyPICO. With nothing paired, it scans and pairs with the first `ICOM BT(...)` radio it finds, using passkey `0000`. Accept the prompt on the radio if one appears.
3. The serial log shows `Pairing success`, and the LED changes to breathing blue. From then on the adapter reconnects to that radio on its own.

To pair with a different radio, send `R` in Serial Monitor (or tap Reset in the Configurator app). This clears the bond and reboots into auto-pair.

## iPhone setup

You don't pair from iOS Settings; the app connects directly.

- **APRSSwift:** pick **ID-5200 Link** as the BLE KISS TNC.
- **RadioMail:** Settings → KISS TNC Modem → choose **ID-5200 Link**.
- **aprs.fi (iOS):** open the app's TNC settings, choose the Bluetooth LE KISS TNC, and select **ID-5200 Link**. The exact menu names may differ between app versions.

The LED shows solid blue when both the radio and the app are connected. It flashes green on RX and red on TX.

## Rig control

The ID-5200 shares one Bluetooth link between KISS and CI-V. While KISS is on, the radio ignores CI-V. To change frequency, the adapter:
1. leaves KISS by sending the KISS return frame `C0 FF C0`,
2. sends CI-V to address `B8`,
3. turns KISS back on with CI-V `1A 00 01`.

**When an app connects,** the adapter watches what the app sends first, for up to 6 seconds (`APRS_TUNE_DELAY_MS` in `Bridge.h`). Anything the app sends during that time is held and passed on once the radio is set up.

- **Packet apps (RadioMail):** the first thing sent is a KISS parameter frame (TX delay, persistence, slot time) or a connected-mode AX.25 frame. The adapter **leaves the frequency alone**, so tune band B to the station yourself. If KISS was off, it turns KISS on, and turns it back off when the app disconnects.
- **APRS apps (APRSSwift):** the first thing sent is an APRS (UI) frame, or the app sends nothing for 6 seconds. The adapter then:
  1. saves band B's frequency, mode, duplex, offset, tone setting, repeater/TSQL tone frequencies and DTCS code, plus whether KISS was on;
  2. sets band B to **144.390 MHz FM, simplex, tone off** (`APRS_FREQUENCY_HZ` in `Bridge.h`; set it to 0 to turn this off);
  3. turns KISS on.

Tested 2026-12-16: RadioMail (KISS parameters at +2 s) kept 145.610. APRSSwift sent nothing for about 16 s and was tuned to 144.390 at 6 s.

This works whether band B is on an MR channel or in VFO. The adapter never switches between MR and VFO, because the ID-5200 has no CI-V command to go back to MR (`08` is rejected). Instead it changes the selected channel's working settings and writes them back afterwards. Tested on an MR repeater channel (443.375, DUP+ 5 MHz, TONE 123.0): it was cleared to clean simplex during the session and restored exactly afterwards.

Band A and the main-band selection are left as they were. The whole sequence takes about 0.3 s.

**Set-frequency requests:** the B.B. Link set-frequency and restore commands are still supported. RadioMail did not send them to this adapter in testing.

**When an APRS app disconnects:** band B gets back all of its saved settings, and KISS goes back to on or off as it was.

**Limits:**
- Data Speed (1200/9600) and Data Band can't be changed over CI-V. Set them in the menu.
- KISS only turns on when band B is in FM, so the adapter switches band B to FM itself.
- To turn rig control off, use the B.B. Link Configurator's "Control Frequency" switch. The setting is saved on the adapter.

## Power

**Default: radio-powered (`RADIO_POWERED 1` in `Adapter.h`).** The TinyPICO plugs into the ID-5200's USB-C port with no battery, so it powers up and down with the radio. In this mode:
- It never sleeps, and there's no low-battery shutdown. With no LiPo attached, the battery-voltage reading floats, and in a battery build that could falsely shut the adapter down.
- The touch button is ignored, so nothing needs to be wired to GPIO 4.
- When the radio powers on, the adapter reconnects to it automatically. The radio's Bluetooth can take a few seconds to come up, so the adapter retries every 15 seconds until it's ready.

Before you rely on it: make sure the ID-5200's USB-C port actually supplies 5 V. With the radio on, plug the TinyPICO in and check that its LED lights.

**Battery build:** set `RADIO_POWERED` to `0` to get B.B. Link's behaviour back: LiPo, touch button on GPIO 4, 5-minute idle sleep, and low-battery shutdown.

LED colours: amber means waiting for the radio, blinking blue means scanning, breathing blue means connected to the radio, and solid blue means both the radio and the app are connected. Green flashes on RX, red on TX.

## Serial console commands (115200 baud)

`r` reboot · `R` factory reset (clears paired radio) · `x<hex>` send raw bytes to the radio, e.g. `xFEFEB8E003FD` (CI-V read frequency); replies print as `RADIO >` when no app is connected · `v`/`V` lower/raise log level · `i` show the BLE name · `I<name>` set a new BLE name

The log also shows the first 20 messages an app sends after connecting, as `APP > +<ms>, <n> bytes: <hex>`.

## Known limitations

- The ESP32 can only scan for Bluetooth Classic devices before its first connection. Rescanning needs a reboot.
- The ID-5200 also has its own BLE link, used by Icom's RS-MS1I/RS-MS3I apps. That link uses Icom's own BLE service, not the KISS service, so third-party KISS apps still need this adapter.
