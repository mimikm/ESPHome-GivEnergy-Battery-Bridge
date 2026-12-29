# ESPHome GivEnergy Battery Bridge

Lets a GivEnergy LV battery work with an inverter that speaks **Pylontech LV CAN**. An ESP32 reads the pack over RS485, the way a GivEnergy inverter does, and presents it to the other inverter as a Pylontech battery. Every value also appears in Home Assistant.

```
GivEnergy LV pack            Waveshare ESP32-S3-RS485-CAN           Inverter
inverter port  A/B  <-RS485->  reads the pack   sends limits  <-CAN->  battery/BMS port
```

> [!WARNING]
> **Experimental. Use at your own risk.** Unofficial and not affiliated with GivEnergy, Sofar, Pylontech or Waveshare.
> A lithium battery can deliver thousands of amps and start a fire. This is **not a protection device**: the pack's own BMS, a DC-rated fuse and an isolator must all stay in place. It may affect your warranty and insurance. Electrical work and grid connection must follow your local rules.

## What has been tested

| | Status |
| --- | --- |
| Pack | **One** GivEnergy 5.2 kWh LV pack, BMS firmware 3022 |
| Inverter | **One** Sofar HYD-ES |
| Reading the pack, CAN link both ways | Works (v0.1.1) |
| Discharge at 100 / 300 / 700 W, charge at 100 W | Works (v0.1.1) |
| Pack switched off: bridge goes silent, inverter faults | Works (v0.1.1); the Sofar took about a minute |
| Inverter refuses to discharge at a 0 A limit | Seen once at 100 W (v0.1.1) |
| **v0.2.0 basic run**: safety checks pass, inverter link on, discharge at 300 W for 6 minutes, no faults or false alarms | **Works** (28 Dec 2026) |
| v0.2.0 charge at 100 W | **Works** (28 Dec 2026) |
| **Allow charge** / **Allow discharge** turned off while running at 100 W, and **Allow discharge** at 700 W | **Works**: down to about 0 A / idle draw within 10 seconds, resumes when turned back on |
| Pack RS485 unplugged while discharging at 100 W (about 30 seconds) | **Works**: limits go to 0 A, CAN goes silent, inverter drops to about idle, limits ramp back up afterwards |
| CAN unplugged while discharging at 100 W | **Works**, but the Sofar **carries on for about a minute** before it faults and stops. Clears and resumes when plugged back in |
| Bridge power lost while discharging at 100 W | **Works**, with the same delay of about a minute. The bridge starts again by itself and the fault clears |
| The other safety blocks (implausible readings, frozen pack clock, second pack, unknown alarms) | **Not triggered on hardware** (unit tests, simulation and capture replay only) |
| Control page on the bridge (v0.2.1): opens, asks for the password, shows live readings, **Allow discharge** switch stops and restarts a 700 W discharge | **Works** (28 Dec 2026) |
| Control page with Home Assistant or the router down | **Not tested** |
| Discharge at 1000 W (about 13 minutes), charge at 1000 and 1200 W | **Works** (28-29 Dec 2026) |
| **Full charge** from 76 to 100 % at 1000-1200 W | **Works** (29 Dec 2026). The bridge's limit began to fall at 3.40 V, the inverter eased from 22.5 A to 9 A by itself, then stopped when the pack reported 100 %. Highest cell 3.446 V, highest pack voltage 54.78 V, no alarms |
| The bridge's own full-charge stops (0 A at 3.55 V per cell, or the pack's "full" alarm) | **Not reached on hardware**: the inverter stopped first |
| Discharge to the low cut-off | **Not tested** |
| Above 1200 W, the 25 A limit reached under load, or comms lost above 100 W | **Not tested** |
| Long-term use, other packs, other inverters | **Not tested** |

**One pack only.** Packs in parallel are detected and blocked.

**If the bridge loses power or the CAN lead comes out, the inverter keeps using the last limits it heard until its own timeout** (about a minute on the tested Sofar). The bridge cannot shorten this. During that time the pack's own BMS is the protection.

## Safety behaviour

The bridge only ever sends Modbus **read** requests to the pack. There is no write function in the code.

**Limits are held at 0 A** unless all of these are true:

- the pack's data is fresh (3 s) and its clock is ticking (not the same answer repeated);
- it reports 16 cells, each 2.0-3.9 V, that agree with its own max/min and add up to the pack voltage;
- SOC, current and temperatures are in a believable range;
- no second pack answers at addresses 2-5.

After a bad reading, 10 s of good data are needed. After 15 s without trusted data the bridge **stops sending CAN**, so the inverter should raise its own BMS fault. Only readings that passed the checks are ever sent.

**The current limit** is the lowest of your setting, the pack's own limits (HR25, and HR26/HR27 where the pack has them) and a fixed 100 A cap. It is then:

- tapered as the highest cell rises from 3.40 to 3.55 V, or the lowest falls from 3.10 to 2.95 V, then latched off until the cells recover;
- reduced below 10 °C and stopped below 2 °C or above 45 °C (charging), or outside -10 to 55 °C (discharging);
- set to 0 A on any pack alarm, including alarm bits that are not documented, or when the pack is not ready.

**Also:**

- **Allow charge** and **Allow discharge** start **off** on a new install.
- Unsafe settings are refused when you build, and capped again in the firmware.
- It does not need Home Assistant or Wi-Fi to run, and does not reboot when they are down.
- A password-protected [control page](#without-home-assistant) on the bridge still has both **Allow** switches.

The voltage and temperature defaults are cautious values for LiFePO4, not GivEnergy figures. Check them against your pack's documentation.

**What it cannot do:** disconnect the battery. It can only ask the inverter to stop. Your fuse, isolator and the pack's BMS are the real protection.

## Hardware

- [Waveshare ESP32-S3-RS485-CAN](https://www.waveshare.com/wiki/ESP32-S3-RS485-CAN) (isolated RS485 and CAN)
- Its own 7-36 V or USB-C supply, one that stays on if the inverter or grid goes off. **Never power it from the battery**: a 16-cell pack is 42-58 V.
- A cable to the inverter's battery port, and the board's **CAN 120 Ω jumper set to 120R**

| Board | Goes to |
| --- | --- |
| RS485 A+ / B- | The two comms wires of the pack's **inverter** port (not the PBMS port). No replies? Swap them. |
| CAN H / L | The inverter's battery CAN port |

### Sofar HYD-ES

Use the **CAN/485m** socket. It takes a small **4P4C** plug (telephone handset size), not an RJ45.

| Pin | Signal |
| --- | --- |
| 1 | CAN H |
| 2 | CAN L |
| 3, 4 | RS485: leave unconnected and insulated |

With the gold contacts facing you and the cable pointing down, pin 1 is on the left by the usual convention. Check it with a meter. The HYD-ES has no terminating resistor of its own that we could measure, so the 120 Ω jumper is essential.

Settings: battery type **PYLON**, and charge/discharge current no higher than the bridge's limits. The display may not let you type a capacity with PYLON: it comes from the Pylontech model you pick. All tests above were done with it showing 50 Ah.

The newer **HYD-EP** has a different connector. Follow its own manual.

#### Controlling the Sofar from Home Assistant

The bridge only passes battery data and limits. To start and stop charging, use **[HA-Sofar-Modbus](https://github.com/mimikm/HA-Sofar-Modbus)**, a Home Assistant integration by the same author. It is a separate connection to the inverter (RS485 through a Modbus IP gateway) and gives you:

- **Battery action**: Auto, Force charge, Force discharge or Pause battery, with a power setting
- inverter state, faults, and battery and grid readings

Set **Energy Storage Mode** to **Passive** on the inverter's display first, or it ignores the commands. All the charge and discharge tests above were done this way. HYD-ES support in the integration is still **beta**. The bridge works without it if the inverter runs in its own Self-use or Time-of-use mode.

## Install

1. Copy `components/` and `givenergy-battery-bridge.yaml` into your ESPHome config folder.
2. Add the entries in `secrets.example.yaml` to your `secrets.yaml`. Never commit that file.
3. Install over USB the first time. Needs ESPHome 2026.12 or newer.

### 1. Bench test: reads only

`canbus_id` is commented out, so nothing goes to an inverter.

1. **Unplug the GivEnergy inverter's comms cable.** Two devices polling one pack will collide.
2. Leave the DC cables off, cover the pack's terminals (they are live) and switch the pack on.
3. **Pack online** should turn on and **Safety state** should say `ok`. Check the voltage, SOC, 16 cells and temperatures.

### 2. CAN test: still no battery power cables

1. With the inverter off and discharged, connect CAN and disconnect any other battery.
2. Uncomment `canbus_id: inverter_can` and install. Keep both **Allow** switches off.
3. Power the inverter. **Inverter link** should turn on, and the inverter should show the pack's SOC.
4. Switch the pack off. The inverter must raise a battery fault, then recover when the pack is back.

**Do not go further if step 4 fails.**

### 3. Battery connected

1. Everything off. Connect DC through the fuse and isolator, and **check polarity with a meter** before closing it.
2. Bridge on, pack on, inverter on. The current should stay near 0 A.
3. Turn on **Allow discharge** and test at low power, then **Allow charge**. Watch the first full charge.

## Without Home Assistant

The bridge serves its own page with both **Allow** switches, the safety state and all readings. It is stored on the board, so it needs no internet. Sign in as `admin` with `battery_bridge_web_password`.

| Situation | Address |
| --- | --- |
| Normal, or only Home Assistant is down | `http://givenergy-battery-bridge.local` or the board's IP address |
| Router or Wi-Fi is down | Wait a minute or two, join the Wi-Fi `GivEnergy-Battery-Bridge`, open `http://192.168.4.1` |

Turning both switches off tells the inverter to stop using the battery. The page **cannot start** a charge or discharge: that is up to the inverter. A Sofar in Passive mode waits for commands from Home Assistant (see [HA-Sofar-Modbus](#controlling-the-sofar-from-home-assistant)), so for running without it choose **Self-use** (needs the CT clamp) or **Time-of-use** on the inverter's display.

The page uses plain HTTP. Keep it on your home network and never forward a port to it. To leave it out, delete the `web_server:` block and the `web_server:` lines under the entities.

`captive_portal` is left out on purpose: it would replace this page on the fallback Wi-Fi.

## Troubleshooting

| You see | Try |
| --- | --- |
| **Pack online** off, **Poll timeouts** climbing | Pack switched on? Swap A and B. Another device polling the pack? |
| **Safety block** on | **Safety state** gives the reason |
| **Inverter link** off, log says `failed with error 2` | 120 Ω jumper, then CAN H/L, then the plug's pin order |
| **CAN output active** on, but no battery on the inverter | It only means the bridge is sending. Look at **Inverter link**. |
| **Inverter over limit** on | The inverter is ignoring the limits. Stop using it with this bridge. |

## Settings

All limits are in the YAML under `givenergy_bms: limits:`.

| Setting | Default | Allowed |
| --- | --- | --- |
| `max_charge_current`, `max_discharge_current` | 25 A | 0-100 A |
| `charge_voltage_per_cell` | 3.45 V (55.2 V) | 3.30-3.55 V |
| `discharge_voltage_per_cell` | 3.00 V (48.0 V) | 2.80-3.20 V |
| `charge_taper_start` / `charge_stop` / `charge_resume` | 3400 / 3550 / 3380 mV | stop at most 3600 mV |
| `discharge_taper_start` / `discharge_stop` / `discharge_resume` | 3100 / 2950 / 3150 mV | stop at least 2800 mV |
| `charge_min_temperature` / `charge_max_temperature` | 2 / 45 °C | 0-20 / 30-50 °C |

Leave `force_charge_on_empty` off unless you understand it: it asks the inverter to charge the battery by itself.

## Tests

```
cd tests
g++ -std=c++17 -O2 -Wall -I../components/givenergy_bms test_proto.cpp -o test_proto && ./test_proto
g++ -std=c++17 -DUSE_GIVENERGY_BMS_CAN -Isim -I../components/givenergy_bms test_component.cpp \
    ../components/givenergy_bms/givenergy_bms.cpp -o test_component && ./test_component
```

`test_proto` checks the decoding, limits and safety checks, and can replay captures. `test_component` runs the real component against a simulated pack and inverter.

## Credits and licence

The protocol was worked out from captures of a real pack. Register meanings were cross-checked against the GivEnergy LV module of [Battery-Emulator](https://github.com/dalathegreat/Battery-Emulator); no code was copied from it.

Licensed under [GPL-3.0](LICENSE), with no warranty.
