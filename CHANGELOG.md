# Changelog

## Unreleased

### Changed
- Control page: the Allow switches and Status are now at the top of the page. Only the YAML changed.

### Tested
- 0.2.1 control page: opens, refuses access without the password, shows live readings. Its Allow discharge switch stopped a 700 W discharge in about 7 seconds, and it resumed when turned back on.
- Discharge at 1000 W, and a full charge to 100 % at 1000-1200 W. The limit tapered from 3.40 V per cell and the Sofar stopped by itself at 100 %, with the highest cell at 3.446 V.

## 0.2.1

### Added
- Password-protected control page on the bridge, with both Allow switches and the readings. Works without Home Assistant, the router or the internet.

### Changed
- `captive_portal` removed, because it would hide the control page on the fallback Wi-Fi.
- New secret: `battery_bridge_web_password`.

### Tested
- 0.2.0 on a GivEnergy 5.2 kWh pack and a Sofar HYD-ES: safety checks passed, inverter link up, 300 W discharge, no faults.
- 0.2.0 at 100 W: charging, both Allow switches, and pack RS485, CAN and bridge power lost while running. All stopped and recovered as intended. After losing CAN or bridge power the Sofar carries on for about a minute before it stops.

## 0.2.0

First version under the name ESPHome GivEnergy Battery Bridge.

### Added
- Safety checks before any limit above 0 A is sent: believable cell voltages, SOC, current and temperatures; cells that add up to the pack voltage; 16 cells; a ticking pack clock.
- A second pack on the bus is detected and blocks operation.
- Undocumented alarm bits stop charging and discharging.
- **Inverter link**, **Safety block** and **Inverter over limit** sensors, and **Safety state** with the reason.
- Fixed upper limits (100 A, 3.55 V per cell and others), enforced when building and again in the firmware.
- Simulation tests that run the real component.

### Changed
- **Allow charge** and **Allow discharge** start off on a new install.
- The bridge no longer reboots when Home Assistant or Wi-Fi is down (`reboot_timeout: 0s` in the YAML).
- The pack's own limits are always obeyed: `use_pack_limits` and `read_pack_limits` can no longer be turned off.
- Only `address: 1` and `cells: 16` are accepted.
- Only readings that passed the checks are sent to the inverter.

### Fixed
- A pack that ignores the HR26/HR27 read was never read at all, because the retries starved every other request.

## 0.1.1
- A missing or miswired pack no longer disables the HR26/HR27 read.

## 0.1.0
- First version.
