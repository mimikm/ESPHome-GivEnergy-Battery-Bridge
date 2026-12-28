# Changelog

## 0.2.0

First version under the name ESPHome GivEnergy Battery Bridge. **Not yet run on real hardware.**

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
