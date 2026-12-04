# Non-critical micro-controllers

This document describes how this Klipper fork can start and run
without an additional micro-controller. Without `is_non_critical`
Klipper behaves exactly like upstream Klipper.

An additional micro-controller (for example the filament station) can
be marked as non-critical:

```
[mcu station]
canbus_uuid: 0123456789ab
is_non_critical: True
#reconnect_interval: 10
```

- If it is not available at startup the printer starts without it. A
  warning is added to the config warnings and an error (`!! Non-critical
  MCU 'station' is not connected ...`) is reported on the console. All commands for it are discarded (steppers on
  it can be moved, nothing happens). The micro-controller must have
  been connected at least once, its data dictionary is cached in
  `.mcu_station.dict` next to the printer config.
- If the connection is lost or the micro-controller shuts down during
  operation the printer keeps running. An error is reported (`!!
  Non-critical MCU 'station' disconnected: ...`) and
  `disconnect_gcode` is run (default: pause a running print).
- `MCU_RECONNECT MCU=station` brings it back online (it is reset if
  needed and configured again). With `reconnect_interval` this is done
  automatically while the printer is not printing.
- After a reconnect the stepper drivers (TMC) and neopixels on it are
  initialized again and its motors are disabled. Other output pins
  start with their configured start values. Modules with their own
  state on the micro-controller can use the `mcu:reconnected` event
  (with the mcu object as parameter) to restore it.
- If the firmware of the micro-controller has changed a `RESTART` is
  required.
- The messages intentionally do not start with `!! MCU`: hosts like
  Repetier-Server treat lines starting with `!! mcu` as a printer
  shutdown and stop the print.
- `printer["mcu station"].non_critical_disconnected` and
  `disconnect_reason` report the state.

Do not mark a micro-controller as non-critical if it controls the
motion system or heaters that must be supervised.

## Tests

`scripts/error_handling_sim/run.sh t_station t_station2` runs these
features against fake micro-controllers on a pty (no hardware needed).
