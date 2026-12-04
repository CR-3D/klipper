# Heater faults

This document describes the non-fatal heater fault handling of this
Klipper fork. Without a `[heater_faults]` section Klipper behaves
exactly like upstream Klipper.

## Configuration

Add a `[heater_faults]` section to make heater errors non-fatal (see
the [config reference](Config_Reference.md#heater_faults)):

```
[heater_faults]
```

A heater faults when

- its sensor reports a temperature outside of `min_temp`/`max_temp`
  for about one second and has not reported a valid temperature since
  the start (for example a tool head with a disconnected or shorted
  sensor), or
- it is "not heating at expected rate" (see
  [verify_heater](Config_Reference.md#verify_heater)).

A heater whose sensor already reported a valid temperature still shuts
down the printer when it leaves `min_temp`/`max_temp` (over
temperature or a sensor that fails during operation). This also
applies after `RESET_HEATER_FAULT` or `ENABLE_HEATER` once the sensor
reported a valid temperature.

On a fault the heater is switched off and can not be turned on again,
an error is reported and `fault_gcode` is run. The default
`fault_gcode` pauses a running print. A `M109`/`TEMPERATURE_WAIT` that
waits for the heater returns, so that the print is paused (and not
aborted). Once the problem is fixed:

```
RESET_HEATER_FAULT HEATER=extruder1
```

then heat up again and `RESUME` the print (the `RESUME` macro should
restore the temperatures).

With `hard_max_temp_margin` (above 0) the micro-controller still shuts
down the printer if a heater exceeds `max_temp` by more than the given
margin. Do not use it with PT100/PT1000 sensors: a disconnected sensor
reads an extremely high temperature and would trigger the hard limit.
With the default of 0 the range is only checked by the host. The
micro-controller always switches off a heater if the host stops
updating it.

Faults are not stored. Faults found during startup (for example a tool
head with a disconnected sensor) do not prevent the printer from
starting, they are shown as warnings once the printer is ready and
have to be cleared after every start.

The range (`min_temp`/`max_temp`) of `temperature_sensor` sections is
checked by the host as well. Out of range is always reported as an
error (and in the `faults` of the `heater_faults` status) instead of
shutting down the printer.

## Disabling heaters and sensors

A heater or temperature sensor can be disabled, for example to print
with one head of an IDEX printer while the other head is defective:

```
DISABLE_HEATER HEATER=extruder1
DISABLE_HEATER SENSOR="temperature_sensor chamber"
```

A disabled heater can not be turned on and its temperature is not
checked. The state is not stored: after a restart the heater/sensor is
enabled again (a defective one faults again and has to be cleared or
disabled again). Enable it with `ENABLE_HEATER`. `QUERY_HEATER_FAULTS`
lists all faults and disabled heaters. Disabling requires the
`[heater_faults]` section.

## Tests

`scripts/error_handling_sim/run.sh t_heater t_print` runs these
features against fake micro-controllers on a pty (no hardware needed).
