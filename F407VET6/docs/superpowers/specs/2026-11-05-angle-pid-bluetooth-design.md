# Angle PID Bluetooth Tuning Design

## Goal

Use the AI PID Tuner's configured `generic_serial_csv` protocol to tune the F407's heading controller over the Bluetooth UART. A dedicated `pid_test.c/.h` module owns protocol receive/transmit and debug scheduling. The existing `PID_angle` instance drives `Task_TurnToAngle` on a 10 ms task flag while unrelated autonomous behavior is disabled for this tuning build.

## Protocol

The AI PID package documents these command lines:

- `SET P:<kp> I:<ki> D:<kd>` updates all three gains.
- `SETPOINT:<degrees>` updates the absolute heading target.
- `STATUS` requests the current tuning state.

Each command is terminated by LF; CRLF is accepted. UART1 will recognize complete newline-delimited lines. Other UARTs retain their existing bracket-delimited framing. The existing packet-size limit remains in force; an overlong line is discarded without changing PID state.

Every 10 ms, the device reports the generic eight-column telemetry row:

```text
timestamp_ms,setpoint,input,pwm,error,p,i,d
```

For this device, `input` is the HWT101 heading in degrees, `pwm` is the signed angular-speed command in degrees per second, and `error` is the shortest signed heading error in degrees. The row ends with CRLF. `STATUS` uses the status line shape shown by the package firmware example and reports the current gains, setpoint, and heading.

## Control Behavior

`Task_TurnToAngle` keeps its existing public signature and shortest-path angle handling. It feeds an equivalent unwrapped heading to `PID_angle`, calls `PID_Update` at the existing 10 ms cadence, reverses the PID output into the existing chassis rotation convention, and clamps angular speed to the existing `SPEED_SPIN_ANGLE` limit. Within `CAM_ANGLE_ERROR`, it requests zero rotation and returns the existing reached value.

The debug task consumes `main_timer_flag` before each PID update. `pid_test.c` owns `PID_Test_Rx`, `PID_Test_Task`, and `PID_Test_Tx`; the RX/TX functions are called from the main loop, and `PID_Test_Task` obtains the absolute target for `Task_TurnToAngle`. Bluetooth telemetry uses a 10 ms timer flag. The turn function refreshes heading from HWT101, so the debug loop does not need camera or search tasks. The tuning schedule does not start the existing search, grab, home, or servo sequences. Existing `key,stop` remains available as the emergency-stop command; unrelated legacy Bluetooth commands are disabled.

Incoming command lines are consumed by one task in a critical section into a bounded, NUL-terminated private buffer. Numeric fields are parsed and range-checked before any live value changes. Invalid or incomplete lines preserve the last valid target and gains. Applying new gains clears PID history to avoid carrying old integral or derivative state into the new parameter set.

## File Boundaries

1. Update `My_Uart_Rx.c` and `My_Uart_Rx.h` together to add UART1 newline framing while preserving bracket framing on the other UARTs.
2. After that pair is verified, create `Task/pid_test.c` and `Task/pid_test.h` for the generic Bluetooth protocol, validation, status/telemetry, and 10 ms debug task.
3. After the new module pair is verified, update `Task.c` and `Task.h` together for `PID_angle` configuration, PID-based turn output, and debug-only `Task_Main` behavior.
4. Register the new pair in `project.uvprojx` and route `main.c` through the PID test module while leaving unrelated task calls disabled.

No change to the PID engine, UART HAL driver, generated CubeMX files, or AI PID package is planned.

## Alternatives

1. Use `generic_serial_csv` as configured locally. This matches the package's CSV telemetry and `SET`/`SETPOINT` command examples and is selected.
2. Use the package's `stm32f407_openmv` profile. The local package documentation describes this as a separate OpenMV text protocol, so it does not match the current configuration or this heading-only tuner.
3. Keep the existing bracket-framed `key,command` protocol. It would require host-side protocol changes and would not match the selected AI PID profile.

## Verification

- UART parser tests cover UART1 LF/CRLF lines, oversized-line recovery, and unchanged bracket-frame behavior on other UARTs.
- PID test module tests cover 10 ms flag consumption, accepted PID/setpoint commands, rejected-command non-overwrite, status output, telemetry field ordering, and emergency stop.
- Task tests cover wrapped angle errors, PID output sign and saturation, and the debug-only task schedule.
- Build the Keil project and run the focused host-side regression tests. Hardware motion and AI service tuning still require a bench test; software tests cannot establish the correct physical rotation direction.
