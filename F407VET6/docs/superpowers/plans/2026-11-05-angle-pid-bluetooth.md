# Angle PID Bluetooth Tuning Implementation Plan

> **For agentic workers:** Execute inline in this session, one associated C/H module pair at a time. Use TDD for each behavior.

**Goal:** Add an isolated `pid_test` mode that tunes the F407 heading PID through the AI PID Tuner's `generic_serial_csv` Bluetooth protocol.

**Architecture:** UART1 gains newline-delimited input while other UART framing stays unchanged. `pid_test.c/.h` owns AI PID Bluetooth commands, 10 ms control scheduling, telemetry, and the tuning target; `Task_TurnToAngle` uses `PID_angle` with shortest-angle error and a bounded angular-speed output. Main runs only the tuning path and motor dispatch.

**Tech Stack:** STM32F407 HAL, Keil uVision project, C99 host harnesses compiled with GCC, PowerShell test scripts.

---

### Task 1: UART1 Newline Framing

**Files:**
- Modify: `project/MDK-ARM/Code/My_Uart_Rx.c`
- Modify: `project/MDK-ARM/Code/My_Uart_Rx.h`
- Create: `project/MDK-ARM/tests/my_uart_rx_line_test.ps1`

- [x] Add a host harness test that dispatches bytes through `Uart_RxDispatch` and asserts `SETPOINT:90\r\n` produces one NUL-terminated UART1 packet without CR, overlong input is discarded, and UART2 `[frame]` behavior remains unchanged.
- [x] Run `powershell -ExecutionPolicy Bypass -File project/MDK-ARM/tests/my_uart_rx_line_test.ps1`; confirm the new UART1 line assertion fails before implementation.
- [x] Add UART1-only LF termination, CR ignore, bounded overflow recovery, and module-prefixed documented framing constants; leave all other UARTs on the existing `[`/`]` parser.
- [x] Re-run the test and confirm all line, overflow, and legacy bracket cases pass.

### Task 2: Dedicated PID Test Protocol Module

**Files:**
- Create: `project/MDK-ARM/Task/pid_test.c`
- Create: `project/MDK-ARM/Task/pid_test.h`
- Create: `project/MDK-ARM/tests/pid_test_protocol_test.ps1`

- [x] Add a host harness for exact `SET P:1.5 I:0.2 D:0.05`, `SETPOINT:-90`, `STATUS`, and `key,stop` lines; assert malformed/partial/out-of-range input leaves prior state unchanged and telemetry has eight comma-separated fields in the documented order.
- [x] Run the new harness and confirm it fails at the expected initial PID gain assertion while using test-only no-op module stubs.
- [ ] Implement one bounded line consumer with strict numeric parsing and all-or-nothing gain/setpoint updates. Implement `PID_Test_Task` to call `Task_TurnToAngle` when scheduled by `Task_Main`. Emit the package status response, CSV telemetry, and command acknowledgments through `huart1`.
- [ ] Re-run the protocol harness, including CRLF, invalid numbers, extra tokens, telemetry ordering, and emergency-stop behavior.

### Task 3: PID-Based Heading Turn

**Files:**
- Modify: `project/MDK-ARM/Task/Task.c`
- Modify: `project/MDK-ARM/Task/Task.h`
- Create: `project/MDK-ARM/tests/task_turn_to_angle_pid_test.ps1`

- [ ] Add a host harness for shortest-path errors at both wrap boundaries, signed rotation mapping, output clamping, and completion deadband.
- [ ] Run it and confirm the fixed-speed implementation fails the PID output assertions.
- [ ] Update `Task_TurnToAngle` to refresh HWT101 yaw, run `PID_Update`, clamp to `SPEED_SPIN_ANGLE`, and preserve its return contract. Set `BLE_Tx_timer_flag` at the 10 ms cadence and keep legacy autonomous task logic out of the test path.
- [ ] Re-run the harness and the existing angle-related task tests.

### Task 4: Firmware Integration

**Files:**
- Modify: `project/Core/Src/main.c`
- Modify: `project/MDK-ARM/Task/Task.c`
- Modify: `project/MDK-ARM/project.uvprojx`

- [ ] Register `Task/pid_test.c` and `Task/pid_test.h` in the Keil Task group.
- [ ] Initialize the test module after `Task_Init`; call only PID test RX/control/TX plus motor dispatch in the main loop, leaving old automatic task, old BLE commands, camera/sensor task, and servo task calls disabled for this tuning build.
- [ ] Produce BLE CSV telemetry at 10 ms using the existing BLE transmit flag set by the 1 ms timer callback; keep control and UART transmission in the main loop.
- [ ] Run all three focused PowerShell tests and the relevant existing regression scripts; build the Keil target if the installed toolchain is available. Inspect the final diff and UTF-8 encoding.
