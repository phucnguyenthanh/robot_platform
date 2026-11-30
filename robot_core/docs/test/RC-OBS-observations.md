# RC-OBS — Observations and issues recorded during testing

| Document ID | RC-OBS | Version | 1.1 | Applies to | robot_core 1.1.0 |
|---|---|---|---|---|---|

This file is hand-written. The contents of §1 are inserted verbatim into the RC-TR report every time it is regenerated.

## 1. List

| ID | Severity | Status | Found by | Description | Resolution |
|---|---|---|---|---|---|
| OBS-001 | Low | Fixed | Writing RC-SPEC-08 | `rc_core_init` did not check `telemetry_hz > control_hz` in the descriptor (only SET_TELEMETRY checked it) | Added rule V3 to `validate()`; added a check to TC-CFG-002 |
| OBS-002 | Low | Open, tracked in TC-HIL-005 | TC-STM-005 | DC motor in POSITION mode: if the filtered velocity is still large at ENABLE (the shaft was just turned quickly), the PI loop produces a small transient (~0.07 rad on the model) that converges within ~1.2 s. It does not rush back to home | Accepted for 1.0. Consider: on ENABLE, reset the filtered velocity to 0 if its absolute value is abnormally large |
| OBS-003 | Low | Documentation clarified | TC-STM-005 (first version) | Encoders are relative: the first sample after startup is the zero reference. The first version of the test assumed otherwise | Recorded as constraint C-04 in RC-SPEC-01; test steps corrected |
| OBS-004 | Low | Fixed (test) | TC-SYS-005 | The check "a new command clears the timeout flag" was flaky because it read a stale STATUS (telemetry 20 Hz) | The test waits for the next STATUS, up to 0.5 s. Not a product defect |
| OBS-005 | Medium | Open, awaiting HIL | Test plan | The FreeRTOS, Cortex-M and STM32 ports have only been compiled against stub headers (TC-BLD-003), not run on a chip | Perform TC-HIL-001..006 before the 1.0 release |
| OBS-007 | Medium | Fixed | rc_host integration test (TC-HOST-017) with the virtual MCU running in real time | Telemetry set to 25 Hz only produced ~19 Hz when the control tick had jitter: the `last = now` schedule skipped a beat whenever a tick arrived a few µs early. PC tests use a fake clock (perfectly regular ticks) so they did not catch it | Fixed schedule `last += period` + half-tick tolerance; added TC-TLM-004 simulating jitter |
| OBS-006 | Low | Documented | FreeRTOS port review | Calling FreeRTOS APIs before the scheduler starts masks interrupts until the scheduler runs (standard FreeRTOS behaviour). A `HAL_Delay` called after that will hang | `app_start()` initialises the board HAL (which uses `HAL_Delay`) before any FreeRTOS function; noted in `examples/hexapod/main_freertos.c` |
