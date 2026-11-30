# RC-TP — Test plan

| Document ID | RC-TP | Version | 1.0 | Applies to | robot_core 1.1.0 |
|---|---|---|---|---|---|

## 1. Objectives

- Verify every requirement in RC-SPEC-02 by at least one method (test, inspection or analysis).
- Automate as much as possible: all PC tests run with a single command and produce a report with traceability.
- Find defects before flashing to hardware; clearly identify what can only be verified on hardware.

## 2. Items under test

| Component | Version | Source |
|---|---|---|
| Core, protocol, drivers, profiles | 1.0.0 | `src/`, `drivers/`, `profiles/`, `include/rc/` |
| POSIX, FreeRTOS, Cortex-M, STM32 ports | 1.0.0 | `ports/` |
| Sample hexapod and diffdrive configurations | 1.0.0 | `examples/` |
| Python host library | 1.0.0 | `tools/rc_proto.py` |

## 3. Test levels

| Level | Group IDs | Scope | Tool | Runs on |
|---|---|---|---|---|
| Build / static | BLD | `-Werror` builds (GCC, Clang), embedded ports against stub headers, C++ headers, sanitizers, forbidden-code scan | `tools/run_tests.py` | PC |
| Unit | PRO, NFR, DRV, PRF | Pure functions: CRC, COBS, IK, drivers called directly with the simulated HAL | `build/test_rc` (C) | PC |
| Integration | CFG, COM, STM, CTL, SAF, TLM | Core + drivers + profiles + real configurations; fake host sending frames, fake clock | `build/test_rc` (C) | PC |
| Host | HST | Python library, byte-for-byte comparison with C | `tools/test_rc_proto.py` | PC |
| System | SYS | Virtual MCU `rc_sim` over a pty + `RobotLink`, real time | `tools/test_e2e.py` | PC |
| Hardware | HIL | Nucleo-F446RE, PCA9685, servos, motors, oscilloscope / logic analyzer | Manual | Test bench |

## 4. Environment

| Item | PC | Hardware (HIL) |
|---|---|---|
| Operating system | Linux (Ubuntu 24.04 or equivalent) | — |
| Compiler | GCC ≥ 11, Clang (optional) | arm-none-eabi-gcc (STM32CubeIDE) |
| Python | ≥ 3.9 (standard library only; pyserial for real ports) | ≥ 3.9 + pyserial |
| Tools | make, AddressSanitizer, UndefinedBehaviorSanitizer | Logic analyzer ≥ 1 MHz, current-limited power supply |
| Board | — | Nucleo-F446RE, 2 × PCA9685, MG996R/DS3218 servos, JGB37 motor + encoder, TB6612 |

PC simulation techniques:
- **Fake clock** (`rc_posix_use_fake_clock`): time only advances when the test allows it, so results are deterministic.
- **Simulated HAL**: records every PWM/GPIO command; ideal motor model `encoder += ±duty·cps·dt`.
- **Fake host**: the test builds frames with `rc_protocol` itself, then reads the ACKs and telemetry.

## 5. Traceability

```
REQ-xxx-nnn (RC-SPEC-02) ──► TC-xxx-nnn (RC-TC, "Requirements" column) ──► JSON results ──► RC-TR
```

- Every test case in code carries exactly the same TC ID as in RC-TC (C: the `tc_entry_t` table; Python: `Suite.case(id, ...)`).
- `tools/run_tests.py` reads RC-SPEC-02 and RC-TC, merges the results, and builds the requirement → test → verdict matrix.
- The report flags these cases: test cases listed in the documents without results, results not listed in the documents, and method-T requirements without a test.

## 6. Criteria

### 6.1 Pass criteria for a test case

Every check (CHECK) in the test case holds, there is at least 1 check, and there are no exceptions or sanitizer errors.

### 6.2 Exit criteria for each phase

| Phase | Condition |
|---|---|
| Release for hardware testing | 100% of automated test cases (BLD, unit, integration, HST, SYS) pass; every *Mandatory* requirement with method T has at least one passing test |
| Release 1.0 | The above, plus 100% of HIL tests pass, and no High-severity issues remain in RC-OBS |

### 6.3 Issue severity

| Severity | Definition |
|---|---|
| High | May cause unintended motion, loss of a safety function, or a system hang |
| Medium | Incorrect function but the robot remains safe |
| Low | Minor deviation, documentation, usability |

## 7. How to run

```bash
make report          # every automated level + generate docs/test/RC-TR-test-report.md
make test            # run the tests only (no report)
./build/test_rc --list                 # list the C test cases
./build/test_rc --filter TC-SAF        # run one group
```

HIL tests are performed manually following the steps in RC-TC. Results are written to `docs/test/hil_results.json` in the format `{"results":[{"id":"TC-HIL-001","status":"PASS","checks":1,"failed":0,"messages":["note"]}]}`. `run_tests.py` merges this file into the report automatically.

## 8. Risks and limitations

| Risk | Impact | Mitigation |
|---|---|---|
| Embedded ports only compiled against stub headers, not run on a chip | HAL/RTOS integration defects only show up on the board | HIL-001..006 test set; flash step by step |
| Ideal motor model (no inertia, no friction) | PI parameters on the real machine will differ | TC-HIL-005: tune the PI on a real motor |
| System tests depend on the PC's real-time behaviour | May be flaky when the machine is overloaded | Timing margins; re-run before concluding there is a defect |
| PCA9685 internal oscillator off by ±10% | Servo angle errors | TC-HIL-002: calibrate with a logic analyzer |
