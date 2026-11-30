# robot_core documentation set

Specification and test documentation for **robot_core**, the shared firmware layer that runs on a microcontroller and can control many kinds of robots.

| Attribute | Value |
|---|---|
| Product | robot_core |
| Software version | see the `VERSION` file in the root directory (currently 1.1.0) |
| Documentation set version | 1.2 |
| Status | Draft for review |

## Document index

### Specifications (`spec/`)

| ID | File | Contents |
|---|---|---|
| RC-SPEC-01 | [spec/RC-SPEC-01-overview.md](spec/RC-SPEC-01-overview.md) | Scope, terminology, system context, constraints |
| RC-SPEC-02 | [spec/RC-SPEC-02-requirements.md](spec/RC-SPEC-02-requirements.md) | List of requirements with IDs `REQ-xxx-nnn` (traceability source) |
| RC-SPEC-03 | [spec/RC-SPEC-03-architecture.md](spec/RC-SPEC-03-architecture.md) | Layered architecture, data flow, threading/locking model, memory |
| RC-SPEC-04 | [spec/RC-SPEC-04-protocol.md](spec/RC-SPEC-04-protocol.md) | Host ↔ MCU communication interface specification (ICD) |
| RC-SPEC-05 | [spec/RC-SPEC-05-porting-api.md](spec/RC-SPEC-05-porting-api.md) | Public API, OSAL, HAL, driver and profile interfaces |
| RC-SPEC-06 | [spec/RC-SPEC-06-drivers-profiles.md](spec/RC-SPEC-06-drivers-profiles.md) | Detailed behaviour of each built-in driver and profile |
| RC-SPEC-07 | [spec/RC-SPEC-07-safety.md](spec/RC-SPEC-07-safety.md) | State machine, safety mechanisms, failure scenario analysis |
| RC-SPEC-08 | [spec/RC-SPEC-08-configuration.md](spec/RC-SPEC-08-configuration.md) | Data-driven robot description, configuration validation rules |

### Testing (`test/`)

| ID | File | Contents |
|---|---|---|
| RC-TP | [test/RC-TP-test-plan.md](test/RC-TP-test-plan.md) | Test plan: strategy, test levels, environment, criteria |
| RC-TC | [test/RC-TC-test-cases.md](test/RC-TC-test-cases.md) | List of test cases `TC-xxx-nnn`, traced to requirements |
| RC-TR | [test/RC-TR-test-report.md](test/RC-TR-test-report.md) | Result report (**auto-generated**, do not edit by hand) |
| RC-OBS | [test/RC-OBS-observations.md](test/RC-OBS-observations.md) | Observations and issues recorded during testing (hand-written, inserted into the report) |

## Conventions

- **Requirement IDs** have the form `REQ-<group>-<number>`, e.g. `REQ-SAF-003`. Each requirement is defined exactly once, in RC-SPEC-02. Other documents reference these IDs.
- **Test case IDs** have the form `TC-<group>-<number>`, e.g. `TC-SAF-003`. The same ID is used in the RC-TC document, the test code (C and Python) and the RC-TR report, so a requirement can be traced to its tests and their results.
- The keywords **MUST / MUST NOT / SHOULD / MAY** are to be interpreted as described in RFC 2119.
- Units: angles in rad, lengths in m, time in s (or explicitly ms, µs).

## Regenerating the test report

```bash
make report        # run every test level and overwrite docs/test/RC-TR-test-report.md
```

The report is always generated from real test runs. For manual notes, write them in `RC-OBS-observations.md`; do not edit RC-TR directly.

## Change history

| Version | Date | Contents |
|---|---|---|
| 1.0 | 2026-11-29 | First version for robot_core 1.0.0 |
| 1.1 | 2026-11-30 | robot_core 1.0.1: fixed the telemetry schedule under jitter (OBS-007), added TC-TLM-004, tightened REQ-TLM-001 |
| 1.2 | 2026-11-30 | robot_core 1.1.0: run-time joint calibration (SET/GET_JOINT_CALIB, JOINT_CALIB), REQ-CFG-006, TC-CFG-005; `rc_robot_t` 1896 bytes |
