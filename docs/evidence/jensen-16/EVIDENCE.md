# Jensen #16

The HAL now requires all 16 PCA9685 channel-off writes to succeed before it reports a healthy configuration. Configuration still requires the existing register readback. A failed write leaves the bus unavailable and allows the existing recovery loop to retry. Retrying the entire sweep avoids trusting cached state after a partial configuration.

## Validation

- Parent revision `bc641170d3c3e9a85d9929d8ffa78b0a036c1fc3`.
- Ran `python firmware/tools/run_hal_tests.py --library <local Adafruit PWM Servo Driver 3.0.3>` through a Windows compatibility wrapper that directed the runner's C++ compiler invocation to Zig C++. Used the pinned upstream driver with the repository's host I2C fakes.
- With the tests against the parent implementation, both regressions failed, exit 1. With the fix, all 15 HAL tests passed, exit 0.
- Injected one full-off write failure with readable configuration registers. The cases cover rejected writes at boot, rejected writes during recovery, and a successful retry after the fault clears.

Software readiness is conditional on CI and independent review. The tests use host fakes. No physical device was energized or tested. The restart decision is tracked in #9.
