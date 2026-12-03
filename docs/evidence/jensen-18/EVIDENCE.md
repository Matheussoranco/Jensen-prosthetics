# Jensen #18: servo writes

Author: Claude Code. Base: `3c398ce`.

## Change

`ServoBus::write()` computes the OFF count from the verified prescale and calls `setPWM()`. The value is cached only
if the chip takes it; otherwise the next call sends it again. The compile-only stub no longer declares
`writeMicroseconds()`, so the host check fails if it is used again.

## Verification (host only)

- Core tests: 138 run, 0 failed.
- HAL tests against Adafruit PWM Servo Driver 3.0.3 and the register model: 19 run, 0 failed.
- With the old `write()`, the three new fault tests fail.
- Pulse counts equal the library's for every width from 500 to 2500 µs.
- 8 application sources compile with `-Wall -Wextra -Werror` (clang). `check_app_syntax.py` could not run with the
  local compiler shim; CI runs it.

## Not verified

No hardware. The failed-read behaviour is that of the library source and a fake that leaves the buffer untouched.
A write that keeps failing is retried every tick but does not mark the bus unhealthy; whether it should is a safety
behaviour decision for the owner.
