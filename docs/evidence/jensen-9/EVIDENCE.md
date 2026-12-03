# Jensen #9: when the hand waits for the wearer

Agent decision under the owner's delegation of 2026-12-03. Author:
claude-code/sonnet-5.5. Stacked on the #18 fix (PR #19).

## Decisions

1. **Every ESP32 boot waits** (option B of the issue). The suggested option A
   (wait only after unexpected resets) rests on `esp_reset_reason()` telling a
   rail dip from a switch-on. Nobody has measured that: no hand has been
   assembled. B needs no hardware assumption. Cost: one deliberate act at every
   switch-on. Moving to A later is a relaxation that bench data can justify.
2. **Any bus outage latches.** Resuming by itself re-grips without the wearer
   asking, and an intermittent wire would do it repeatedly. So that one corrupted
   transaction does not cost a resume, `poll()` reads twice before declaring an
   outage.
3. **Three refused writes in a row on one channel are an outage.** The #18 fix
   resends a refused write; a channel that keeps refusing cannot be commanded.
   Torque is removed through /OE and the rail, not over I2C.

## Behaviour change

- Switch-on no longer energises the hand. This is the intended change.
- The two tests that asserted automatic resume after an outage now assert the
  opposite, then resume as the wearer.
- The test rig's `reset()` now switches on and resumes; `powerOn()` stops at the
  wait.

## Run

| Check | Result |
|:--|:--|
| `python firmware/tools/run_core_tests.py` | 143 tests, 0 failed |
| `python firmware/tools/run_hal_tests.py` | 23 tests, 0 failed |
| application and HAL sources, `-c -Wall -Wextra -Werror` against stubs | clean |

The ESP32 target build runs in CI. Local compiler: `ziglang` clang.

## Not verified

No hardware was run. Nothing here shows that a servo stays unpowered on a real
board through a restart or a bus fault; `verification/README.md` lists those as
`PENDING`.
