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

## Review round on `b31c068f` (Lead, changes requested)

1. A second outage during a wait kept the earlier consent window. Now every tick
   with a bad bus after the self-test restarts the window and the button-release
   qualification. Four core tests added; three failed before the fix, and the
   fourth was corrected to fail for the intended reason.
2. `cal digit` could energise the outputs between the bus recording an outage and
   the controller consuming it. The entry now requires
   `ServoBus::readyForDirectControl()`. A HAL test covers that method across the
   outage-then-recovery order. The CLI call itself is only compile-checked: the
   host tests do not build `serial_cli.cpp` into a runnable binary.

`wearer_cannot_resume_into_a_dead_bus` changed: it accepted a hold that had begun
while the bus was down.

## Review round on `1e3d131` (Lead, changes requested)

A severe fault during the 0.4 s boot self-test moved the machine to
SafeTorqueOff, the test never ran, and consent only refused a *failed* test. A
park during boot did the same. Consent now requires `SelfTestPassed`, and the
controller runs the test until it has a verdict, restarting its timer on every
bad-bus tick. Three tests added covering three interruptions with valid and
invalid configurations; with the invalid one all three resumed before the fix.

## Run

| Check | Result |
|:--|:--|
| `python firmware/tools/run_core_tests.py` | 150 tests, 0 failed |
| `python firmware/tools/run_hal_tests.py` | 24 tests, 0 failed |
| 8 application and HAL sources, `-c -Wall -Wextra -Werror` against stubs | clean |

The ESP32 target build runs in CI. Local compiler: `ziglang` clang.

## Not verified

No hardware was run. Nothing here shows that a servo stays unpowered on a real
board through a restart or a bus fault; `verification/README.md` lists those as
`PENDING`.
