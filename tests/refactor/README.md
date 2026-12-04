# Native regression suite for the firmware refactor

From a clean checkout, run:

```sh
python3 tests/refactor/run.py
python3 tests/refactor/run.py --suite r7 --suite r2-confirm
```

Use `--repo /path/to/clean/firmware-checkout` to test another compatible
checkout, and `--expect-sha <full-commit>` to pin it. This suite is opt-in
and does not touch the old `tests/control` or `tests/vision` entry points.
It needs Python 3.8+, Git, Bash, a native GCC-compatible `cc`/GNU ELF
linker (including `--wrap`), binutils `nm`, awk, and GNU `timeout`.
Use Linux x86-64 with GCC/binutils for the verified environment. Each
probe builds in a temporary directory and compares emitted output to the
full byte-for-byte golden trace, not merely the digest or pass count.
Failure reports the first differing trace row. No network, devices, ARM
toolchain, or edits to the checkout are needed.

## Coverage and provenance

`manifest.json` records the firmware anchor, each imported VER fixture and
its original source SHA-256, and the exact raw trace SHA/row counts. All
packaged goldens are the traces independently reproduced on G2 firmware
`d9bde813ab30aa8149fa8e13c30a779a24517762`, gzip-compressed to retain the full
evidence without adding multi-megabyte text files. The suite re-executes
the probes on the requested checkout, validates their exit status and
trace bytes, and independently recounts named cases/assertions when
applicable. Not every trace row is an assertion.

The historical standalone suites are **not passing** on the anchor: prior
independent attempts were blocked at compilation. The legacy control suite
expects APIs/types such as `App_RunOnce`, its stop enums, and `SonicResult`;
the legacy vision suite expects types/fields/constants such as
`Vision_Status_t`, `Target`, and `VISION_TARGET_VALID`. They are not run or
fixed here. This runner reuses the native HAL/simulation sources from
`tests/control`, not its stale test entry point.

- **r7 (G2):** 34 cases / 192 assert lines. Finish-marker scheduling,
  signed output retention, deadline sampling, clock faults/cancellation,
  and operator priority including a key seen in the second sample.
- **r2-confirm (E2):** 28 / 322. Cycle-counter confirmation, sensor
  order, stop/fault conditions, service suppression, and pickup handoff.
- **pickup (D2):** 29 / 414. Dedicated grab waveform, four timed holds,
  late/wrapped steps, commit ordering, terminal cancellation and legacy
  synchronous entry. The retained E2 projection supplies the new
  confirmation boundary before the same D2 observations.
- **placement-full (F1):** 27 / 60,818. Full R3 waveform, stop/fault and
  release/handoff boundaries, including modeled per-millisecond polls.
  `r3-main` and `placement-profiles` retain the earlier scheduler and
  profile-specific checks as separate probes.
- **ordered-motor, line-follower, boot-main, reverse-stops,
  r2-stage-guard, route-retained:** retained ordered PWM and IR outputs,
  unaffected boot/main projections and scoped routing/stop observations.

Some fixture files are both harnesses and compositional source templates:
`r7_g1_template.py` and `pickup_template.py` are not separate suites. Their
embedded C and compile setup are retained for the transferred VER probes.
Port changes are intentionally limited to package-relative source lookups,
the existing retained case selections, the F1 historical commit assertion
(now the runner clean/SHA check), and the clock-symbol adapter for older
probes. Running on a newer revision does not claim historical hashes as
proof that its trace passed.

### Superseded comparisons

- G1's blocking R7 approval trace is historical; current R7 behavior uses
  the G2 timed scheduler. Retained route rows exclude old R7 mode 12.
- The retained broad route projection uses cases 0, 1, 4–11 and 13:
  cases 2/3 use obsolete pre-D2 pickup completion, and 12 predates G2.
  Use the dedicated D2/E2/G2 probes for those behaviors.
- Legacy boot/main case 1 expected FINISH at a fixed time with the old
  synchronous R7 wait. The retained subset is cases 0 and 2–7; current
  finish scheduling is covered by the dedicated G2 probe.
- The original P2-A end-to-end reverse/pickup rows use superseded downstream
  timing. The retained reverse-stops fixture runs cases 3–7; the E2 and D2
  probes cover the current confirmation and grip.
- The rejected E2 fallback fixture and candidate are not packaged. Timing
  fault cases assert the accepted terminal behavior, not a blocking fallback.

## What the native mocks do not establish

These tests compile selected production C against the historical HAL shim.
The harness controls IR reads, key inputs, HAL tick, fake DWT/CoreDebug
registers, and simulated peripheral side effects; GNU link wrappers
observe calls or drive dispatch edges. OLED/serial service cadence is
observed, not measured on devices. Older unaffected probes link a fixed
clock symbol; primary clock tests explicitly advance the modeled DWT.
The F1/D2 harness expands the pinned production `Delay_ms` body against
simulated time and stop polling, not an actual DWT busy-wait or CPU budget.
A detected mock stall is not proof of watchdog coverage if both clocks or
the dispatcher stop. The traces do not establish physical timing, travel,
braking, pickup/placement success, echo capture, UART reliability, or
actual servo power. ARM build and bench/track checks remain separate.
