# DotBot v3 (SwarmIT sandbox)

Inria's [DotBot](https://github.com/DotBots) v3: a differential-drive robot on an
nRF5340, positioned by Lighthouse 2 (LH2), on a Mari radio network. User code
runs as a TrustZone **non-secure "sandbox" image** under the SwarmIT
bootloader and is flashed **over the air** through the Mari gateway. There is
no Zephyr on the robot: images are built with plain CMake and GCC.

The element that uses this board is [`examples/element/dotbot`](../../../examples/element/dotbot/README.md).

## Versions

These must match each other and the robots:

| Piece | Version | Where |
|---|---|---|
| SwarmIT bootloader + network core on the robots | **0.12.0** | `dotbot device flash swarmit-sandbox` |
| Bootloader call table | 0.12.0 | `swarmit_nsc_0.12.0.ld`, `swarmit.h` |
| DotBot-libs (drivers, `dotbot_control`) | `228ce9a` (= DotBot-firmware 1.26.0) | `west.yml`, project `dotbot-libs` |
| PyDotBot on the host | 0.34.0 | `uv tool install 'pydotbot[calibrate]==0.34.0'` |

Moving to another SwarmIT release means regenerating `swarmit_nsc_<ver>.ld`
from that release's `cmse_implib.a` (its header says how), checking
`swarmit.h` against its `cmse_implib.h`, and moving `dotbot-libs` to the
DotBot-firmware release built for it. Upstream is changing quickly; an image
whose table does not match the bootloader calls the wrong functions.

## What is here

| File | Purpose |
|---|---|
| `toolchain-gcc-arm.cmake` | CMake toolchain: the Zephyr SDK's `arm-zephyr-eabi-gcc` (or `arm-none-eabi-gcc`) |
| `dotbot_v3.cmake` | `dotbot_v3_add_image()`: flags, defines and includes of DotBot-firmware's SES sandbox project, linking, `.bin` |
| `sandbox_nrf5340_app.ld` | GNU linker script equivalent to the SES memory map + placement (flash `0x10000`, RAM `0x20020000`–`0x20040000`) |
| `swarmit_nsc_0.12.0.ld`, `swarmit.h` | The bootloader's 16 non-secure-callable entry points and their prototypes |
| `dotbot_platform.c/.h` | RTC time base, `k_msleep`, and the 10 ms cooperative background task |
| `dotbot_compat.c`, `zephyr_compat/` | Stand-ins for the few Zephyr calls `transport.c`/`gossip.c` make; logs to SwarmIT's log channel |
| `tapestry_dotbot_config.h` | The `CONFIG_*` values Kconfig would provide |
| `substrate_dotbot.c/.h` | Tapestry's substrate over Inria's `dotbot_control`: wheel speeds, LH2 + encoder pose, LED, dashboard advertisement |

## How it runs

- **No RTOS.** Tapestry's loop runs every 100 ms and blocks in `k_msleep`
  (auto-ID blocks for seconds). While anything sleeps, the platform runs the
  substrate's control tick every 10 ms in thread context: encoders, the LH2
  fix, `db_control_tick()` (wheel speed loops, pose estimator), motors, and
  the advertisement. The wheels stay under control and the watchdog stays fed.
- **Watchdog.** SwarmIT resets the image if `swarmit_keep_alive()` is not
  called for 1 s. The control tick calls it with every fix read.
- **Thread context only** for the position, log and keep-alive calls (they take
  a shared-memory mutex): never from an interrupt handler.
- **Memory.** The element links an 8 KB stack and a 4 KB heap; `_sbrk` is
  bounded to the heap (newlib's would grow into the stack). DotBot-libs'
  startup (`nRF/System/cpu.c`) hangs on a non-empty `.tdata`; the linker
  script asserts it stays empty.
- **Frames.** DotBot-libs' estimator: mm in the LH2 site frame, heading 0 facing +y,
  growing with (left − right) wheel travel. Tapestry: logical units, heading 0
  facing +x. `substrate_dotbot.h` has the mapping.

## Hardware notes (from bring-up)

- **Power.** The USB-C debug chip only enumerates while the supercap is
  charged, despite the hardware page: keep a 6–18 V barrel charger
  (5.5 × 2.5 mm, centre positive) on J4 at the bench.
- **Flashing over USB-C** (bootloader, debug): nrfjprog 10.24.x with J-Link 9.x
  prints harmless `error -256` lines that pydotbot reads as failures; a wrapper
  filtering them, installed as both `nrfjprog` and `nrfjprog.exe` ahead of the
  real one on `PATH`, works around it. Keep only one probe attached while
  flashing.
- **Gateway** (nRF5340 DK, `dotbot device flash mari-gateway --schedule tiny`):
  may need a pin reset (`nrfjprog -f NRF53 --pinreset`) to start after a
  flash. Robots rejoin a re-flashed gateway only after a power cycle, and join
  `tiny` slowly (one to two minutes).
- **LH2** must be calibrated (`dotbot swarm calibrate-lh2`) before the robot
  can acquire a heading.
