# TLSF Allocator Unity Unit Tests

On-device Unity unit test suite for the optional RT-Thread TLSF memory allocator
(`rtos/rtthread/src/tlsf.c` and `rtos/rtthread/include/rttlsf.h`).

| Test Case | Harness | Suites Included | Requirements |
| :--- | :--- | :--- | :--- |
| `tlsf.qemu` | `unity` | `tlsf_core`, `tlsf_sys`, `tlsf_retention` | QEMU (`qemu_sf32lb52x`), no hardware required |
| `tlsf.board` | `unity` | `tlsf_core`, `tlsf_sys`, `tlsf_retention` | Any HCPU board |

## Suites

- `tlsf_core` (`src/test_tlsf_core.c`): exact block coalescing and byte conservation, boundary and integer-overflow guards, power-of-two and large-alignment `rt_tlsf_memalign()`, in-place and relocating `rt_tlsf_realloc()`, multi-pool add/remove and overlap guards, and `rt_tlsf_check()` corruption resilience.
- `tlsf_sys` (`src/test_tlsf_sys.c`): `rt_malloc` / `rt_calloc` / `rt_realloc` / `rt_free` / `rt_malloc_align` / `rt_free_align`, heap statistics and `rt_mem_is_sysheap()`, allocation/free hooks, secondary fallback heap spill and `-RT_EBUSY` unlink guards, private heap isolation, and FinSH diagnostics (`memcheck`, `list_tlsf`, `memtrace`).
- `tlsf_retention` (`src/test_tlsf_retention.c`): uncompressed and compressed backup/restore roundtrips, decompression failure recovery/retry, pool-filtered selective backup/restore, tampered stream rejection, and full/filtered coredump export.

## Quick Start

```bash
# Windows PowerShell: . .\export.ps1
# Linux/macOS:        source ./export.sh

# List and plan test cases
sdk.py test list -T tests/rtos/tlsf
sdk.py test plan -T tests/rtos/tlsf -t tlsf.qemu
sdk.py test plan -T tests/rtos/tlsf -p sf32lb52-lcd_n16r8

# Run under QEMU (no board required)
sdk.py test run -T tests/rtos/tlsf -t tlsf.qemu

# Run on a connected HCPU board via Lab Agent
sdk.py test run -T tests/rtos/tlsf -t tlsf.board -p sf32lb52-lcd_n16r8
```

## Manual Build

```bash
cd tests/rtos/tlsf/project
scons --board=qemu_sf32lb52x -j8
```
