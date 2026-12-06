# userland/sweetgl — getting CoreAnimation onto the Mali-G76

The kernel side of this port already runs the GPU: `bsd/dev/rosemary_gpu.c` powers the MFG
domains, `bsd/dev/rosemary_mali.c` keeps four-level page tables and a job queue, and
`iokit/Kernel/arm/RosemaryMali.cpp` publishes a user client that speaks the Linux panfrost
UAPI (patches 0146–0160, `rosemarygpu=5`). What is missing is the userland half: the library
that CoreAnimation loads instead of its software rasteriser.

This directory is that half. It follows the two ports that have already done it on Mali and
Adreno respectively:

| Port | GPU | What it contributes |
|---|---|---|
| `Wojtacho/ios-unsweet` | Mali-T720 | `sweet_drm_pan.c` (panfrost DRM emulation), Mesa build for iOS, EAGL shim |
| `joranv1/ios-sailfish` | Adreno 530 | `tools/sweetgl/` — `eagl.c`, `adapt.py`, dispatch tables, `mesa.patch` |
| `orhunnx/ios-a5xelte` | Mali-T720 | design notes: panfrost kernel audit, Metal↔Mali boundaries |

## What is here now

| File | State |
|---|---|
| `sweet_drm.h` | the libdrm surface and the selector map, done |
| `include/xf86drm.h` | libdrm subset Mesa compiles against, done |
| `sweet_drm_pan.c` | DRM emulation over RedwoodMali: create/mmap/close BO, submit, wait, get_param, get_bo_offset, advise, IOSurface import, version. Syncobj, prime and perfcnt fail on purpose so kmod falls back to implicit fences. Done, not yet compiled |
| `build.sh`, `mesa-fixup.py`, `adapt.py`, `eagl.c` | **missing** — next step |

## The ABI, as the kernel implements it

`RosemaryMali.cpp` passes the Linux structure through unchanged and writes the answer back
into the same memory (`IOConnectCallStructMethod`, input and output are the same buffer):

| Selector | Request | Structure |
|---|---|---|
| `0x09` | GEM_CLOSE | `{u32 handle, pad}` |
| `0x40` | PANFROST_SUBMIT | `drm_panfrost_submit`; the queue's sequence number comes back in `jc` |
| `0x41` | PANFROST_WAIT_BO | `{u32 handle, pad; s64 timeout_ns}` |
| `0x42` | PANFROST_CREATE_BO | `{u32 size, flags, handle, pad; u64 offset}` |
| `0x43` | PANFROST_MMAP_BO | `{u32 handle, flags; u64 offset}`, offset = handle << 12 |
| `0x44` | PANFROST_GET_PARAM | `{u32 param, pad; u64 value}` |
| `0x45` | PANFROST_GET_BO_OFFSET | `{u32 handle, pad; u64 offset}` |
| `0x48` | PANFROST_MADVISE | `{u32 handle, madv, retained}` |
| `0x7e` | IOSurface | `redwood_surface` — the pixels of a CA layer as a buffer |

A buffer's memory is published as client memory of type `handle`, so `sweet_drm_bo_map()`
takes it with `IOConnectMapMemory64(conn, handle, …)`.

## Next steps

1. `mesa-fixup.py` — redirect Mesa's `os_mmap`/`pan_kmod` file operations to `sweet_drm_bo_map`
   and `drmIoctl` (the same hooks unsweet uses, adapted to the selectors above).
2. `build.sh` — cross-build Mesa for iOS arm64 with `-Dgallium-drivers=panfrost`,
   `-Dplatforms=`, `-Dgbm=disabled`, static libs, then link `sweetgl.dylib` with
   `sweet_drm_pan.c` and `eagl.c` (from sailfish's `tools/sweetgl`, which is generic).
3. CI job (macOS) producing `sweetgl.dylib`, ad-hoc signed, zero-padded to a fixed size.
4. Injection into `backboardd` (the `sweetinject`/`safeinject` mechanism this port already
   uses for other libraries) plus `rosemarygpu=5`.