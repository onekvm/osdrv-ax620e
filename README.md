# osdrv-ax620e

English | [简体中文](README.zh-CN.md)

OneKVM's own video drivers for NanoKVM Pro (AX630C) and NanoKVM Go (AX620Q), built as out-of-tree kernel modules.

| Module | Source | Purpose |
| --- | --- | --- |
| `open_vin_csi2.ko` | `kernel/open_vin_csi2.c` | MIPI CSI-2 receiver and D-PHY (V4L2 subdev) |
| `open_vin_capture.ko` | `kernel/open_vin_capture.c` | VIN/IFE capture `/dev/video*`; buffers can be exported as dma-buf; MMAP is cacheable on lazy-cma; `G_PARM`/`ENUM_FRAMEINTERVALS` report the measured input frame rate |
| `ax630c_venc_vcmd.ko` | `kernel/vc8000e/` | VC8000E encoder command engine, frame buffer allocation and dma-buf import |
| `ax630c_venc_v4l2.ko` | `kernel/vc8000e/ax630c_venc_v4l2.c` | Optional V4L2 mem2mem encoder: YUYV input, H.264/H.265 output, for GStreamer `v4l2h264enc`/`v4l2h265enc` and ffmpeg `*_v4l2m2m`; packaged separately as `kernel-module-ax630c-venc-v4l2` |
| `ax630c_tdp.ko` | `kernel/ax630c_tdp.c` | TDP V4L2 mem2mem scaling and color conversion |
| `onekvm_ax630c_npu.ko` | `kernel/npu/` | NPU: power-up, contiguous buffers, OCM mapping, program launch and completion-interrupt wait; `/dev/onekvm-ax-npu`, interface `include/uapi/onekvm/ax630c_npu.h`. Written from observed hardware behavior and contains no vendor code; for user space see the `ax` backend of onekvm-npu |

| Path | Contents |
| --- | --- |
| `tools/ax630c_npu_dtb.py` | Adds the NPU node (`onekvm,ax630c-npu` on Pro, `onekvm,ax620q-npu` with `onekvm,lazy-cma` on Go; registers 0x3800000, OCM 0x3000000, PMU 0x2100000, SPI 38/42) under `/soc` in the Pro or Go DTB; the kernel dts does not describe the NPU, so the distro runs this after `ax620e_media_dtb.py` when packaging the boot DTB |
| `tools/ax620e_media_dtb.py` | Rewrites the Pro and Go DTBs when the distro packages the boot image |
| `kernel/vc8000e/vcenc/` | VC8000E register and bitstream-header generation code used by the V4L2 encoder, taken verbatim from onekvm-video-ax630c; provenance in `UPSTREAM.md` |
| `tests/` | Host tests: `make -C tests test` (includes DTB rewriting, frame-by-frame comparison of the encoder rate control against the reference implementation, the VIN frame-rate estimate, and the cache ownership of cached VIN mappings against a cache-line model) |

## Memory

On Pro, VIN and VENC share `onekvm-lazy-cma` by default. Capture frames are preferably migrated out of normal memory on demand, and large encoder blocks are preferably taken from the shared 96 MiB reusable CMA pool; freed buffers are kept for reuse and returned to Linux under memory pressure. The boot DTB retains the default 100 MiB CMA and the fixed 8 MiB command region. Go also uses a shared pool, with a default size of 64 MiB. The distro passes the machine's `ONEKVM_LAZY_CMA_POOL_MIB` to `ax620e_media_dtb.py` as `--lazy-pool-mib` when it packages the boot image. The size must be a multiple of 4 MiB, up to 96 MiB on Pro or 88 MiB on Go. A size of 0 keeps lazy CMA active with ordinary memory as its only source. Use 0 only for experiments that can run without the shared pool. On Pro, 4K30 under stress still needs about 90.9 MiB of CMA.

Devices select the shared supplier through the `onekvm,lazy-cma` phandle. VIN vb2 buffers are held and mapped by a dma-buf and exported as-is; VENC still returns bus addresses to user space, and its mmap keeps page references through the dma-buf. `vcmd_core.c` adapts the mmap entry point without modifying the `eswin/` vendor sources. After an allocation is FREEd or the device fd is closed, active VMAs keep holding the buffer; it enters the retained pool only when the last reference is dropped.

On a lazy-cma device tree VIN maps capture buffers cacheable to user space (module parameter `cached_mmap`, default on; it applies to mappings made afterwards). Cache ownership moves with the buffer: QBUF removes the user PTEs and writes back lines user space may have dirtied; the first access after DQBUF invalidates the buffer and maps it whole, one fault per frame. A client that never reads the pixels, such as Core, which passes frames on as dma-bufs, takes no fault and no cache operation. Counters are in `cached_mmap_stats` of the VIN platform device. The exported dma-buf and the no-map carveout layout stay uncached. On the NanoKVM Pro Desk a memcpy of one 1080p frame takes 3.2 ms through the cached mapping, fault and invalidate included, and 42 ms uncached.

Without this phandle, the original device trees remain supported:

- VIN: `dma_alloc_coherent()` allocates from the device CMA region. The buffer-count limit is estimated from actual usage: in a `no-map` region each block is rounded up to a power of two, in a CMA region to `CONFIG_CMA_ALIGNMENT` (1 MiB). At 4096×2160 each block is 17 MiB, so 96 MiB holds 5 blocks (the old 32 MiB-per-block estimate allowed only 3).
- VC8000E: when the region is `reusable`, each `HANTRO_IOCH_ALLOC_FRAMEBUF` calls `dma_alloc_pages()` and freeing returns the pages immediately; when it is still `no-map`, addresses are allocated within the fixed range as before. The user-space ABI is unchanged.
- Running `ax620e_media_dtb.py` without `--lazy-pool-mib` produces two separate reusable pools. Using the original kernel DTB keeps the no-map layout.

`tests/dma-lifetime.c` is an on-device test, built by the distro into the `ax620e-dma-lifetime-test` deploy artifact. With the video service stopped, it checks zeroing, rejection of cross-owner mappings, and active mappings during FREE/close/reclaim. `tests/vin-cached-mmap.c` (deploy artifact `ax620e-vin-cached-mmap-test`) runs on a lazy-cma device with the video service stopped and an input present: untouched mappings cost nothing, cached reads equal the uncached dma-buf view, data written through the mapping never reaches the next frame, and each frame costs one fault, invalidate and clean. Host layout tests still run with `make -C tests test`.

## V4L2 encoder

`ax630c_venc_v4l2` is an in-kernel client of `ax630c_venc_vcmd`: the VCMD driver registers the child device `ax630c-venc`, on which the encoder creates `/dev/videoN` and shares command scheduling with Core's user-space encoding sessions. The OUTPUT queue supports MMAP and DMABUF import; the CAPTURE queue is MMAP. Working buffers come from the default CMA. Rate control is an integer implementation (`ax630c_venc_rc.h`) that matches `vcenc_rc.h` in onekvm-video-ax630c frame for frame. Statistics are in `/sys/bus/platform/devices/ax630c-venc/stats`.

Zero-copy usage: `v4l2src io-mode=dmabuf ! v4l2h264enc output-io-mode=dmabuf-import` measured 60 fps at 1080p60 on the NanoKVM Pro Desk with about 6% process CPU. ffmpeg 8's `v4l2` input and `*_v4l2m2m` only use MMAP copies: with the cached VIN mapping (lazy-cma layout) 1080p60 runs at 60 fps with about 49% process CPU, also with the default output and `-r 60`; with the no-map carveout layout the mapping is uncached, giving about 24.5 fps with about 117% process CPU. VIN measures the input frame rate from frame-done timestamps and reports it through `G_PARM` and `ENUM_FRAMEINTERVALS` (n/1 or n×1000/1001 when close to a standard rate), so ffmpeg and GStreamer get 60 fps and the matching encoder level without being given a frame rate; until the input has been captured once after boot the rate is reported as unknown. There the copy path cannot keep up with constant 60 fps output: both the default output and `-r 60` insert duplicate frames and the backlog keeps growing, so add `-fps_mode passthrough`. A capture size larger than the input delivers no frames (DQBUF blocks), and the first stream at the correct size after that may also deliver none; streaming again recovers. Each queue holds at most 16 buffers, all from the default CMA.

These drivers originally lived in `drivers/media/platform/axera/` of `linux-6.18-ax620e`; their commit history moved into this repository along with the directory.

Required kernel options (built-in or modular): `VIDEO_DEV`, `MEDIA_CONTROLLER`, `VIDEO_V4L2_SUBDEV_API`, `V4L2_FWNODE`, `V4L2_MEM2MEM_DEV`, `VIDEOBUF2_CORE`, `VIDEOBUF2_V4L2`, `VIDEOBUF2_MEMOPS`, `VIDEOBUF2_DMA_CONTIG`, `DMA_SHARED_BUFFER`, `MFD_SYSCON`.

See [AGENTS.md](AGENTS.md) for build instructions and constraints.
