/*
 * sweet_drm.h: what libdrm looks like inside the window server on this port.
 *
 * Mesa's panfrost driver reaches the kernel only through libdrm
 * (src/panfrost/lib/kmod/panfrost_kmod.c) plus one mmap. Neither a /dev/dri
 * node nor libdrm itself exists on iOS, so this port answers those calls in
 * user space on top of RedwoodMali's user client (RosemaryMali.cpp), the same
 * way ios-unsweet's sweet_drm_pan.c answers them for its SweetMali and
 * ios-sailfish's sweet_drm.c for its freedreno.
 *
 * The kernel side is the Linux panfrost UAPI verbatim: one request selector
 * per DRM_IOCTL_PANFROST_*, with the ioctl's own structure passed in and the
 * answer written back into the same structure.
 */
#ifndef SWEET_DRM_H
#define SWEET_DRM_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* RedwoodMali's selectors (iokit/Kernel/arm/RosemaryMali.cpp). */
#define SWEET_SEL_GEM_CLOSE     0x09
#define SWEET_SEL_SUBMIT        0x40
#define SWEET_SEL_WAIT_BO       0x41
#define SWEET_SEL_CREATE_BO     0x42
#define SWEET_SEL_MMAP_BO       0x43
#define SWEET_SEL_GET_PARAM     0x44
#define SWEET_SEL_GET_BO_OFFSET 0x45
#define SWEET_SEL_MADVISE       0x48
#define SWEET_SEL_SURFACE       0x7e    /* an IOSurface's memory as a buffer */

/*
 * A device handle is an index into the table below, not a file descriptor:
 * Mesa keeps the number it gets from drmOpen/drmOpenRender and hands it back
 * to every drmIoctl, so it only has to be stable and small.
 *
 * The kernel connection is made once per process. Two window servers do not
 * exist, and a second connection would get a second GPU address space, which
 * is exactly what the "one AS for every client" design avoids.
 */
int sweet_drm_open(void);
void sweet_drm_close(void);
void *sweet_drm_handle(void);           /* the io_connect_t, for the EAGL layer */

/* The mmap Mesa would do on the DRM fd: the kernel's write-combined mapping. */
void *sweet_drm_bo_map(uint32_t handle, size_t size);

/* The text image of an IOSurface drawn by the GPU (EAGL texImageIOSurface). */
int sweet_drm_import_iosurface(uint32_t surface_id, uint32_t *handle);

/* Counters the layer logs: jobs submitted, and how they ended. */
extern uint32_t sweet_drm_submits;
extern uint32_t sweet_drm_failed;

#ifdef __cplusplus
}
#endif

#endif /* SWEET_DRM_H */