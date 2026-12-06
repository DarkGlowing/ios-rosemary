/*
 * sweet_drm_pan.c: libdrm + panfrost DRM emulation for Mesa on this port.
 *
 * Mesa's panfrost driver (src/panfrost/lib/kmod/panfrost_kmod.c and
 * src/gallium/drivers/panfrost) talks to the kernel only through the libdrm
 * calls declared in xf86drm.h and one mmap. This file answers them on top of
 * RedwoodMali's user client (RosemaryMali.cpp), which passes the Linux
 * panfrost UAPI structures through unchanged:
 *
 *   DRM_IOCTL_PANFROST_CREATE_BO      0x42  struct sweet_panfrost_create_bo
 *   DRM_IOCTL_PANFROST_SUBMIT         0x40  struct sweet_panfrost_submit
 *   DRM_IOCTL_PANFROST_WAIT_BO        0x41  struct sweet_panfrost_wait_bo
 *   DRM_IOCTL_PANFROST_MMAP_BO        0x43  struct sweet_panfrost_mmap_bo
 *   DRM_IOCTL_PANFROST_GET_PARAM      0x44  struct sweet_panfrost_get_param
 *   DRM_IOCTL_PANFROST_GET_BO_OFFSET  0x45  struct sweet_panfrost_get_bo_offset
 *   DRM_IOCTL_PANFROST_MADVISE        0x48  struct sweet_panfrost_madvise
 *   DRM_IOCTL_GEM_CLOSE               0x09  struct sweet_gem_close
 *   (an IOSurface)                    0x7e  struct redwood_surface
 *
 * Deliberate differences from linux, each one measured in the kernel side:
 *
 *   - MMAP_BO answers offset = handle << 12. The kernel's mapping is taken by
 *     IOConnectMapMemory64 with the handle as the memory type, so the offset
 *     is only a token that gets a unique nonzero value; a client that really
 *     mmaps it would map nothing.
 *   - SUBMIT is queued, and the number it returns in `jc` is the sequence the
 *     jobs run in (RedwoodMali's worker thread). Nothing blocks here: the
 *     waits below do.
 *   - WAIT_BO waits for the last sequence number the buffer was submitted
 *     with, and flushes the processor's cache lines of the kernel's mapping
 *     when it returns, because the Mali does not look into that cache.
 *   - No syncobjs, no dma-buf, no perfcnt. Mesa checks and falls back to
 *     implicit fences (pan_kmod.c: has_syncobj stays false), which is what the
 *     buffer waits above implement.
 *
 * Boot-arg sweetgl=0 on the kernel side, or SWEETGL_SYNC=1 here, is not
 * needed: a submit that cannot be queued returns its own error and the layer
 * reports it.
 */
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <mach/mach_time.h>
#include <IOKit/IOKitLib.h>

#include "sweet_drm.h"
#include "xf86drm.h"

/* The kernel's structures, byte for byte (RosemaryMali.cpp). */
struct sweet_gem_close {
	uint32_t handle, pad;
};

struct sweet_panfrost_submit {
	uint64_t jc;
	uint64_t in_syncs;
	uint32_t in_sync_count;
	uint32_t out_sync;
	uint64_t bo_handles;
	uint32_t bo_handle_count;
	uint32_t requirements;
};

struct sweet_panfrost_wait_bo {
	uint32_t handle, pad;
	int64_t timeout_ns;
};

struct sweet_panfrost_create_bo {
	uint32_t size, flags, handle, pad;
	uint64_t offset;
};

struct sweet_panfrost_mmap_bo {
	uint32_t handle, flags;
	uint64_t offset;
};

struct sweet_panfrost_get_param {
	uint32_t param, pad;
	uint64_t value;
};

struct sweet_panfrost_get_bo_offset {
	uint32_t handle, pad;
	uint64_t offset;
};

struct sweet_panfrost_madvise {
	uint32_t handle, madv, retained;
};

struct redwood_surface {
	uint32_t surface;
	uint32_t handle;
	uint64_t size;
	uint32_t offset, rowBytes;
	uint32_t width, height, pixelFormat, planes;
};

/* DRM ioctl numbering, from drm.h and panfrost_drm.h (DRM_COMMAND_BASE = 0x40). */
#define PANFROST_IOCTL(n)        (0x40 + (n))
#define PANFROST_SUBMIT          0
#define PANFROST_WAIT_BO         1
#define PANFROST_CREATE_BO       2
#define PANFROST_MMAP_BO         3
#define PANFROST_GET_PARAM       4
#define PANFROST_GET_BO_OFFSET   5
#define PANFROST_PERFCNT_ENABLE  6
#define PANFROST_PERFCNT_DUMP    7
#define PANFROST_MADVISE         8
#define PANFROST_DEV_QUERY       9

uint32_t sweet_drm_submits;
uint32_t sweet_drm_failed;

static pthread_mutex_t sweet_lock = PTHREAD_MUTEX_INITIALIZER;
static io_connect_t sweet_conn = 0;
static int sweet_fd = -1;

static uint64_t
now_ms(void)
{
	static mach_timebase_info_data_t tb;

	if (tb.denom == 0) {
		mach_timebase_info(&tb);
	}
	return mach_absolute_time() * tb.numer / tb.denom / 1000000ull;
}

int
sweet_drm_open(void)
{
	io_service_t service;
	kern_return_t kr;

	pthread_mutex_lock(&sweet_lock);
	if (sweet_conn != 0) {
		pthread_mutex_unlock(&sweet_lock);
		return sweet_fd;
	}
	service = IOServiceGetMatchingService(MACH_PORT_NULL,
	    IOServiceMatching("RosemaryMali"));
	if (service == 0) {
		/* The service is registered by the kernel before userland starts; a miss
		 * here means the kernel was built without 0151 or the GPU was not kept
		 * (rosemarygpu=5). Say so once, with the number Mesa will see. */
		fprintf(stderr, "sweet-gl: no RosemaryMali service (rosemarygpu=5?)\n");
		pthread_mutex_unlock(&sweet_lock);
		return -1;
	}
	sweet_conn = 0;
	kr = IOServiceOpen(service, mach_task_self(), 0, &sweet_conn);
	IOObjectRelease(service);
	if (kr != KERN_SUCCESS || sweet_conn == 0) {
		fprintf(stderr, "sweet-gl: IOServiceOpen -> 0x%x\n", kr);
		sweet_conn = 0;
		pthread_mutex_unlock(&sweet_lock);
		return -1;
	}
	sweet_fd = 1;                   /* not a descriptor: a stable small number */
	fprintf(stderr, "sweet-gl: GPU connected\n");
	pthread_mutex_unlock(&sweet_lock);
	return sweet_fd;
}

void
sweet_drm_close(void)
{
	pthread_mutex_lock(&sweet_lock);
	if (sweet_conn != 0) {
		IOServiceClose(sweet_conn);
		sweet_conn = 0;
	}
	sweet_fd = -1;
	pthread_mutex_unlock(&sweet_lock);
}

void *
sweet_drm_handle(void)
{
	return (void *)(uintptr_t)sweet_conn;
}

/*
 * One request: the structure in, the structure back.
 *
 * Every selector RosemaryMali implements takes its argument as a structure and
 * writes the answer into the same memory, which is what drmIoctl's arg already
 * is. A short read is not possible: the kernel copies min(input size, struct).
 */
static int
sweet_request(uint32_t selector, void *arg, size_t size)
{
	size_t out = size;
	kern_return_t kr;

	if (sweet_conn == 0 && sweet_drm_open() < 0) {
		return -ENODEV;
	}
	kr = IOConnectCallStructMethod(sweet_conn, selector, arg, size, arg, &out);
	if (kr == kIOReturnNotReady) {
		return -EAGAIN;         /* the GPU is not up yet: Mesa retries or falls back */
	}
	if (kr != KERN_SUCCESS) {
		return -EIO;
	}
	return 0;
}

/*
 * The mapping is made here, not by mmap: the kernel publishes each buffer as
 * client memory of type `handle`, and IOConnectMapMemory64 asks for it by that
 * type. Mesa reaches this through mesa-fixup.py's os_mmap redirect.
 */
void *
sweet_drm_bo_map(uint32_t handle, size_t size)
{
	vm_address_t address = 0;
	vm_size_t length = (vm_size_t)size;
	kern_return_t kr;

	if (sweet_conn == 0 && sweet_drm_open() < 0) {
		return NULL;
	}
	kr = IOConnectMapMemory64(sweet_conn, handle, mach_task_self(), &address,
	    &length, kIOMapAnywhere | kIOMapWriteCombineCache);
	if (kr != KERN_SUCCESS) {
		fprintf(stderr, "sweet-gl: map of bo %u (%zu bytes) -> 0x%x\n", handle, size, kr);
		return NULL;
	}
	return (void *)address;
}

int
sweet_drm_import_iosurface(uint32_t surface_id, uint32_t *handle)
{
	struct redwood_surface s;
	int err;

	memset(&s, 0, sizeof(s));
	s.surface = surface_id;
	err = sweet_request(SWEET_SEL_SURFACE, &s, sizeof(s));
	if (err != 0) {
		return err;
	}
	if (s.handle == 0xffffffffu) {
		return -ENOENT;         /* the kernel was asked to describe only */
	}
	*handle = s.handle;
	return 0;
}

/*
 * libdrm's entry point. Mesa's kmod calls drmIoctl(dev->fd, DRM_IOCTL_*), and
 * drmIoctl is a weak symbol there, so this definition is what runs.
 *
 * _IOC_NR of a DRM ioctl is the command number; the direction and size bits
 * are the ones our own headers produced and are not looked at.
 */
int
drmIoctl(int fd, unsigned long request, void *arg)
{
	uint32_t nr = (uint32_t)(request & 0xff);
	int err = -EINVAL;

	(void)fd;
	if (arg == NULL) {
		return -EINVAL;
	}
	switch (nr) {
	case SWEET_SEL_GEM_CLOSE:
		err = sweet_request(SWEET_SEL_GEM_CLOSE, arg, sizeof(struct sweet_gem_close));
		break;
	case PANFROST_IOCTL(PANFROST_CREATE_BO):
		err = sweet_request(SWEET_SEL_CREATE_BO, arg, sizeof(struct sweet_panfrost_create_bo));
		if (err == 0) {
			sweet_drm_submits += 0;
		}
		break;
	case PANFROST_IOCTL(PANFROST_SUBMIT):
		err = sweet_request(SWEET_SEL_SUBMIT, arg, sizeof(struct sweet_panfrost_submit));
		if (err == 0) {
			sweet_drm_submits++;
		} else {
			sweet_drm_failed++;
		}
		break;
	case PANFROST_IOCTL(PANFROST_WAIT_BO):
		err = sweet_request(SWEET_SEL_WAIT_BO, arg, sizeof(struct sweet_panfrost_wait_bo));
		break;
	case PANFROST_IOCTL(PANFROST_MMAP_BO):
		err = sweet_request(SWEET_SEL_MMAP_BO, arg, sizeof(struct sweet_panfrost_mmap_bo));
		break;
	case PANFROST_IOCTL(PANFROST_GET_PARAM):
		err = sweet_request(SWEET_SEL_GET_PARAM, arg, sizeof(struct sweet_panfrost_get_param));
		break;
	case PANFROST_IOCTL(PANFROST_GET_BO_OFFSET):
		err = sweet_request(SWEET_SEL_GET_BO_OFFSET, arg,
		    sizeof(struct sweet_panfrost_get_bo_offset));
		break;
	case PANFROST_IOCTL(PANFROST_MADVISE):
		err = sweet_request(SWEET_SEL_MADVISE, arg, sizeof(struct sweet_panfrost_madvise));
		break;
	case PANFROST_IOCTL(PANFROST_DEV_QUERY):
		/*
		 * Newer Mesa asks for the device's own description (panfrost's
		 * DRM_PANFROST_DEV_QUERY) before anything else. This kernel does not
		 * answer it; the parameter queries above carry the same facts, and
		 * kmod falls back to them when the query fails with EINVAL.
		 */
		err = -EINVAL;
		break;
	case PANFROST_IOCTL(PANFROST_PERFCNT_ENABLE):
	case PANFROST_IOCTL(PANFROST_PERFCNT_DUMP):
		err = -EINVAL;          /* no performance counters: not asked twice */
		break;
	default:
		fprintf(stderr, "sweet-gl: ioctl %#lx is not answered here\n", request);
		err = -EINVAL;
		break;
	}
	return err;
}

/*
 * The rest of the libdrm surface Mesa's kmod uses. Each one either does what
 * the name says through the requests above or fails in a way kmod handles by
 * not using the feature.
 */
int
drmOpen(const char *name, const char *busid)
{
	(void)name;
	(void)busid;
	return sweet_drm_open();
}

int
drmOpenRender(unsigned int render)
{
	(void)render;
	return sweet_drm_open();
}

int
drmOpenControl(unsigned int control)
{
	(void)control;
	return -1;
}

int
drmClose(int fd)
{
	(void)fd;
	sweet_drm_close();
	return 0;
}

int
drmGetCap(int fd, uint64_t capability, uint64_t *value)
{
	(void)fd;
	if (value != NULL) {
		*value = 0;
	}
	return -EINVAL;                 /* no DRM_CAP_* is claimed */
}

int
drmSetMaster(int fd)
{
	(void)fd;
	return 0;
}

int
drmDropMaster(int fd)
{
	(void)fd;
	return 0;
}

/* dma-buf is not exported or imported anywhere on iOS; the IOSurface path
 * below is what the window server uses instead. */
int
drmPrimeHandleToFD(int fd, uint32_t handle, uint32_t flags, int *prime_fd)
{
	(void)fd;
	(void)handle;
	(void)flags;
	(void)prime_fd;
	return -EINVAL;
}

int
drmPrimeFDToHandle(int fd, int prime_fd, uint32_t *handle)
{
	(void)fd;
	(void)prime_fd;
	(void)handle;
	return -EINVAL;
}

/* No syncobjs: kmod then keeps its implicit fences, which are the WAIT_BO
 * calls above. */
int
drmSyncobjCreate(int fd, uint32_t flags, uint32_t *handle)
{
	(void)fd;
	(void)flags;
	(void)handle;
	return -EINVAL;
}

int
drmSyncobjDestroy(int fd, uint32_t handle)
{
	(void)fd;
	(void)handle;
	return -EINVAL;
}

int
drmSyncobjWait(int fd, uint32_t *handles, unsigned num_handles, int64_t timeout_nsec,
    unsigned flags, uint32_t *first_signaled)
{
	(void)fd;
	(void)handles;
	(void)num_handles;
	(void)timeout_nsec;
	(void)flags;
	(void)first_signaled;
	return -EINVAL;
}

int
drmSyncobjTimelineWait(int fd, uint32_t *handles, uint64_t *points, unsigned num_handles,
    int64_t timeout_nsec, unsigned flags, uint32_t *first_signaled)
{
	(void)fd;
	(void)handles;
	(void)points;
	(void)num_handles;
	(void)timeout_nsec;
	(void)flags;
	(void)first_signaled;
	return -EINVAL;
}

int
drmSyncobjExportSyncFile(int fd, uint32_t handle, int *sync_file_fd)
{
	(void)fd;
	(void)handle;
	(void)sync_file_fd;
	return -EINVAL;
}

int
drmSyncobjImportSyncFile(int fd, uint32_t handle, int sync_file_fd)
{
	(void)fd;
	(void)handle;
	(void)sync_file_fd;
	return -EINVAL;
}

int
drmSyncobjHandleToFD(int fd, uint32_t handle, int *obj_fd)
{
	(void)fd;
	(void)handle;
	(void)obj_fd;
	return -EINVAL;
}

int
drmSyncobjFDToHandle(int fd, int obj_fd, uint32_t *handle)
{
	(void)fd;
	(void)obj_fd;
	(void)handle;
	return -EINVAL;
}

int
drmSyncobjReset(int fd, const uint32_t *handles, uint32_t handle_count)
{
	(void)fd;
	(void)handles;
	(void)handle_count;
	return -EINVAL;
}

int
drmSyncobjSignal(int fd, const uint32_t *handles, uint32_t handle_count)
{
	(void)fd;
	(void)handles;
	(void)handle_count;
	return -EINVAL;
}

int
drmSyncobjTimelineSignal(int fd, const uint32_t *handles, uint64_t *points, uint32_t handle_count)
{
	(void)fd;
	(void)handles;
	(void)points;
	(void)handle_count;
	return -EINVAL;
}

int
drmSyncobjTransfer(int fd, uint32_t dst_handle, uint64_t dst_point, uint32_t src_handle,
    uint64_t src_point, uint32_t flags)
{
	(void)fd;
	(void)dst_handle;
	(void)dst_point;
	(void)src_handle;
	(void)src_point;
	(void)flags;
	return -EINVAL;
}

int
drmSyncobjQuery(int fd, uint32_t *handles, uint64_t *points, uint32_t handle_count)
{
	(void)fd;
	(void)handles;
	(void)points;
	(void)handle_count;
	return -EINVAL;
}

int
drmSyncobjQuery2(int fd, uint32_t *handles, uint64_t *points, uint32_t handle_count, uint32_t flags)
{
	(void)fd;
	(void)handles;
	(void)points;
	(void)handle_count;
	(void)flags;
	return -EINVAL;
}

/*
 * drmCommandWrite / drmCommandWriteRead are drmIoctl with a command number and
 * no direction bits (DRM_COMMAND_BASE + index), which is exactly what the
 * switch above already understands.
 */
int
drmCommandWrite(int fd, unsigned long index, void *data, unsigned long size)
{
	(void)size;
	return drmIoctl(fd, 0x40ul + index, data);
}

int
drmCommandWriteRead(int fd, unsigned long index, void *data, unsigned long size)
{
	(void)size;
	return drmIoctl(fd, 0x40ul + index, data);
}

int
drmCloseBufferHandle(int fd, uint32_t handle)
{
	struct sweet_gem_close c;

	memset(&c, 0, sizeof(c));
	c.handle = handle;
	return drmIoctl(fd, SWEET_SEL_GEM_CLOSE, &c);
}

/*
 * drmGetVersion: kmod asks for the driver's name and version to decide which
 * UAPI rules apply. The answers are this port's, not libdrm's, so the name is
 * the driver and the version is the kernel patch that introduced each feature.
 */
drmVersionPtr
drmGetVersion(int fd)
{
	drmVersionPtr v;

	(void)fd;
	v = calloc(1, sizeof(*v));
	if (v == NULL) {
		return NULL;
	}
	v->version_major = 1;
	v->version_minor = 0;
	v->version_patchlevel = 0;
	v->name = strdup("rosemary-mali");
	v->name_len = (int)strlen(v->name) + 1;
	v->date = strdup("20261206");
	v->date_len = (int)strlen(v->date) + 1;
	v->desc = strdup("RedwoodMali panfrost UAPI");
	v->desc_len = (int)strlen(v->desc) + 1;
	return v;
}

void
drmFreeVersion(drmVersionPtr v)
{
	if (v == NULL) {
		return;
	}
	free(v->name);
	free(v->date);
	free(v->desc);
	free(v);
}