/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _KVMVIDEO_H
#define _KVMVIDEO_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define KVMVIDEO_IOC_MAGIC 'K'

/* Frame info returned by DQBUF */
struct kvmvideo_frame {
    __u32 index;        /* buffer index */
    __u32 width;        /* frame width in pixels */
    __u32 height;       /* frame height in pixels */
    __u32 bytesperline; /* stride in bytes (width * 2 for UYVY) */
    __u32 size;         /* total frame size in bytes */
    __u64 timestamp;    /* kernel timestamp (ns) */
    __u32 sequence;     /* frame sequence number */
    __u32 flags;        /* KVMVIDEO_FLAG_* */
};

#define KVMVIDEO_FLAG_HDMI_SIGNAL   0x01  /* HDMI signal detected */
#define KVMVIDEO_FLAG_RESOLUTION    0x02  /* resolution changed since last frame */

/* Stream control */
#define KVMVIDEO_IOC_STREAM_ON   _IO(KVMVIDEO_IOC_MAGIC, 1)
#define KVMVIDEO_IOC_STREAM_OFF  _IO(KVMVIDEO_IOC_MAGIC, 2)

/* Dequeue a completed frame (blocks until available) */
#define KVMVIDEO_IOC_DQBUF      _IOR(KVMVIDEO_IOC_MAGIC, 3, struct kvmvideo_frame)

/* Return a frame buffer for reuse */
#define KVMVIDEO_IOC_QBUF       _IOW(KVMVIDEO_IOC_MAGIC, 4, __u32)

/* Get current HDMI status */
struct kvmvideo_status {
    __u32 hdmi_connected;   /* 1 if HDMI source detected */
    __u32 width;            /* detected width (0 if no signal) */
    __u32 height;           /* detected height */
    __u32 fps;              /* detected frame rate */
    __u32 interlaced;       /* 1 if interlaced */
};

#define KVMVIDEO_IOC_GET_STATUS _IOR(KVMVIDEO_IOC_MAGIC, 5, struct kvmvideo_status)

/* Number of DMA frame buffers */
#define KVMVIDEO_NUM_BUFFERS 4

/* Max resolution */
#define KVMVIDEO_MAX_WIDTH   1920
#define KVMVIDEO_MAX_HEIGHT  1080

#endif /* _KVMVIDEO_H */
