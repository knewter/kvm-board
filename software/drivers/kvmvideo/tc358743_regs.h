/* SPDX-License-Identifier: GPL-2.0 */
/*
 * TC358743 register definitions — ported from mainline drivers/media/i2c/tc358743_regs.h
 * Only the registers we need for 1080p HDMI → UYVY CSI-2 output.
 */
#ifndef _TC358743_REGS_H
#define _TC358743_REGS_H

/* I2C address */
#define TC358743_I2C_ADDR       0x0F

/* Chip ID */
#define TC358743_CHIPID_REG     0x0000
#define TC358743_CHIPID         0x0000  /* reads as 0x0000 for TC358743 */

/* System control */
#define SYSCTL          0x0002
#define CONFCTL0        0x0004
#define CONFCTL1        0x0006

/* HDMI interrupt */
#define HDMI_INT0       0x8500
#define HDMI_INT1       0x8501
#define SYS_INT         0x8502
#define SYS_STATUS      0x8520
#define VI_STATUS       0x8521
#define VI_STATUS1      0x8522

/* HDMI PHY */
#define PHY_CTL0        0x8531
#define PHY_CTL1        0x8532
#define PHY_BIAS        0x8534
#define PHY_CSQ         0x853F
#define SYS_FREQ0       0x8540
#define SYS_FREQ1       0x8541

/* HDMI clock */
#define CLK_CTL         0x8544

/* HDMI PLL */
#define PLL_DBG         0x855E
#define LOCKDET_REF0    0x8570
#define LOCKDET_REF1    0x8571
#define LOCKDET_REF2    0x8572

/* CSI-2 TX */
#define CSITX_CLKEN     0x0108
#define PPICLKEN        0x010C
#define MODECONF        0x0110
#define PPILEN          0x0118
#define LANEEN          0x0120  /* bit[0]=CLK, bits[4:1]=D0-D3 */
#define CSITX_START     0x011C
#define LINEINITCNT     0x0210
#define LPTXTIMECNT     0x0260
#define TCLK_HEADERCNT  0x0262
#define TCLK_TRAILCNT   0x0264
#define THS_HEADERCNT   0x0266
#define TWAKEUP         0x026A
#define TCLK_POSTCNT    0x026C
#define THS_TRAILCNT    0x026E
#define HSTXVREGCNT     0x0234
#define HSTXVREGEN      0x0238
#define TXOPTIONCNTRL   0x0238
#define CSITX_INTERNAL  0x023C

/* HDMI RX */
#define HDMI_DET        0x8543  /* HDMI detection */
#define APPL_CTL        0x84F0
#define DDC_CTL         0x8543  /* DDC/EDID control */

/* Video format */
#define VI_REP          0x8576  /* input video repetition */
#define VOUT_SET2       0x8573  /* output format selection */

/* Color space */
#define VOUT_CSC        0x8571

/* EDID */
#define EDID_MODE       0x85C7
#define EDID_LEN1       0x85CA
#define EDID_LEN2       0x85CB

/* EDID data starts at 0x8C00 */
#define EDID_RAM        0x8C00

/* System reset values */
#define SYSCTL_SLEEP    0x0001
#define SYSCTL_WAKE     0x0000

/* CONFCTL0 bits */
#define CONFCTL0_AUTOINDEX   (1 << 2)
#define CONFCTL0_PDWNREQ     (1 << 8)

/* 2-lane CSI config for LANEEN register */
#define LANEEN_2LANE    0x13  /* CLK + D0 + D1 enabled */

/* Data format for CSI-2 TX — UYVY (YUV 4:2:2 8-bit) */
#define CSI_FMT_YUV422_8  0x1E

/*
 * Minimal 1080p EDID — 128 bytes
 * Supports: 1920x1080@60Hz, 1280x720@60Hz, 720x480@60Hz
 * Audio: 2ch LPCM (even though we don't use it)
 */
static const unsigned char tc358743_default_edid[128] = {
    0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, /* header */
    0x31, 0xD8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, /* manufacturer (KVM) */
    0x01, 0x1E, 0x01, 0x03, 0x80, 0x00, 0x00, 0x78, /* EDID 1.3, digital */
    0x0A, 0xEE, 0x91, 0xA3, 0x54, 0x4C, 0x99, 0x26, /* color characteristics */
    0x0F, 0x50, 0x54, 0x00, 0x00, 0x00, 0x01, 0x01, /* established timings */
    0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    /* Detailed timing: 1920x1080@60Hz */
    0x02, 0x3A, 0x80, 0x18, 0x71, 0x38, 0x2D, 0x40,
    0x58, 0x2C, 0x45, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x1E,
    /* Detailed timing: 1280x720@60Hz */
    0x01, 0x1D, 0x00, 0x72, 0x51, 0xD0, 0x1E, 0x20,
    0x6E, 0x28, 0x55, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x1E,
    /* Monitor name */
    0x00, 0x00, 0x00, 0xFC, 0x00, 0x4B, 0x56, 0x4D, /* "KVM Board" */
    0x20, 0x42, 0x6F, 0x61, 0x72, 0x64, 0x0A, 0x20,
    0x20, 0x20,
    /* Monitor range */
    0x00, 0x00, 0x00, 0xFD, 0x00, 0x18, 0x4B, 0x1A,
    0x51, 0x17, 0x00, 0x0A, 0x20, 0x20, 0x20, 0x20,
    0x20, 0x20,
    0x00, 0x00  /* checksum placeholder — compute at runtime */
};

#endif /* _TC358743_REGS_H */
