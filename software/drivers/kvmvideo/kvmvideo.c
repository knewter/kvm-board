// SPDX-License-Identifier: GPL-2.0
/*
 * kvmvideo — Minimal MIPI CSI-2 capture driver for TC358743 on SG2000
 *
 * Bypasses the CVITEK ISP pipeline. Directly configures:
 *   - MIPI RX PHY/MAC for 2-lane YUV422 reception
 *   - DMA ring buffer for raw frame capture
 *   - TC358743 via I2C for HDMI → CSI-2 bridging
 *
 * Exposes /dev/kvmvideo with mmap + ioctl for userspace frame access.
 *
 * This is a work-in-progress skeleton. The register init sequences need
 * to be verified against real hardware. The DMA setup is based on the
 * SDK's VI/CIF driver source (osdrv/interdrv/cif/ and osdrv/interdrv/vi/).
 */

#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/dma-mapping.h>
#include <linux/cdev.h>
#include <linux/fs.h>
#include <linux/poll.h>
#include <linux/wait.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/delay.h>
#include <linux/clk.h>
#include <linux/gpio/consumer.h>

#include "kvmvideo.h"
#include "tc358743_regs.h"

#define DRIVER_NAME "kvmvideo"

/* Frame buffer */
struct kvmvideo_buffer {
	dma_addr_t phys;
	void *virt;
	size_t size;
	u32 sequence;
	u64 timestamp;
	bool ready;  /* frame DMA complete, ready for userspace */
};

struct kvmvideo_dev {
	struct device *dev;
	struct cdev cdev;
	dev_t devno;
	struct class *class;

	/* MIPI RX registers */
	void __iomem *csi_mac;     /* CSI MAC register base */
	void __iomem *csi_wrap;    /* CSI PHY wrapper base */

	/* TC358743 I2C */
	struct i2c_client *tc_client;

	/* GPIO */
	struct gpio_desc *reset_gpio;

	/* DMA buffers */
	struct kvmvideo_buffer bufs[KVMVIDEO_NUM_BUFFERS];
	int write_idx;    /* buffer currently being DMA'd to */
	int read_idx;     /* next buffer for userspace to read */
	u32 frame_seq;

	/* State */
	bool streaming;
	u32 width;
	u32 height;
	u32 bytesperline;

	/* Synchronization */
	wait_queue_head_t wait;
	spinlock_t lock;
};

/* ---- TC358743 I2C ---- */

static int tc_write16(struct kvmvideo_dev *kvm, u16 reg, u16 val)
{
	u8 buf[4] = { reg >> 8, reg & 0xFF, val >> 8, val & 0xFF };
	struct i2c_msg msg = {
		.addr = TC358743_I2C_ADDR,
		.flags = 0,
		.len = 4,
		.buf = buf,
	};

	if (!kvm->tc_client)
		return -ENODEV;

	return i2c_transfer(kvm->tc_client->adapter, &msg, 1) == 1 ? 0 : -EIO;
}

static int tc_write8(struct kvmvideo_dev *kvm, u16 reg, u8 val)
{
	u8 buf[3] = { reg >> 8, reg & 0xFF, val };
	struct i2c_msg msg = {
		.addr = TC358743_I2C_ADDR,
		.flags = 0,
		.len = 3,
		.buf = buf,
	};

	if (!kvm->tc_client)
		return -ENODEV;

	return i2c_transfer(kvm->tc_client->adapter, &msg, 1) == 1 ? 0 : -EIO;
}

static int tc_read16(struct kvmvideo_dev *kvm, u16 reg, u16 *val)
{
	u8 addr[2] = { reg >> 8, reg & 0xFF };
	u8 data[2];
	struct i2c_msg msgs[2] = {
		{ .addr = TC358743_I2C_ADDR, .flags = 0, .len = 2, .buf = addr },
		{ .addr = TC358743_I2C_ADDR, .flags = I2C_M_RD, .len = 2, .buf = data },
	};

	if (!kvm->tc_client)
		return -ENODEV;

	if (i2c_transfer(kvm->tc_client->adapter, msgs, 2) != 2)
		return -EIO;

	*val = (data[0] << 8) | data[1];
	return 0;
}

static int tc358743_reset(struct kvmvideo_dev *kvm)
{
	if (kvm->reset_gpio) {
		gpiod_set_value_cansleep(kvm->reset_gpio, 1);
		msleep(10);
		gpiod_set_value_cansleep(kvm->reset_gpio, 0);
		msleep(50);
	}

	/* Software reset */
	tc_write16(kvm, SYSCTL, SYSCTL_SLEEP);
	msleep(10);
	tc_write16(kvm, SYSCTL, SYSCTL_WAKE);
	msleep(50);

	return 0;
}

static int tc358743_init(struct kvmvideo_dev *kvm)
{
	int ret;
	u16 chipid;

	ret = tc358743_reset(kvm);
	if (ret)
		return ret;

	/* Verify chip ID */
	ret = tc_read16(kvm, TC358743_CHIPID_REG, &chipid);
	if (ret) {
		dev_err(kvm->dev, "Failed to read TC358743 chip ID\n");
		return ret;
	}
	dev_info(kvm->dev, "TC358743 chip ID: 0x%04x\n", chipid);

	/*
	 * TODO: Full TC358743 initialization sequence.
	 * Port from mainline drivers/media/i2c/tc358743.c:
	 *   - tc358743_initial_setup()
	 *   - tc358743_set_csi()
	 *   - EDID programming
	 *   - HDMI PHY configuration
	 *
	 * For now this is a skeleton. The full init requires ~100 register
	 * writes covering: PLL, HDMI PHY, color space, CSI-2 TX timing,
	 * EDID upload, and interrupt configuration.
	 *
	 * Key settings for our use case:
	 *   - 2-lane CSI-2 TX
	 *   - UYVY output format
	 *   - Auto-detect input resolution
	 *   - Program EDID for 1080p/720p/480p
	 */

	/* Enable 2-lane CSI-2 TX */
	tc_write16(kvm, LANEEN, LANEEN_2LANE);

	/* Program EDID */
	/* tc358743_program_edid(kvm); */

	dev_info(kvm->dev, "TC358743 initialized (skeleton — full init TBD)\n");
	return 0;
}

/* ---- MIPI RX Configuration ---- */

static void mipi_rx_config(struct kvmvideo_dev *kvm)
{
	/*
	 * TODO: Configure MIPI RX PHY and MAC for 2-lane YUV422 reception.
	 *
	 * Based on SDK source (osdrv/interdrv/cif/chip/cv180x/cif.c):
	 *   _cif_set_attr_mipi() → configures CSI lane mode, data format
	 *   _cif_set_phy_2l() → configures 2-lane PHY timing
	 *
	 * Key register writes needed:
	 *   1. CSI_LANE_MODE = 1 (2-lane)
	 *   2. CSI_FORMAT_SET = YUV422_8BIT (0x1E)
	 *   3. PHY HS settle time (depends on link frequency)
	 *   4. MAC clock selection (RX_MAC_CLK_600M for 1080p)
	 *   5. Lane mapping (physical to logical)
	 *
	 * These registers are at offsets documented in:
	 *   cif/chip/cv180x/drv/inc/reg_fields_csi_mac.h
	 *   cif/chip/cv180x/drv/inc/reg_fields_csi_wrap.h
	 */

	dev_info(kvm->dev, "MIPI RX configured (skeleton)\n");
}

/* ---- DMA ---- */

static int kvmvideo_alloc_buffers(struct kvmvideo_dev *kvm)
{
	int i;
	size_t frame_size = KVMVIDEO_MAX_WIDTH * KVMVIDEO_MAX_HEIGHT * 2; /* UYVY = 2 bytes/pixel */

	for (i = 0; i < KVMVIDEO_NUM_BUFFERS; i++) {
		kvm->bufs[i].size = frame_size;
		kvm->bufs[i].virt = dma_alloc_coherent(kvm->dev, frame_size,
						       &kvm->bufs[i].phys, GFP_KERNEL);
		if (!kvm->bufs[i].virt) {
			dev_err(kvm->dev, "Failed to allocate DMA buffer %d\n", i);
			return -ENOMEM;
		}
		kvm->bufs[i].ready = false;
	}

	dev_info(kvm->dev, "Allocated %d × %zu byte DMA buffers\n",
		 KVMVIDEO_NUM_BUFFERS, frame_size);
	return 0;
}

static void kvmvideo_free_buffers(struct kvmvideo_dev *kvm)
{
	int i;

	for (i = 0; i < KVMVIDEO_NUM_BUFFERS; i++) {
		if (kvm->bufs[i].virt) {
			dma_free_coherent(kvm->dev, kvm->bufs[i].size,
					  kvm->bufs[i].virt, kvm->bufs[i].phys);
			kvm->bufs[i].virt = NULL;
		}
	}
}

/* ---- Frame completion IRQ ---- */

static irqreturn_t kvmvideo_irq(int irq, void *data)
{
	struct kvmvideo_dev *kvm = data;
	unsigned long flags;

	/*
	 * TODO: Read CSI MAC interrupt status register.
	 * On frame complete:
	 *   1. Mark current buffer as ready
	 *   2. Advance write_idx
	 *   3. Program next DMA buffer address
	 *   4. Wake up userspace poll
	 */

	spin_lock_irqsave(&kvm->lock, flags);

	kvm->bufs[kvm->write_idx].ready = true;
	kvm->bufs[kvm->write_idx].sequence = kvm->frame_seq++;
	kvm->bufs[kvm->write_idx].timestamp = ktime_get_ns();

	kvm->write_idx = (kvm->write_idx + 1) % KVMVIDEO_NUM_BUFFERS;

	spin_unlock_irqrestore(&kvm->lock, flags);

	wake_up_interruptible(&kvm->wait);

	return IRQ_HANDLED;
}

/* ---- Char device ops ---- */

static int kvmvideo_open(struct inode *inode, struct file *file)
{
	struct kvmvideo_dev *kvm = container_of(inode->i_cdev, struct kvmvideo_dev, cdev);
	file->private_data = kvm;
	return 0;
}

static unsigned int kvmvideo_poll(struct file *file, poll_table *wait)
{
	struct kvmvideo_dev *kvm = file->private_data;
	unsigned int mask = 0;

	poll_wait(file, &kvm->wait, wait);

	if (kvm->bufs[kvm->read_idx].ready)
		mask |= POLLIN | POLLRDNORM;

	return mask;
}

static long kvmvideo_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct kvmvideo_dev *kvm = file->private_data;

	switch (cmd) {
	case KVMVIDEO_IOC_STREAM_ON:
		if (kvm->streaming)
			return 0;
		mipi_rx_config(kvm);
		kvm->streaming = true;
		dev_info(kvm->dev, "Streaming ON\n");
		return 0;

	case KVMVIDEO_IOC_STREAM_OFF:
		kvm->streaming = false;
		dev_info(kvm->dev, "Streaming OFF\n");
		return 0;

	case KVMVIDEO_IOC_DQBUF: {
		struct kvmvideo_frame frame;
		int idx;

		if (wait_event_interruptible(kvm->wait,
					     kvm->bufs[kvm->read_idx].ready))
			return -ERESTARTSYS;

		idx = kvm->read_idx;
		frame.index = idx;
		frame.width = kvm->width;
		frame.height = kvm->height;
		frame.bytesperline = kvm->bytesperline;
		frame.size = frame.bytesperline * frame.height;
		frame.timestamp = kvm->bufs[idx].timestamp;
		frame.sequence = kvm->bufs[idx].sequence;
		frame.flags = KVMVIDEO_FLAG_HDMI_SIGNAL;

		if (copy_to_user((void __user *)arg, &frame, sizeof(frame)))
			return -EFAULT;

		return 0;
	}

	case KVMVIDEO_IOC_QBUF: {
		u32 idx;
		if (copy_from_user(&idx, (void __user *)arg, sizeof(idx)))
			return -EFAULT;
		if (idx >= KVMVIDEO_NUM_BUFFERS)
			return -EINVAL;
		kvm->bufs[idx].ready = false;
		kvm->read_idx = (idx + 1) % KVMVIDEO_NUM_BUFFERS;
		return 0;
	}

	case KVMVIDEO_IOC_GET_STATUS: {
		struct kvmvideo_status status = {
			.hdmi_connected = 1,  /* TODO: read TC358743 SYS_STATUS */
			.width = kvm->width,
			.height = kvm->height,
			.fps = 30,
			.interlaced = 0,
		};
		if (copy_to_user((void __user *)arg, &status, sizeof(status)))
			return -EFAULT;
		return 0;
	}

	default:
		return -ENOTTY;
	}
}

static int kvmvideo_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct kvmvideo_dev *kvm = file->private_data;
	unsigned long offset = vma->vm_pgoff << PAGE_SHIFT;
	int idx = offset / kvm->bufs[0].size;

	if (idx >= KVMVIDEO_NUM_BUFFERS)
		return -EINVAL;

	return dma_mmap_coherent(kvm->dev, vma,
				 kvm->bufs[idx].virt,
				 kvm->bufs[idx].phys,
				 kvm->bufs[idx].size);
}

static const struct file_operations kvmvideo_fops = {
	.owner = THIS_MODULE,
	.open = kvmvideo_open,
	.poll = kvmvideo_poll,
	.unlocked_ioctl = kvmvideo_ioctl,
	.mmap = kvmvideo_mmap,
};

/* ---- Platform driver ---- */

static int kvmvideo_probe(struct platform_device *pdev)
{
	struct kvmvideo_dev *kvm;
	int ret;

	kvm = devm_kzalloc(&pdev->dev, sizeof(*kvm), GFP_KERNEL);
	if (!kvm)
		return -ENOMEM;

	kvm->dev = &pdev->dev;
	spin_lock_init(&kvm->lock);
	init_waitqueue_head(&kvm->wait);
	kvm->width = 1920;
	kvm->height = 1080;
	kvm->bytesperline = 1920 * 2;  /* UYVY */

	platform_set_drvdata(pdev, kvm);

	/* Allocate DMA buffers */
	ret = kvmvideo_alloc_buffers(kvm);
	if (ret)
		return ret;

	/* Create char device */
	ret = alloc_chrdev_region(&kvm->devno, 0, 1, DRIVER_NAME);
	if (ret)
		goto err_free_bufs;

	cdev_init(&kvm->cdev, &kvmvideo_fops);
	ret = cdev_add(&kvm->cdev, kvm->devno, 1);
	if (ret)
		goto err_unreg_chrdev;

	kvm->class = class_create(THIS_MODULE, DRIVER_NAME);
	if (IS_ERR(kvm->class)) {
		ret = PTR_ERR(kvm->class);
		goto err_cdev_del;
	}

	device_create(kvm->class, &pdev->dev, kvm->devno, NULL, DRIVER_NAME);

	dev_info(&pdev->dev, "kvmvideo: /dev/%s created (skeleton driver)\n", DRIVER_NAME);
	dev_info(&pdev->dev, "kvmvideo: TODO — map MIPI RX regs, init TC358743, enable IRQ\n");

	return 0;

err_cdev_del:
	cdev_del(&kvm->cdev);
err_unreg_chrdev:
	unregister_chrdev_region(kvm->devno, 1);
err_free_bufs:
	kvmvideo_free_buffers(kvm);
	return ret;
}

static int kvmvideo_remove(struct platform_device *pdev)
{
	struct kvmvideo_dev *kvm = platform_get_drvdata(pdev);

	device_destroy(kvm->class, kvm->devno);
	class_destroy(kvm->class);
	cdev_del(&kvm->cdev);
	unregister_chrdev_region(kvm->devno, 1);
	kvmvideo_free_buffers(kvm);

	return 0;
}

static const struct of_device_id kvmvideo_of_match[] = {
	{ .compatible = "kvmboard,kvmvideo" },
	{ },
};
MODULE_DEVICE_TABLE(of, kvmvideo_of_match);

static struct platform_driver kvmvideo_driver = {
	.probe = kvmvideo_probe,
	.remove = kvmvideo_remove,
	.driver = {
		.name = DRIVER_NAME,
		.of_match_table = kvmvideo_of_match,
	},
};

module_platform_driver(kvmvideo_driver);

MODULE_DESCRIPTION("Minimal MIPI CSI-2 capture for TC358743 on SG2000");
MODULE_AUTHOR("KVM Board Project");
MODULE_LICENSE("GPL");
