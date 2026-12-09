// SPDX-License-Identifier: GPL-2.0+
/*
 * DRM driver for Ilitek ILI9486 panels
 *
 * Copyright 2020 Kamlesh Gurudasani <kamlesh.gurudasani@gmail.com>
 */

#include <linux/backlight.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/gpio/driver.h>	/* DEBUG hardcode: gpio_device_find_by_fwnode / gpiochip_request_own_desc */
#include <linux/gpio/machine.h>	/* DEBUG hardcode: enum gpio_lookup_flags, GPIO_ACTIVE_LOW/HIGH */
#include <linux/of.h>		/* DEBUG hardcode: of_find_node_by_path / of_fwnode_handle */
#include <linux/module.h>
#include <linux/property.h>
#include <linux/spi/spi.h>

#include <video/mipi_display.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_damage_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_mipi_dbi.h>
#include <drm/drm_modeset_helper.h>
#include <drm/drm_print.h>
#include <drm/drm_rect.h>

#define ILI9486_ITFCTR1         0xb0
#define ILI9486_PWCTRL1         0xc2
#define ILI9486_VMCTRL1         0xc5
#define ILI9486_PGAMCTRL        0xe0
#define ILI9486_NGAMCTRL        0xe1
#define ILI9486_DGAMCTRL        0xe2
#define ILI9486_MADCTL_BGR      BIT(3)
#define ILI9486_MADCTL_MV       BIT(5)
#define ILI9486_MADCTL_MX       BIT(6)
#define ILI9486_MADCTL_MY       BIT(7)

/* One whole frame of RGB888, the format the core converts updates into. */
#define ILI9486_TX_BUF_SIZE	(480 * 320 * 3)
/*
 * Pixel data is sent in slices of at most this many bytes (whole pixels):
 * one DMA transfer each on the Atmel controller (SPI_MAX_DMA_XFER = 65535),
 * and the SPI core's dummy RX buffer (SPI_CONTROLLER_MUST_RX), which it grows
 * to the largest transfer seen, stays an order-4 allocation instead of one
 * the size of a frame.
 */
#define ILI9486_WRITE_SLICE	(21504 * 3)
#define ILI9486_WRITE_SLICES	DIV_ROUND_UP(ILI9486_TX_BUF_SIZE, ILI9486_WRITE_SLICE)

/*
 * Display updates send their pixel data asynchronously: ili9486_fb_dirty()
 * converts the update into tx_buf, queues it as one SPI message and returns,
 * so the client can draw its next frame while this one is on the wire (on
 * this board the transfer takes ~45 ms for a camera preview, and DirtyFB used
 * to block the drawing thread for all of it). Anything that touches the panel
 * or tx_buf afterwards -- every command, the next update's conversion,
 * enable/disable/remove -- first waits for that transfer
 * (ili9486_wait_write()), because the dc line must stay high and tx_buf
 * unchanged until the last byte is out. One buffer is therefore enough.
 * @pending is protected by dbi->cmdlock.
 */
struct ili9486 {
	struct mipi_dbi_dev dbidev;
	u8 *cmd_buf;		/* DMA-safe byte for MIPI_DCS_WRITE_MEMORY_START */
	struct spi_message msg;
	struct spi_transfer xfers[ILI9486_WRITE_SLICES];
	struct completion done;
	bool pending;
};

static struct ili9486 *to_ili9486(struct mipi_dbi *dbi)
{
	return container_of(dbi, struct ili9486, dbidev.dbi);
}

static bool sw_invert;
module_param(sw_invert, bool, 0444);
MODULE_PARM_DESC(sw_invert,
		 "Invert pixel data in software instead of the panel's INVON (default: false)");

static const uint32_t ili9486_formats[] = {
	DRM_FORMAT_RGB888,	/* formats[0]: what is sent to the panel */
	DRM_FORMAT_XRGB8888,
};

static void ili9486_write_done(void *context)
{
	struct ili9486 *ili = context;

	complete(&ili->done);
}

/* Wait for the asynchronous pixel write, if one is in flight. Call with dbi->cmdlock held. */
static void ili9486_wait_write(struct ili9486 *ili)
{
	lockdep_assert_held(&ili->dbidev.dbi.cmdlock);

	if (!ili->pending)
		return;

	wait_for_completion(&ili->done);
	ili->pending = false;
	if (ili->msg.status)
		drm_err_once(&ili->dbidev.drm, "Async display write failed %d\n",
			     ili->msg.status);
}

static void ili9486_wait_write_locked(struct ili9486 *ili)
{
	struct mipi_dbi *dbi = &ili->dbidev.dbi;

	mutex_lock(&dbi->cmdlock);
	ili9486_wait_write(ili);
	mutex_unlock(&dbi->cmdlock);
}

/*
 * MIPI_DCS_WRITE_MEMORY_START with @len bytes of RGB888 from @buf (tx_buf):
 * the command byte goes out synchronously, then the pixel data is queued as one
 * message of ILI9486_WRITE_SLICE transfers and this returns without waiting for
 * it. Call with dbi->cmdlock held, after ili9486_wait_write().
 */
static int ili9486_write_async(struct ili9486 *ili, u8 *buf, size_t len)
{
	struct mipi_dbi *dbi = &ili->dbidev.dbi;
	struct spi_device *spi = dbi->spi;
	unsigned int n = 0;
	int ret;

	lockdep_assert_held(&dbi->cmdlock);

	if (WARN_ON_ONCE(ili->pending || len > ILI9486_TX_BUF_SIZE))
		return -EINVAL;

	if (sw_invert) {
		size_t i;

		for (i = 0; i < len; i++)
			buf[i] = ~buf[i];
	}

	spi_bus_lock(spi->controller);
	gpiod_set_value_cansleep(dbi->dc, 0);
	*ili->cmd_buf = MIPI_DCS_WRITE_MEMORY_START;
	ret = mipi_dbi_spi_transfer(spi, mipi_dbi_spi_cmd_max_speed(spi, 1), 8,
				    ili->cmd_buf, 1);
	/* Pixel data follows: dc stays high until ili9486_wait_write() returns */
	gpiod_set_value_cansleep(dbi->dc, 1);
	spi_bus_unlock(spi->controller);
	if (ret || !len)
		return ret;

	memset(ili->xfers, 0, sizeof(ili->xfers));
	while (len) {
		size_t chunk = min_t(size_t, len, ILI9486_WRITE_SLICE);

		ili->xfers[n].tx_buf = buf;
		ili->xfers[n].len = chunk;
		ili->xfers[n].bits_per_word = 8;
		ili->xfers[n].speed_hz = mipi_dbi_spi_cmd_max_speed(spi, chunk);
		buf += chunk;
		len -= chunk;
		n++;
	}
	spi_message_init_with_transfers(&ili->msg, ili->xfers, n);
	ili->msg.complete = ili9486_write_done;
	ili->msg.context = ili;
	reinit_completion(&ili->done);

	ret = spi_async(spi, &ili->msg);
	if (ret)
		return ret;

	ili->pending = true;
	return 0;
}

/*
 * The PiScreen/waveshare rpi-lcd-35 has a SPI to 16-bit parallel bus converter
 * in front of the  display controller. This means that 8-bit values have to be
 * transferred as 16-bit.
 */
static int waveshare_command(struct mipi_dbi *mipi, u8 *cmd, u8 *par,
			     size_t num)
{
	struct spi_device *spi = mipi->spi;
	u32 speed_hz;
	int ret;

	/* dbi->cmdlock is held by mipi_dbi_command_buf() */
	ili9486_wait_write(to_ili9486(mipi));

	spi_bus_lock(spi->controller);

	gpiod_set_value_cansleep(mipi->dc, 0);
	speed_hz = mipi_dbi_spi_cmd_max_speed(spi, 1);
	ret = mipi_dbi_spi_transfer(spi, speed_hz, 8, cmd, 1);
	if (ret || !num)
		goto out_unlock;

	if (*cmd == MIPI_DCS_WRITE_MEMORY_START) {
		/*
		 * Pixel data is already RGB888 (B,G,R in memory): the core
		 * converted the update once, into dbidev->tx_buf, because
		 * formats[0] is RGB888. The panel takes it as-is in its 18-bit
		 * mode (COLMOD 0x66 uses the top 6 bits of each byte), with
		 * MADCTL_BGR cleared to match the byte order and INVON doing the
		 * inversion, so it goes out with no per-pixel CPU work, in
		 * ILI9486_WRITE_SLICE pieces.
		 *
		 * This replaces converting RGB565 to inverted 18-bit in 16 KB
		 * chunks here: two conversion passes, and a CPU gap between
		 * every chunk. The frame buffer is allocated once at probe
		 * (ILI9486_TX_BUF_SIZE), so nothing is allocated per update.
		 */
		gpiod_set_value_cansleep(mipi->dc, 1);

		if (sw_invert) {
			struct mipi_dbi_dev *dbidev =
				container_of(mipi, struct mipi_dbi_dev, dbi);
			u8 *dst = (u8 *)dbidev->tx_buf;	/* declared u16 *, holds bytes */
			size_t i;

			/* par is normally tx_buf already; never write a client buffer */
			if (WARN_ON_ONCE(num > ILI9486_TX_BUF_SIZE)) {
				ret = -EINVAL;
				goto out_unlock;
			}
			for (i = 0; i < num; i++)
				dst[i] = ~par[i];
			par = dst;
		}

		while (num) {
			size_t chunk = min_t(size_t, num, ILI9486_WRITE_SLICE);

			speed_hz = mipi_dbi_spi_cmd_max_speed(spi, chunk);
			ret = mipi_dbi_spi_transfer(spi, speed_hz, 8, par, chunk);
			if (ret)
				goto out_unlock;

			par += chunk;
			num -= chunk;
		}
	} else {
		/*
		 * Configuration parameters are always 8-bit here; the 16-bit
		 * bpw case in the generic helper only applies to pixel data,
		 * which is handled above.
		 */
		gpiod_set_value_cansleep(mipi->dc, 1);
		speed_hz = mipi_dbi_spi_cmd_max_speed(spi, num);
		ret = mipi_dbi_spi_transfer(spi, speed_hz, 8, par, num);
	}

 out_unlock:
	spi_bus_unlock(spi->controller);

	return ret;
}

static void waveshare_enable(struct drm_simple_display_pipe *pipe,
			     struct drm_crtc_state *crtc_state,
			     struct drm_plane_state *plane_state)
{
	struct mipi_dbi_dev *dbidev = drm_to_mipi_dbi_dev(pipe->crtc.dev);
	struct mipi_dbi *dbi = &dbidev->dbi;
	u8 addr_mode;
	int ret, idx;

	if (!drm_dev_enter(pipe->crtc.dev, &idx))
		return;

	DRM_DEBUG_KMS("\n");

	/* the flush below converts into tx_buf before sending any command */
	ili9486_wait_write_locked(to_ili9486(dbi));

	ret = mipi_dbi_poweron_conditional_reset(dbidev);
	if (ret < 0)
		goto out_exit;
	if (ret == 1)
		goto out_enable;

	mipi_dbi_command(dbi, ILI9486_ITFCTR1);
	mipi_dbi_command(dbi, MIPI_DCS_EXIT_SLEEP_MODE);
	msleep(250);

	mipi_dbi_command(dbi, MIPI_DCS_SET_PIXEL_FORMAT, 0x66);

	mipi_dbi_command(dbi, ILI9486_PWCTRL1, 0x44);

	mipi_dbi_command(dbi, ILI9486_VMCTRL1, 0x00, 0x23, 0x00, 0x23);

	// mipi_dbi_command(dbi, ILI9486_PGAMCTRL,
	// 		 0x0F, 0x1F, 0x1C, 0x0C, 0x0F, 0x08, 0x48, 0x98,
	// 		 0x37, 0x0A, 0x13, 0x04, 0x11, 0x0D, 0x0);
	// mipi_dbi_command(dbi, ILI9486_NGAMCTRL,
	// 		 0x0F, 0x32, 0x2E, 0x0B, 0x0D, 0x05, 0x47, 0x75,
	// 		 0x37, 0x06, 0x10, 0x03, 0x24, 0x20, 0x00);
	// mipi_dbi_command(dbi, ILI9486_DGAMCTRL,
	// 		 0x0F, 0x32, 0x2E, 0x0B, 0x0D, 0x05, 0x47, 0x75,
	// 		 0x37, 0x06, 0x10, 0x03, 0x24, 0x20, 0x00);
	mipi_dbi_command(dbi, MIPI_DCS_ENTER_NORMAL_MODE);

	mipi_dbi_command(dbi, MIPI_DCS_SET_DISPLAY_ON);
	msleep(100);

 out_enable:
	switch (dbidev->rotation) {
	case 90:
		addr_mode = ILI9486_MADCTL_MY;
		break;
	case 180:
		addr_mode = ILI9486_MADCTL_MV;
		break;
	case 270:
		addr_mode = ILI9486_MADCTL_MX;
		break;
	default:
		addr_mode = ILI9486_MADCTL_MV | ILI9486_MADCTL_MY |
			ILI9486_MADCTL_MX;
		break;
	}
	/*
	 * No ILI9486_MADCTL_BGR: the RGB888 data arrives B,G,R in memory (it
	 * used to be sent R,G,B with BGR set). The inversion the panel needs is
	 * done by INVON, unless sw_invert does it in waveshare_command(). Both
	 * are set here, after out_enable, so they also apply when the panel
	 * was already on and the init sequence above was skipped.
	 */
	mipi_dbi_command(dbi, sw_invert ? MIPI_DCS_EXIT_INVERT_MODE :
					  MIPI_DCS_ENTER_INVERT_MODE);
	mipi_dbi_command(dbi, MIPI_DCS_SET_ADDRESS_MODE, addr_mode);
	mipi_dbi_enable_flush(dbidev, crtc_state, plane_state);
 out_exit:
	drm_dev_exit(idx);
}

/*
 * Same as the core's mipi_dbi_fb_dirty() for this panel (dc line, 8-bit bus,
 * so the update always goes through tx_buf), on an x-aligned rectangle, with
 * the pixel data sent asynchronously (see struct ili9486).
 */
static void ili9486_fb_dirty(struct iosys_map *src, struct drm_framebuffer *fb,
			     struct drm_rect *rect,
			     struct drm_format_conv_state *fmtcnv_state)
{
	struct mipi_dbi_dev *dbidev = drm_to_mipi_dbi_dev(fb->dev);
	struct mipi_dbi *dbi = &dbidev->dbi;
	struct ili9486 *ili = to_ili9486(dbi);
	unsigned int xs = rect->x1 + dbidev->left_offset;
	unsigned int xe = rect->x2 - 1 + dbidev->left_offset;
	unsigned int ys = rect->y1 + dbidev->top_offset;
	unsigned int ye = rect->y2 - 1 + dbidev->top_offset;
	int ret;

	/* the previous update may still be sending from tx_buf */
	ili9486_wait_write_locked(ili);

	ret = mipi_dbi_buf_copy(dbidev->tx_buf, src, fb, rect, dbi->swap_bytes,
				fmtcnv_state);
	if (ret)
		goto err_msg;

	mipi_dbi_command(dbi, MIPI_DCS_SET_COLUMN_ADDRESS, (xs >> 8) & 0xff,
			 xs & 0xff, (xe >> 8) & 0xff, xe & 0xff);
	mipi_dbi_command(dbi, MIPI_DCS_SET_PAGE_ADDRESS, (ys >> 8) & 0xff,
			 ys & 0xff, (ye >> 8) & 0xff, ye & 0xff);

	/* RGB888 whether the framebuffer was RGB888 or XRGB8888 */
	mutex_lock(&dbi->cmdlock);
	ret = ili9486_write_async(ili, (u8 *)dbidev->tx_buf,
				  drm_rect_width(rect) * drm_rect_height(rect) * 3);
	mutex_unlock(&dbi->cmdlock);
err_msg:
	if (ret)
		drm_err_once(fb->dev, "Failed to update display %d\n", ret);
}

/*
 * mipi_dbi_pipe_update(), except that the damage rectangle is widened to a
 * multiple of 4 pixels horizontally (the panel is 480 wide, so it stays
 * inside). The core packs the converted RGB888 lines with a pitch of
 * width * 3 bytes and writes them 32 bits at a time; with an odd pitch every
 * other line is misaligned, and on this ARMv5 CPU each such store traps into
 * the kernel's alignment fixup -- measured at ~29 ms to convert a 318x238
 * camera preview instead of ~3 ms. Widening costs at most 6 pixels a line.
 */
static void ili9486_pipe_update(struct drm_simple_display_pipe *pipe,
				struct drm_plane_state *old_state)
{
	struct drm_plane_state *state = pipe->plane.state;
	struct drm_shadow_plane_state *shadow_plane_state =
		to_drm_shadow_plane_state(state);
	struct drm_framebuffer *fb = state->fb;
	struct drm_rect rect;
	int idx;

	if (!pipe->crtc.state->active)
		return;

	if (WARN_ON(!fb))
		return;

	if (!drm_dev_enter(fb->dev, &idx))
		return;

	if (drm_atomic_helper_damage_merged(old_state, state, &rect)) {
		rect.x1 = round_down(rect.x1, 4);
		rect.x2 = min_t(int, round_up(rect.x2, 4), fb->width);
		ili9486_fb_dirty(&shadow_plane_state->data[0], fb, &rect,
				 &shadow_plane_state->fmtcnv_state);
	}

	drm_dev_exit(idx);
}

static void ili9486_pipe_disable(struct drm_simple_display_pipe *pipe)
{
	struct mipi_dbi_dev *dbidev = drm_to_mipi_dbi_dev(pipe->crtc.dev);

	/* the core's blank fills tx_buf before sending any command */
	ili9486_wait_write_locked(to_ili9486(&dbidev->dbi));
	mipi_dbi_pipe_disable(pipe);
}

static const struct drm_simple_display_pipe_funcs waveshare_pipe_funcs = {
	.mode_valid = mipi_dbi_pipe_mode_valid,
	.enable = waveshare_enable,
	.disable = ili9486_pipe_disable,
	.update = ili9486_pipe_update,
	.begin_fb_access = mipi_dbi_pipe_begin_fb_access,
	.end_fb_access = mipi_dbi_pipe_end_fb_access,
	.reset_plane = mipi_dbi_pipe_reset_plane,
	.duplicate_plane_state = mipi_dbi_pipe_duplicate_plane_state,
	.destroy_plane_state = mipi_dbi_pipe_destroy_plane_state,
};

static const struct drm_display_mode waveshare_mode = {
	DRM_SIMPLE_MODE(480, 320, 73, 49),
};

DEFINE_DRM_GEM_DMA_FOPS(ili9486_fops);

static const struct drm_driver ili9486_driver = {
	.driver_features	= DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.fops			= &ili9486_fops,
	DRM_GEM_DMA_DRIVER_OPS_VMAP,
	DRM_FBDEV_DMA_DRIVER_OPS,
	.debugfs_init		= mipi_dbi_debugfs_init,
	.name			= "ili9486",
	.desc			= "Ilitek ILI9486",
	.major			= 1,
	.minor			= 0,
};

static const struct of_device_id ili9486_of_match[] = {
	{ .compatible = "waveshare,rpi-lcd-35" },
	{ .compatible = "ozzmaker,piscreen" },
	{},
};
MODULE_DEVICE_TABLE(of, ili9486_of_match);

static const struct spi_device_id ili9486_id[] = {
	{ "ili9486", 0 },
	{ "rpi-lcd-35", 0 },
	{ "piscreen", 0 },
	{ }
};
MODULE_DEVICE_TABLE(spi, ili9486_id);

/*
 * DEBUG HARDCODE (Nucare SPRD SAM9X75, temporary)
 * ------------------------------------------------
 * The runtime DT on this board is corrupted (FDT relocation collision),
 * so devm_gpiod_get(dev, "reset"/"dc", ...) fails with -ENOENT even though
 * reset-gpios / dc-gpios are present in the .dts source.
 *
 * This helper bypasses the DT lookup: it finds the pioA gpiochip by its
 * device-tree node path and requests a hardcoded line number on it. The
 * board mapping baked in below is:
 *
 *     reset  =  pioA pin 18  (active-low)   LCD_RESX
 *     dc     =  pioA pin 15  (active-high)  LCD_RS_DCX
 *
 * REVERT THIS once the FDT collision is fixed (set fdt_high=0xffffffff in
 * U-Boot env, or move fdt_addr_r out of the kernel's decompress range).
 */
static struct gpio_desc *ili9486_dbg_request_pioA(struct device *dev,
						  unsigned int line,
						  const char *label,
						  enum gpio_lookup_flags lflags,
						  enum gpiod_flags dflags)
{
	struct device_node *np;
	struct gpio_device *gdev;
	struct gpio_chip *gc;
	struct gpio_desc *desc;

	np = of_find_node_by_path("/apb/pinctrl@fffff400/gpio@fffff400");
	if (!np) {
		dev_err(dev, "DEBUG: pioA node not found\n");
		return ERR_PTR(-ENODEV);
	}

	gdev = gpio_device_find_by_fwnode(of_fwnode_handle(np));
	of_node_put(np);
	if (!gdev) {
		dev_warn(dev, "DEBUG: pioA gpio_device not ready, deferring\n");
		return ERR_PTR(-EPROBE_DEFER);
	}

	gc = gpio_device_get_chip(gdev);
	if (!gc) {
		gpio_device_put(gdev);
		dev_err(dev, "DEBUG: pioA gpio_chip is NULL\n");
		return ERR_PTR(-ENODEV);
	}

	desc = gpiochip_request_own_desc(gc, line, label, lflags, dflags);
	gpio_device_put(gdev);
	if (IS_ERR(desc))
		dev_err(dev, "DEBUG: gpiochip_request_own_desc(pioA[%u]) failed: %ld\n",
			line, PTR_ERR(desc));
	return desc;
}

static int ili9486_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct mipi_dbi_dev *dbidev;
	struct drm_device *drm;
	struct mipi_dbi *dbi;
	struct ili9486 *ili;
	struct gpio_desc *dc;
	u32 rotation = 0;
	int ret;

	ili = devm_drm_dev_alloc(dev, &ili9486_driver, struct ili9486,
				 dbidev.drm);
	if (IS_ERR(ili))
		return PTR_ERR(ili);

	dbidev = &ili->dbidev;
	dbi = &dbidev->dbi;
	drm = &dbidev->drm;

	ili->cmd_buf = devm_kmalloc(dev, 1, GFP_KERNEL);
	if (!ili->cmd_buf)
		return -ENOMEM;
	init_completion(&ili->done);

	/* === DEBUG HARDCODE BEGIN: bypass DT, force PA18/PA15 === */
	dbi->reset = ili9486_dbg_request_pioA(dev, 18, "lcd-reset",
					      GPIO_ACTIVE_HIGH, GPIOD_OUT_HIGH);
	if (IS_ERR(dbi->reset))
		return dev_err_probe(dev, PTR_ERR(dbi->reset),
				     "DEBUG: hardcoded reset gpio failed\n");

	dc = ili9486_dbg_request_pioA(dev, 15, "lcd-dc",
				      GPIO_ACTIVE_HIGH, GPIOD_OUT_LOW);
	if (IS_ERR(dc))
		return dev_err_probe(dev, PTR_ERR(dc),
				     "DEBUG: hardcoded dc gpio failed\n");
	/* === DEBUG HARDCODE END ===
	 * Original DT-based lookups (restore when FDT is fixed):
	 *   dbi->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	 *   if (IS_ERR(dbi->reset))
	 *           return dev_err_probe(dev, PTR_ERR(dbi->reset),
	 *                                "Failed to get GPIO 'reset'\n");
	 *   dc = devm_gpiod_get(dev, "dc", GPIOD_OUT_LOW);
	 *   if (IS_ERR(dc))
	 *           return dev_err_probe(dev, PTR_ERR(dc),
	 *                                "Failed to get GPIO 'dc'\n");
	 */

	dbidev->backlight = devm_of_find_backlight(dev);
	if (IS_ERR(dbidev->backlight))
		return PTR_ERR(dbidev->backlight);

	device_property_read_u32(dev, "rotation", &rotation);

	ret = mipi_dbi_spi_init(spi, dbi, dc);
	if (ret)
		return ret;

	dbi->command = waveshare_command;
	// dbi->read_commands = NULL;

	/*
	 * RGB888 first: the core converts each update once, XRGB8888 -> RGB888,
	 * into a frame-sized tx_buf allocated here at probe (the same
	 * allocation order as the RGB565 buffer mipi_dbi_dev_init() used).
	 * RGB565 can't be offered: the core would pass it through unconverted.
	 */
	ret = mipi_dbi_dev_init_with_formats(dbidev, &waveshare_pipe_funcs,
					     ili9486_formats,
					     ARRAY_SIZE(ili9486_formats),
					     &waveshare_mode, rotation,
					     ILI9486_TX_BUF_SIZE);
	if (ret)
		return ret;
	drm->mode_config.preferred_depth = 24;

	drm_mode_config_reset(drm);

	ret = drm_dev_register(drm, 0);
	if (ret)
		return ret;

	spi_set_drvdata(spi, drm);

	/* fbdev (/dev/fb0) at 32 bpp: RGB565 is no longer a supported format */
	drm_client_setup_with_fourcc(drm, DRM_FORMAT_XRGB8888);

	return 0;
}

static void ili9486_remove(struct spi_device *spi)
{
	struct drm_device *drm = spi_get_drvdata(spi);

	drm_dev_unplug(drm);
	drm_atomic_helper_shutdown(drm);
	/* the disable above waits too; this covers a pipe that was already off */
	ili9486_wait_write_locked(to_ili9486(&drm_to_mipi_dbi_dev(drm)->dbi));
}

static void ili9486_shutdown(struct spi_device *spi)
{
	struct drm_device *drm = spi_get_drvdata(spi);

	drm_atomic_helper_shutdown(drm);
	ili9486_wait_write_locked(to_ili9486(&drm_to_mipi_dbi_dev(drm)->dbi));
}

static struct spi_driver ili9486_spi_driver = {
	.driver = {
		.name = "ili9486",
		.of_match_table = ili9486_of_match,
	},
	.id_table = ili9486_id,
	.probe = ili9486_probe,
	.remove = ili9486_remove,
	.shutdown = ili9486_shutdown,
};
module_spi_driver(ili9486_spi_driver);

MODULE_DESCRIPTION("Ilitek ILI9486 DRM driver");
MODULE_AUTHOR("Kamlesh Gurudasani <kamlesh.gurudasani@gmail.com>");
MODULE_LICENSE("GPL");
