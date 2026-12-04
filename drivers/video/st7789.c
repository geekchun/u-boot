// SPDX-License-Identifier: GPL-2.0+
/*
 * Sitronix ST7789V based SPI TFT LCD panel driver
 *
 * The panel is connected to an SPI bus, with a GPIO used as the D/C
 * (data/command) select line, another one as the hardware reset and an
 * optional one controlling the backlight.
 *
 * The frame buffer is stored in RGB565 (as U-Boot VIDEO_BPP16 does) while
 * the ST7789 expects big endian RGB565, so the pixels are byte swapped
 * while being pushed out to the panel.
 */

#include <command.h>
#include <dm.h>
#include <dm/device_compat.h>
#include <errno.h>
#include <malloc.h>
#include <spi.h>
#include <sunxi_gpio.h>
#include <video.h>
#include <vsprintf.h>
#include <asm/gpio.h>
#include <asm/io.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/kernel.h>

#define ST7789_DEFAULT_WIDTH	240
#define ST7789_DEFAULT_HEIGHT	240

/* ST7789 commands */
#define ST7789_SWRESET		0x01
#define ST7789_SLPOUT		0x11
#define ST7789_NORON		0x13
#define ST7789_INVOFF		0x20
#define ST7789_INVON		0x21
#define ST7789_DISPON		0x29
#define ST7789_CASET		0x2a
#define ST7789_RASET		0x2b
#define ST7789_RAMWR		0x2c
#define ST7789_MADCTL		0x36
#define ST7789_COLMOD		0x3a

/* MADCTL bits */
#define MADCTL_MY		BIT(7)
#define MADCTL_MX		BIT(6)
#define MADCTL_MV		BIT(5)
#define MADCTL_BGR		BIT(3)

/* COLMOD: 16 bits per pixel, RGB565 */
#define COLMOD_RGB565		0x05

/**
 * struct st7789_init_cmd - one entry of the panel initialisation table
 * @cmd: command byte
 * @len: number of parameter bytes
 * @data: parameter bytes
 * @delay: delay in ms after the command was sent
 */
struct st7789_init_cmd {
	u8 cmd;
	u8 len;
	u8 data[14];
	u8 delay;
};

/**
 * struct st7789_priv - driver private data
 * @reset_gpio: reset line (active low)
 * @dc_gpio: data/command select line
 * @bl_gpio: backlight enable line (optional)
 * @dev: the SPI slave device the panel is attached to
 * @width: panel width, in pixels
 * @height: panel height, in pixels
 * @madctl: value of the MADCTL register (rotation/colour order)
 * @txbuf: scratch buffer holding the byte swapped pixels of one update;
 *	   sized for the whole panel so a refresh is a single SPI transfer
 */
struct st7789_priv {
	struct gpio_desc reset_gpio;
	struct gpio_desc dc_gpio;
	struct gpio_desc bl_gpio;
	struct udevice *dev;
	u16 width;
	u16 height;
	u8 madctl;
	u8 *txbuf;
};

/*
 * Initialisation table as used by the panel vendor: all parameters first,
 * then inversion on, sleep out and display on (the MADCTL write is inserted
 * by the probe function, matching LCD_direction() in the vendor code).
 */
static const struct st7789_init_cmd st7789_init_seq[] = {
	{ ST7789_COLMOD, 1, { COLMOD_RGB565 }, 0 },
	/* Porch setting */
	{ 0xb2, 5, { 0x0c, 0x0c, 0x00, 0x33, 0x33 }, 0 },
	/* Gate control */
	{ 0xb7, 1, { 0x35 }, 0 },
	/* VCOM setting */
	{ 0xbb, 1, { 0x19 }, 0 },
	/* LCM control */
	{ 0xc0, 1, { 0x2c }, 0 },
	/* VDV and VRH command enable */
	{ 0xc2, 1, { 0x01 }, 0 },
	/* VRH set */
	{ 0xc3, 1, { 0x12 }, 0 },
	/* VDV set */
	{ 0xc4, 1, { 0x20 }, 0 },
	/* Frame rate control, ~60Hz */
	{ 0xc6, 1, { 0x0f }, 0 },
	/* Power control */
	{ 0xd0, 2, { 0xa4, 0xa1 }, 0 },
	/* Positive voltage gamma control */
	{ 0xe0, 14, { 0xd0, 0x04, 0x0d, 0x11, 0x13, 0x2b, 0x3f,
		      0x54, 0x4c, 0x18, 0x0d, 0x0b, 0x1f, 0x23 }, 0 },
	/* Negative voltage gamma control */
	{ 0xe1, 14, { 0xd0, 0x04, 0x0c, 0x11, 0x13, 0x2c, 0x3f,
		      0x44, 0x51, 0x2f, 0x1f, 0x1f, 0x20, 0x23 }, 0 },
	/* Display inversion on, as in the vendor init sequence */
	{ ST7789_INVON, 0, { 0 }, 0 },
	{ ST7789_SLPOUT, 0, { 0 }, 120 },
	{ ST7789_DISPON, 0, { 0 }, 20 },
};

/*
 * Send a command byte, followed by a block of parameter bytes, in a single
 * SPI transaction (the chip select stays asserted in between).
 */
static int st7789_write_cmd_data(struct udevice *dev, u8 cmd,
				 const u8 *data, int len)
{
	struct st7789_priv *priv = dev_get_priv(dev);
	int ret;

	ret = dm_gpio_set_value(&priv->dc_gpio, 0);
	if (ret)
		return ret;

	ret = dm_spi_xfer(dev, 8, &cmd, NULL,
			  len ? SPI_XFER_BEGIN : (SPI_XFER_BEGIN | SPI_XFER_END));
	if (ret)
		return ret;

	if (!len)
		return 0;

	ret = dm_gpio_set_value(&priv->dc_gpio, 1);
	if (ret)
		return ret;

	return dm_spi_xfer(dev, len * 8, data, NULL, SPI_XFER_END);
}

/*
 * Send a command byte and keep the chip select asserted afterwards, so that a
 * stream of data (e.g. RAMWR followed by the pixel data) can follow.
 */
static int st7789_write_cmd_start(struct udevice *dev, u8 cmd)
{
	struct st7789_priv *priv = dev_get_priv(dev);
	int ret;

	ret = dm_gpio_set_value(&priv->dc_gpio, 0);
	if (ret)
		return ret;

	return dm_spi_xfer(dev, 8, &cmd, NULL, SPI_XFER_BEGIN);
}

/* Send a block of pixel data, the chip select must already be asserted. */
static int st7789_write_data(struct udevice *dev, const void *data, int len,
			     bool last)
{
	return dm_spi_xfer(dev, len * 8, data, NULL, last ? SPI_XFER_END : 0);
}

static int st7789_set_window(struct udevice *dev, int x0, int y0,
			     int x1, int y1)
{
	u8 buf[4];
	int ret;

	buf[0] = x0 >> 8;
	buf[1] = x0 & 0xff;
	buf[2] = x1 >> 8;
	buf[3] = x1 & 0xff;
	ret = st7789_write_cmd_data(dev, ST7789_CASET, buf, sizeof(buf));
	if (ret)
		return ret;

	buf[0] = y0 >> 8;
	buf[1] = y0 & 0xff;
	buf[2] = y1 >> 8;
	buf[3] = y1 & 0xff;
	return st7789_write_cmd_data(dev, ST7789_RASET, buf, sizeof(buf));
}

static int st7789_display_init(struct udevice *dev)
{
	struct st7789_priv *priv = dev_get_priv(dev);
	int i, ret;

	ret = st7789_write_cmd_data(dev, ST7789_MADCTL, &priv->madctl, 1);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(st7789_init_seq); i++) {
		const struct st7789_init_cmd *c = &st7789_init_seq[i];

		ret = st7789_write_cmd_data(dev, c->cmd, c->data, c->len);
		if (ret) {
			dev_err(dev, "failed to send command %#x: %d\n",
				c->cmd, ret);
			return ret;
		}

		if (c->delay)
			mdelay(c->delay);
	}

	/* Leave the address window covering the whole panel */
	return st7789_set_window(dev, 0, 0, priv->width - 1, priv->height - 1);
}

static int st7789_startup(struct udevice *dev)
{
	struct st7789_priv *priv = dev_get_priv(dev);
	int ret;

	if (dm_gpio_is_valid(&priv->bl_gpio))
		dm_gpio_set_value(&priv->bl_gpio, 0);

	/*
	 * Hardware reset, active low. dm_gpio_set_value() inverts the logical
	 * value for GPIO_ACTIVE_LOW descriptors, so a logical 1 drives the pin
	 * low (reset asserted) and a logical 0 releases it. The panel must be
	 * left released, otherwise it stays in reset and ignores all commands.
	 */
	dm_gpio_set_value(&priv->reset_gpio, 1);	/* assert reset */
	mdelay(10);
	dm_gpio_set_value(&priv->reset_gpio, 0);	/* release reset */
	mdelay(120);

	ret = dm_spi_claim_bus(dev);
	if (ret) {
		dev_err(dev, "failed to claim SPI bus: %d\n", ret);
		return ret;
	}

	ret = st7789_display_init(dev);

	dm_spi_release_bus(dev);

	return ret;
}

static int st7789_sync(struct udevice *vid)
{
	struct video_priv *uc_priv = dev_get_uclass_priv(vid);
	struct st7789_priv *priv = dev_get_priv(vid);
	struct udevice *dev = priv->dev;
	int x0 = 0, y0 = 0, x1 = priv->width, y1 = priv->height;
	int ret, x, y;
	u8 *dst;

	if (IS_ENABLED(CONFIG_VIDEO_DAMAGE)) {
		int dxs = uc_priv->damage.xstart;
		int dys = uc_priv->damage.ystart;
		int dxe = uc_priv->damage.xend;
		int dye = uc_priv->damage.yend;

		/* Nothing was drawn since the last sync */
		if (dxe <= dxs || dye <= dys)
			return 0;

		x0 = dxs;
		y0 = dys;
		x1 = dxe;
		y1 = dye;
	}

	ret = dm_spi_claim_bus(dev);
	if (ret) {
		dev_err(dev, "failed to claim SPI bus: %d\n", ret);
		return ret;
	}

	ret = st7789_set_window(dev, x0, y0, x1 - 1, y1 - 1);
	if (ret)
		goto out;

	/*
	 * RAMWR and the pixel data must go out in one transaction: the chip
	 * select has to stay asserted until the last data byte.
	 */
	ret = st7789_write_cmd_start(dev, ST7789_RAMWR);
	if (ret)
		goto out;

	ret = dm_gpio_set_value(&priv->dc_gpio, 1);
	if (ret)
		goto out_data;

	dst = priv->txbuf;
	for (y = y0; y < y1; y++) {
		const u16 *src = (const u16 *)(uc_priv->fb +
					       y * uc_priv->line_length) + x0;

		for (x = x0; x < x1; x++) {
			u16 pix = *src++;

			*dst++ = pix >> 8;
			*dst++ = pix & 0xff;
		}
	}

	/*
	 * The whole damaged area goes out as a single transfer: splitting it
	 * per scan line made every extra dm_spi_xfer() call re-program the
	 * controller, which was the main cost when the console scrolled.
	 */
	ret = st7789_write_data(dev, priv->txbuf, (x1 - x0) * (y1 - y0) * 2,
				true);

out_data:
	if (ret)
		/* Make sure a failed transfer does not leave CS asserted */
		dm_spi_xfer(dev, 0, NULL, NULL, SPI_XFER_END);
out:
	dm_spi_release_bus(dev);

	return ret;
}

static int st7789_bind(struct udevice *dev)
{
	struct video_uc_plat *plat = dev_get_uclass_plat(dev);
	u32 width = dev_read_u32_default(dev, "st7789,width",
					 ST7789_DEFAULT_WIDTH);
	u32 height = dev_read_u32_default(dev, "st7789,height",
					  ST7789_DEFAULT_HEIGHT);
	u32 rotation = dev_read_u32_default(dev, "st7789,rotation", 0);

	if (rotation == 90 || rotation == 270)
		swap(width, height);

	plat->size = width * height * sizeof(u16);

	return 0;
}

static int st7789_probe(struct udevice *dev)
{
	struct video_priv *uc_priv = dev_get_uclass_priv(dev);
	struct st7789_priv *priv = dev_get_priv(dev);
	u32 width, height, rotation;
	int ret;

	priv->dev = dev;
	priv->width = dev_read_u32_default(dev, "st7789,width",
					   ST7789_DEFAULT_WIDTH);
	priv->height = dev_read_u32_default(dev, "st7789,height",
					    ST7789_DEFAULT_HEIGHT);
	rotation = dev_read_u32_default(dev, "st7789,rotation", 0);

	switch (rotation) {
	case 0:
		priv->madctl = 0;
		break;
	case 90:
		priv->madctl = MADCTL_MV | MADCTL_MX;
		break;
	case 180:
		priv->madctl = MADCTL_MX | MADCTL_MY;
		break;
	case 270:
		priv->madctl = MADCTL_MV | MADCTL_MY;
		break;
	default:
		dev_err(dev, "invalid rotation %u\n", rotation);
		return -EINVAL;
	}

	if (dev_read_bool(dev, "st7789,bgr"))
		priv->madctl |= MADCTL_BGR;

	width = priv->width;
	height = priv->height;
	if (rotation == 90 || rotation == 270)
		swap(width, height);
	priv->width = width;
	priv->height = height;

	priv->txbuf = malloc((size_t)priv->width * priv->height * 2);
	if (!priv->txbuf)
		return -ENOMEM;

	ret = gpio_request_by_name(dev, "dc-gpios", 0, &priv->dc_gpio,
				   GPIOD_IS_OUT);
	if (ret) {
		dev_err(dev, "missing dc-gpios\n");
		goto err_row;
	}

	ret = gpio_request_by_name(dev, "reset-gpios", 0, &priv->reset_gpio,
				   GPIOD_IS_OUT);
	if (ret) {
		dev_err(dev, "missing reset-gpios\n");
		goto err_row;
	}

	ret = gpio_request_by_name(dev, "backlight-gpios", 0, &priv->bl_gpio,
				   GPIOD_IS_OUT);
	if (ret && ret != -ENOENT) {
		dev_err(dev, "failed to request backlight-gpios: %d\n", ret);
		goto err_row;
	}
	if (ret == -ENOENT)
		priv->bl_gpio.dev = NULL;

	uc_priv->bpix = VIDEO_BPP16;
	uc_priv->xsize = priv->width;
	uc_priv->ysize = priv->height;
	uc_priv->rot = 0;

	ret = st7789_startup(dev);
	if (ret)
		goto err_row;

	if (dm_gpio_is_valid(&priv->bl_gpio)) {
		ret = dm_gpio_set_value(&priv->bl_gpio, 1);
		if (ret)
			goto err_row;
	}

	return 0;

err_row:
	free(priv->txbuf);

	return ret;
}

static const struct video_ops st7789_ops = {
	.video_sync = st7789_sync,
};

static const struct udevice_id st7789_ids[] = {
	{ .compatible = "sitronix,st7789v" },
	{ .compatible = "sitronix,st7789" },
	{ }
};

U_BOOT_DRIVER(st7789_video) = {
	.name = "st7789_video",
	.id = UCLASS_VIDEO,
	.of_match = st7789_ids,
	.ops = &st7789_ops,
	.bind = st7789_bind,
	.probe = st7789_probe,
	.priv_auto = sizeof(struct st7789_priv),
};

/* ---- debugging aid: "st7789" command ---- */

/*
 * PIO / SPI1 addresses of the F1C100s. Only used by the "info" subcommand,
 * which exists to diagnose misconfigured pin muxes and dead SPI controllers.
 */
#define SUNIV_PIO_BASE		0x01c20800
#define SUNIV_PE_CFG0		(SUNIV_PIO_BASE + 0x90)
#define SUNIV_PE_CFG1		(SUNIV_PIO_BASE + 0x94)
#define SUNIV_PE_DATA		(SUNIV_PIO_BASE + 0xa0)
#define SUNIV_SPI1_BASE		0x01c06000

static void st7789_dump_regs(void)
{
	u32 cfg0 = readl((void *)SUNIV_PE_CFG0);
	u32 cfg1 = readl((void *)SUNIV_PE_CFG1);
	u32 data = readl((void *)SUNIV_PE_DATA);
	int pin;

	printf("PE_CFG0 %#010x PE_CFG1 %#010x PE_DATA %#010x\n",
	       cfg0, cfg1, data);

	/* PE5 = DC, PE6 = backlight, PE7..PE9 = SPI1, PE10 = reset */
	for (pin = 5; pin <= 11; pin++) {
		u32 cfg = pin < 8 ? cfg0 : cfg1;

		printf("  PE%-2d mux %d level %d\n", pin,
		       (cfg >> ((pin % 8) * 4)) & 0xf, (data >> pin) & 1);
	}

	printf("SPI1 tfr %#010x clk %#010x sta %#010x\n",
	       readl((void *)(SUNIV_SPI1_BASE + 0x08)),
	       readl((void *)(SUNIV_SPI1_BASE + 0x24)),
	       readl((void *)(SUNIV_SPI1_BASE + 0x1c)));
}

/*
 * Program the panel pins by hand, without going through the pinctrl and gpio
 * uclasses. Used to tell a broken mux/DT apart from broken wiring.
 */
static void st7789_force_mux(void)
{
	void *bank = (void *)(ulong)(SUNIV_PIO_BASE +
				     4 * SUNXI_PINCTRL_BANK_SIZE);
	u32 *data = (u32 *)((ulong)bank + 0x10);

	sunxi_gpio_set_cfgbank(bank, 5, 1);	/* PE5  DC      output */
	sunxi_gpio_set_cfgbank(bank, 6, 1);	/* PE6  BL      output */
	sunxi_gpio_set_cfgbank(bank, 10, 1);	/* PE10 RESET   output */
	sunxi_gpio_set_cfgbank(bank, 7, 4);	/* PE7  SPI1 CS   */
	sunxi_gpio_set_cfgbank(bank, 8, 4);	/* PE8  SPI1 MOSI */
	sunxi_gpio_set_cfgbank(bank, 9, 4);	/* PE9  SPI1 CLK  */

	/* DC high (data), backlight on, reset released */
	writel(readl(data) | BIT(5) | BIT(6) | BIT(10), data);
}

static struct udevice *st7789_find(void)
{
	struct udevice *dev;

	for (uclass_first_device(UCLASS_VIDEO, &dev); dev;
	     uclass_next_device(&dev)) {
		if (dev_get_driver_ops(dev) == &st7789_ops)
			return dev;
	}

	return NULL;
}

static int do_st7789(struct cmd_tbl *cmdtp, int flag, int argc,
		     char *const argv[])
{
	struct udevice *dev = st7789_find();
	struct video_priv *uc_priv;
	struct st7789_priv *priv;
	int ret, i, len;

	if (!dev) {
		printf("no st7789 video device\n");
		return CMD_RET_FAILURE;
	}

	uc_priv = dev_get_uclass_priv(dev);
	priv = dev_get_priv(dev);

	if (argc < 2 || !strcmp(argv[1], "info")) {
		printf("%ux%u bpix %d fb %p madctl %#x damage %d,%d-%d,%d\n",
		       priv->width, priv->height, uc_priv->bpix, uc_priv->fb,
		       priv->madctl, uc_priv->damage.xstart,
		       uc_priv->damage.ystart, uc_priv->damage.xend,
		       uc_priv->damage.yend);
		st7789_dump_regs();
		return CMD_RET_SUCCESS;
	}

	if (!strcmp(argv[1], "mux")) {
		st7789_force_mux();
		st7789_dump_regs();
		return CMD_RET_SUCCESS;
	}

	if (!strcmp(argv[1], "fill")) {
		u16 colour;
		u16 *fb = (u16 *)uc_priv->fb;
		int x, y;

		if (argc < 3)
			return CMD_RET_USAGE;

		colour = simple_strtoul(argv[2], NULL, 16);
		for (y = 0; y < priv->height; y++) {
			u16 *line = (u16 *)((u8 *)fb + y * uc_priv->line_length);

			for (x = 0; x < priv->width; x++)
				line[x] = colour;
		}

		video_damage(dev, 0, 0, priv->width, priv->height);
		ret = st7789_sync(dev);
		printf("fill %#x -> %d\n", colour, ret);
		return ret ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
	}

	if (!strcmp(argv[1], "bl")) {
		if (argc < 3)
			return CMD_RET_USAGE;

		if (!dm_gpio_is_valid(&priv->bl_gpio)) {
			printf("no backlight gpio\n");
			return CMD_RET_FAILURE;
		}

		ret = dm_gpio_set_value(&priv->bl_gpio,
					simple_strtoul(argv[2], NULL, 10));
		printf("backlight %s -> %d\n", argv[2], ret);
		return ret ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
	}

	if (!strcmp(argv[1], "cmd")) {
		u8 buf[32];

		if (argc < 3 || argc > 3 + (int)sizeof(buf))
			return CMD_RET_USAGE;

		len = argc - 3;
		for (i = 0; i < len; i++)
			buf[i] = simple_strtoul(argv[3 + i], NULL, 16);

		ret = dm_spi_claim_bus(dev);
		if (ret)
			return CMD_RET_FAILURE;

		ret = st7789_write_cmd_data(dev, simple_strtoul(argv[2], NULL, 16),
					    buf, len);
		dm_spi_release_bus(dev);
		printf("cmd %s -> %d\n", argv[2], ret);
		return ret ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
	}

	printf("unknown subcommand '%s'\n", argv[1]);

	return CMD_RET_USAGE;
}

U_BOOT_CMD(st7789, 8, 1, do_st7789,
	   "ST7789 panel test",
	   "info                - show panel state and pin mux registers\n"
	   "st7789 mux                 - force PE5..PE11 pin functions\n"
	   "st7789 fill <rgb565>       - fill the screen and push it\n"
	   "st7789 bl <0|1>            - backlight off/on\n"
	   "st7789 cmd <hex> [data...] - send a raw command");