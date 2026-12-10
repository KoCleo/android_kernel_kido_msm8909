/* SPDX-License-Identifier: GPL-2.0-only */
/* Coolpad 301A standalone SPI panel and opt-in fbdev bridge. */
#include <linux/delay.h>
#include <linux/fb.h>
#include <linux/gpio.h>
#include <linux/ktime.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/pwm.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>

#define GROVER_WIDTH 240
#define GROVER_HEIGHT 204
#define GROVER_CMD_HZ 4800000
/* KOCO: 25 MHz by default; select the tested 50 MHz ceiling at runtime. */
#define GROVER_BALANCED_PIXEL_HZ 25000000
#define GROVER_FAST_PIXEL_HZ 50000000
#define GROVER_PWM_PERIOD_NS 30000
#define GROVER_MAX_BRIGHTNESS 255
/* Preserve the previous 20% PWM level until Android supplies a setting. */
#define GROVER_DEFAULT_BRIGHTNESS (GROVER_MAX_BRIGHTNESS / 5)
#define GROVER_TEST_MS 8000
#define GROVER_SPI_ROWS 64
#define GROVER_ROW_BYTES (GROVER_WIDTH * sizeof(__be16))
#define GROVER_FB_FRAMES 3
#define GROVER_FB_FRAME_BYTES (GROVER_WIDTH * GROVER_HEIGHT * sizeof(u32))

struct grover_panel {
	struct spi_device *spi;
	struct regulator_bulk_data rails[2];
	struct pwm_device *pwm;
	struct led_classdev backlight;
	struct work_struct backlight_work;
	unsigned int requested_brightness;
	unsigned int programmed_brightness;
	bool backlight_registered;
	struct delayed_work off;
	struct delayed_work refresh;
	struct mutex fb_lock;
	struct fb_info *fb;
	unsigned int fb_yoffset;
	__be16 *next_frame;
	__be16 *last_frame;
	u32 transfers;
	u32 fb_palette[16];
	bool fb_running;
	bool fb_blanked;
	bool fb_frame_valid;
	bool fb_fast;
	int dc;
	int reset;
	bool powered;
	bool lit;
	u8 *row;
};

static int grover_write(struct grover_panel *p, bool data, size_t len)
{
	struct spi_transfer xfer = {
		.tx_buf = p->row,
		.len = len,
		.speed_hz = min_t(u32, GROVER_CMD_HZ, p->spi->max_speed_hz),
	};
	struct spi_message msg;

	gpio_set_value_cansleep(p->dc, data);
	spi_message_init(&msg);
	spi_message_add_tail(&xfer, &msg);
	return spi_sync(p->spi, &msg);
}

/* Panel commands still use grover_write() and its original low clock. */
static int grover_write_pixels(struct grover_panel *p, size_t len)
{
	struct spi_transfer xfer = {
		.tx_buf = p->row,
		.len = len,
		.speed_hz = min_t(u32, p->fb_fast ? GROVER_FAST_PIXEL_HZ :
				  GROVER_BALANCED_PIXEL_HZ, p->spi->max_speed_hz),
	};
	struct spi_message msg;

	spi_message_init(&msg);
	spi_message_add_tail(&xfer, &msg);
	return spi_sync(p->spi, &msg);
}

static int grover_commands(struct grover_panel *p, const char *name)
{
	const u8 *cmd;
	int len, count, wait, ret;

	cmd = of_get_property(p->spi->dev.of_node, name, &len);
	if (!cmd || len < 3)
		return -EINVAL;

	while (len) {
		if (len < 3)
			return -EINVAL;
		wait = cmd[0];
		count = cmd[1];
		if (!count || count > len - 2)
			return -EINVAL;
		p->row[0] = cmd[2];
		ret = grover_write(p, false, 1);
		if (ret)
			return ret;
		if (count > 1) {
			memcpy(p->row, cmd + 3, count - 1);
			ret = grover_write(p, true, count - 1);
			if (ret)
				return ret;
		}
		if (wait)
			msleep(wait);
		cmd += count + 2;
		len -= count + 2;
	}
	return 0;
}

static void grover_power_off(struct grover_panel *p)
{
	int ret;

	if (p->lit) {
		pwm_disable(p->pwm);
		p->lit = false;
	}
	if (!p->powered)
		return;

	ret = grover_commands(p, "qcom,mdss-spi-off-command");
	if (ret)
		dev_warn(&p->spi->dev, "panel off commands failed: %d\n", ret);
	msleep(120);
	gpio_set_value_cansleep(p->reset, 0);
	regulator_bulk_disable(ARRAY_SIZE(p->rails), p->rails);
	p->powered = false;
}

/* Caller holds fb_lock; PWM provider operations can sleep. */
static int grover_update_backlight(struct grover_panel *p)
{
	unsigned int level = ACCESS_ONCE(p->requested_brightness);
	int ret;

	/* Keep the old behavior: never light a blank or not-yet-drawn screen. */
	if (!p->fb_running || p->fb_blanked || !p->fb_frame_valid || !level) {
		if (p->lit) {
			pwm_disable(p->pwm);
			p->lit = false;
		}
		return 0;
	}

	if (p->programmed_brightness != level) {
		ret = pwm_config(p->pwm,
				 DIV_ROUND_UP(GROVER_PWM_PERIOD_NS * level,
					      GROVER_MAX_BRIGHTNESS),
				 GROVER_PWM_PERIOD_NS);
		if (ret)
			return ret;
		p->programmed_brightness = level;
	}
	if (!p->lit) {
		ret = pwm_enable(p->pwm);
		if (ret)
			return ret;
		p->lit = true;
	}
	return 0;
}

static void grover_backlight_work(struct work_struct *work)
{
	struct grover_panel *p = container_of(work, struct grover_panel,
					      backlight_work);
	int ret;

	mutex_lock(&p->fb_lock);
	ret = grover_update_backlight(p);
	mutex_unlock(&p->fb_lock);
	if (ret)
		dev_warn_ratelimited(&p->spi->dev, "backlight PWM: %d\n", ret);
}

static void grover_backlight_set(struct led_classdev *led,
				enum led_brightness brightness)
{
	struct grover_panel *p = container_of(led, struct grover_panel,
					      backlight);

	ACCESS_ONCE(p->requested_brightness) = brightness;
	queue_work(system_freezable_wq, &p->backlight_work);
}

static void grover_test_end(struct work_struct *work)
{
	struct grover_panel *p = container_of(work, struct grover_panel,
					      off.work);

	grover_power_off(p);
	dev_info(&p->spi->dev, "green test ended; panel powered off\n");
}

/* Transfer only the bounding strip of changed rows, in RGB565 wire order. */
static int grover_fb_window(struct grover_panel *p, unsigned int first,
			    unsigned int last)
{
	int ret;

	p->row[0] = 0x2b; /* Column window remains set to the full width. */
	ret = grover_write(p, false, 1);
	if (ret)
		return ret;
	p->row[0] = 0;
	p->row[1] = first;
	p->row[2] = 0;
	p->row[3] = last;
	ret = grover_write(p, true, 4);
	if (ret)
		return ret;
	p->row[0] = 0x2c;
	return grover_write(p, false, 1);
}

static void grover_fb_refresh(struct work_struct *work)
{
	struct grover_panel *p = container_of(work, struct grover_panel,
					      refresh.work);
	const u32 *pixels;
	unsigned int first = GROVER_HEIGHT, last = 0;
	unsigned int row, i, rows, delay = 20;
	ktime_t started;
	int ret = 0;

	mutex_lock(&p->fb_lock);
	if (!p->fb_running || p->fb_blanked)
		goto out;
	pixels = (const u32 __force *)p->fb->screen_base +
		 ACCESS_ONCE(p->fb_yoffset) * GROVER_WIDTH;
	for (row = 0; row < GROVER_HEIGHT; row++) {
		__be16 *dst = p->next_frame + row * GROVER_WIDTH;

		for (i = 0; i < GROVER_WIDTH; i++) {
			u32 rgba = ACCESS_ONCE(*pixels++);
			u16 rgb = ((rgba & 0xf8) << 8) |
				  ((rgba & 0xfc00) >> 5) |
				  ((rgba & 0xf80000) >> 19);

			dst[i] = cpu_to_be16(rgb);
		}
		if (!p->fb_frame_valid ||
		    memcmp(dst, p->last_frame + row * GROVER_WIDTH,
			   GROVER_ROW_BYTES)) {
			if (first == GROVER_HEIGHT)
				first = row;
			last = row;
		}
	}
	if (first < GROVER_HEIGHT) {
		started = ktime_get();
		ret = grover_fb_window(p, first, last);
		gpio_set_value_cansleep(p->dc, 1);
		for (row = first; !ret && row <= last; row += rows) {
			rows = min_t(unsigned int, last - row + 1, GROVER_SPI_ROWS);
			memcpy(p->row, p->next_frame + row * GROVER_WIDTH,
			       rows * GROVER_ROW_BYTES);
			ret = grover_write_pixels(p, rows * GROVER_ROW_BYTES);
		}
		if (!ret) {
			p->fb_frame_valid = true;
			swap(p->next_frame, p->last_frame);
			delay = 4;
			if (++p->transfers <= 4 || !(p->transfers % 128))
				dev_info(&p->spi->dev,
					 "SPI flush #%u: %u rows in %lld us\n",
					 p->transfers, last - first + 1,
					 (long long)ktime_to_us(ktime_sub(ktime_get(), started)));
		} else {
			/* The LCD may have consumed part of a failed transfer. */
			p->fb_frame_valid = false;
			if (p->fb_fast) {
				p->fb_fast = false;
				dev_warn(&p->spi->dev, "fast SPI failed; back to balanced\n");
			}
		}
	}
	if (!ret) {
		int bl_ret = grover_update_backlight(p);

		if (bl_ret)
			dev_warn_ratelimited(&p->spi->dev,
					     "backlight PWM: %d\n", bl_ret);
	}
	if (ret)
		dev_warn_ratelimited(&p->spi->dev, "SPI framebuffer flush: %d\n", ret);
	/* fbdev users can write to mmap without notifying the driver. */
	queue_delayed_work(system_freezable_wq, &p->refresh,
			   msecs_to_jiffies(ret ? 250 : delay));
out:
	mutex_unlock(&p->fb_lock);
}

/* KOCO: This sysfs switch exposes only the two audited pixel clocks. */
static ssize_t display_profile_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct grover_panel *p = dev_get_drvdata(dev);

	return scnprintf(buf, PAGE_SIZE, "%s\n",
			 ACCESS_ONCE(p->fb_fast) ? "fast" : "balanced");
}

static ssize_t display_profile_store(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	struct grover_panel *p = dev_get_drvdata(dev);
	bool fast;

	if (sysfs_streq(buf, "balanced")) {
		fast = false;
	} else if (sysfs_streq(buf, "fast")) {
		if (p->spi->max_speed_hz < GROVER_FAST_PIXEL_HZ)
			return -EOPNOTSUPP;
		fast = true;
	} else {
		return -EINVAL;
	}

	mutex_lock(&p->fb_lock);
	p->fb_fast = fast;
	mutex_unlock(&p->fb_lock);
	return count;
}
static DEVICE_ATTR(display_profile, 0660, display_profile_show,
		   display_profile_store);

static void grover_free_frame(void *buffer)
{
	vfree(buffer);
}

static int grover_fb_check_var(struct fb_var_screeninfo *var,
			       struct fb_info *info)
{
	if (var->xres != GROVER_WIDTH || var->yres != GROVER_HEIGHT ||
	    var->bits_per_pixel != 32 || var->xoffset ||
	    (var->vmode & FB_VMODE_YWRAP))
		return -EINVAL;

	var->xres_virtual = GROVER_WIDTH;
	if (var->yres_virtual < GROVER_HEIGHT)
		var->yres_virtual = GROVER_HEIGHT;
	if (var->yres_virtual > GROVER_HEIGHT * GROVER_FB_FRAMES ||
	    var->yoffset > var->yres_virtual - GROVER_HEIGHT)
		return -EINVAL;

	var->red = (struct fb_bitfield){ .offset = 0, .length = 8 };
	var->green = (struct fb_bitfield){ .offset = 8, .length = 8 };
	var->blue = (struct fb_bitfield){ .offset = 16, .length = 8 };
	var->transp = (struct fb_bitfield){ .offset = 24, .length = 8 };
	var->grayscale = 0;
	var->nonstd = 0;
	return 0;
}

static int grover_fb_pan(struct fb_var_screeninfo *var, struct fb_info *info)
{
	struct grover_panel *p = info->par;

	if (var->xoffset || (var->vmode & FB_VMODE_YWRAP) ||
	    var->yoffset > GROVER_HEIGHT * (GROVER_FB_FRAMES - 1))
		return -EINVAL;
	ACCESS_ONCE(p->fb_yoffset) = var->yoffset;
	/* Present on demand in fast mode. Keep the mmap polling fallback for
	 * clients that draw in place, and don't wake the worker while blanked.
	 */
	if (ACCESS_ONCE(p->fb_fast) && ACCESS_ONCE(p->fb_running) &&
	    !ACCESS_ONCE(p->fb_blanked))
		mod_delayed_work(system_freezable_wq, &p->refresh, 0);
	return 0;
}

static int grover_fb_blank(int blank, struct fb_info *info)
{
	struct grover_panel *p = info->par;

	mutex_lock(&p->fb_lock);
	p->fb_blanked = blank != FB_BLANK_UNBLANK;
	if (p->fb_blanked) {
		if (p->lit) {
			pwm_disable(p->pwm);
			p->lit = false;
		}
	} else if (p->fb_running) {
		p->fb_frame_valid = false;
		queue_delayed_work(system_freezable_wq, &p->refresh, 0);
	}
	mutex_unlock(&p->fb_lock);
	return 0;
}

static int grover_fb_mmap(struct fb_info *info, struct vm_area_struct *vma)
{
	return remap_vmalloc_range(vma, (void __force *)info->screen_base,
				   vma->vm_pgoff);
}

static int grover_fb_setcolreg(unsigned int reg, unsigned int r,
			       unsigned int g, unsigned int b, unsigned int a,
			       struct fb_info *info)
{
	u32 *palette = info->pseudo_palette;

	if (reg >= 16)
		return 1;
	palette[reg] = (r >> 8) | (g & 0xff00) | ((b & 0xff00) << 8) |
		       ((a & 0xff00) << 16);
	return 0;
}

static void grover_fb_destroy(struct fb_info *info)
{
	vfree((void __force *)info->screen_base);
	framebuffer_release(info);
}

static struct fb_ops grover_fb_ops = {
	.owner = THIS_MODULE,
	.fb_read = fb_sys_read,
	.fb_write = fb_sys_write,
	.fb_fillrect = sys_fillrect,
	.fb_copyarea = sys_copyarea,
	.fb_imageblit = sys_imageblit,
	.fb_check_var = grover_fb_check_var,
	.fb_pan_display = grover_fb_pan,
	.fb_blank = grover_fb_blank,
	.fb_mmap = grover_fb_mmap,
	.fb_setcolreg = grover_fb_setcolreg,
	.fb_destroy = grover_fb_destroy,
};

static int grover_fb_register(struct grover_panel *p)
{
	struct device *dev = &p->spi->dev;
	struct fb_info *info;
	int ret;

	p->next_frame = vzalloc(GROVER_ROW_BYTES * GROVER_HEIGHT);
	if (!p->next_frame)
		return -ENOMEM;
	ret = devm_add_action(dev, grover_free_frame, p->next_frame);
	if (ret) {
		vfree(p->next_frame);
		return ret;
	}
	p->last_frame = vzalloc(GROVER_ROW_BYTES * GROVER_HEIGHT);
	if (!p->last_frame)
		return -ENOMEM;
	ret = devm_add_action(dev, grover_free_frame, p->last_frame);
	if (ret) {
		vfree(p->last_frame);
		return ret;
	}

	info = framebuffer_alloc(0, dev);
	if (!info)
		return -ENOMEM;
	info->screen_size = PAGE_ALIGN(GROVER_FB_FRAME_BYTES * GROVER_FB_FRAMES);
	info->screen_base = (void __iomem *)vmalloc_user(info->screen_size);
	if (!info->screen_base) {
		framebuffer_release(info);
		return -ENOMEM;
	}
	info->fbops = &grover_fb_ops;
	info->par = p;
	info->pseudo_palette = p->fb_palette;
	info->flags = FBINFO_DEFAULT | FBINFO_VIRTFB;
	strlcpy(info->fix.id, "grover-spi", sizeof(info->fix.id));
	info->fix.type = FB_TYPE_PACKED_PIXELS;
	info->fix.visual = FB_VISUAL_TRUECOLOR;
	info->fix.smem_len = info->screen_size;
	info->fix.line_length = GROVER_WIDTH * sizeof(u32);
	info->fix.ypanstep = 1;
	info->var.xres = GROVER_WIDTH;
	info->var.yres = GROVER_HEIGHT;
	info->var.yres_virtual = GROVER_HEIGHT * GROVER_FB_FRAMES;
	info->var.bits_per_pixel = 32;
	info->var.activate = FB_ACTIVATE_NOW;
	info->var.width = -1;
	info->var.height = -1;
	grover_fb_check_var(&info->var, info);
	p->fb = info;
	ret = register_framebuffer(info);
	if (ret)
		goto fail;

	p->requested_brightness = GROVER_DEFAULT_BRIGHTNESS;
	p->backlight.name = "lcd-backlight";
	p->backlight.max_brightness = GROVER_MAX_BRIGHTNESS;
	p->backlight.brightness = GROVER_DEFAULT_BRIGHTNESS;
	p->backlight.brightness_set = grover_backlight_set;
	ret = led_classdev_register(dev, &p->backlight);
	if (ret)
		dev_warn(dev, "LCD brightness registration failed: %d\n", ret);
	else
		p->backlight_registered = true;

	mutex_lock(&p->fb_lock);
	p->fb_running = true;
	queue_delayed_work(system_freezable_wq, &p->refresh, 0);
	mutex_unlock(&p->fb_lock);
	dev_info(dev, "registered fb%d, %ux%u RGBA8888 -> RGB565 at %u Hz\n",
		 info->node, GROVER_WIDTH, GROVER_HEIGHT, p->spi->max_speed_hz);
	return 0;
fail:
	p->fb = NULL;
	grover_fb_destroy(info);
	return ret;
}

static void grover_fb_stop(struct grover_panel *p)
{
	mutex_lock(&p->fb_lock);
	p->fb_running = false;
	mutex_unlock(&p->fb_lock);
	cancel_delayed_work_sync(&p->refresh);
	if (p->backlight_registered) {
		led_classdev_unregister(&p->backlight);
		p->backlight_registered = false;
	}
	cancel_work_sync(&p->backlight_work);
	unregister_framebuffer(p->fb);
	p->fb = NULL;
}


static int grover_test_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct grover_panel *p;
	int ret, i;

	if (!dev->of_node || !spi->max_speed_hz ||
	    spi->max_speed_hz > GROVER_FAST_PIXEL_HZ)
		return -EINVAL;
	p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	p->row = devm_kmalloc(dev, GROVER_WIDTH * 2 * GROVER_SPI_ROWS, GFP_KERNEL);
	if (!p->row)
		return -ENOMEM;
	p->spi = spi;
	INIT_DELAYED_WORK(&p->off, grover_test_end);
	INIT_DELAYED_WORK(&p->refresh, grover_fb_refresh);
	INIT_WORK(&p->backlight_work, grover_backlight_work);
	mutex_init(&p->fb_lock);

	p->dc = of_get_named_gpio(dev->of_node, "dc-gpios", 0);
	if (p->dc < 0)
		return p->dc;
	p->reset = of_get_named_gpio(dev->of_node, "reset-gpios", 0);
	if (p->reset < 0)
		return p->reset;
	ret = devm_gpio_request_one(dev, p->dc, GPIOF_OUT_INIT_LOW, "panel-dc");
	if (ret)
		return ret;
	ret = devm_gpio_request_one(dev, p->reset, GPIOF_OUT_INIT_LOW,
				   "panel-reset");
	if (ret)
		return ret;
	p->pwm = devm_pwm_get(dev, NULL);
	if (IS_ERR(p->pwm))
		return PTR_ERR(p->pwm);
	p->rails[0].supply = "vdd";
	p->rails[1].supply = "vddio";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(p->rails), p->rails);
	if (ret)
		return ret;

	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		return ret;
	ret = regulator_bulk_enable(ARRAY_SIZE(p->rails), p->rails);
	if (ret)
		return ret;
	p->powered = true;
	gpio_set_value_cansleep(p->reset, 1);
	msleep(20);
	gpio_set_value_cansleep(p->reset, 0);
	usleep_range(1000, 2000);
	gpio_set_value_cansleep(p->reset, 1);
	msleep(20);

	ret = grover_commands(p, "qcom,mdss-spi-on-command");
	if (ret)
		goto fail;
	if (of_device_is_compatible(dev->of_node, "zeusis,grover-st7789h-fb")) {
		ret = grover_fb_register(p);
		if (ret)
			goto fail;
		spi_set_drvdata(spi, p);
		if (spi->max_speed_hz == GROVER_FAST_PIXEL_HZ) {
			ret = device_create_file(dev, &dev_attr_display_profile);
			if (ret)
				dev_warn(dev, "display profile unavailable: %d\n", ret);
		}
		return 0;
	}

	/* Keep the original short RGB565 green smoke test. */
	for (i = 0; i < GROVER_WIDTH * 2; i += 2) {
		p->row[i] = 0x07;
		p->row[i + 1] = 0xe0;
	}
	for (i = 0; i < GROVER_HEIGHT; i++) {
		ret = grover_write(p, true, GROVER_WIDTH * 2);
		if (ret)
			goto fail;
	}

	ret = pwm_config(p->pwm, GROVER_PWM_PERIOD_NS / 5,
			 GROVER_PWM_PERIOD_NS);
	if (ret)
		goto fail;
	ret = pwm_enable(p->pwm);
	if (ret)
		goto fail;
	p->lit = true;
	spi_set_drvdata(spi, p);
	dev_info(dev, "BOYI green test sent at requested %u Hz; backlight on for 8 s\n",
		 spi->max_speed_hz);
	schedule_delayed_work(&p->off, msecs_to_jiffies(GROVER_TEST_MS));
	return 0;

fail:
	dev_err(dev, "panel smoke test failed: %d\n", ret);
	grover_power_off(p);
	return ret;
}

static void grover_test_shutdown(struct spi_device *spi)
{
	struct grover_panel *p = spi_get_drvdata(spi);

	if (p->fb)
		grover_fb_stop(p);
	cancel_delayed_work_sync(&p->off);
	grover_power_off(p);
}

static int grover_test_remove(struct spi_device *spi)
{
	device_remove_file(&spi->dev, &dev_attr_display_profile);
	grover_test_shutdown(spi);
	return 0;
}

static const struct of_device_id grover_test_match[] = {
	{ .compatible = "zeusis,grover-st7789h-smoke-test" },
	{ .compatible = "zeusis,grover-st7789h-fb" },
	{ }
};
MODULE_DEVICE_TABLE(of, grover_test_match);

static struct spi_driver grover_test_driver = {
	.driver = {
		.name = "grover-st7789h-test",
		.owner = THIS_MODULE,
		.of_match_table = grover_test_match,
	},
	.probe = grover_test_probe,
	.remove = grover_test_remove,
	.shutdown = grover_test_shutdown,
};
module_spi_driver(grover_test_driver);
MODULE_LICENSE("GPL v2");
