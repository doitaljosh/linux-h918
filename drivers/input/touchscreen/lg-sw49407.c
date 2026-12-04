// SPDX-License-Identifier: GPL-2.0-only
/* LG V20 SW49407 SPI touchscreen, protocol from LG downstream driver. */
#include <linux/device.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>

#define SW_SLOTS 10
#define SW_REPORT 264 /* packed downstream report including debug tail */
struct sw_touch {
 struct spi_device *spi;
 struct input_dev *input;
 u16 cmd;
 u8 *tx, *rx;
};

static int sw_read(struct sw_touch *t, u16 addr, void *out, size_t n)
{
 struct spi_transfer x = { .tx_buf = t->tx, .rx_buf = t->rx, .len = n + 6 };
 int ret;
 if (n > SW_REPORT || addr > 0xfff || addr >= 0xc00)
  return -EINVAL;
 memset(t->tx, 0, n + 6);
 t->tx[0] = (n > 4 ? 0x20 : 0) | (addr >> 8);
 t->tx[1] = addr;
 ret = spi_sync_transfer(t->spi, &x, 1);
 if (!ret)
  memcpy(out, t->rx + 6, n);
 return ret;
}

static int sw_write(struct sw_touch *t, u16 addr, u32 value)
{
 if (addr < 0xc00 || addr > 0xeff)
  return -EINVAL;
 t->tx[0] = 0x40 | (addr >> 8);
 t->tx[1] = addr;
 put_unaligned_le32(value, t->tx + 2);
 return spi_write(t->spi, t->tx, 6);
}

static irqreturn_t sw_irq(int irq, void *data)
{
 struct sw_touch *t = data;
 u8 report[SW_REPORT];
 u32 hdr, status, a, b, c;
 unsigned int i, count, id, event;
 int ret = sw_read(t, 0x200, report, sizeof(report));
 if (ret) {
  dev_warn_ratelimited(&t->spi->dev, "TOUCH01: report read %d\n", ret);
  goto release;
 }
 status = get_unaligned_le32(report + 4);
 hdr = get_unaligned_le32(report + 8);
 count = (hdr >> 8) & 31;
 if (((status ^ 0x5080e0) & 0x6e0) || count > SW_SLOTS) {
  dev_warn_ratelimited(&t->spi->dev, "TOUCH01: invalid report status=%08x header=%08x\n", status, hdr);
  goto release;
 }
 if (hdr & 0xff)
  goto release; /* gestures not supported */
 if (count && (report[12] & 31) == 15)
  goto release; /* OEM palm sentinel */
 for (i = 0; i < count; i++) {
  const u8 *p = report + 12 + i * 12;
  a = get_unaligned_le32(p);
  b = get_unaligned_le32(p + 4);
  c = get_unaligned_le32(p + 8);
  id = a & 31;
  event = (a >> 16) & 3;
  if (id >= SW_SLOTS || (event != 1 && event != 2))
   continue;
  if ((a >> 18) > 1439 || (b & 0x3fff) > 2719)
   continue;
  input_mt_slot(t->input, id);
  input_mt_report_slot_state(t->input, MT_TOOL_FINGER, true);
  input_report_abs(t->input, ABS_MT_POSITION_X, a >> 18);
  input_report_abs(t->input, ABS_MT_POSITION_Y, b & 0x3fff);
  input_report_abs(t->input, ABS_MT_PRESSURE, (b >> 14) & 255);
  input_report_abs(t->input, ABS_MT_TOUCH_MAJOR, (c >> 4) & 0x3fff);
  input_report_abs(t->input, ABS_MT_TOUCH_MINOR, c >> 18);
  input_report_abs(t->input, ABS_MT_ORIENTATION,
    ((c >> 4) & 0x3fff) == (c >> 18) ? 1 : clamp_t(int, (s8)(a >> 8), -90, 90));
 }
release:
 input_mt_sync_frame(t->input);
 input_sync(t->input);
 return IRQ_HANDLED;
}

static int sw_probe(struct spi_device *spi)
{
 struct device *dev = &spi->dev;
 struct sw_touch *t;
 struct gpio_desc *reset;
 struct input_dev *in;
 u8 map[42], chip[24], raw[4];
 u32 ptr, version;
 u16 chipaddr, mapaddr;
 int ret;
 t = devm_kzalloc(dev, sizeof(*t), GFP_KERNEL);
 if (!t) return -ENOMEM;
 t->spi = spi;
 t->tx = devm_kzalloc(dev, SW_REPORT + 6, GFP_KERNEL);
 t->rx = devm_kzalloc(dev, SW_REPORT + 6, GFP_KERNEL);
 if (!t->tx || !t->rx) return -ENOMEM;
 spi->bits_per_word = 8;
 ret = spi_setup(spi);
 if (ret) return ret;
 reset = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
 if (IS_ERR(reset)) return dev_err_probe(dev, PTR_ERR(reset), "TOUCH01 reset GPIO\n");
 /* Deassert only: do not pulse reset on the shared display assembly. */
 ret = gpiod_direction_output(reset, 0);
 if (ret) return ret;
 msleep(90);
 ret = sw_read(t, 0x43, raw, sizeof(raw));
 if (ret) return dev_err_probe(dev, ret, "TOUCH01 info pointer\n");
 ptr = get_unaligned_le32(raw);
 chipaddr = ptr & 0xfff;
 mapaddr = (ptr >> 12) & 0xfff;
 dev_info(dev, "TOUCH01: info pointer=%08x chip=%03x map=%03x\n", ptr, chipaddr, mapaddr);
 if ((ptr >> 24) || !chipaddr || !mapaddr) return -ENODEV;
 ret = sw_read(t, chipaddr, chip, sizeof(chip));
 if (ret) return ret;
 version = get_unaligned_le32(chip);
 dev_info(dev, "TOUCH01: version=%08x product=%.8s\n", version, chip + 8);
 if ((version >> 16) != 0x0409) return -ENODEV;
 ret = sw_read(t, mapaddr, map, sizeof(map));
 if (ret) return ret;
 t->cmd = get_unaligned_le16(map + 2);
 if (t->cmd < 0xc00 || t->cmd > 0xefc || get_unaligned_le16(map + 20) != 0x200 || get_unaligned_le16(map + 22) != 0x201)
  return dev_err_probe(dev, -EINVAL, "TOUCH01 unexpected register map cmd=%03x\n", t->cmd);
 if (spi->irq <= 0) return -EINVAL;
 in = devm_input_allocate_device(dev);
 if (!in) return -ENOMEM;
 t->input = in;
 in->name = "LG SW49407 Touchscreen";
 in->id.bustype = BUS_SPI;
 input_set_abs_params(in, ABS_MT_POSITION_X, 0, 1439, 0, 0);
 input_set_abs_params(in, ABS_MT_POSITION_Y, 0, 2719, 0, 0);
 input_set_abs_params(in, ABS_MT_PRESSURE, 0, 255, 0, 0);
 input_set_abs_params(in, ABS_MT_TOUCH_MAJOR, 0, 1439, 0, 0);
 input_set_abs_params(in, ABS_MT_TOUCH_MINOR, 0, 2719, 0, 0);
 input_set_abs_params(in, ABS_MT_ORIENTATION, -90, 90, 0, 0);
 ret = input_mt_init_slots(in, SW_SLOTS, INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
 if (ret) return ret;
 ret = input_register_device(in);
 if (ret) return ret;
 /* IRQ remains disabled during SPI initialization. */
 ret = devm_request_threaded_irq(dev, spi->irq, NULL, sw_irq, IRQF_ONESHOT | IRQF_NO_AUTOEN, dev_name(dev), t);
 if (ret) return ret;
 ret = sw_write(t, t->cmd, 1);
 if (!ret) ret = sw_write(t, t->cmd + 1, 1);
 if (!ret) ret = sw_write(t, t->cmd + 3, 0x185);
 if (ret) return dev_err_probe(dev, ret, "TOUCH01 controller init\n");
 enable_irq(spi->irq);
 dev_info(dev, "TOUCH01: multitouch ready cmd=%03x irq=%d\n", t->cmd, spi->irq);
 return 0;
}
static const struct of_device_id sw_of_match[] = {
 { .compatible = "lge,sw49407" }, { }
};
MODULE_DEVICE_TABLE(of, sw_of_match);
static struct spi_driver sw_driver = {
 .driver = { .name = "lg-sw49407-touch", .of_match_table = sw_of_match },
 .probe = sw_probe,
};
module_spi_driver(sw_driver);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("LG SW49407 touchscreen experimental driver");
