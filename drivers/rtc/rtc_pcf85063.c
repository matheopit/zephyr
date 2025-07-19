/*
 * Copyright (c) 2025 Gourgue Mathieu <bclmgo@free.fr>
 *
 * SPDX-License-Identifier: Apache-2.0
 */


/* Datasheets Information.
 *  https://www.nxp.com/docs/en/data-sheet/PCF85063A.pdf
 *  Adapt from linux kernel rtc_pfc85023 and zephyr rtc_pfc8523.c
*/

#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include "rtc_utils.h"

#include <stdint.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/rtc.h>
#include <zephyr/sys/timeutil.h>
#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(pcf85063);

#define DT_DRV_COMPAT nxp_pcf85063

#if DT_ANY_INST_HAS_PROP_STATUS_OKAY(int1_gpios) &&                                                \
	(defined(CONFIG_RTC_ALARM) || defined(CONFIG_RTC_UPDATE))
/* The user may need only alarms but not interrupts so we will only
 * include all the interrupt code if the user configured it in the dts
 */
#define PCF85063_INT1_GPIOS_IN_USE 1
#endif


#define PCF85063_REG_CTRL1		0x00 /* status */
#define PCF85063_REG_CTRL1_CAP_SEL	BIT(0)
#define PCF85063_REG_CTRL1_STOP		BIT(5)
#define PCF85063_REG_CTRL1_EXT_TEST	BIT(7)

#define PCF85063_REG_CTRL2		0x01
#define PCF85063_CTRL2_AF		BIT(6)
#define PCF85063_CTRL2_AIE		BIT(7)

#define PCF85063_REG_OFFSET		0x02
#define PCF85063_OFFSET_SIGN_BIT	6	/* 2's complement sign bit */
#define PCF85063_OFFSET_MODE		BIT(7)
#define PCF85063_OFFSET_STEP0		4340
#define PCF85063_OFFSET_STEP1		4069

#define PCF85063_REG_CLKO_F_MASK	0x07 /* frequency mask */
#define PCF85063_REG_CLKO_F_32768HZ	0x00
#define PCF85063_REG_CLKO_F_OFF		0x07

#define PCF85063_REG_RAM		0x03

#define PCF85063_REG_SC			0x04 /* datetime */
#define PCF85063_REG_SC_OS		0x80

#define PCF85063_REG_ALM_S		0x0b

#define PCF85063_AEN 			BIT(7) /* disable rtc alarm register */

#define PCF85063_ALARM_SET_IN_ON (PCF85063_CTRL2_AIE | PCF85063_CTRL2_AF)

#define PCF85063_RTC_ALARM_TIME_MASK                                                                \
	(RTC_ALARM_TIME_MASK_SECOND | RTC_ALARM_TIME_MASK_MINUTE | RTC_ALARM_TIME_MASK_HOUR | \
		RTC_ALARM_TIME_MASK_MONTHDAY | RTC_ALARM_TIME_MASK_WEEKDAY)

#define PCF8563_RTC_TIME_MASK                                                                      \
	(RTC_ALARM_TIME_MASK_SECOND | RTC_ALARM_TIME_MASK_MINUTE | RTC_ALARM_TIME_MASK_HOUR |      \
	 RTC_ALARM_TIME_MASK_MONTH | RTC_ALARM_TIME_MASK_MONTHDAY | RTC_ALARM_TIME_MASK_YEAR |     \
	 RTC_ALARM_TIME_MASK_WEEKDAY)

struct pcf85063_config {
	const struct i2c_dt_spec i2c;
	#ifdef PCF85063_INT1_GPIOS_IN_USE
	const struct gpio_dt_spec int1;
	#endif
};


#ifdef PCF85063_INT1_GPIOS_IN_USE
/* This work will run the user callback function */
static void callback_work_handler(struct k_work *work);
K_WORK_DEFINE(callback_work, callback_work_handler);
#endif

struct pcf85063_data {
#ifdef PCF85063_INT1_GPIOS_IN_USE
	rtc_alarm_callback alarm_callback;
	void *alarm_user_data;
	const struct device *dev;
	struct gpio_callback int1_callback;
	struct k_work callback_work;
#endif
};

static int pcf85063_set_time(const struct device *dev, const struct rtc_time *timeptr)
{
	const struct pcf85063_config *config = dev->config;
	int ret;
	uint8_t raw_time[7];

	if (!rtc_utils_validate_rtc_time(timeptr, PCF8563_RTC_TIME_MASK)) {
		LOG_ERR("invalid time");
		return -EINVAL;
	}

	/*
	 * to accurately set the time, reset the divider chain and keep it in
	 * reset state until all time/date registers are written
	 */
	ret = i2c_reg_update_byte_dt(&config->i2c, PCF85063_REG_CTRL1,
				PCF85063_REG_CTRL1_EXT_TEST |
				PCF85063_REG_CTRL1_STOP,
				PCF85063_REG_CTRL1_STOP);

    if (ret) {
		LOG_ERR("Error when reset divider chain: %i", ret);
		return ret;
	}

	/* hours, minutes and seconds */
	raw_time[0] = bin2bcd(timeptr->tm_sec) & 0x7F; /* clear OS flag */

	raw_time[1] = bin2bcd(timeptr->tm_min);
	raw_time[2] = bin2bcd(timeptr->tm_hour);

	/* Day of month, 1 - 31 */
	raw_time[3] = bin2bcd(timeptr->tm_mday);

	/* Day, 0 - 6 */
	raw_time[4] = timeptr->tm_wday & 0x07;

	/* month, 1 - 12 */
	raw_time[5] = bin2bcd(timeptr->tm_mon + 1);

	/* year and century */
	raw_time[6] = bin2bcd(timeptr->tm_year - 100);

	/* Write to device */
	ret = i2c_burst_write_dt(&config->i2c, PCF85063_REG_SC,
				 raw_time, sizeof(raw_time));
	if (ret) {
		LOG_ERR("Error when setting time: %i", ret);
		return ret;
	}
	/*
	 * Write the control register as a separate action since the size of
	 * the register space is different between the PCF85063TP and
	 * PCF85063A devices.  The rollover point can not be used.
	 */
	return i2c_reg_update_byte_dt(&config->i2c, PCF85063_REG_CTRL1,
				PCF85063_REG_CTRL1_STOP, 0);
}

static int pcf85063_get_time(const struct device *dev, struct rtc_time *timeptr)
{
	const struct pcf85063_config *config = dev->config;
	int ret;
	uint8_t raw_time[7];

	ret = i2c_burst_read_dt(&config->i2c, PCF85063_REG_SC,
				raw_time, sizeof(raw_time));
	if (ret) {
		LOG_ERR("Unable to get time. Err: %i", ret);
		return ret;
	}

	/* if the clock has lost its power it makes no sense to use its time */
	if (raw_time[0] & PCF85063_REG_SC_OS) {
		LOG_WRN("Clock integrity failed");;
		return -ENODATA;
	}

	timeptr->tm_sec = bcd2bin(raw_time[0] & 0x7F);
	timeptr->tm_min = bcd2bin(raw_time[1] & 0x7F);
	timeptr->tm_hour = bcd2bin(raw_time[2] & 0x3F); /* rtc hr 0-23 */
	timeptr->tm_mday = bcd2bin(raw_time[3] & 0x3F);
	timeptr->tm_wday = raw_time[4] & 0x07;
	timeptr->tm_mon = bcd2bin(raw_time[5] & 0x1F) - 1; /* rtc mn 1-12 */
	timeptr->tm_year = bcd2bin(raw_time[6]);
	timeptr->tm_year += 100;

	return 0;
}

#ifdef PCF85063_INT1_GPIOS_IN_USE

/* The logic related to the pin interrupt logic */
static void callback_work_handler(struct k_work *work)
{
	/* This function is run as a work so the user can spend here all the necessary time */
	struct pcf85063_data *data = CONTAINER_OF(work, struct pcf85063_data, callback_work);

	if (data->alarm_callback == NULL) {
		LOG_WRN("No PCF85063 alarm callback function provided");
	} else {
		data->alarm_callback(data->dev, 0, data->alarm_user_data);
	}
}

/* The function called when the clock alarm activates the interrupt*/
static void gpio_callback_function(const struct device *dev, struct gpio_callback *cb,
		    uint32_t pins)
{
	struct pcf85063_data *data = CONTAINER_OF(cb, struct pcf85063_data, int1_callback);

	LOG_DBG("PCF85063 interrupt detected");
	/* By using a work we are able to run "heavier" code */
	k_work_submit(&(data->callback_work));

}

#endif /* PCF85063_INT1_GPIOS_IN_USE */

#ifdef CONFIG_RTC_ALARM

static int pcf85063_alarm_get_supported_fields(const struct device *dev, uint16_t id,
					      uint16_t *mask)
{
	ARG_UNUSED(dev);

	/* This device only has one channel*/
	if (id != 0) {
		LOG_ERR("invalid ID %d", id);
		return -EINVAL;
	}

	*mask = PCF85063_RTC_ALARM_TIME_MASK;

	return 0;
}

static int pcf85063_alarm_set_time(const struct device *dev, uint16_t id, uint16_t mask,
				  const struct rtc_time *timeptr)
{
	const struct pcf85063_config *config = dev->config;
	uint8_t regs[4];
	int ret;

	if (id != 0) {
		LOG_ERR("invalid ID %d", id);
		return -EINVAL;
	}

	if ((mask & ~(PCF85063_RTC_ALARM_TIME_MASK)) != 0) {
		LOG_ERR("invalid alarm field mask 0x%04x", mask);
		return -EINVAL;
	}

	if (!rtc_utils_validate_rtc_time(timeptr, mask)) {
		LOG_ERR("invalid alarm time");
		return -EINVAL;
	}

	/*
	 * The first bit is used as enabled/disabled flag.
	 * The mask will clean it and also the unused bits
	 */
	if ((mask & RTC_ALARM_TIME_MASK_SECOND) != 0) {
		regs[0] = bin2bcd(timeptr->tm_sec);
	} else {
		/* First bit to 1 is alarm disabled */
		regs[0] = PCF85063_AEN;
	}

	if ((mask & RTC_ALARM_TIME_MASK_MINUTE) != 0) {
		regs[1] = bin2bcd(timeptr->tm_min);
	} else {
		regs[1] = PCF85063_AEN;
	}

	if ((mask & RTC_ALARM_TIME_MASK_HOUR) != 0) {
		regs[2] = bin2bcd(timeptr->tm_hour);
	} else {
		regs[2] = PCF85063_AEN;
	}

	if ((mask & RTC_ALARM_TIME_MASK_MONTHDAY) != 0) {
		regs[3] = bin2bcd(timeptr->tm_mday);
	} else {
		regs[3] = PCF85063_AEN;
	}

	if ((mask & RTC_ALARM_TIME_MASK_WEEKDAY) != 0) {
		regs[4] = bin2bcd(timeptr->tm_wday);
	} else {
		regs[4] = PCF85063_AEN;
	}

	err = i2c_reg_update_byte_dt(&config->i2c, PCF85063_REG_CTRL2, PCF85063_CTRL2_AIE |
		      PCF85063_CTRL2_AF, 0);
	if (err) {
		LOG_ERR("Error when disable interrupt alarm: %i", err);
		return err;
	}

	ret = i2c_burst_write_dt(&config->i2c, PCF85063_REG_ALM_S, regs, sizeof(regs));
	if (ret) {
		LOG_ERR("Error when setting alarm: %i", ret);
		return ret;
	}

	/* Dont forget to enable interrupts */
	return i2c_reg_update_byte_dt(
		&config->i2c,
		PCF85063_REG_CTRL2,
		PCF85063_CTRL2_AIE | PCF85063_CTRL2_AF,
		PCF85063_ALARM_SET_IN_ON);
}

static int pcf85063_alarm_get_time(const struct device *dev, uint16_t id, uint16_t *mask,
				  struct rtc_time *timeptr)
{
	const struct pcf85063_config *config = dev->config;
	uint8_t regs[4];
	int err;

	if (id != 0) {
		LOG_ERR("invalid ID %d", id);
		return -EINVAL;
	}

	err = i2c_burst_read_dt(&config->i2c, PCF85063_REG_ALM_S, regs, sizeof(regs));
	if (err) {
		LOG_ERR("Error when getting alarm time: %i", err);
		return err;
	}

	/* Initialize data structure and mask */
	memset(timeptr, 0U, sizeof(*timeptr));
	*mask = 0U;

	/* The first bit is the enabled flag */
	if (!(regs[0] & PCF85063_AEN)) {
		timeptr->tm_sec = bcd2bin(regs[0] &  0x7f);
		*mask |= RTC_ALARM_TIME_MASK_SECOND;
	}

	if (!(regs[1] & PCF85063_AEN)) {
		timeptr->tm_min = bcd2bin(regs[1] & 0x7f);
		*mask |= RTC_ALARM_TIME_MASK_MINUTE;
	}

	if (!(regs[2] & PCF85063_AEN)) {
		timeptr->tm_hour = bcd2bin(regs[2] & 0x3f);
		*mask |= RTC_ALARM_TIME_MASK_HOUR;
	}

	if (!(regs[3] & PCF85063_AEN)) {
		timeptr->tm_mday = bcd2bin(regs[3] & 0x3f);
		*mask |= RTC_ALARM_TIME_MASK_MONTHDAY;
	}

	if (!(regs[4] & PCF85063_AEN)) {
		timeptr->tm_wday = bcd2bin(regs[4] & 0x7);
		*mask |= RTC_ALARM_TIME_MASK_WEEKDAY;
	}

	return 0;
}

static int pcf85063_alarm_is_pending(const struct device *dev, uint16_t id)
{
	/* The description of this register is at page 7, section 8.3.2 Register Control_status_2
	 * There are several kinds of alarms, but here we only need to know that anything but 0
	 * means that there was some kind of alarm active
	 */
	const struct pcf85063_config *config = dev->config;
	uint8_t reg;
	int err;

	if (id != 0) {
		LOG_ERR("invalid ID %d", id);
		return -EINVAL;
	}

	err = i2c_reg_read_byte_dt(&config->i2c, PCF85063_REG_CTRL2, &reg);
	if (err) {
		LOG_ERR("Error when getting the control register 2: %i", err);
		return err;
	}

	/* Only the last bits use useful here */
	if (reg & PCF85063_ALARM_SET_IN_ON) {
		/* Clean the alarm */
		i2c_reg_update_byte_dt(
		&config->i2c,
		PCF85063_REG_CTRL2,
		PCF85063_CTRL2_AIE | PCF85063_CTRL2_AF,
		0);
		if (err) {
			LOG_ERR("Error when clearing alarms: %d", err);
			return err;
		}
		/* There was an alarm */
		return 1;
	}
	/* No alarms */
	return 0;
}

static int pcf85063_alarm_set_callback(const struct device *dev, uint16_t id,
				      rtc_alarm_callback callback, void *user_data)
{
#ifndef PCF85063_INT1_GPIOS_IN_USE
	ARG_UNUSED(dev);
	ARG_UNUSED(id);
	ARG_UNUSED(callback);
	ARG_UNUSED(user_data);

	return -ENOTSUP;
#else /* PCF85063_INT1_GPIOS_IN_USE */
	const struct pcf85063_config *config = dev->config;
	struct pcf85063_data *data = dev->data;
	int ret;

	if (config->int1.port == NULL) {
		return -ENOTSUP;
	}

	if (id != 0) {
		LOG_ERR("invalid ID %d", id);
		return -EINVAL;
	}

	data->alarm_callback = callback;
	data->alarm_user_data = user_data;
	data->dev = dev;

	/* The PCF85063 int pin requires a pull up to work */
	ret = gpio_pin_configure_dt(&config->int1, GPIO_INPUT);
	if (ret < 0) {
		LOG_ERR("Error %d: failed to configure %s pin %d",
		       ret, config->int1.port->name, config->int1.pin);
		return ret;
	}

	ret = gpio_pin_interrupt_configure_dt(&config->int1, GPIO_INT_EDGE_FALLING);
	if (ret < 0) {
		LOG_ERR("Error %d: failed to configure interrupt on %s pin %d",
			ret, config->int1.port->name, config->int1.pin);
		return ret;
	}


	gpio_init_callback(&data->int1_callback, gpio_callback_function, BIT(config->int1.pin));
	gpio_add_callback(config->int1.port, &data->int1_callback);
	LOG_DBG("Alarm set");
	return 0;
#endif /* PCF85063_INT1_GPIOS_IN_USE */
}

#endif /* CONFIG_RTC_ALARM */

#ifdef CONFIG_RTC_CALIBRATION

/* See PCF85023 data sheet 7.2.3 Register Offset */
#if defined(CONFIG_RTC_PCF85063_OFFSET_MODE_SLOW)
#define PCF85063_OFFSET_PPB_PER_LSB 4340
#elif defined(CONFIG_RTC_PCF85063_OFFSET_MODE_FAST)
#define PCF85063_OFFSET_PPB_PER_LSB 4069
#else
#error Unsupported offset mode
#endif

#define PCF85063_OFFSET_PPB_MIN (-64 * PCF85063_OFFSET_PPB_PER_LSB)
#define PCF85063_OFFSET_PPB_MAX (63 * PCF85063_OFFSET_PPB_PER_LSB)

static int pcf85063_set_calibration(const struct device *dev, int32_t freq_ppb)
{
	int32_t period_ppb = freq_ppb * -1;
	int8_t offset;

	if (period_ppb < PCF85063_OFFSET_PPB_MIN || period_ppb > PCF85063_OFFSET_PPB_MAX) {
		LOG_WRN("calibration value (%d ppb) out of range", freq_ppb);
		return -EINVAL;
	}

	offset = period_ppb / PCF85063_OFFSET_PPB_PER_LSB;

	if (IS_ENABLED(CONFIG_RTC_PCF85063_OFFSET_MODE_FAST)) {
		offset |= PCF85063_OFFSET_MODE;
	}

	LOG_DBG("freq_ppb = %d, period_ppb = %d, offset = %d", freq_ppb, period_ppb, offset);

	return i2c_reg_write_byte_dt(dev, PCF85063_REG_OFFSET, offset);
}

static int pcf85063_get_calibration(const struct device *dev, int32_t *freq_ppb)
{
	int32_t period_ppb;
	int8_t offset;
	int err;

	err = i2c_reg_read_byte_dt(dev, PCF85063_REG_OFFSET, &offset);
	if (err != 0) {
		return err;
	}

	/* Clear mode bit and sign extend the offset */
	period_ppb = (offset << 1U) >> 1U;

	period_ppb = period_ppb * PCF85063_OFFSET_PPB_PER_LSB;
	*freq_ppb = period_ppb * -1;

	LOG_DBG("freq_ppb = %d, period_ppb = %d, offset = %d", *freq_ppb, period_ppb, offset);

	return 0;
}

#endif /* CONFIG_RTC_CALIBRATION */


static DEVICE_API(rtc, pcf85063_driver_api) = {
	.set_time = pcf85063_set_time,
	.get_time = pcf85063_get_time,
#ifdef CONFIG_RTC_ALARM
	.alarm_get_supported_fields = pcf85063_alarm_get_supported_fields,
	.alarm_set_time = pcf85063_alarm_set_time,
	.alarm_get_time = pcf85063_alarm_get_time,
	.alarm_is_pending = pcf85063_alarm_is_pending,
	.alarm_set_callback = pcf85063_alarm_set_callback,
#endif /* CONFIG_RTC_ALARM */
#ifdef CONFIG_RTC_CALIBRATION
	.set_calibration = pcf85063_set_calibration,
	.get_calibration = pcf85063_get_calibration,
#endif /* CONFIG_RTC_CALIBRATION */
};


static int pcf85063_init(const struct device *dev)
{
	const struct pcf85063_config *config = dev->config;
	int ret;
	uint8_t reg;
	#ifdef PCF85063_INT1_GPIOS_IN_USE
	struct pcf85063_data *data = dev->data;

	data->callback_work = callback_work;
	#endif

	if (!device_is_ready(config->i2c.bus)) {
		LOG_ERR("Failed to get pointer to %s device!", config->i2c.bus->name);
		return -ENODEV;
	}

	/* Check if it's alive. */
	ret = i2c_reg_read_byte_dt(&config->i2c, PCF85063_REG_CTRL1, &reg);
	if (ret) {
		LOG_ERR("Failed to read from PCF85063! (err %i)", ret);
		return -ENODEV;
	}

	LOG_INF("%s is initialized!", dev->name);

	return 0;
}

#define PCF85063_INIT(inst)                                                                         \
	static const struct pcf85063_config pcf85063_config_##inst = {                               \
		.i2c = I2C_DT_SPEC_INST_GET(inst),                                                 \
		IF_ENABLED(PCF85063_INT1_GPIOS_IN_USE,                                              \
		(.int1 = GPIO_DT_SPEC_INST_GET_OR(inst, int1_gpios, {0})))                         \
		};                                                                                 \
                                                                                                   \
	static struct pcf85063_data pcf85063_data_##inst;                                            \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(inst, &pcf85063_init, NULL,                                           \
			      &pcf85063_data_##inst, &pcf85063_config_##inst, POST_KERNEL,           \
			      CONFIG_RTC_INIT_PRIORITY, &pcf85063_driver_api);

DT_INST_FOREACH_STATUS_OKAY(PCF85063_INIT)
