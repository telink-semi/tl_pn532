/*
 * Copyright (c) 2026 Telink Semiconductor
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Zephyr PN532 passive tag emulator driver with ISO/IEC 7816-4 APDU exchange implementation
 */

#include "pn532.h"
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/gpio.h>

#include <zephyr/logging/log.h>

#define MODULE_NAME pn532
LOG_MODULE_REGISTER(MODULE_NAME, CONFIG_PN532_LOG_LEVEL);

static const char *pn532_module_name = STRINGIFY(MODULE_NAME);

static struct k_work_q pn532_workq;

static inline int pn532_send_frame(struct pn532_data *data, const void *frame, size_t frame_len);
static inline int pn532_receive_frame(struct pn532_data *data, void *frame, size_t frame_len);
static inline int pn532_wait_ready(struct pn532_data *data, uint32_t timeout_ms);
static inline int pn532_read_ack(struct pn532_data *data);
static inline int pn532_send_command(struct pn532_data *data, const void *cmd, size_t cmd_len,
				     uint32_t timeout_ms, bool post_ack_wait);
static inline int pn532_cmd_tginitastarget(struct pn532_data *data);

static void pn532_isr_handler(const struct device *port, struct gpio_callback *cb,
			      gpio_port_pins_t pins);
static void pn532_isr_work_handler(struct k_work *item);
static void pn532_allow_send_timeout_work_handler(struct k_work *item);

int pn532_reset(struct pn532_data *data)
{
	int result;

	(void)k_mutex_lock(&data->protector, K_FOREVER);
	do {
		LOG_DBG("%s %s", pn532_module_name, __func__);
		result = gpio_pin_set(data->rst_port, data->rst_port_pin, GPIO_OUTPUT_ACTIVE);
		if (result) {
			LOG_ERR("%s rst gpio set active failed %d", pn532_module_name, result);
			break;
		}
		k_msleep(2);
		result = gpio_pin_set(data->rst_port, data->rst_port_pin, GPIO_OUTPUT_INACTIVE);
		if (result) {
			LOG_ERR("%s rst gpio set inactive failed %d", pn532_module_name, result);
			break;
		}

		struct k_work_sync sync_handle;

		(void)k_work_cancel_sync(&data->isr_work, &sync_handle);
		(void)k_work_cancel_delayable_sync(&data->allow_send_timeout_work, &sync_handle);
		result = i2c_recover_bus(data->i2c_bus);
		if (result && result != -ENOSYS) {
			LOG_ERR("%s recover i2c bus failed %d", pn532_module_name, result);
			break;
		}
		k_msleep(2);
		result = 0;
	} while (0);
	(void)k_mutex_unlock(&data->protector);

	return result;
}

int pn532_probe(struct pn532_data *data)
{
	int result;

	(void)k_mutex_lock(&data->protector, K_FOREVER);
	do {
		LOG_DBG("%s %s", pn532_module_name, __func__);

		static const uint8_t cmd_getfirmwareversion[] = {0x02};
		uint8_t rsp_getfirmwareversion[5];

		result = pn532_send_command(data, cmd_getfirmwareversion,
					    sizeof(cmd_getfirmwareversion),
					    PN532_SEND_CMD_TIMEOUT_MS, true);
		if (result < 0) {
			LOG_ERR("%s send command getfirmwareversion failed %d", pn532_module_name,
				result);
			break;
		}
		result = pn532_receive_frame(data, rsp_getfirmwareversion,
					     sizeof(rsp_getfirmwareversion));
		if (result != sizeof(rsp_getfirmwareversion) || rsp_getfirmwareversion[0] != 0x03) {
			LOG_ERR("%s response getfirmwareversion failed %d", pn532_module_name,
				result);
			result = -EBADMSG;
			break;
		}
		if (rsp_getfirmwareversion[1] != 0x32) {
			LOG_ERR("%s invalid ic %02x", pn532_module_name, rsp_getfirmwareversion[1]);
			result = -ENXIO;
			break;
		}
		result = 0;
		LOG_INF("%s fw version: %u.%u support: 0x%02x", pn532_module_name,
			rsp_getfirmwareversion[2], rsp_getfirmwareversion[3],
			rsp_getfirmwareversion[4]);
	} while (0);
	(void)k_mutex_unlock(&data->protector);

	return result;
}

int pn532_init(struct pn532_data *data)
{
	int result = -EALREADY;

	(void)k_mutex_lock(&data->protector, K_FOREVER);
	do {
		LOG_DBG("%s %s", pn532_module_name, __func__);
		if (data->inited) {
			break;
		}
		result = -ENODEV;
		if (!device_is_ready(data->i2c_bus)) {
			LOG_ERR("%s device %s not ready", pn532_module_name, data->i2c_bus->name);
			break;
		}
		if (!device_is_ready(data->isr_port)) {
			LOG_ERR("%s device %s not ready", pn532_module_name, data->isr_port->name);
			break;
		}
		if (!device_is_ready(data->rst_port)) {
			LOG_ERR("%s device %s not ready", pn532_module_name, data->rst_port->name);
			break;
		}
		result = gpio_pin_configure(data->rst_port, data->rst_port_pin,
					    GPIO_OUTPUT_INACTIVE | GPIO_ACTIVE_LOW);
		if (result) {
			LOG_ERR("%s rst gpio setup failed %d", pn532_module_name, result);
			break;
		}
		result = i2c_configure(data->i2c_bus,
				       I2C_SPEED_SET(I2C_SPEED_FAST) | I2C_MODE_CONTROLLER);
		if (result) {
			LOG_ERR("%s i2c configuration failed %d", pn532_module_name, result);
			break;
		}
		result = pn532_reset(data);
		if (result) {
			LOG_ERR("%s reset failed %d", pn532_module_name, result);
			break;
		}
		result = pn532_probe(data);
		if (result) {
			LOG_ERR("%s probe failed %d", pn532_module_name, result);
			break;
		}

		static const uint8_t cmd_samconfiguration[] = {0x14, 0x01, 0x00, 0x01};
		uint8_t rsp_samconfiguration[1];

		result =
			pn532_send_command(data, cmd_samconfiguration, sizeof(cmd_samconfiguration),
					   PN532_SEND_CMD_TIMEOUT_MS, true);
		if (result < 0) {
			LOG_ERR("%s send command samconfiguration failed %d", pn532_module_name,
				result);
			break;
		}
		result = pn532_receive_frame(data, rsp_samconfiguration,
					     sizeof(rsp_samconfiguration));
		if (result != sizeof(rsp_samconfiguration) || rsp_samconfiguration[0] != 0x15) {
			LOG_ERR("%s response samconfiguration failed %d", pn532_module_name,
				result);
			result = -EBADMSG;
			break;
		}
		data->event_handler = NULL;
		data->event_ctx = NULL;
		k_work_init(&data->isr_work, pn532_isr_work_handler);
		k_work_init_delayable(&data->allow_send_timeout_work,
				      pn532_allow_send_timeout_work_handler);
		result = gpio_pin_configure(data->isr_port, data->isr_port_pin,
					    GPIO_INPUT | GPIO_PULL_UP | GPIO_ACTIVE_LOW);
		if (result) {
			LOG_ERR("%s isr gpio setup failed %d", pn532_module_name, result);
			break;
		}
		gpio_init_callback(&data->gpio_cb, pn532_isr_handler, BIT(data->isr_port_pin));
		result = gpio_add_callback(data->isr_port, &data->gpio_cb);
		if (result) {
			LOG_ERR("%s isr add gpio callback failed %d", pn532_module_name, result);
			break;
		}
		result = gpio_pin_interrupt_configure(data->isr_port, data->isr_port_pin,
						      GPIO_INT_EDGE_TO_ACTIVE);
		if (result) {
			LOG_ERR("%s isr gpio enable failed %d", pn532_module_name, result);
			break;
		}
		result = pn532_cmd_tginitastarget(data);
		if (result) {
			LOG_ERR("%s command tginitastarget failed %d", pn532_module_name, result);
			break;
		}
		data->inited = true;
		LOG_DBG("%s init ok", pn532_module_name);
	} while (0);
	(void)k_mutex_unlock(&data->protector);

	return result;
}

int pn532_deinit(struct pn532_data *data)
{
	int result = -EALREADY;

	(void)k_mutex_lock(&data->protector, K_FOREVER);
	do {
		LOG_DBG("%s %s", pn532_module_name, __func__);
		if (!data->inited) {
			break;
		}
		result = gpio_pin_interrupt_configure(data->isr_port, data->isr_port_pin,
						      GPIO_INT_DISABLE);
		if (result) {
			LOG_ERR("%s isr gpio disable failed", pn532_module_name);
			break;
		}
		result = gpio_remove_callback(data->isr_port, &data->gpio_cb);
		if (result) {
			LOG_ERR("%s isr gpio rm callback failed", pn532_module_name);
			break;
		}

		struct k_work_sync sync_handle;

		(void)k_work_cancel_sync(&data->isr_work, &sync_handle);
		(void)k_work_cancel_delayable_sync(&data->allow_send_timeout_work, &sync_handle);
		result = pn532_reset(data);
		if (result) {
			LOG_ERR("%s reset failed %d", pn532_module_name, result);
			break;
		}
		result = gpio_pin_configure(data->isr_port, data->isr_port_pin, GPIO_DISCONNECTED);
		if (result) {
			LOG_ERR("%s isr gpio setup failed", pn532_module_name);
			break;
		}
		result = gpio_pin_configure(data->rst_port, data->rst_port_pin, GPIO_DISCONNECTED);
		if (result) {
			LOG_ERR("%s rst gpio setup failed", pn532_module_name);
			break;
		}
		data->inited = false;
		LOG_DBG("%s deinit ok", pn532_module_name);
	} while (0);
	(void)k_mutex_unlock(&data->protector);

	return result;
}

int pn532_send(struct pn532_data *data, const void *buf, size_t buf_len)
{
	int result = -EINVAL;

	(void)k_mutex_lock(&data->protector, K_FOREVER);
	do {
		LOG_DBG("%s %s", pn532_module_name, __func__);
		if (!buf || !buf_len || buf_len > PN532_MAX_PAYLOAD_SIZE - 1) {
			LOG_ERR("%s invalid data send", pn532_module_name);
			break;
		}
		if (!data->inited) {
			result = -ENODEV;
			LOG_ERR("%s not inited", pn532_module_name);
			break;
		}
		if (!k_work_delayable_is_pending(&data->allow_send_timeout_work)) {
			result = -EPROTO;
			LOG_ERR("%s send denied", pn532_module_name);
			break;
		}

		uint8_t tgsetdata[PN532_MAX_PAYLOAD_SIZE];

		tgsetdata[0] = 0x8e;
		memcpy(&tgsetdata[1], buf, buf_len);
		result = pn532_send_command(data, tgsetdata, 1 + buf_len, PN532_SEND_CMD_TIMEOUT_MS,
					    false);
		if (result < 0) {
			LOG_ERR("%s send command tgsetdata failed %d", pn532_module_name, result);
			break;
		}
		LOG_DBG("%s send ok", pn532_module_name);
	} while (0);
	(void)k_mutex_unlock(&data->protector);

	return result;
}

void pn532_set_callback(struct pn532_data *data, pn532_on_event event_handler, void *ctx)
{
	LOG_DBG("%s %s", pn532_module_name, __func__);
	(void)k_mutex_lock(&data->protector, K_FOREVER);
	data->event_handler = event_handler;
	data->event_ctx = ctx;
	(void)k_mutex_unlock(&data->protector);
}

static inline int pn532_send_frame(struct pn532_data *data, const void *frame, size_t frame_len)
{
	size_t total_len = (frame_len < 0xff) ? (frame_len + 8) : (frame_len + 11);

	if (!frame_len || frame_len > PN532_MAX_PAYLOAD_SIZE || total_len > sizeof(data->buf)) {
		LOG_ERR("%s send frame length error", pn532_module_name);
		return -EINVAL;
	}

	const uint8_t *src = (const uint8_t *)frame;
	uint8_t checksum = 0xd4;

	if (frame_len < 0xff) {
		data->buf[0] = 0x00;
		data->buf[1] = 0x00;
		data->buf[2] = 0xff;
		data->buf[3] = (uint8_t)(frame_len + 1);
		data->buf[4] = (uint8_t)(0x100 - data->buf[3]);
		data->buf[5] = 0xd4;
		for (size_t i = 0; i < frame_len; ++i) {
			data->buf[6 + i] = src[i];
			checksum += src[i];
		}
		data->buf[6 + frame_len] = (uint8_t)(0x100 - checksum);
		data->buf[6 + frame_len + 1] = 0x00;
	} else {
		data->buf[0] = 0x00;
		data->buf[1] = 0x00;
		data->buf[2] = 0xff;
		data->buf[3] = 0xff;
		data->buf[4] = 0xff;
		data->buf[5] = (uint8_t)((frame_len + 1) >> 8);
		data->buf[6] = (uint8_t)(frame_len + 1);
		data->buf[7] = (uint8_t)(0x100 - data->buf[5] - data->buf[6]);
		data->buf[8] = 0xd4;
		for (size_t i = 0; i < frame_len; ++i) {
			data->buf[9 + i] = src[i];
			checksum += src[i];
		}
		data->buf[9 + frame_len] = (uint8_t)(0x100 - checksum);
		data->buf[9 + frame_len + 1] = 0x00;
	}

	int result = i2c_write(data->i2c_bus, data->buf, total_len, PN532_I2C_ADDR);
	if (result) {
		LOG_ERR("%s send frame failed %d", pn532_module_name, result);
	} else {
		result = total_len;
	}

	return result;
}

static inline int pn532_receive_frame(struct pn532_data *data, void *frame, size_t frame_len)
{
	int result = 0;

	do {
		if (gpio_pin_get(data->isr_port, data->isr_port_pin) == 0) {
			LOG_WRN("%s no frame to read", pn532_module_name);
			break;
		}
		result = i2c_read(data->i2c_bus, data->buf, sizeof(data->buf), PN532_I2C_ADDR);
		if (result) {
			LOG_ERR("%s receive frame failed %d", pn532_module_name, result);
			break;
		}
		if (!(data->buf[0] & 0x1)) {
			LOG_ERR("%s response not ready", pn532_module_name);
			result = -EBUSY;
			break;
		}
		if (data->buf[1] != 0x00 || data->buf[2] != 0x00 || data->buf[3] != 0xff) {
			LOG_ERR("%s bad preamble start", pn532_module_name);
			return -EBADMSG;
		}

		size_t tfi_offset, data_length;

		if (data->buf[4] == 0x00 && data->buf[5] == 0xff) { /* ack frame */
			if (data->buf[6]) {
				LOG_ERR("%s invalid ack frame", pn532_module_name);
				result = -EBADMSG;
			} else {
				result = 0;
			}
			break;
		} else if (data->buf[4] == 0xff && data->buf[5] == 0x00) { /* nack frame */
			if (data->buf[6]) {
				LOG_ERR("%s invalid nack frame", pn532_module_name);
				result = -EBADMSG;
			} else {
				result = 0;
			}
			break;
		} else if (data->buf[4] == 0xff && data->buf[5] == 0xff) { /* extended frame */
			if ((data->buf[6] + data->buf[7] + data->buf[8]) & 0xff) {
				LOG_ERR("%s invalid extended frame", pn532_module_name);
				result = -EBADMSG;
				break;
			}
			data_length = ((uint16_t)data->buf[6] << 8) | data->buf[7];
			tfi_offset = 9;
		} else if (!((data->buf[4] + data->buf[5]) & 0xff)) { /* normal frame */
			data_length = data->buf[4];
			tfi_offset = 6;
		} else {
			LOG_ERR("%s invalid normal frame", pn532_module_name);
			result = -EBADMSG;
			break;
		}
		if (!data_length || data_length > PN532_MAX_PAYLOAD_SIZE) {
			LOG_ERR("%s invalid frame length", pn532_module_name);
			result = -EBADMSG;
			break;
		}
		if (data->buf[tfi_offset + data_length + 1]) {
			LOG_ERR("%s invalid frame ending", pn532_module_name);
			result = -EBADMSG;
			break;
		}
		if (data->buf[tfi_offset] != 0xd5 && data->buf[tfi_offset] != 0x7f) {
			LOG_ERR("%s invalid pn532 frame identifier", pn532_module_name);
			result = -EBADMSG;
			break;
		}
		if (data_length - 1 > frame_len) {
			LOG_ERR("%s frame is too big", pn532_module_name);
			result = -ENOMEM;
			break;
		}

		uint8_t *dst = (uint8_t *)frame;
		uint8_t checksum = data->buf[tfi_offset];

		for (size_t i = 0; i < data_length - 1; ++i) {
			dst[i] = data->buf[tfi_offset + 1 + i];
			checksum += dst[i];
		}
		if ((checksum + data->buf[tfi_offset + data_length]) & 0xff) {
			LOG_ERR("%s invalid frame checksum", pn532_module_name);
			result = -EBADMSG;
			break;
		}
		result = data_length - 1;
		if (!result && data->buf[tfi_offset] == 0x7f) {
			LOG_WRN("%s error response is received", pn532_module_name);
		}
	} while (0);

	return result;
}

static inline int pn532_wait_ready(struct pn532_data *data, uint32_t timeout_ms)
{
	int result = -ETIMEDOUT;
	int64_t time_finish = k_uptime_get() + timeout_ms;

	while (k_uptime_get() < time_finish) {
		uint8_t status_byte;

		result = i2c_read(data->i2c_bus, &status_byte, sizeof(status_byte), PN532_I2C_ADDR);
		if (!result && status_byte & 0x1) { /* bit 0 - RDY */
			result = 0;
			break;
		}
		k_msleep(1);
	}

	return result;
}

static inline int pn532_read_ack(struct pn532_data *data)
{
	int result;

	do {
		result = i2c_read(data->i2c_bus, data->buf, 7, PN532_I2C_ADDR);
		if (result) {
			LOG_ERR("%s read ack failed %d", pn532_module_name, result);
			break;
		}
		if (!(data->buf[0] & 0x1)) { /* bit 0 - RDY */
			result = -EBUSY;
			LOG_ERR("%s ack not ready", pn532_module_name);
			break;
		}
		if (memcmp(&data->buf[1], (uint8_t[]){0x00, 0x00, 0xff, 0x00, 0xff, 0x00}, 6)) {
			result = -EBADMSG;
			LOG_ERR("%s invalid ack frame", pn532_module_name);
			break;
		}
		result = 0;
	} while (0);

	return result;
}

static inline int pn532_send_command(struct pn532_data *data, const void *cmd, size_t cmd_len,
				     uint32_t timeout_ms, bool post_ack_wait)
{
	int result;

	result = gpio_pin_interrupt_configure(data->isr_port, data->isr_port_pin, GPIO_INT_DISABLE);
	if (result) {
		LOG_ERR("%s isr gpio disable failed", pn532_module_name);
	}
	do {
		result = pn532_send_frame(data, cmd, cmd_len);
		if (result < 0) {
			LOG_ERR("%s send frame failed %d", pn532_module_name, result);
			break;
		}
		result = pn532_wait_ready(data, timeout_ms);
		if (result) {
			LOG_ERR("%s wait command failed %d", pn532_module_name, result);
			break;
		}
		result = pn532_read_ack(data);
		if (result) {
			LOG_ERR("%s wait command failed %d", pn532_module_name, result);
			break;
		}
		if (!post_ack_wait) {
			break;
		}
		result = pn532_wait_ready(data, timeout_ms);
		if (result) {
			LOG_ERR("%s wait command failed %d", pn532_module_name, result);
			break;
		}
	} while (0);
	result = gpio_pin_interrupt_configure(data->isr_port, data->isr_port_pin,
					      GPIO_INT_EDGE_TO_ACTIVE);
	if (result) {
		LOG_ERR("%s isr gpio enable failed %d", pn532_module_name, result);
	}
	if (!post_ack_wait && gpio_pin_get(data->isr_port, data->isr_port_pin) == 1) {
		result = k_work_submit_to_queue(&pn532_workq, &data->isr_work);
		if (result < 0) {
			LOG_ERR("%s failed to submit isr work %d", pn532_module_name, result);
		}
	}

	return result;
}

static inline int pn532_cmd_tginitastarget(struct pn532_data *data)
{
	static const uint8_t cmd_tginitastarget[] = {
		0x8c,             /* TgInitAsTarget */
		0x05,             /* PICC only (0x01) | ISO14443-4 (0x04) */
		0x04, 0x00,       /* SENS_RES (ATQA) */
		0x74, 0x6c, 0x6b, /* NFCID1t (3 bytes -> UID 08 74 6c 6b) */
		0x20,             /* SEL_RES (SAK = 0x20 -> ISO-DEP / 14443-4) */
		/* [8..25] FeliCa params (18 bytes) */
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00,
		/* [26..35] NFCID3t (10 bytes) */
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, /* [36] LenGt = 0 */
		0x00  /* [37] LenTk = 0 */
	};
	int result = pn532_send_command(data, cmd_tginitastarget, sizeof(cmd_tginitastarget),
					PN532_SEND_CMD_TIMEOUT_MS, false);

	if (result < 0) {
		LOG_ERR("%s send command tginitastarget failed %d", pn532_module_name, result);
	}

	return result;
}

static void pn532_isr_handler(const struct device *port, struct gpio_callback *cb,
			      gpio_port_pins_t pins)
{
	struct pn532_data *data = CONTAINER_OF(cb, struct pn532_data, gpio_cb);

	/* LOG_DBG("%s %s", pn532_module_name, __func__); */

	int result = k_work_submit_to_queue(&pn532_workq, &data->isr_work);

	if (result < 0) {
		LOG_ERR("%s failed to submit isr work %d", pn532_module_name, result);
	}
}

static void pn532_isr_work_handler(struct k_work *item)
{
	struct pn532_data *data = CONTAINER_OF(item, struct pn532_data, isr_work);
	int result;
	static const uint8_t tggetdata[] = {0x86};

	/* LOG_DBG("%s %s", pn532_module_name, __func__); */
	(void)k_mutex_lock(&data->protector, K_FOREVER);
	do {
		uint8_t income[PN532_MAX_PAYLOAD_SIZE];

		result = pn532_receive_frame(data, income, sizeof(income));
		if (result < 0) {
			LOG_ERR("%s read frame failed %d", pn532_module_name, result);
			break;
		}
		switch (income[0]) {
		case 0x8d: /* response tginitastarget */
			result = pn532_send_command(data, tggetdata, sizeof(tggetdata),
						    PN532_SEND_CMD_TIMEOUT_MS, false);
			if (result < 0) {
				LOG_ERR("%s send command tggetdata failed %d", pn532_module_name,
					result);
				break;
			}
			if (data->event_handler) {
				(void)k_mutex_unlock(&data->protector);
				data->event_handler(PN532_EVENT_SESSION_ON, data->event_ctx, NULL,
						    0);
				(void)k_mutex_lock(&data->protector, K_FOREVER);
			}
			break;
		case 0x87: /* response tggetdata */
			if (result < 2) {
				result = -EPROTO;
				LOG_ERR("%s response tggetdata malformed", pn532_module_name);
				break;
			}
			if (income[1] & 0x3f) {
				if (data->event_handler) {
					(void)k_mutex_unlock(&data->protector);
					data->event_handler(PN532_EVENT_SESSION_OFF,
							    data->event_ctx, NULL, 0);
					(void)k_mutex_lock(&data->protector, K_FOREVER);
				}
				pn532_cmd_tginitastarget(data);
				break;
			}
			if (k_work_reschedule_for_queue(&pn532_workq,
							&data->allow_send_timeout_work,
							K_MSEC(PN532_RESPONSE_TIMEOUT_MS)) < 0) {
				LOG_ERR("%s failed to submit allow send timeout work",
					pn532_module_name);
			}
			if (data->event_handler) {
				(void)k_mutex_unlock(&data->protector);
				data->event_handler(PN532_EVENT_DATA_RECEIVED, data->event_ctx,
						    &income[2], result - 2);
				(void)k_mutex_lock(&data->protector, K_FOREVER);
			}
			break;
		case 0x8f: /* response tgsetdata */
			if (k_work_cancel_delayable(&data->allow_send_timeout_work) < 0) {
				LOG_ERR("%s failed to cancel allow send timeout work",
					pn532_module_name);
			}
			if (result < 2) {
				result = -EPROTO;
				LOG_ERR("%s response tgsetdata malformed", pn532_module_name);
				break;
			}
			if (income[1] & 0x3f) {
				if (data->event_handler) {
					(void)k_mutex_unlock(&data->protector);
					data->event_handler(PN532_EVENT_SESSION_OFF,
							    data->event_ctx, NULL, 0);
					(void)k_mutex_lock(&data->protector, K_FOREVER);
				}
				pn532_cmd_tginitastarget(data);
				break;
			}
			if (data->event_handler) {
				(void)k_mutex_unlock(&data->protector);
				data->event_handler(PN532_EVENT_DATA_SENT, data->event_ctx, NULL,
						    0);
				(void)k_mutex_lock(&data->protector, K_FOREVER);
			}
			result = pn532_send_command(data, tggetdata, sizeof(tggetdata),
						    PN532_SEND_CMD_TIMEOUT_MS, false);
			if (result < 0) {
				LOG_ERR("%s send command tggetdata failed %d", pn532_module_name,
					result);
				break;
			}
			break;
		default:
			LOG_HEXDUMP_WRN(income, result, STRINGIFY(MODULE_NAME) " unhandled income");
			result = -EPROTO;
			break;
		}
	} while (0);
	(void)k_mutex_unlock(&data->protector);
}

static void pn532_allow_send_timeout_work_handler(struct k_work *item)
{
	struct pn532_data *data = CONTAINER_OF(k_work_delayable_from_work(item), struct pn532_data,
					       allow_send_timeout_work);

	/* LOG_DBG("%s %s", pn532_module_name, __func__); */
	(void)k_mutex_lock(&data->protector, K_FOREVER);
	if (data->event_handler) {
		(void)k_mutex_unlock(&data->protector);
		data->event_handler(PN532_EVENT_SESSION_OFF, data->event_ctx, NULL, 0);
		(void)k_mutex_lock(&data->protector, K_FOREVER);
	}
	pn532_cmd_tginitastarget(data);
	(void)k_mutex_unlock(&data->protector);
}

static int pn532_init_workq(void)
{
	static K_THREAD_STACK_DEFINE(pn532_workq_stack, CONFIG_PN532_WORKER_STACK_SIZE);

	LOG_DBG("%s %s", pn532_module_name, __func__);
	k_work_queue_init(&pn532_workq);
	k_work_queue_start(&pn532_workq, pn532_workq_stack,
			   K_THREAD_STACK_SIZEOF(pn532_workq_stack), CONFIG_PN532_WORKER_PRIORITY,
			   NULL);
	return 0;
}

SYS_INIT(pn532_init_workq, POST_KERNEL, CONFIG_PN532_WORKER_INIT_PRIO);
