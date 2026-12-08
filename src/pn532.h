/*
 * Copyright (c) 2026 Telink Semiconductor
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Zephyr PN532 driver header
 */

#ifndef PN532_H
#define PN532_H

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>

struct pn532_data;

enum pn532_event {
	PN532_EVENT_SESSION_ON,
	PN532_EVENT_SESSION_OFF,
	PN532_EVENT_DATA_RECEIVED,
	PN532_EVENT_DATA_SENT,
};

typedef void (*pn532_on_event)(enum pn532_event event, void *ctx, uint8_t *buf, size_t buf_len);

struct pn532_data {
	const struct device *const i2c_bus;
	const struct device *const isr_port;
	const uint8_t isr_port_pin;
	bool inited;
	struct gpio_callback gpio_cb;
	struct k_work isr_work;
	pn532_on_event event_handler;
	void *event_ctx;
	IF_ENABLED(CONFIG_PN532_MULTITHREAD_SUPPORT,
		(struct k_mutex protector;)
	)
};

#define PN532_DATA_DEFINE(name, pn532_node_label)                                                  \
	struct pn532_data name = {                                                                 \
		.i2c_bus = DEVICE_DT_GET(DT_PHANDLE(DT_NODELABEL(pn532_node_label), i2c_bus)),     \
		.isr_port = DEVICE_DT_GET(DT_PHANDLE(DT_NODELABEL(pn532_node_label), isr_port)),   \
		.isr_port_pin = DT_PROP(DT_NODELABEL(pn532_node_label), isr_port_pin),             \
		IF_ENABLED(CONFIG_PN532_MULTITHREAD_SUPPORT,                                       \
			(.protector = Z_MUTEX_INITIALIZER(name.protector),)                        \
		) }

int pn532_init(struct pn532_data *data);
void pn532_set_callback(struct pn532_data *data, pn532_on_event event_handler, void *ctx);
int pn532_deinit(struct pn532_data *data);
int pn532_send(struct pn532_data *data, const void *buf, size_t buf_len);

#endif /* PN532_H */
