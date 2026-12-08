/*
 * Copyright (c) 2026 Telink Semiconductor
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Zephyr PN532 driver implementation
 */

#include "pn532.h"
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/gpio.h>

#include <zephyr/logging/log.h>

#define MODULE_NAME pn532
LOG_MODULE_REGISTER(MODULE_NAME, CONFIG_PN532_LOG_LEVEL);

static const char *pn532_module_name = STRINGIFY(MODULE_NAME);

static struct k_work_q pn532_workq;

static void pn532_isr_handler(const struct device *port, struct gpio_callback *cb,
			      gpio_port_pins_t pins);
static void pn532_isr_work_handler(struct k_work *item);

int pn532_init(struct pn532_data *data)
{
	int result = -EALREADY;

	IF_ENABLED(CONFIG_PN532_MULTITHREAD_SUPPORT,
		((void)k_mutex_lock(&data->protector, K_FOREVER);)
	)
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
		/* TODO: pn232 i2c init commands */
		data->event_handler = NULL;
		data->event_ctx = NULL;
		k_work_init(&data->isr_work, pn532_isr_work_handler);
		result = gpio_pin_configure(data->isr_port, data->isr_port_pin,
					    GPIO_INPUT | GPIO_PULL_UP | GPIO_ACTIVE_LOW);
		if (result) {
			LOG_ERR("%s gpio setup failed %d", pn532_module_name, result);
			break;
		}
		gpio_init_callback(&data->gpio_cb, pn532_isr_handler, BIT(data->isr_port_pin));
		result = gpio_add_callback(data->isr_port, &data->gpio_cb);
		if (result) {
			LOG_ERR("%s add gpio callback failed %d", pn532_module_name, result);
			break;
		}
		result = gpio_pin_interrupt_configure(data->isr_port, data->isr_port_pin,
						      GPIO_INT_EDGE_TO_ACTIVE);
		if (result) {
			LOG_ERR("%s gpio isr setup failed %d", pn532_module_name, result);
			break;
		}
		data->inited = true;
		LOG_DBG("%s init ok", pn532_module_name);
	} while (0);
	IF_ENABLED(CONFIG_PN532_MULTITHREAD_SUPPORT,
		((void)k_mutex_unlock(&data->protector);)
	)
	return result;
}

int pn532_deinit(struct pn532_data *data)
{
	int result = -EALREADY;

	IF_ENABLED(CONFIG_PN532_MULTITHREAD_SUPPORT,
		((void)k_mutex_lock(&data->protector, K_FOREVER);)
	)
	do {
		LOG_DBG("%s %s", pn532_module_name, __func__);
		if (!data->inited) {
			break;
		}
		/* TODO: pn232 i2c deinit commands */
		result = gpio_pin_interrupt_configure(data->isr_port, data->isr_port_pin,
						      GPIO_INT_DISABLE);
		if (result) {
			LOG_ERR("%s gpio isr disable failed", pn532_module_name);
			break;
		}
		result = gpio_remove_callback(data->isr_port, &data->gpio_cb);
		if (result) {
			LOG_ERR("%s rm gpio callback failed", pn532_module_name);
			break;
		}
		result = gpio_pin_configure(data->isr_port, data->isr_port_pin, GPIO_DISCONNECTED);
		if (result) {
			LOG_ERR("%s gpio disable failed", pn532_module_name);
			break;
		}

		struct k_work_sync sync_handle;

		(void)k_work_cancel_sync(&data->isr_work, &sync_handle);
		data->inited = false;
		LOG_DBG("%s deinit ok", pn532_module_name);
	} while (0);
	IF_ENABLED(CONFIG_PN532_MULTITHREAD_SUPPORT,
		((void)k_mutex_unlock(&data->protector);)
	)
	return result;
}

int pn532_send(struct pn532_data *data, const void *buf, size_t buf_len)
{
	int result = -EINVAL;

	IF_ENABLED(CONFIG_PN532_MULTITHREAD_SUPPORT,
		((void)k_mutex_lock(&data->protector, K_FOREVER);)
	)
	do {
		LOG_DBG("%s %s", pn532_module_name, __func__);
		if (!buf || !buf_len) {
			LOG_ERR("%s invalid data send", pn532_module_name);
			break;
		}
		if (!data->inited) {
			result = -ENODEV;
			LOG_ERR("%s not inited", pn532_module_name);
			break;
		}
		/* TODO: pn232 i2c send commands */
		if (result) {
			LOG_ERR("%s send failed %d", pn532_module_name, result);
			break;
		}
		LOG_DBG("%s send ok", pn532_module_name);
	} while (0);
	IF_ENABLED(CONFIG_PN532_MULTITHREAD_SUPPORT,
		((void)k_mutex_unlock(&data->protector);)
	)
	return result;
}

void pn532_set_callback(struct pn532_data *data, pn532_on_event event_handler, void *ctx)
{
	LOG_DBG("%s %s", pn532_module_name, __func__);
	IF_ENABLED(CONFIG_PN532_MULTITHREAD_SUPPORT,
		((void)k_mutex_lock(&data->protector, K_FOREVER);)
	)
	data->event_handler = event_handler;
	data->event_ctx = ctx;
	IF_ENABLED(CONFIG_PN532_MULTITHREAD_SUPPORT,
		((void)k_mutex_unlock(&data->protector);)
	)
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

	/* LOG_DBG("%s %s", pn532_module_name, __func__); */
	IF_ENABLED(CONFIG_PN532_MULTITHREAD_SUPPORT,
		((void)k_mutex_lock(&data->protector, K_FOREVER);)
	)
	/* TODO: pn232 i2c handle isr commands */
	IF_ENABLED(CONFIG_PN532_MULTITHREAD_SUPPORT,
		((void)k_mutex_unlock(&data->protector);)
	)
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
