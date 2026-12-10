/*
 * Copyright (c) 2026 RobotPilots-SZU
 * SPDX-License-Identifier: Apache-2.0
 */
#include "fake_uart.h"

#include <errno.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/irq_offload.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/ring_buffer.h>

struct FakeUart
{
	struct k_spinlock Lock;
	uart_irq_callback_user_data_t IrqCallback;
	void* IrqUserData;
	bool IrqEnabled;
	struct ring_buf Fifo;
	uint8_t FifoData[512];
	uart_callback_t Callback;
	void* UserData;
	uint8_t* Buffer;
	size_t Size;
	uint8_t* Next;
	size_t NextSize;
	struct SerialTestFaults Faults;
	atomic_t EnableCount;
	atomic_t DisableCount;
	struct k_sem DisableEntered;
	struct k_sem Supplied;
	struct k_sem Enabled;
	struct k_sem ResponseEntered;
	struct k_sem ResponseRelease;
};

static int Disable(const struct device* dev);

static int Init(const struct device* dev)
{
	struct FakeUart* data = dev->data;
	ring_buf_init(&data->Fifo, sizeof(data->FifoData), data->FifoData);
	k_sem_init(&data->DisableEntered, 0, 1);
	k_sem_init(&data->Enabled, 0, 1);
	k_sem_init(&data->Supplied, 0, 1);
	k_sem_init(&data->ResponseEntered, 0, 1);
	k_sem_init(&data->ResponseRelease, 0, 1);
	return 0;
}

struct CallbackContext
{
	const struct device* Dev;
	struct uart_event* Event;
};

static void InvokeCallback(const void* context)
{
	const struct CallbackContext* call = context;
	struct FakeUart* data = call->Dev->data;
	data->Callback(call->Dev, call->Event, data->UserData);
}

static void Emit(const struct device* dev, struct uart_event* event)
{
	const struct CallbackContext context = {.Dev = dev, .Event = event};
	irq_offload(InvokeCallback, &context);
}

static int SetCallback(const struct device* dev, uart_callback_t callback, void* userData)
{
	struct FakeUart* data = dev->data;
	data->Callback = callback;
	data->UserData = userData;
	return 0;
}

static int Enable(const struct device* dev, uint8_t* buffer, size_t length, int32_t timeout)
{
	ARG_UNUSED(timeout);
	struct FakeUart* data = dev->data;
	atomic_inc(&data->EnableCount);
	int result = 0;
	K_SPINLOCK(&data->Lock)
	{
		if (data->Faults.EnableFailures > 0)
		{
			--data->Faults.EnableFailures;
			result = data->Faults.EnableError;
		}
		else if (data->Buffer != NULL)
		{
			result = -EBUSY;
		}
		else
		{
			data->Buffer = buffer;
			data->Size = length;
		}
	}
	if (result == 0)
	{
		struct uart_event event = {.type = UART_RX_BUF_REQUEST};
		data->Callback(dev, &event, data->UserData);
		k_sem_give(&data->Enabled);
	}
	return result;
}

static int ProvideBuffer(const struct device* dev, uint8_t* buffer, size_t length)
{
	struct FakeUart* data = dev->data;
	int result = 0;
	enum SerialTestBufferAction action = SerialTestNoAction;
	K_SPINLOCK(&data->Lock)
	{
		action = data->Faults.BufferAction;
		data->Faults.BufferAction = SerialTestNoAction;
		if (action == SerialTestHoldDisabledBeforeAccept)
		{
			result = -EACCES;
		}
		else if (data->Faults.BufferError != 0)
		{
			result = data->Faults.BufferError;
			if (data->Faults.BufferFailures > 1)
			{
				--data->Faults.BufferFailures;
			}
			else
			{
				data->Faults.BufferError = 0;
				data->Faults.BufferFailures = 0;
			}
		}
		else if (data->Next != NULL || buffer == data->Buffer)
		{
			result = -EBUSY;
		}
		else
		{
			data->Next = buffer;
			data->NextSize = length;
		}
	}
	if (action != SerialTestNoAction)
	{
		__ASSERT_NO_MSG(!k_is_in_isr());
		const int disabled = Disable(dev);
		__ASSERT_NO_MSG(disabled == 0);
		ARG_UNUSED(disabled);
	}
	if (action == SerialTestHoldDisabledBeforeAccept)
	{
		k_sem_give(&data->ResponseEntered);
		k_sem_take(&data->ResponseRelease, K_FOREVER);
	}
	if (result == 0 && action == SerialTestNoAction)
	{
		k_sem_give(&data->Supplied);
	}
	return result;
}

static int Disable(const struct device* dev)
{
	struct FakeUart* data = dev->data;
	atomic_inc(&data->DisableCount);
	int result = 0;
	bool deferred = false;
	K_SPINLOCK(&data->Lock)
	{
		if (data->Faults.DisableFailures != 0)
		{
			--data->Faults.DisableFailures;
			result = data->Faults.DisableError;
		}
		else if (data->Faults.DeferDisable)
		{
			data->Faults.DeferDisable = false;
			deferred = true;
		}
	}
	if (result != 0)
	{
		return result;
	}
	if (deferred)
	{
		k_sem_give(&data->DisableEntered);
		return 0;
	}
	uint8_t* buffer = NULL;
	uint8_t* next = NULL;
	K_SPINLOCK(&data->Lock)
	{
		buffer = data->Buffer;
		next = data->Next;
		data->Buffer = NULL;
		data->Next = NULL;
	}
	if (buffer == NULL)
	{
		return -EFAULT;
	}
	struct uart_event released = {.type = UART_RX_BUF_RELEASED, .data.rx_buf.buf = buffer};
	Emit(dev, &released);
	if (next != NULL)
	{
		released.data.rx_buf.buf = next;
		Emit(dev, &released);
	}
	struct uart_event disabled = {.type = UART_RX_DISABLED};
	Emit(dev, &disabled);
	return 0;
}

static int ErrCheck(const struct device* dev)
{
	ARG_UNUSED(dev);
	return 0;
}

static int PollIn(const struct device* dev, unsigned char* byte)
{
	struct FakeUart* data = dev->data;
	int result = -1;
	K_SPINLOCK(&data->Lock)
	{
		if (data->Faults.PollError != 0)
		{
			result = data->Faults.PollError;
			data->Faults.PollError = 0;
		}
		else if (ring_buf_get(&data->Fifo, byte, 1) != 0)
		{
			result = 0;
		}
	}
	return result;
}

static int FifoRead(const struct device* dev, uint8_t* bytes, int size)
{
	struct FakeUart* data = dev->data;
	int length = 0;
	K_SPINLOCK(&data->Lock)
	{
		if (data->Faults.FifoError != 0)
		{
			length = data->Faults.FifoError;
			data->Faults.FifoError = 0;
		}
		else
		{
			length = (int)ring_buf_get(&data->Fifo, bytes, (uint32_t)size);
		}
	}
	return length;
}

static int IrqReady(const struct device* dev)
{
	struct FakeUart* data = dev->data;
	int ready = 0;
	K_SPINLOCK(&data->Lock) { ready = data->IrqEnabled && !ring_buf_is_empty(&data->Fifo); }
	return ready;
}

static void IrqUpdate(const struct device* dev)
{
	ARG_UNUSED(dev);
}

static void IrqCallbackSet(const struct device* dev, uart_irq_callback_user_data_t callback, void* userData)
{
	struct FakeUart* data = dev->data;
	data->IrqCallback = callback;
	data->IrqUserData = userData;
}

static void InvokeInterrupt(const void* argument)
{
	const struct device* dev = argument;
	struct FakeUart* data = dev->data;
	data->IrqCallback(dev, data->IrqUserData);
}

static void IrqEnable(const struct device* dev)
{
	struct FakeUart* data = dev->data;
	K_SPINLOCK(&data->Lock) { data->IrqEnabled = true; }
	if (IrqReady(dev))
	{
		InvokeInterrupt(dev);
	}
}

static void IrqDisable(const struct device* dev)
{
	struct FakeUart* data = dev->data;
	K_SPINLOCK(&data->Lock) { data->IrqEnabled = false; }
}

static DEVICE_API(uart, api) = {
    .err_check = ErrCheck,
    .poll_in = PollIn,
    .fifo_read = FifoRead,
    .irq_rx_ready = IrqReady,
    .irq_rx_enable = IrqEnable,
    .irq_rx_disable = IrqDisable,
    .irq_callback_set = IrqCallbackSet,
    .irq_update = IrqUpdate,
    .callback_set = SetCallback,
    .rx_enable = Enable,
    .rx_buf_rsp = ProvideBuffer,
    .rx_disable = Disable,
};

static struct FakeUart ports[8];

DEVICE_DEFINE(
    serial_test_0,
    "serial_test_0",
    Init,
    NULL,
    &ports[0],
    NULL,
    POST_KERNEL,
    CONFIG_SERIAL_INIT_PRIORITY,
    &api
);
DEVICE_DEFINE(
    serial_test_1,
    "serial_test_1",
    Init,
    NULL,
    &ports[1],
    NULL,
    POST_KERNEL,
    CONFIG_SERIAL_INIT_PRIORITY,
    &api
);
DEVICE_DEFINE(
    serial_test_2,
    "serial_test_2",
    Init,
    NULL,
    &ports[2],
    NULL,
    POST_KERNEL,
    CONFIG_SERIAL_INIT_PRIORITY,
    &api
);

DEVICE_DEFINE(
    serial_test_3,
    "serial_test_3",
    Init,
    NULL,
    &ports[3],
    NULL,
    POST_KERNEL,
    CONFIG_SERIAL_INIT_PRIORITY,
    &api
);
DEVICE_DEFINE(
    serial_test_4,
    "serial_test_4",
    Init,
    NULL,
    &ports[4],
    NULL,
    POST_KERNEL,
    CONFIG_SERIAL_INIT_PRIORITY,
    &api
);
DEVICE_DEFINE(
    serial_test_5,
    "serial_test_5",
    Init,
    NULL,
    &ports[5],
    NULL,
    POST_KERNEL,
    CONFIG_SERIAL_INIT_PRIORITY,
    &api
);
DEVICE_DEFINE(
    serial_test_6,
    "serial_test_6",
    Init,
    NULL,
    &ports[6],
    NULL,
    POST_KERNEL,
    CONFIG_SERIAL_INIT_PRIORITY,
    &api
);
DEVICE_DEFINE(
    serial_test_7,
    "serial_test_7",
    Init,
    NULL,
    &ports[7],
    NULL,
    POST_KERNEL,
    CONFIG_SERIAL_INIT_PRIORITY,
    &api
);

const struct device* SerialTestDevice(size_t index)
{
	static const struct device* const devices[] = {
	    DEVICE_GET(serial_test_0), DEVICE_GET(serial_test_1), DEVICE_GET(serial_test_2), DEVICE_GET(serial_test_3),
	    DEVICE_GET(serial_test_4), DEVICE_GET(serial_test_5), DEVICE_GET(serial_test_6), DEVICE_GET(serial_test_7),
	};
	return devices[index];
}

void SerialTestSetFaults(const struct device* dev, struct SerialTestFaults faults)
{
	struct FakeUart* data = dev->data;
	K_SPINLOCK(&data->Lock) { data->Faults = faults; }
}

void SerialTestFeed(const struct device* dev, const uint8_t* bytes, size_t length, size_t offset)
{
	struct FakeUart* data = dev->data;
	struct uart_event event = {.type = UART_RX_RDY};
	K_SPINLOCK(&data->Lock)
	{
		__ASSERT_NO_MSG(data->Buffer != NULL && offset + length <= data->Size);
		for (size_t i = 0; i < length; ++i)
		{
			data->Buffer[offset + i] = bytes[i];
		}
		event.data.rx.buf = data->Buffer;
		event.data.rx.offset = offset;
		event.data.rx.len = length;
	}
	Emit(dev, &event);
}

void SerialTestRotate(const struct device* dev)
{
	struct FakeUart* data = dev->data;
	struct uart_event released = {.type = UART_RX_BUF_RELEASED};
	bool receiving = false;
	enum SerialTestBufferAction action = SerialTestNoAction;
	K_SPINLOCK(&data->Lock)
	{
		released.data.rx_buf.buf = data->Buffer;
		data->Buffer = data->Next;
		data->Size = data->NextSize;
		data->Next = NULL;
		receiving = data->Buffer != NULL;
		action = data->Faults.BufferAction;
	}
	Emit(dev, &released);
	struct uart_event event = {.type = receiving ? UART_RX_BUF_REQUEST : UART_RX_DISABLED};
	if (action == SerialTestNoAction)
	{
		Emit(dev, &event);
	}
	else
	{
		data->Callback(dev, &event, data->UserData);
	}
}

void SerialTestStop(const struct device* dev, int reason)
{
	struct uart_event stopped = {.type = UART_RX_STOPPED, .data.rx_stop.reason = reason};
	Emit(dev, &stopped);
}

void SerialTestDisable(const struct device* dev)
{
	const int result = Disable(dev);
	if (result != 0)
	{
		__ASSERT_NO_MSG(false);
	}
}

int SerialTestWaitResponse(const struct device* dev)
{
	struct FakeUart* data = dev->data;
	return k_sem_take(&data->ResponseEntered, K_SECONDS(1));
}

void SerialTestReleaseResponse(const struct device* dev)
{
	struct FakeUart* data = dev->data;
	k_sem_give(&data->ResponseRelease);
}

void SerialTestResetSupplied(const struct device* dev)
{
	struct FakeUart* data = dev->data;
	k_sem_reset(&data->Supplied);
}

int SerialTestWaitSupplied(const struct device* dev)
{
	struct FakeUart* data = dev->data;
	return k_sem_take(&data->Supplied, K_SECONDS(1));
}

int SerialTestEnableCount(const struct device* dev)
{
	struct FakeUart* data = dev->data;
	return atomic_get(&data->EnableCount);
}

size_t SerialTestBufferSize(const struct device* dev)
{
	struct FakeUart* data = dev->data;
	size_t size = 0;
	K_SPINLOCK(&data->Lock) { size = data->Size; }
	return size;
}

int SerialTestWaitDisable(const struct device* dev)
{
	struct FakeUart* data = dev->data;
	return k_sem_take(&data->DisableEntered, K_SECONDS(1));
}

int SerialTestDisableCount(const struct device* dev)
{
	struct FakeUart* data = dev->data;
	return atomic_get(&data->DisableCount);
}

void SerialTestFifoFeed(const struct device* dev, const uint8_t* bytes, size_t length, bool isr)
{
	struct FakeUart* data = dev->data;
	size_t written = 0;
	K_SPINLOCK(&data->Lock) { written = ring_buf_put(&data->Fifo, bytes, length); }
	__ASSERT_NO_MSG(written == length);
	if (IrqReady(dev) && data->IrqCallback != NULL)
	{
		if (isr)
		{
			irq_offload(InvokeInterrupt, dev);
		}
		else
		{
			InvokeInterrupt(dev);
		}
	}
}

void SerialTestResetEnabled(const struct device* dev)
{
	struct FakeUart* data = dev->data;
	k_sem_reset(&data->Enabled);
}

int SerialTestWaitEnabled(const struct device* dev)
{
	struct FakeUart* data = dev->data;
	return k_sem_take(&data->Enabled, K_SECONDS(1));
}
