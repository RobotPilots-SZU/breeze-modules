/*
 * Copyright (c) 2026 RobotPilots-SZU
 * SPDX-License-Identifier: Apache-2.0
 */
#include "fake_uart.h"

#include <errno.h> // IWYU pragma: keep
#include <string.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/irq_offload.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/ring_buffer.h>

struct FakeUart
{
	bool FailInit;
	struct k_spinlock Lock;
	uart_irq_callback_user_data_t IrqCallback;
	void* IrqUserData;
	bool IrqEnabled;
	bool TxEnabled;
	struct uart_event DeferredTx;
	bool CallbackActive;
	bool CallbackInIsr;
	k_tid_t CallbackThread;
	bool ReadyCached;
	struct ring_buf Fifo;
	uint8_t FifoData[512];
	uart_callback_t Callback;
	void* UserData;
	uint8_t* Buffer;
	size_t Size;
	uint8_t* Next;
	size_t NextSize;
	struct SerialTestFaults Faults;
	atomic_t CallbackCount;
	atomic_t EnableCount;
	atomic_t ResponseCount;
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
	return data->FailInit ? -ENODEV : 0;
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
	int result = 0;
	K_SPINLOCK(&data->Lock)
	{
		atomic_inc(&data->CallbackCount);
		if (data->Faults.CallbackFailures)
		{
			--data->Faults.CallbackFailures;
			result = data->Faults.CallbackError;
		}
		if (result == 0)
		{
			data->Callback = callback;
			data->UserData = userData;
		}
	}
	return result;
}

static int Enable(const struct device* dev, uint8_t* buffer, size_t length, int32_t timeout)
{
	ARG_UNUSED(timeout);
	struct FakeUart* data = dev->data;
	atomic_inc(&data->EnableCount);
	int result = 0;
	void (*onEnable)(const struct device*) = NULL;
	K_SPINLOCK(&data->Lock)
	{
		onEnable = data->Faults.OnEnable;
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
		if (onEnable != NULL)
		{
			onEnable(dev);
		}
	}
	return result;
}

static int ProvideBuffer(const struct device* dev, uint8_t* buffer, size_t length)
{
	struct FakeUart* data = dev->data;
	atomic_inc(&data->ResponseCount);
	int result = 0;
	enum SerialTestBufferAction action = SerialTestNoAction;
	K_SPINLOCK(&data->Lock)
	{
		action = data->Faults.BufferAction;
		data->Faults.BufferAction = SerialTestNoAction;
		if (action == SerialTestRequestBeforeBusy)
		{
			result = -EBUSY;
		}
		else if (action == SerialTestHoldDisabledBeforeAccept || action == SerialTestDisableBeforeReject)
		{
			result = -EACCES;
		}
		else if (data->Faults.BufferError != 0)
		{
			result = data->Faults.BufferError;
			data->Faults.BufferError = 0;
		}
		else if (data->Buffer == NULL || data->Next != NULL || buffer == data->Buffer)
		{
			result = data->Buffer == NULL ? -EACCES : -EBUSY;
		}
		else
		{
			data->Next = buffer;
			data->NextSize = length;
		}
	}
	if (action == SerialTestRequestBeforeBusy)
	{
		SerialTestRequestBuffer(dev);
	}
	else if (action != SerialTestNoAction)
	{
		__ASSERT(!k_is_in_isr(), "Serial fake: test response action requires thread context");
		const int disabled = Disable(dev);
		__ASSERT(disabled == 0, "Serial fake: test action failed to disable UART");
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
	void (*onDisable)(const struct device*) = NULL;
	K_SPINLOCK(&data->Lock)
	{
		onDisable = data->Faults.OnDisable;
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
		if (result == -EFAULT)
		{
			// 当前 STM32 驱动已关闭时仍同步报告 DISABLED，不伪造缓冲释放。
			struct uart_event disabled = {.type = UART_RX_DISABLED};
			Emit(dev, &disabled);
		}
		return result;
	}
	if (deferred)
	{
		k_sem_give(&data->DisableEntered);
		return 0;
	}
	if (onDisable != NULL)
	{
		onDisable(dev);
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
	struct FakeUart* data = dev->data;
	int result = 0;
	K_SPINLOCK(&data->Lock)
	{
		result = data->Faults.LineErrors;
		data->Faults.LineErrors = 0;
	}
	return result;
}

static int PollIn(const struct device* dev, unsigned char* byte)
{
	struct FakeUart* data = dev->data;
	int result = -1;
	K_SPINLOCK(&data->Lock)
	{
		if (data->Faults.PollError != 0 && data->Faults.PollBeforeError == 0)
		{
			result = data->Faults.PollError;
			data->Faults.PollError = 0;
		}
		else if (ring_buf_get(&data->Fifo, byte, 1) != 0)
		{
			result = 0;
			if (data->Faults.PollError != 0)
			{
				--data->Faults.PollBeforeError;
			}
		}
	}
	return result;
}

static int FifoRead(const struct device* dev, uint8_t* bytes, int size)
{
	struct FakeUart* data = dev->data;
	__ASSERT(data->CallbackActive, "Serial fake: FIFO API called outside callback");
	__ASSERT(data->CallbackThread == k_current_get(), "Serial fake: FIFO callback thread changed");
	__ASSERT(data->CallbackInIsr == k_is_in_isr(), "Serial fake: FIFO callback ISR context changed");
	int length = 0;
	K_SPINLOCK(&data->Lock)
	{
		if (data->Faults.FifoReadError != 0)
		{
			length = data->Faults.FifoReadError;
			data->Faults.FifoReadError = 0;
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
	K_SPINLOCK(&data->Lock)
	{
		if (data->CallbackActive && data->Faults.ReadyError != 0)
		{
			ready = data->Faults.ReadyError;
			data->Faults.ReadyError = 0;
		}
		else
		{
			ready = data->CallbackActive ? data->ReadyCached : data->IrqEnabled && !ring_buf_is_empty(&data->Fifo);
		}
		if (data->CallbackActive && data->Faults.EdgeTriggeredReady)
		{
			data->ReadyCached = false;
		}
	}
	return ready;
}

static void IrqUpdate(const struct device* dev)
{
	struct FakeUart* data = dev->data;
	__ASSERT(data->CallbackActive, "Serial fake: FIFO API called outside callback");
	// MC02 的 RX ready 直接读取硬件标志，即使本次中断来自 TX。
	K_SPINLOCK(&data->Lock) { data->ReadyCached = !ring_buf_is_empty(&data->Fifo); }
}

static void IrqCallbackSet(const struct device* dev, uart_irq_callback_user_data_t callback, void* userData)
{
	struct FakeUart* data = dev->data;
	atomic_inc(&data->CallbackCount);
	data->IrqCallback = callback;
	data->IrqUserData = userData;
}

static void InvokeInterrupt(const void* argument)
{
	const struct device* dev = argument;
	struct FakeUart* data = dev->data;
	data->CallbackThread = k_current_get();
	data->CallbackInIsr = k_is_in_isr();
	data->CallbackActive = true;
	data->IrqCallback(dev, data->IrqUserData);
	data->CallbackActive = false;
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

// 模拟同口回环，走已注册的实际接收路径。
static void PollOut(const struct device* dev, unsigned char byte)
{
	struct FakeUart* data = dev->data;
	void (*onPollOut)(unsigned char) = NULL;
	K_SPINLOCK(&data->Lock) { onPollOut = data->Faults.OnPollOut; }
	if (onPollOut)
	{
		onPollOut(byte);
	}
	if (data->Callback)
	{
		SerialTestFeedThread(dev, &byte, 1, 0);
	}
	else
	{
		SerialTestFifoFeed(dev, &byte, 1, false);
	}
}

static int AsyncTx(const struct device* dev, const uint8_t* bytes, size_t length, int32_t timeout)
{
	ARG_UNUSED(timeout);
	struct FakeUart* data = dev->data;
	if (data->Faults.OnAsyncTx)
	{
		data->Faults.OnAsyncTx();
	}
	if (data->Faults.TxBusy)
	{
		--data->Faults.TxBusy;
		return -EBUSY;
	}
	const bool abort = data->Faults.TxAbort;
	data->Faults.TxAbort = false;
	const size_t sent = abort ? length / 2 : length;
	if (data->Buffer)
	{
		SerialTestFeedThread(dev, bytes, sent, 0);
	}
	else
	{
		SerialTestFifoFeed(dev, bytes, sent, false);
	}
	struct uart_event event = {.type = abort ? UART_TX_ABORTED : UART_TX_DONE, .data.tx = {.buf = bytes, .len = sent}};
	if (data->Faults.DeferTx)
	{
		data->Faults.DeferTx = false;
		data->DeferredTx = event;
		return 0;
	}
	data->Callback(dev, &event, data->UserData);
	return 0;
}

void SerialTestCompleteTx(const struct device* dev)
{
	struct FakeUart* data = dev->data;
	Emit(dev, &data->DeferredTx);
}

static int TxReady(const struct device* dev)
{
	struct FakeUart* data = dev->data;
	return data->TxEnabled;
}

static int Fill(const struct device* dev, const uint8_t* bytes, int size)
{
	struct FakeUart* data = dev->data;
	__ASSERT_NO_MSG(data->CallbackActive && data->TxEnabled);
	return ring_buf_put(&data->Fifo, bytes, MIN(size, 2));
}

static void EnableTx(const struct device* dev)
{
	struct FakeUart* data = dev->data;
	data->TxEnabled = true;
	while (data->TxEnabled || IrqReady(dev))
	{
		InvokeInterrupt(dev);
	}
}

static void DisableTx(const struct device* dev)
{
	struct FakeUart* data = dev->data;
	data->TxEnabled = false;
}

static DEVICE_API(uart, api) = {
    .poll_out = PollOut,
    .tx = AsyncTx,
    .irq_tx_ready = TxReady,
    .irq_tx_enable = EnableTx,
    .irq_tx_disable = DisableTx,
    .fifo_fill = Fill,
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

enum
{
	SerialTestPortCount = 43,
	UnreadyPort = 10,
};
static struct FakeUart ports[SerialTestPortCount] = {[UnreadyPort] = {.FailInit = true}};

#define SERIAL_TEST_DEVICE(index)                                                                                      \
	DEVICE_DEFINE(                                                                                                     \
	    serial_test_##index, "serial_test_" #index, Init, NULL, &ports[index], NULL, POST_KERNEL,                      \
	    CONFIG_SERIAL_INIT_PRIORITY, &api                                                                              \
	)

SERIAL_TEST_DEVICE(0);
SERIAL_TEST_DEVICE(1);
SERIAL_TEST_DEVICE(2);
SERIAL_TEST_DEVICE(3);
SERIAL_TEST_DEVICE(4);
SERIAL_TEST_DEVICE(5);
SERIAL_TEST_DEVICE(6);
SERIAL_TEST_DEVICE(7);
SERIAL_TEST_DEVICE(8);
SERIAL_TEST_DEVICE(9);
SERIAL_TEST_DEVICE(10);
SERIAL_TEST_DEVICE(11);
SERIAL_TEST_DEVICE(12);
SERIAL_TEST_DEVICE(13);
SERIAL_TEST_DEVICE(15);
SERIAL_TEST_DEVICE(16);
SERIAL_TEST_DEVICE(17);
SERIAL_TEST_DEVICE(18);
SERIAL_TEST_DEVICE(19);
SERIAL_TEST_DEVICE(20);
SERIAL_TEST_DEVICE(21);
SERIAL_TEST_DEVICE(22);
SERIAL_TEST_DEVICE(23);
SERIAL_TEST_DEVICE(24);
SERIAL_TEST_DEVICE(25);
SERIAL_TEST_DEVICE(27);
SERIAL_TEST_DEVICE(28);
SERIAL_TEST_DEVICE(29);
SERIAL_TEST_DEVICE(30);
SERIAL_TEST_DEVICE(31);
SERIAL_TEST_DEVICE(32);
SERIAL_TEST_DEVICE(33);
SERIAL_TEST_DEVICE(34);
SERIAL_TEST_DEVICE(35);
SERIAL_TEST_DEVICE(36);
SERIAL_TEST_DEVICE(37);
SERIAL_TEST_DEVICE(38);
SERIAL_TEST_DEVICE(39);
SERIAL_TEST_DEVICE(40);
SERIAL_TEST_DEVICE(41);
SERIAL_TEST_DEVICE(42);

static DEVICE_API(uart, unsupportedApi) = {.poll_in = PollIn};
DEVICE_DEFINE(
    serial_test_14,
    "serial_test_14",
    Init,
    NULL,
    &ports[14],
    NULL,
    POST_KERNEL,
    CONFIG_SERIAL_INIT_PRIORITY,
    &unsupportedApi
);

// 支持回调注册，但缺少 irq_rx_enable、rx_buf_rsp 和 poll_in。
static DEVICE_API(uart, partialApi) = {
    .irq_callback_set = IrqCallbackSet,
    .irq_rx_disable = IrqDisable,
    .irq_rx_ready = IrqReady,
    .fifo_read = FifoRead,
    .callback_set = SetCallback,
    .rx_enable = Enable,
    .rx_disable = Disable,
};
DEVICE_DEFINE(
    serial_test_26,
    "serial_test_26",
    Init,
    NULL,
    &ports[26],
    NULL,
    POST_KERNEL,
    CONFIG_SERIAL_INIT_PRIORITY,
    &partialApi
);

const struct device* SerialTestDevice(size_t index)
{
	static const struct device* const devices[] = {
	    DEVICE_GET(serial_test_0),  DEVICE_GET(serial_test_1),  DEVICE_GET(serial_test_2),  DEVICE_GET(serial_test_3),
	    DEVICE_GET(serial_test_4),  DEVICE_GET(serial_test_5),  DEVICE_GET(serial_test_6),  DEVICE_GET(serial_test_7),
	    DEVICE_GET(serial_test_8),  DEVICE_GET(serial_test_9),  DEVICE_GET(serial_test_10), DEVICE_GET(serial_test_11),
	    DEVICE_GET(serial_test_12), DEVICE_GET(serial_test_13), DEVICE_GET(serial_test_14), DEVICE_GET(serial_test_15),
	    DEVICE_GET(serial_test_16), DEVICE_GET(serial_test_17), DEVICE_GET(serial_test_18), DEVICE_GET(serial_test_19),
	    DEVICE_GET(serial_test_20), DEVICE_GET(serial_test_21), DEVICE_GET(serial_test_22), DEVICE_GET(serial_test_23),
	    DEVICE_GET(serial_test_24), DEVICE_GET(serial_test_25), DEVICE_GET(serial_test_26), DEVICE_GET(serial_test_27),
	    DEVICE_GET(serial_test_28), DEVICE_GET(serial_test_29), DEVICE_GET(serial_test_30), DEVICE_GET(serial_test_31),
	    DEVICE_GET(serial_test_32), DEVICE_GET(serial_test_33), DEVICE_GET(serial_test_34), DEVICE_GET(serial_test_35),
	    DEVICE_GET(serial_test_36), DEVICE_GET(serial_test_37), DEVICE_GET(serial_test_38), DEVICE_GET(serial_test_39),
	    DEVICE_GET(serial_test_40), DEVICE_GET(serial_test_41), DEVICE_GET(serial_test_42),
	};
	return devices[index];
}

void SerialTestSetFaults(const struct device* dev, struct SerialTestFaults faults)
{
	struct FakeUart* data = dev->data;
	K_SPINLOCK(&data->Lock) { data->Faults = faults; }
}

static void Feed(const struct device* dev, const uint8_t* bytes, size_t length, size_t offset, bool isr)
{
	struct FakeUart* data = dev->data;
	struct uart_event event = {.type = UART_RX_RDY};
	K_SPINLOCK(&data->Lock)
	{
		__ASSERT(
		    data->Buffer != NULL && offset + length <= data->Size, "Serial fake: test RX feed exceeds active DMA buffer"
		);
		memcpy(data->Buffer + offset, bytes, length);
		event.data.rx.buf = data->Buffer;
		event.data.rx.offset = offset;
		event.data.rx.len = length;
	}
	if (isr)
	{
		Emit(dev, &event);
	}
	else
	{
		data->Callback(dev, &event, data->UserData);
	}
}

void SerialTestFeed(const struct device* dev, const uint8_t* bytes, size_t length, size_t offset)
{
	Feed(dev, bytes, length, offset, true);
}

void SerialTestFeedThread(const struct device* dev, const uint8_t* bytes, size_t length, size_t offset)
{
	Feed(dev, bytes, length, offset, false);
}

int SerialTestCallbackCount(const struct device* dev)
{
	struct FakeUart* data = dev->data;
	return atomic_get(&data->CallbackCount);
}

bool SerialTestCallbackRegistered(const struct device* dev)
{
	struct FakeUart* data = dev->data;
	bool registered = false;
	K_SPINLOCK(&data->Lock) { registered = data->Callback != NULL || data->IrqCallback != NULL; }
	return registered;
}

bool SerialTestIrqEnabled(const struct device* dev)
{
	struct FakeUart* data = dev->data;
	bool enabled = false;
	K_SPINLOCK(&data->Lock) { enabled = data->IrqEnabled; }
	return enabled;
}

void SerialTestRotate(const struct device* dev)
{
	struct FakeUart* data = dev->data;
	struct uart_event released = {.type = UART_RX_BUF_RELEASED};
	bool receiving = false;
	bool requestFirst = false;
	enum SerialTestBufferAction action = SerialTestNoAction;
	K_SPINLOCK(&data->Lock)
	{
		released.data.rx_buf.buf = data->Buffer;
		data->Buffer = data->Next;
		data->Size = data->NextSize;
		data->Next = NULL;
		receiving = data->Buffer != NULL;
		action = data->Faults.BufferAction;
		requestFirst = receiving && data->Faults.RequestBeforeRelease && action == SerialTestNoAction;
	}
	struct uart_event event = {.type = receiving ? UART_RX_BUF_REQUEST : UART_RX_DISABLED};
	if (requestFirst)
	{
		Emit(dev, &event);
		Emit(dev, &released);
		return;
	}
	Emit(dev, &released);
	if (action == SerialTestNoAction)
	{
		Emit(dev, &event);
	}
	else
	{
		data->Callback(dev, &event, data->UserData);
	}
}

void SerialTestRequestBuffer(const struct device* dev)
{
	struct uart_event request = {.type = UART_RX_BUF_REQUEST};
	Emit(dev, &request);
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
		__ASSERT(false, "Serial fake: test disable returned an error");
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

int SerialTestResponseCount(const struct device* dev)
{
	struct FakeUart* data = dev->data;
	return (int)atomic_get(&data->ResponseCount);
}

int SerialTestEnableCount(const struct device* dev)
{
	struct FakeUart* data = dev->data;
	return (int)atomic_get(&data->EnableCount);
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
	return (int)atomic_get(&data->DisableCount);
}

void SerialTestFifoFeed(const struct device* dev, const uint8_t* bytes, size_t length, bool isr)
{
	struct FakeUart* data = dev->data;
	size_t written = 0;
	K_SPINLOCK(&data->Lock) { written = ring_buf_put(&data->Fifo, bytes, length); }
	__ASSERT(written == length, "Serial fake: test FIFO overflow");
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
