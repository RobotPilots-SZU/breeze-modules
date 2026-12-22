/*
 * Copyright (c) 2026 RobotPilots-SZU
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

struct device;

#ifdef __cplusplus
extern "C"
{
#endif

	enum SerialTestBufferAction
	{
		SerialTestNoAction,
		SerialTestRequestBeforeBusy,
		SerialTestHoldDisabledBeforeAccept,
		SerialTestDisableAfterAccept,
		SerialTestDisableBeforeReject,
	};

	struct SerialTestFaults
	{
		void (*OnAsyncTx)(void);
		void (*OnPollOut)(unsigned char byte);
		void (*OnEnable)(const struct device* dev);
		void (*OnDisable)(const struct device* dev);
		int CallbackError;
		unsigned int CallbackFailures;
		int ReadyError;
		int FifoReadError;
		int PollError;
		unsigned int PollBeforeError;
		int LineErrors;
		int DisableError;
		unsigned int DisableFailures;
		bool DeferDisable;
		unsigned int TxBusy;
		bool TxAbort;
		bool DeferTx;
		int EnableError;
		unsigned int EnableFailures;
		int BufferError;
		enum SerialTestBufferAction BufferAction;
		bool EdgeTriggeredReady;
		bool RequestBeforeRelease;
	};

	const struct device* SerialTestDevice(size_t index);
	void SerialTestCompleteTx(const struct device* dev);
	void SerialTestSetFaults(const struct device* dev, struct SerialTestFaults faults);
	size_t SerialTestBufferSize(const struct device* dev);
	void SerialTestFeed(const struct device* dev, const uint8_t* bytes, size_t length, size_t offset);
	void SerialTestFeedThread(const struct device* dev, const uint8_t* bytes, size_t length, size_t offset);
	int SerialTestCallbackCount(const struct device* dev);
	bool SerialTestCallbackRegistered(const struct device* dev);
	bool SerialTestIrqEnabled(const struct device* dev);
	void SerialTestFifoFeed(const struct device* dev, const uint8_t* bytes, size_t length, bool isr);
	void SerialTestRotate(const struct device* dev);
	void SerialTestRequestBuffer(const struct device* dev);
	void SerialTestStop(const struct device* dev, int reason);
	void SerialTestDisable(const struct device* dev);
	void SerialTestResetEnabled(const struct device* dev);
	int SerialTestWaitEnabled(const struct device* dev);
	void SerialTestResetSupplied(const struct device* dev);
	int SerialTestWaitSupplied(const struct device* dev);
	int SerialTestResponseCount(const struct device* dev);
	int SerialTestEnableCount(const struct device* dev);
	int SerialTestWaitDisable(const struct device* dev);
	int SerialTestDisableCount(const struct device* dev);
	int SerialTestWaitResponse(const struct device* dev);
	void SerialTestReleaseResponse(const struct device* dev);

#ifdef __cplusplus
}
#endif
