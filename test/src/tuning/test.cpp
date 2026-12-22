// NOLINTBEGIN(readability-magic-numbers)

#include <zephyr/ztest.h>

#ifdef CONFIG_BREEZE_MODULE_TUNING_PROTO
#include "frame.hpp"
#endif
#include "service.hpp"
#include "vofa.hpp"

#include <array>
#include <breeze/tuning.hpp>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <zephyr/kernel.h>

namespace
{

enum class TestMode : std::uint8_t
{
	Off = 0,
	On = 1,
	Fault = 2,
};

struct TestSubject
{
	float Gain = 2.5F;
	std::int32_t Offset = -12;
	std::uint32_t Counter = 42;
	bool Active = true;
	TestMode Mode = TestMode::On;
	float ReadOnlyVal = 9.0F;

	float GetComputed() const { return _computed; }
	void SetComputed(float v) { _computed = v; }
	float GetReadOnlyFn() const { return Gain * 2.0F; }

private:
	float _computed = 3.25F;
};

TestSubject subject;
K_MUTEX_DEFINE(subjectMutex);

constexpr std::array subjectProps = {
    breeze::tuning::MkProp<&TestSubject::Gain>("gain"),
    breeze::tuning::MkProp<&TestSubject::Offset>("offset"),
    breeze::tuning::MkProp<&TestSubject::Counter>("counter"),
    breeze::tuning::MkProp<&TestSubject::Active>("active"),
    breeze::tuning::MkProp<&TestSubject::Mode>("mode"),
    breeze::tuning::MkProp<&TestSubject::ReadOnlyVal>("ro_val", true),
    breeze::tuning::MkProp<&TestSubject::GetComputed, &TestSubject::SetComputed>("computed"),
    breeze::tuning::MkProp<&TestSubject::GetReadOnlyFn>("ro_fn"),
};

float directFloat = 1.25F;
const std::int32_t directConst = 77;
TestMode directMode = TestMode::Off;
k_spinlock directSpinlock{};

const std::array directProps = {
    breeze::tuning::MkProp("fval", &directFloat),
    breeze::tuning::MkProp("cval", &directConst),
    breeze::tuning::MkProp("mode", &directMode),
};

bool EnsureRegistered()
{
	static const bool registered =
	    breeze::tuning::Register(breeze::tuning::MakeInstance("test_subj", subject, subjectProps, &subjectMutex)) &&
	    breeze::tuning::Register(breeze::tuning::MakeInstance("test_direct", directProps, &directSpinlock));
	return registered;
}

} // namespace

ZTEST(tuning, register_validation_and_duplicate)
{
	zassert_true(EnsureRegistered(), "initial registration should succeed");
	zassert_false(
	    breeze::tuning::Register(breeze::tuning::MakeInstance("test_subj", subject, subjectProps)),
	    "duplicate name must fail"
	);
	zassert_false(
	    breeze::tuning::Register({.Name = "", .Instance = &subject, .Props = subjectProps}),
	    "empty name must fail"
	);
	zassert_false(
	    breeze::tuning::Register({.Name = "null_inst", .Instance = nullptr, .Props = subjectProps}),
	    "null instance with callback props must fail"
	);
	zassert_false(
	    breeze::tuning::Register({
	        .Name = "null_lock",
	        .Instance = nullptr,
	        .Props = directProps,
	        .Lock = nullptr,
	        .LockKind = breeze::models::LockType::Mutex,
	    }),
	    "non-None LockKind with null lock must fail"
	);
}

ZTEST(tuning, get_and_set_all_types)
{
	zassert_true(EnsureRegistered(), "registration failed");

	breeze::models::PropertyType type{};
	breeze::tuning::detail::PropertyValue val{};

	zassert_equal(breeze::tuning::detail::GetProperty("test_subj", "gain", type, val), 0);
	zassert_equal(type, breeze::models::PropertyType::F32);
	zassert_equal(std::get<float>(val), 2.5F);

	zassert_equal(breeze::tuning::detail::SetProperty("test_subj", "gain", 4.5F), 0);
	zassert_equal(subject.Gain, 4.5F);

	zassert_equal(breeze::tuning::detail::SetProperty("test_subj", "offset", std::int32_t{-99}), 0);
	zassert_equal(subject.Offset, -99);

	zassert_equal(breeze::tuning::detail::SetProperty("test_subj", "counter", std::uint32_t{777}), 0);
	zassert_equal(subject.Counter, 777U);

	zassert_equal(breeze::tuning::detail::SetProperty("test_subj", "active", false), 0);
	zassert_false(subject.Active);

	zassert_equal(
	    breeze::tuning::detail::SetProperty("test_subj", "mode", static_cast<std::uint8_t>(TestMode::Fault)), 0
	);
	zassert_equal(subject.Mode, TestMode::Fault);

	// Getter/Setter
	zassert_equal(breeze::tuning::detail::GetProperty("test_subj", "computed", type, val), 0);
	zassert_equal(std::get<float>(val), 3.25F);
	zassert_equal(breeze::tuning::detail::SetProperty("test_subj", "computed", 7.5F), 0);
	zassert_equal(subject.GetComputed(), 7.5F);

	// Read-only member & getter-only function
	zassert_equal(breeze::tuning::detail::SetProperty("test_subj", "ro_val", 1.0F), -ENOTSUP);
	zassert_equal(breeze::tuning::detail::SetProperty("test_subj", "ro_fn", 1.0F), -ENOTSUP);

	// Type mismatch & unknown target
	zassert_equal(breeze::tuning::detail::SetProperty("test_subj", "gain", std::int32_t{1}), -EINVAL);
	zassert_equal(breeze::tuning::detail::GetProperty("missing", "gain", type, val), -ENOENT);
	zassert_equal(breeze::tuning::detail::GetProperty("test_subj", "missing", type, val), -ENOENT);
}

ZTEST(tuning, direct_memory_and_spinlock)
{
	zassert_true(EnsureRegistered(), "registration failed");

	breeze::models::PropertyType type{};
	breeze::tuning::detail::PropertyValue val{};

	zassert_equal(breeze::tuning::detail::GetProperty("test_direct", "fval", type, val), 0);
	zassert_equal(type, breeze::models::PropertyType::F32);
	zassert_equal(std::get<float>(val), 1.25F);

	zassert_equal(breeze::tuning::detail::SetProperty("test_direct", "fval", 8.5F), 0);
	zassert_equal(directFloat, 8.5F);

	zassert_equal(breeze::tuning::detail::GetProperty("test_direct", "cval", type, val), 0);
	zassert_equal(std::get<std::int32_t>(val), 77);
	zassert_equal(breeze::tuning::detail::SetProperty("test_direct", "cval", std::int32_t{1}), -ENOTSUP);

	zassert_equal(
	    breeze::tuning::detail::SetProperty("test_direct", "mode", static_cast<std::uint8_t>(TestMode::On)), 0
	);
	zassert_equal(directMode, TestMode::On);

	breeze::tuning::detail::ResolvedTarget target{};
	zassert_equal(breeze::tuning::detail::ResolveTarget("test_direct.fval", target), 0);
	float sampled = 0.0F;
	zassert_true(breeze::tuning::detail::ReadAsFloat(target, sampled));
	zassert_equal(sampled, 8.5F);
}

ZTEST(tuning, resolve_target_and_read_as_float)
{
	zassert_true(EnsureRegistered(), "registration failed");

	breeze::tuning::detail::ResolvedTarget target{};
	zassert_equal(breeze::tuning::detail::ResolveTarget("test_subj.ro_fn", target), 0);

	subject.Gain = 3.0F;
	float f = 0.0F;
	zassert_true(breeze::tuning::detail::ReadAsFloat(target, f));
	zassert_equal(f, 6.0F);

	zassert_equal(breeze::tuning::detail::ResolveTarget("bad_format", target), -EINVAL);
	zassert_equal(breeze::tuning::detail::ResolveTarget("test_subj.none", target), -ENOENT);
}

ZTEST(tuning, encode_justfloat_frame)
{
	const std::array<float, 2> channels = {1.0F, -2.5F};
	std::array<std::uint8_t, 16> bytes{};
	const std::size_t written = breeze::tuning::detail::EncodeJustFloat(channels, bytes);

	zassert_equal(written, 12U, "2 floats + 4-byte tail must be 12 bytes");
	float decoded0 = 0.0F;
	float decoded1 = 0.0F;
	std::memcpy(&decoded0, bytes.data(), sizeof(float));
	std::memcpy(&decoded1, bytes.data() + 4, sizeof(float));
	zassert_equal(decoded0, 1.0F);
	zassert_equal(decoded1, -2.5F);

	// JustFloat tail: 0x00, 0x00, 0x80, 0x7F
	zassert_equal(bytes[8], 0x00U);
	zassert_equal(bytes[9], 0x00U);
	zassert_equal(bytes[10], 0x80U);
	zassert_equal(bytes[11], 0x7FU);
}

ZTEST(tuning, inspect_channel_slots)
{
	zassert_true(EnsureRegistered(), "registration failed");

	zassert_equal(breeze::tuning::detail::BindInspectChannel(0, "test_subj.gain"), 0);
	zassert_equal(breeze::tuning::detail::BindInspectChannel(2, "test_direct.fval"), 0);
	zassert_equal(
	    breeze::tuning::detail::BindInspectChannel(CONFIG_BREEZE_MODULE_TUNING_VOFA_MAX_CHANNELS, "test_subj.gain"),
	    -EINVAL
	);
	zassert_equal(breeze::tuning::detail::BindInspectChannel(1, "test_subj.missing"), -ENOENT);
	zassert_equal(breeze::tuning::detail::UnbindInspectChannel(0), 0);
	zassert_equal(breeze::tuning::detail::UnbindInspectChannel(CONFIG_BREEZE_MODULE_TUNING_VOFA_MAX_CHANNELS), -EINVAL);
	breeze::tuning::detail::ClearInspectChannels();
}

ZTEST(tuning, index_based_access)
{
	zassert_true(EnsureRegistered(), "registration failed");
	zassert_true(breeze::tuning::detail::GetInstanceCount() >= 2U);

	breeze::models::InstanceDescriptor inst{};
	zassert_true(breeze::tuning::detail::GetInstanceById(0, inst));
	zassert_equal(std::strcmp(inst.Name, "test_subj"), 0);
	zassert_false(breeze::tuning::detail::GetInstanceById(999, inst));

	breeze::models::PropertyType type{};
	breeze::tuning::detail::PropertyValue val{};
	zassert_equal(breeze::tuning::detail::GetPropertyById(0, 0, type, val), 0);
	zassert_equal(type, breeze::models::PropertyType::F32);

	zassert_equal(breeze::tuning::detail::SetPropertyById(0, 0, 5.25F), 0);
	zassert_equal(subject.Gain, 5.25F);

	// Read-only property index 5 ("ro_val") must return -EACCES
	zassert_equal(breeze::tuning::detail::SetPropertyById(0, 5, 1.0F), -EACCES);
	// Type mismatch
	zassert_equal(breeze::tuning::detail::SetPropertyById(0, 0, std::int32_t{1}), -EINVAL);
	// Out of range
	zassert_equal(breeze::tuning::detail::GetPropertyById(0, 999, type, val), -ENOENT);
}

#ifdef CONFIG_BREEZE_MODULE_TUNING_PROTO
ZTEST(tuning, frame_codec_and_resync)
{
	const std::array<std::uint8_t, 5> payloadA = {0x08, 0x01, 0x12, 0x02, 0xAA};
	const std::array<std::uint8_t, 2> payloadB = {0x52, 0x50}; // contains SOF bytes inside payload
	std::array<std::uint8_t, 32> frameA{};
	std::array<std::uint8_t, 32> frameB{};

	const std::size_t lenA = breeze::tuning::detail::EncodeFrame(payloadA, frameA);
	const std::size_t lenB = breeze::tuning::detail::EncodeFrame(payloadB, frameB);
	zassert_equal(lenA, payloadA.size() + breeze::tuning::detail::FRAME_OVERHEAD_SIZE);
	zassert_equal(lenB, payloadB.size() + breeze::tuning::detail::FRAME_OVERHEAD_SIZE);

	std::array<std::uint8_t, 16> rxBuf{};
	breeze::tuning::detail::FrameDecoder decoder(rxBuf);

	// Leading garbage including stray SOF0
	zassert_false(decoder.PushByte(0x00));
	zassert_false(decoder.PushByte(0x52));
	zassert_false(decoder.PushByte(0x52));

	// Feed frameA
	bool gotA = false;
	for (std::size_t i = 0; i < lenA; ++i)
	{
		if (decoder.PushByte(frameA[i]))
		{
			gotA = true;
			zassert_equal(decoder.Payload().size(), payloadA.size());
			zassert_mem_equal(decoder.Payload().data(), payloadA.data(), payloadA.size());
		}
	}
	zassert_true(gotA);

	// Corrupt CRC of frameB and verify error count + recovery on next valid frameB
	std::array<std::uint8_t, 32> badFrameB = frameB;
	badFrameB[lenB - 1] ^= 0xFFU;
	for (std::size_t i = 0; i < lenB; ++i)
	{
		zassert_false(decoder.PushByte(badFrameB[i]));
	}
	zassert_equal(decoder.CrcErrorCount(), 1U);

	bool gotB = false;
	for (std::size_t i = 0; i < lenB; ++i)
	{
		if (decoder.PushByte(frameB[i]))
		{
			gotB = true;
			zassert_equal(decoder.Payload().size(), payloadB.size());
			zassert_mem_equal(decoder.Payload().data(), payloadB.data(), payloadB.size());
		}
	}
	zassert_true(gotB);

	// Oversized length must be rejected
	zassert_false(decoder.PushByte(breeze::tuning::detail::FRAME_SOF0));
	zassert_false(decoder.PushByte(breeze::tuning::detail::FRAME_SOF1));
	zassert_false(decoder.PushByte(0xFF));
	zassert_false(decoder.PushByte(0x00));
	zassert_equal(decoder.LengthErrorCount(), 1U);
}
#endif

ZTEST_SUITE(tuning, NULL, NULL, NULL, NULL, NULL);

// NOLINTEND(readability-magic-numbers)
