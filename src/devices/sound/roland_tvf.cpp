// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    Roland TVF (Fujitsu MB87424A), the JD-800's and JD-990's filter and
    amplifier, thirty-two channels behind the EP.

    TODO:
    - the arithmetic widths and rounding are provisional
    - the key mask, which holds a channel's ramps in giulioz's reading
    - the command's bits 15-5, the four zero pairs, and the readback's layout
    - the readback of the filter states and the ramp steps
    - the summing modes and the bus latch are giulioz's reading, unmeasured here

***************************************************************************/

#include "emu.h"
#include "roland_tvf.h"

#define LOG_REGS  (1U << 1)

#define VERBOSE (0)
#include "logmacro.h"

DEFINE_DEVICE_TYPE(ROLAND_TVF, roland_tvf_device, "roland_tvf", "Roland TVF")

roland_tvf_device::roland_tvf_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, ROLAND_TVF, tag, owner, clock)
	, device_sound_interface(mconfig, *this)
	, m_stream(nullptr)
	, m_readback(0)
{
}

void roland_tvf_device::device_start()
{
	m_stream = stream_alloc(VOICES, VOICES, clock());

	save_item(NAME(m_regs));
	save_item(STRUCT_MEMBER(m_voices, regs));
	for (int i = 0; i < VOICES; i++)
	{
		save_item(NAME(m_voices[i].cutoff.value), i);
		save_item(NAME(m_voices[i].cutoff.start), i);
		save_item(NAME(m_voices[i].cutoff.target), i);
		save_item(NAME(m_voices[i].cutoff.elapsed), i);
		save_item(NAME(m_voices[i].cutoff.rate), i);
		save_item(NAME(m_voices[i].cutoff.shift), i);
		save_item(NAME(m_voices[i].amplitude.value), i);
		save_item(NAME(m_voices[i].amplitude.start), i);
		save_item(NAME(m_voices[i].amplitude.target), i);
		save_item(NAME(m_voices[i].amplitude.elapsed), i);
		save_item(NAME(m_voices[i].amplitude.rate), i);
		save_item(NAME(m_voices[i].amplitude.shift), i);
	}
	save_item(STRUCT_MEMBER(m_voices, low));
	save_item(STRUCT_MEMBER(m_voices, band));
	save_item(NAME(m_result));
	save_item(NAME(m_bus));
	save_item(NAME(m_readback));
}

void roland_tvf_device::device_clock_changed()
{
	m_stream->set_sample_rate(clock());
}

void roland_tvf_device::device_reset()
{
	std::fill(std::begin(m_regs), std::end(m_regs), 0);
	for (voice &v : m_voices)
		v = voice();
	m_result = 0;
	m_bus = 0;
	m_readback = 0;
}

u16 roland_tvf_device::read(offs_t offset)
{
	return BIT(offset, 0) ? u16((m_readback >> 16) & 0xff) : u16(m_readback);
}

void roland_tvf_device::select_w(int word, u16 data)
{
	const voice &v = m_voices[data & (VOICES - 1)];
	if (word < SELECT_CURRENT)
	{
		if (((word >> 1) & 3) == ((READBACK_SELECT >> 1) & 3))
			m_readback = ((v.regs[DAMPING] & 0xff) << 8) | ((v.regs[FLAGS] >> 8) & 0x06) | (u32((v.regs[DAMPING] >> 8) & 0x1f) << 16);
		return;
	}
	switch ((word >> 1) & 7)
	{
	case 0: m_readback = ramp_word(v.cutoff, false); break;
	case 1: m_readback = ramp_word(v.amplitude, false); break;
	case 4: m_readback = ramp_word(v.cutoff, true); break;
	case 5: m_readback = ramp_word(v.amplitude, true); break;
	case 6:
	case 7: m_readback = 0x0fffff; break;
	default: break;
	}
}

void roland_tvf_device::write(offs_t offset, u16 data)
{
	const int word = offset & (WORDS - 1);
	LOGMASKED(LOG_REGS, "%s: word %02X = %04X (voice %d)\n", machine().describe_context(), word, data, m_regs[SELECT] & (VOICES - 1));

	switch (word)
	{
	case VOICES_IN_USE:
	case SUMMING:
		m_stream->update();
		m_regs[word] = data;
		return;

	case KEY_HIGH:
	case KEY_LOW:
	case COMMAND:
		m_regs[word] = data;
		return;

	default:
		m_stream->update();
		if (word >= SELECT)
		{
			m_regs[word] = data;
			select_w(word, data);
			return;
		}
		voice_w(m_regs[SELECT] & (VOICES - 1), word, data);
		return;
	}
}

void roland_tvf_device::voice_w(int n, int word, u16 data)
{
	voice &v = m_voices[n];
	v.regs[word] = data;
	switch (word)
	{
	case READBACK_LOW:
	case READBACK_HIGH:
	case STATE_A:
	case STATE_B:
	case STATE_C:
	case STATE_D:
	case STATE_F:
		v.low = 0;
		v.band = 0;
		break;

	case STATE_E:
		v.low = 0;
		v.band = 0;
		v.amplitude.jump(data);
		break;

	case CUTOFF_INITIAL:
		v.cutoff.jump(data);
		break;

	case CUTOFF:
		if (BIT(data, 15))
			v.cutoff.jump(data & 0x7fff);
		else
			v.cutoff.set(data, m_regs[COMMAND]);
		break;

	case AMPLITUDE:
		if (BIT(data, 15))
			v.amplitude.jump(data & 0x7fff);
		else
			v.amplitude.set(data, m_regs[COMMAND]);
		break;
	}
}


//-------------------------------------------------
//  the channels
//-------------------------------------------------

void roland_tvf_device::ramp::jump(u16 data)
{
	target = value = s32(data) << (COEFFICIENT_FRACTION_BITS - 14);
	rate = 0;
}

void roland_tvf_device::ramp::set(u16 data, u16 command)
{
	static constexpr s32 MANTISSA[4] = { 16, 13, 11, 9 };
	target = s32(data) << (COEFFICIENT_FRACTION_BITS - 14);
	start = value;
	elapsed = 0;
	switch (command & 0x1f)
	{
	case 0x00: rate = 128; shift = 7; break;
	case 0x1f: rate = 1; shift = 11; break;
	default: rate = MANTISSA[command & 3]; shift = 7 + ((command >> 2) & 7); break;
	}
	if (value == target)
		rate = 0;
}

void roland_tvf_device::ramp::advance()
{
	if (rate)
	{
		const s64 progress = s64(++elapsed) * rate;
		if (progress >= (s64(1) << shift))
		{
			value = target;
			rate = 0;
		}
		else
			value = start + s64(target - start) * progress / (s64(1) << shift);
	}
}

void roland_tvf_device::service(voice &v)
{
	v.cutoff.advance();
	v.amplitude.advance();
}

s64 roland_tvf_device::rounded_shift(s64 value, int bits)
{
	const s64 half = s64(1) << (bits - 1);
	return value < 0 ? -((-value + half) >> bits) : (value + half) >> bits;
}

s32 roland_tvf_device::filter(voice &v, s64 sample) const
{
	const s32 f = v.cutoff.value;
	const s32 low = saturate(v.low + rounded_shift(s64(f) * v.band, COEFFICIENT_FRACTION_BITS));
	const s32 high = saturate(sample - low - rounded_shift(s64(v.regs[DAMPING]) * v.band, 12));
	v.low = low;
	v.band = saturate(v.band + rounded_shift(s64(f) * high, COEFFICIENT_FRACTION_BITS));
	switch (mode_of(v))
	{
	case MODE_HPF: return high;
	case MODE_BPF: return v.band;
	default: return low;
	}
}

bool roland_tvf_device::keeps_sum(int n) const
{
	switch (m_regs[SUMMING] & 7)
	{
	case 0: return false;
	case 1: return BIT(n, 0);
	case 2: return n & 3;
	case 3: return n & 7;
	case 4: return n;
	default: return true;
	}
}

bool roland_tvf_device::emits(int n) const
{
	switch (m_regs[SUMMING] & 7)
	{
	case 0: return true;
	case 1: return BIT(n, 0);
	case 2: return (n & 3) == 3;
	case 3: return (n & 7) == 7;
	case 4: return n == VOICES - 1;
	default: return false;
	}
}

void roland_tvf_device::pair(int n, s32 first, s32 second, s32 &out_first, s32 &out_second)
{
	voice &a = m_voices[n];
	voice &b = m_voices[n + 1];
	service(a);
	service(b);

	const s32 previous = m_result;
	const int structure = structure_of(a);
	s32 result_a = 0;
	s32 result_b;
	switch (structure)
	{
	case PAIR_SUM_THEN_FILTERS:
		result_b = amplify(b, filter(b, filter(a, s64(first) + second)));
		break;

	case PAIR_RING_THEN_FILTERS:
	{
		const s64 ring = rounded_shift(8 * s64(amplify(a, first)) * second, SAMPLE_FRACTION_BITS) + (mixes_second(a) ? second : 0);
		result_b = amplify(b, filter(b, filter(a, ring)));
		break;
	}

	case PAIR_FILTERS_THEN_RING:
	{
		const s32 filtered = filter(b, second);
		const s64 ring = rounded_shift(8 * s64(amplify(a, filter(a, first))) * filtered, SAMPLE_FRACTION_BITS) + (mixes_second(a) ? filtered : 0);
		result_b = amplify(b, ring);
		break;
	}

	default:
		result_a = amplify(a, filter(a, first));
		if (keeps_sum(n))
			result_a = saturate(s64(result_a) + previous);
		result_b = amplify(b, filter(b, second));
		break;
	}

	s32 carry;
	if (structure == PAIR_INDEPENDENT)
		carry = keeps_sum(n + 1) ? result_a : 0;
	else
		carry = ((m_regs[SUMMING] & 7) == 0 ? n == 0 : keeps_sum(n)) ? previous : 0;
	result_b = saturate(s64(result_b) + carry);
	m_result = result_b;

	if (structure == PAIR_INDEPENDENT && emits(n))
		m_bus = result_a;
	out_first = m_bus;
	if (emits(n + 1))
		m_bus = result_b;
	out_second = m_bus;
}

void roland_tvf_device::sound_stream_update(sound_stream &stream)
{
	const int last = m_regs[VOICES_IN_USE] & (VOICES - 1);
	for (int i = 0; i < stream.samples(); i++)
	{
		for (int n = 0; n < VOICES; n += 2)
		{
			s32 first = 0, second = 0;
			if (n <= last)
			{
				const s32 input_a = s32(std::clamp(stream.get(n, i), -1.0f, 1.0f) * SAMPLE_ONE);
				const s32 input_b = s32(std::clamp(stream.get(n + 1, i), -1.0f, 1.0f) * SAMPLE_ONE);
				pair(n, input_a, input_b, first, second);
			}
			stream.put_int(n, i, first, SAMPLE_ONE);
			stream.put_int(n + 1, i, second, SAMPLE_ONE);
		}
	}
}
