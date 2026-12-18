// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    Korg output mute and coupling

    A series JFET (2SK433, 2SK381) for each of four outputs, all gates
    driven through diodes from one RC network
    Used in: Korg M1, M1R, 01/W, 01R/W, 03R/W

    TODO:
    - JFET parameters are typical values

***************************************************************************/

#include "emu.h"
#include "korg_mute.h"

#include <algorithm>

DEFINE_DEVICE_TYPE(KORG_MUTE, korg_mute_device, "korg_mute", "Korg Output Mute")

korg_mute_device::korg_mute_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, KORG_MUTE, tag, owner, clock)
	, device_sound_interface(mconfig, *this)
	, m_stream(nullptr)
	, m_time_constant(0.0)
	, m_low(-12.0)
	, m_high(5.0)
	, m_scale(1.0)
	, m_coupling{ 1.0, 1.0 }
	, m_gate(0.0)
	, m_mute(1)
{
}

void korg_mute_device::device_start()
{
	m_stream = stream_alloc(CHANNELS, CHANNELS, SAMPLE_RATE_OUTPUT_ADAPTIVE);
	m_gate = m_low;
	for (auto &stage : m_charge)
		std::fill(std::begin(stage), std::end(stage), 0.0);

	save_item(NAME(m_gate));
	save_item(NAME(m_charge));
	save_item(NAME(m_mute));
}

void korg_mute_device::mute_w(int state)
{
	m_stream->update();
	m_mute = state ? 1 : 0;
}

double korg_mute_device::pass(double input, double limit)
{
	static constexpr double PINCH_OFF = 1.0;
	static constexpr double BETA = 30.0; // of the JFET, times the 10K load

	if (limit >= std::max(input, 0.0) + PINCH_OFF)
		return input;

	const double over = limit - input;
	if (limit <= 0.0)
	{
		if (over <= 0.0)
			return 0.0;
		const double saturated = -BETA * over * over;
		if (saturated >= limit)
			return saturated;
	}

	const double b = 2.0 * BETA * limit + 1.0;
	const double channel = std::max(over, 0.0);
	const double root = b * b - 4.0 * BETA * BETA * (limit * limit - channel * channel);
	const double output = (b - sqrt(std::max(root, 0.0))) / (2.0 * BETA);
	return (input < 0.0) ? std::clamp(output, input, 0.0) : std::clamp(output, 0.0, input);
}

void korg_mute_device::sound_stream_update(sound_stream &stream)
{
	static constexpr double THRESHOLD = 1.6; // diode and pinch-off

	const double target = m_mute ? m_low : m_high;
	const double decay = exp(-1.0 / (m_time_constant * stream.sample_rate()));
	const double in = 1.0 - exp(-1.0 / (m_coupling[0] * stream.sample_rate()));
	const double out = 1.0 - exp(-1.0 / (m_coupling[1] * stream.sample_rate()));

	for (int sample = 0; sample < stream.samples(); sample++)
	{
		m_gate = target + (m_gate - target) * decay;
		for (unsigned channel = 0; channel < CHANNELS; channel++)
		{
			const double input = stream.get(channel, sample) * m_scale - m_charge[0][channel];
			m_charge[0][channel] += input * in;
			const double output = pass(input, m_gate + THRESHOLD) - m_charge[1][channel];
			m_charge[1][channel] += output * out;
			stream.put(channel, sample, -output / m_scale);
		}
	}
}
