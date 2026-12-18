// license:BSD-3-Clause
// copyright-holders:superctr
#ifndef MAME_KORG_KORG_MUTE_H
#define MAME_KORG_KORG_MUTE_H

#pragma once

class korg_mute_device : public device_t, public device_sound_interface
{
public:
	korg_mute_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock = 0);

	// resistor and capacitor at the gates, supplies of the driver, volts at the switch for full scale
	void set_circuit(double resistance, double capacitance, double low, double high, double scale)
	{
		m_time_constant = resistance * capacitance;
		m_low = low;
		m_high = high;
		m_scale = scale;
	}

	// the coupling capacitors before and after the switch, each with the resistance it works into
	void set_coupling(double resistance_in, double capacitance_in, double resistance_out, double capacitance_out)
	{
		m_coupling[0] = resistance_in * capacitance_in;
		m_coupling[1] = resistance_out * capacitance_out;
	}

	void mute_w(int state);

protected:
	virtual void device_start() override ATTR_COLD;

	virtual void sound_stream_update(sound_stream &stream) override;

private:
	static constexpr unsigned CHANNELS = 4;

	static double pass(double input, double limit);

	sound_stream *m_stream;

	double m_time_constant;
	double m_low;
	double m_high;
	double m_scale;
	double m_coupling[2];

	double m_gate;
	double m_charge[2][CHANNELS];
	u8 m_mute;
};

DECLARE_DEVICE_TYPE(KORG_MUTE, korg_mute_device)

#endif // MAME_KORG_KORG_MUTE_H
