// license:BSD-3-Clause
// copyright-holders:R. Belmont, O. Galibert
/**************************************************************************************************

    L7A1045 L6028 DSP-A (called just "L6028" on the Akai schematics)
    (QFP120 package)
    Emulation by R. Belmont and O. Galibert
    Thanks to Happy for invaluable reverse-engineering assistance.
    Thanks to dariuszchynek for master level and delay information.
    Thanks also to original authors David Haywood, Angelo Salese, and ElSemi.

    This is the audio chip used in the following:
    * SNK Hyper NeoGeo 64 (arcade platform)
    * AKAI MPC2000 Classic (sampler/synth)
    * AKAI MPC2000XL (sampler/synth)
    * AKAI MPC3000 (sampler/synth)
    * AKAI S2000 (rack mount sampler)
    * AKAI S3000 / CD3000 (rack mount samplers)
    * AKAI S3000XL / CD3000XL (rack mount samplers)
    * AKAI S3200 (rack mount sampler)

    Paired with an NEC V53 CPU in all cases.

    The chip has a total of 10 unique outputs, 8 individual outputs and a stereo pair.  Each voice
    can be sent to an individual output, the stereo pair, or both.

    Companion chips include
    L7A0906 L6029 DFL - "second digital filter"
    L7A1414 L6038 DFX - digital multi-effects processor (S3200, optional add-on for S2000 and S3000)

    The chip uses 8-point windowed sinc interpolation (up from 4 on the S1000).  A good read about
    how that works is at https://www.dsprelated.com/freebooks/pasp/Windowed_Sinc_Interpolation.html

    The DSP takes 16 bytes of space (8 16-bit words) in the CPU memory map
    0  ---- rrrr ---v vvvv
        v = voice (0-31)
        r = register in the channel

    1  xxxx xxxx xxxx xxxx
    2  xxxx xxxx xxxx xxxx
    3  xxxx xxxx xxxx xxxx
        Currently selected voice register contents (see below)

    4  ---- ---k -?dp swww
        k = key on the armed voices (register 0 flag bit 0)
        d = DMA start
        w, s = the DMA moves (w + 1) * (s + 1) words a sample; the DMA voice's
               address steps by its pitch, keeping the first word at each address
        p = with s, voices 0 and 16 take alternate words (stereo recording)
        V53 writes 0x004f here to cause a DMA request,
        which will then send the key on command to this register.

    5  ---- ---- ---? vvvv
        v = master level for the stereo pair and all individual outputs.
        MPC2000 OS 1.72 and MPC2000XL display 0 as mute and 1-15 as -72 to
        +12 dB in 6 dB steps (13 = 0 dB).  The S2000 and S3000/CD3000 family
        use 9-15 for -18 to +18 dB (12 = 0 dB).  MPC3000 initializes it to
        14 and the Vailixi OS switches between 0 and 14 to mute/unmute.

        Bit 4 may select the ROM sample format. All seven HNG64 sound
        programs set it for commands f100-f10f (e.g. buriki at bff9)
        and use 8-bit non-linear ROM samples. S3000XL and CD3000XL
        leave it clear when playing 16-bit linear PCM from FlashROM.
        Both use s = 1 in voice register 0. Needs hardware verification.

    6  ---- ---- ---- ----
        Performs an atomic update where all 48 bits of the current voice's
        current register are zeroed all at once.  (Are they zeroed or are 3
        copies of what's written here put into them?)
        HNG64 and the S3000 silence a voice with this on register 3 before reusing it.


    Voice register format (thanks to Happy for reverse-engineering assistance):
       offset 2           offset 1           offset 0
       fedcba9876543210 | fedcba9876543210 | fedcba9876543210

    0  ffffffffssssaaaa   aaaaaaaaaaaaaaaa   aaaa------------
        f = flags.  Bit 0 arms the voice for the next key-on; the S3000 OSes set it
            for every voice they key on and clear it when moving a sounding voice.
        s = 0 for RAM address space, 1 for ROM address space
        a = sample start address (24 bits, in samples)

        For DMA, this is set to the DMA start address on channel 0
        and it's expected to increment for each word transferred.
        S3000XL OS 2.00 also uses s = 1 for 16-bit FlashROM DMA (at 26198).

    1  ffffffff----aaaa   aaaaaaaaaaaaaaaa   rrrrrrrrrrrrrrrr
        f = flags.  0 for loop encoded by distance from sample end, 1 for loop encoded as an absolute address (see register 2)
        a = sample end address, bits 23-4
        r = sample rate in 4.12 fixed point relative to 44100 Hz (0x1000 = 44100 Hz)

        For DMA, this register on channel 0 appears to be an inverted address mask?
        Given a DMA of 0x1000 words, this is typically set to 0xfffff1000.

    If the flags field of register 1 is 0, register 2 is encoded like this:
    2  ----------------   mmmmmmmmmmmmmmmm   bbbbbbbbbbbbbbbb
        b = loop length, signed.  Loop start = sample end - loop length.
        m = 2's complement negative of the loop length multiplier, in the same
            signed 4.12 fixed point format as the sample rate.
            A multiplier of 0x1000 means b is exactly the loop length, whereas
            a multiplier of 0x0800 means b is double the loop length so you must
            divide it by 2 to get the actual loop length.

    If the flags field of register 1 is 1, register 2 is encoded like this:
    2  ----------------   aaaaaaaaaaaaaaaa   aaaa--------AAAA
        a = loop start address, bits 19-0
        A = loop start address, bits 23-20

    3  ----------------   --vvvvvvvvvvvvvv   ----------------
        v = current volume envelope level, at half the scale of the target in register 4

    4  ----------------   vvvvvvvvvvvvvvvv   rrrrrrrrrrrrrrrr
        v = volume envelope target value; bit 15 set selects a linear step
            of r/8 a sample (MPC3000), clear a rise of r*r/2^14 a sample and
            a fall of level*r/2^20 a sample (S3000)
        r = volume envelope rate, signed (positive rises)

    5  ----------------   --cccccccccccccc   ----------------
        c = current lowpass filter cutoff frequency, at half the scale of the target in register 6

    6  ----------------   fcccccccccccRRRR   rrrrrrrrrrrrrrrr
        f = a flag, not part of the cutoff; the S3000 OS sets it on filter 2's voices
            and alone on the effect returns
        c = filter cutoff frequency target bits 14-4
        R = filter resonance (4 bits, 0 = 1.0, 0xf = 0.0)
        r = filter cutoff glide rate, signed (positive rises), cutoff*r/2^19 a sample

    7  ----------------   vvvvvvvvvvvvdddd   llllllllrrrrrrrr left/right volume
        d = routing destination
            0xf sends to the delay. S3000 OS 2.00 multiplies the level by
            -330 and masks off the bottom four bits (at 2546a).
            0-7 sends to one of the individual outputs as follows:
            5, 1, 4, 0, 7, 3, 6, 2 maps to outputs 0-7 in order.
        l = left volume (8 bit, 0-255)
        r = right volume (8 bit, 0-255)
        v = signed 12-bit send level; its magnitude for the individual outputs

    8  ----------------   ----------------   ---------------- (written as an atomic update)

    9  ----------------   ----------------   ---------------- (written as an atomic update)

    a  ----------------   aaaaaaaaaaaaaaaa   vvvvvvvvvvvvvvdd
        Slot 0 reads back the delay position. Slots 1-31 are delay taps.
        a is a relative address in the first 0x10000 words of sample RAM
        v is a signed 14-bit coefficient
        d is destination, 00 left channel, 01 right channel, 10 unknown, 11 feedback to delay buffer

        MPC3000 OS 3.16 (M3K316.SYS at 1fb4b) uses slots 1-9 in groups of
        three (left, right, feedback) with address ffff - floor(ms * 44.1).
        HNG64 uses slots 1-10 for feedback, 12-21 for left and 22-31 for
        right. The sams64 sound program multiplies signed levels by 655
        at e2ab and writes 1 - delay in samples at e2d3.

        All seven HNG64 sound programs use destination 2 during initialization
        (sams64 at d5a6). They write 7ffe at offset ffff to slots 31 down to 1,
        then replace all taps before sending audio to the delay. The normal
        tap writers translate table value 2 to destination 3 for feedback
        (sams64 at e2b9, S3000 OS 2.00 at 1fca2).

    TODO:
    - Verify delay timing, gain, clipping and the function of destination 2 on hardware.
    - Verify interpolation coefficients, precision, and start/loop padding against hardware.
    - Verify the envelope curves and the unknown flags in registers 4 and 6 against hardware.

    Delay effect notes from the S3000's editor page.
    These are the register A slots used by this firmware.
    1 & 2 are the first stage volume and routing
    5 is first stage feedback amount
    12 & 13 are the second stage volume and routing
    16 is second stage feedback amount
    18 & 19 are the third stage volume and routing
    20 & 21 are the final output volume and routing
    22 is third stage feedback amount

**************************************************************************************************/

#include "emu.h"
#include "l7a1045_l6028_dsp_a.h"
#include "debugger.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <utility>

#define LOG_REGISTERS           (1U << 1)
#define LOG_READBACK_POSITION   (1U << 2)
#define LOG_READBACK_VOL        (1U << 3)
#define LOG_READBACK_FILTER     (1U << 4)
#define LOG_KEYON               (1U << 5)
#define LOG_DMA                 (1U << 6)

#define VERBOSE (0)

#define LOG_OUTPUT_FUNC osd_printf_info
#include "logmacro.h"

enum
{
	L6028_Start = 0,
	L6028_End,
	L6028_Loop_Start,
	L6028_Volume_Env,
	L6028_Volume_Env_Target,
	L6028_Filter_Env,
	L6028_Filter_Env_Target,
	L6028_Mixer_Params,
	L6028_Delay = 0x0a
};

static constexpr int CONTROL_STEREO         = 3;
static constexpr int CONTROL_PAIR           = 4;
static constexpr int CONTROL_DMA_START      = 6;
static constexpr int CONTROL_KEY_ON         = 8;

DEFINE_DEVICE_TYPE(L7A1045, l7a1045_sound_device, "l7a1045", "L7A1045 L6028 DSP-A")

// channel mapping is weird
static constexpr int channel_remap[8] = { 3, 1, 7, 5, 2, 0, 6, 4 };

namespace {

// Windowed sinc interpolator.  Coefficients are textbook; they may differ on the
// L6028 but would likely require a decap to recover.
// Tap k is sinc(f-k) * (1 + cos(pi*(f-k)/4))/2, k = -3..4, normalized per phase.
const std::array<std::array<int32_t, 8>, 0x1000> interpolation_coefficients = []
{
	std::array<std::array<int32_t, 8>, 0x1000> result{};
	result[0][3] = 1 << 30;
	for (int phase = 1; phase <= 0x800; phase++)
	{
		std::array<double, 8> weights;
		double total = 0;
		for (int tap = 0; tap < 8; tap++)
		{
			const double x = std::numbers::pi * (double(phase) / 0x1000 - (tap - 3));
			weights[tap] = (std::sin(x) / x) * (1.0 + std::cos(x / 4.0)) / 2.0;
			total += weights[tap];
		}

		int32_t residual = 1 << 30;
		for (int tap = 0; tap < 8; tap++)
		{
			result[phase][tap] = (phase == 0x800 && tap >= 4)
				? result[phase][7 - tap]
				: int32_t(std::lround(weights[tap] * (1 << 30) / total));
			residual -= result[phase][tap];
		}

		if (phase == 0x800)
		{
			result[phase][3] += residual / 2;
			result[phase][4] += residual / 2;
		}
		else
		{
			result[phase][3] += residual;
			for (int tap = 0; tap < 8; tap++)
				result[0x1000 - phase][7 - tap] = result[phase][tap];
		}
	}
	return result;
}();

} // anonymous namespace

l7a1045_sound_device::l7a1045_sound_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock)
	: device_t(mconfig, L7A1045, tag, owner, clock),
	  device_sound_interface(mconfig, *this),
	  device_memory_interface(mconfig, *this),
	  m_drq_handler(*this),
	  m_stream(nullptr),
	  m_key(0),
	  m_armed(0),
	  m_dma_word(0),
	  m_dma_latch(0),
	  m_dma_latched(false),
	  m_control(0),
	  m_dma_timer(nullptr),
	  m_cur_channel(0),
	  m_cur_register(0),
	  m_master_level(0),
	  m_delay_pos(0),
	  m_sample_rate(44100.0),
	  m_regs{},
	  m_mem_config("l6028", ENDIANNESS_LITTLE, 16, 25),
	  m_rom_config("l6028_rom", ENDIANNESS_LITTLE, 16, 25)
{
}

void l7a1045_sound_device::map(address_map &map)
{
	map(0x0000, 0x0001).w(FUNC(l7a1045_sound_device::voice_select_w));
	map(0x0002, 0x0007).rw(FUNC(l7a1045_sound_device::voiceregs_r), FUNC(l7a1045_sound_device::voiceregs_w));
	map(0x0008, 0x0009).rw(FUNC(l7a1045_sound_device::control_r), FUNC(l7a1045_sound_device::control_w));
	map(0x000a, 0x000a).w(FUNC(l7a1045_sound_device::master_level_w));
	map(0x000c, 0x000d).w(FUNC(l7a1045_sound_device::atomic_w));
}

device_memory_interface::space_config_vector l7a1045_sound_device::memory_space_config() const
{
	return space_config_vector
	{
		std::make_pair(AS_DATA, &m_mem_config),
		std::make_pair(AS_IO, &m_rom_config)
	};
}

void l7a1045_sound_device::device_start()
{
	space(AS_DATA).cache(m_cache);
	space(AS_IO).cache(m_rom_cache);

	// Allocate the stream
	m_sample_rate = clock() / 768.0f;
	m_stream = stream_alloc(0, 10, m_sample_rate);

	m_dma_timer = timer_alloc(FUNC(l7a1045_sound_device::dma_timer_callback), this);

	save_item(STRUCT_MEMBER(m_voice, loop_start));
	save_item(STRUCT_MEMBER(m_voice, loop_frac));
	save_item(STRUCT_MEMBER(m_voice, start));
	save_item(STRUCT_MEMBER(m_voice, end));
	save_item(STRUCT_MEMBER(m_voice, step));
	save_item(STRUCT_MEMBER(m_voice, pos));
	save_item(STRUCT_MEMBER(m_voice, frac));
	save_item(STRUCT_MEMBER(m_voice, sample_history));
	save_item(STRUCT_MEMBER(m_voice, history_count));
	save_item(STRUCT_MEMBER(m_voice, l_volume));
	save_item(STRUCT_MEMBER(m_voice, r_volume));
	save_item(STRUCT_MEMBER(m_voice, env_level));
	save_item(STRUCT_MEMBER(m_voice, env_target));
	save_item(STRUCT_MEMBER(m_voice, env_step));
	save_item(STRUCT_MEMBER(m_voice, flt_level));
	save_item(STRUCT_MEMBER(m_voice, flt_target));
	save_item(STRUCT_MEMBER(m_voice, flt_step));
	save_item(STRUCT_MEMBER(m_voice, flt_resonance));
	save_item(STRUCT_MEMBER(m_voice, b));
	save_item(STRUCT_MEMBER(m_voice, l));
	save_item(STRUCT_MEMBER(m_voice, send_dest));
	save_item(STRUCT_MEMBER(m_voice, send_level));
	save_item(STRUCT_MEMBER(m_voice, sample_type));
	save_item(NAME(m_key));
	save_item(NAME(m_armed));
	save_item(NAME(m_dma_word));
	save_item(NAME(m_dma_latch));
	save_item(NAME(m_dma_latched));
	save_item(NAME(m_control));
	save_item(NAME(m_cur_channel));
	save_item(NAME(m_cur_register));
	save_item(NAME(m_master_level));
	save_item(NAME(m_delay_pos));
	save_item(NAME(m_regs));
}

void l7a1045_sound_device::device_reset()
{
	m_key = 0;
	m_armed = 0;
	m_dma_latched = false;
	m_control = 0;
	m_dma_timer->adjust(attotime::never);
	m_drq_handler(CLEAR_LINE);
	m_master_level = 0;
	m_delay_pos = 0;
	std::fill_n(m_regs[L6028_Delay], NUM_VOICES, 0);
	for (auto &voice : m_voice)
	{
		voice.history_count = 0;
	}
}

void l7a1045_sound_device::advance_history(l7a1045_voice &voice, uint32_t address, uint32_t count)
{
	// Record source samples crossed, not the previous output samples.  Only the
	// final three addresses matter even when the pitch skips many source samples.
	if (count >= 3)
	{
		for (int i = 0; i < 3; i++)
		{
			voice.sample_history[i] = address + count - 1 - i;
		}
		voice.history_count = 3;
	}
	else
	{
		for (uint32_t i = 0; i < count; i++)
		{
			voice.sample_history[2] = voice.sample_history[1];
			voice.sample_history[1] = voice.sample_history[0];
			voice.sample_history[0] = address + i;
			voice.history_count = std::min<int>(voice.history_count + 1, 3);
		}
	}
}

int32_t l7a1045_sound_device::read_sample(uint8_t sample_type, uint32_t address)
{
	if (sample_type == 0) // 16-bit linear, little-endian RAM
	{
		return int16_t(m_cache.read_word(address << 1));
	}

	// 12-bit non-linear ROM, encoded into 8 bits.  Expand before interpolation.
	const uint8_t data = m_rom_cache.read_byte(address);
	const int32_t mantissa = (data >> 2) - (BIT(data, 7) ? 0x40 : 0);
	return mantissa * (1 << (4 + 2 * (~data & 3)));
}

int32_t l7a1045_sound_device::interpolated_sample(const l7a1045_voice &voice, uint32_t address, uint32_t frac)
{
	if (voice.sample_type > 1)
	{
		logerror("l7a1045: unknown sample type %d\n", voice.sample_type);
		return 0;
	}

	const int32_t sample = read_sample(voice.sample_type, address);
	if (!frac)
	{
		return sample;
	}

	// loop_start actually holds a length.
	const uint32_t loop_length = voice.loop_start;
	const bool valid_loop = (voice.end > voice.start) && loop_length && (loop_length <= voice.end - voice.start);
	if (address < voice.start || address >= voice.end || (!valid_loop && (voice.end - address <= 4)))
	{
		return sample;
	}

	const auto &coefficients = interpolation_coefficients[frac];
	int64_t result = int64_t(sample) * coefficients[3];
	for (int i = 0; i < voice.history_count; i++)
	{
		result += int64_t(read_sample(voice.sample_type, voice.sample_history[i])) * coefficients[2 - i];
	}

	// Missing history at a restart is zero.  Lookahead follows the logical loop;
	// whether the chip instead reads firmware-supplied guard samples needs testing.
	for (int i = 4; i < 8; i++)
	{
		if (++address == voice.end)
		{
			address = voice.end - loop_length;
		}
		result += int64_t(read_sample(voice.sample_type, address)) * coefficients[i];
	}

	// Round symmetrically, with headroom for sinc overshoot at the filter input.
	return (result < 0) ? -((-result + (int64_t(1) << 29)) >> 30) : ((result + (int64_t(1) << 29)) >> 30);
}

void l7a1045_sound_device::sound_stream_update(sound_stream &stream)
{
	const float gain = m_master_level ? std::ldexp(1.0f / 32768, m_master_level - 13) : 0.0f;
	const uint32_t playing = m_key & ~dma_voices();

	struct delay_tap
	{
		uint16_t offset;
		int16_t level;
		uint8_t dest;
	};
	delay_tap taps[NUM_VOICES - 1];
	int tap_count = 0;

	for (int i = 1; i < NUM_VOICES; i++)
	{
		const uint32_t reg = m_regs[L6028_Delay][i];
		const int16_t level = int16_t(reg & 0xfffc);
		const uint8_t dest = reg & 3;
		if (level && dest != 2)
		{
			taps[tap_count++] = { uint16_t(reg >> 16), level, dest };
		}
	}

	for (int j = 0; j < stream.samples(); j++)
	{
		int64_t delay_input = 0;
		bool delay_active = tap_count != 0;

		for (int i = 0; i < NUM_VOICES; i++)
		{
			if (!BIT(playing, i))
			{
				continue;
			}

			l7a1045_voice *const vptr = &m_voice[i];
			const uint32_t start = vptr->start;
			const uint32_t end = vptr->end;
			uint32_t &pos = vptr->pos;
			uint32_t &frac = vptr->frac;

			const uint32_t previous_address = start + pos;
			const uint32_t advance = frac >> 12;
			pos += advance;
			frac &= 0xfff;

			if ((end > start) && ((start + pos) >= end))
			{
				if (previous_address < end)
				{
					advance_history(*vptr, previous_address, end - previous_address);
				}
				else
				{
					vptr->history_count = 0;
				}

				const uint32_t length = end - start;
				if (vptr->loop_start)
				{
					// the overshoot past the loop end is kept so loops stay in tune; it can exceed a very short loop
					const uint32_t loop_frac = (vptr->loop_start < length) ? vptr->loop_frac : 0;
					const uint64_t loop_length = (uint64_t(vptr->loop_start) << 12) | loop_frac;
					const uint64_t overshoot = ((uint64_t(pos - length) << 12) | frac) % loop_length;
					const uint64_t phase = (uint64_t(length) << 12) - loop_length + overshoot;
					pos = phase >> 12;
					frac = phase & 0xfff;

					const uint32_t loop_address = end - vptr->loop_start;
					if ((start + pos) > loop_address)
					{
						advance_history(*vptr, loop_address, start + pos - loop_address);
					}
				}
				else
				{
					pos = length;
				}
			}
			else
			{
				advance_history(*vptr, previous_address, advance);
			}

			const int32_t sample = interpolated_sample(*vptr, start + pos, frac);
			frac += vptr->step;

			{
				const uint32_t target = uint32_t(vptr->env_target & 0x7fff) << 16;
				const uint32_t rate = std::abs(int32_t(vptr->env_step));
				if (BIT(vptr->env_target, 15))
				{
					const uint32_t step = rate << 13;
					if (vptr->env_level < target)
						vptr->env_level = (target - vptr->env_level > step) ? (vptr->env_level + step) : target;
					else
						vptr->env_level = (vptr->env_level - target > step) ? (vptr->env_level - step) : target;
				}
				else if (vptr->env_step > 0 && vptr->env_level < target)
					vptr->env_level = std::min<uint64_t>(target, uint64_t(vptr->env_level) + ((uint64_t(rate) * rate) << 2));
				else if (vptr->env_step < 0 && vptr->env_level > target)
				{
					const uint32_t step = (uint64_t(rate) * (vptr->env_level >> 16)) >> 4;
					vptr->env_level = (vptr->env_level - target > step) ? (vptr->env_level - step) : target;
				}
			}

			{
				const uint32_t target = uint32_t(vptr->flt_target) << 16;
				const uint32_t step = (uint64_t(std::abs(int32_t(vptr->flt_step))) * (vptr->flt_level >> 16)) >> 3;
				if (vptr->flt_step < 0 && vptr->flt_level > target)
					vptr->flt_level = (vptr->flt_level - target > step) ? (vptr->flt_level - step) : target;
				else if (vptr->flt_step > 0 && vptr->flt_level < target)
					vptr->flt_level = std::min<uint64_t>(target, uint64_t(vptr->flt_level) + step);
			}

			// low pass filter processing using a chamberlin configuration
			// q is 0..1 where 1 is normal and 0 is self-resonating
			// k is 0..2 where 2 is nyquist (2 * sin(pi * fc/fs))
			//    B(0) = L(0) = 0
			//    H' = x0 - L - B  (highpass)
			//    B' = B + k * H'  (bandpass)
			//    L' = L + k * B'  (lowpass)
			//    y0 = L'
			// (fwiw, if you want notch it's H' + L)

			const int64_t h = int64_t(sample) - vptr->l - vptr->b + ((int64_t(vptr->flt_resonance) * vptr->b) >> 4);
			const int32_t flt_freq = vptr->flt_level >> 16;
			vptr->b += (flt_freq * h) >> 15;
			vptr->l += (int64_t(flt_freq) * vptr->b) >> 15;

			const int64_t fout = int64_t(vptr->l) * int64_t(vptr->env_level >> 16);
			stream.add(L6028_LEFT, j, ((fout * vptr->l_volume) >> 24) * gain);
			stream.add(L6028_RIGHT, j, ((fout * vptr->r_volume) >> 24) * gain);

			if (vptr->send_level)
			{
				if (vptr->send_dest == 0xf)
				{
					delay_input += (fout * vptr->send_level) >> 12;
					delay_active = true;
				}
				else if (vptr->send_dest < 8)
				{
					stream.add(L6028_OUT0 + channel_remap[vptr->send_dest], j, ((fout * std::abs(vptr->send_level)) >> 27) * gain);
				}
			}
		}

		if (delay_active)
		{
			// SNK encodes an N-sample delay as 1-N, including feedback
			// taps at 0000, ffff and fffe (the last three samples).
			int64_t mix[4] = { 0, 0, 0, delay_input };

			for (int i = 0; i < tap_count; i++)
			{
				const delay_tap &tap = taps[i];
				const uint16_t address = m_delay_pos + tap.offset - 1;
				mix[tap.dest] += int16_t(m_cache.read_word(address << 1)) * tap.level;
			}

			// feedback is before the master level; truncation towards zero lets the tails die away
			const int16_t sample = std::clamp<int64_t>(mix[3] / 32768, -32768, 32767);
			m_cache.write_word(m_delay_pos << 1, sample);
			stream.add(L6028_LEFT, j, mix[0] * (gain / 32768));
			stream.add(L6028_RIGHT, j, mix[1] * (gain / 32768));
		}

		m_delay_pos++;
	}
}

void l7a1045_sound_device::voice_select_w(offs_t offset, uint16_t data, uint16_t mem_mask)
{
	// ---- rrrr 000c cccc
	// r = register
	// c = channel

	m_stream->update();

	if (ACCESSING_BITS_0_7)
	{
		m_cur_channel = data;
		if (m_cur_channel & 0xe0)
		{
			logerror("%s l7a1045_sound_select_w unknown channel %01x\n", machine().describe_context(), m_cur_channel & 0xff);
		}
		m_cur_channel &= 0x1f;
	}

	if (ACCESSING_BITS_8_15)
	{
		m_cur_register = (data >> 8);
		if (m_cur_register > 0x0a)
		{
			logerror("%s l7a1045_sound_select_w unknown register %01x\n", machine().describe_context(), m_cur_register & 0xff);
		}
		m_cur_register &= 0x0f;
	}
}

uint16_t l7a1045_sound_device::voiceregs_r(offs_t offset)
{
	const l7a1045_voice *vptr = &m_voice[m_cur_channel];

	m_stream->update();

	// substitute the current voice status if necessary
	uint64_t value = m_regs[m_cur_register][m_cur_channel];
	switch (m_cur_register)
	{
	case L6028_Start:
	{
		const uint32_t current_addr = vptr->start + vptr->pos;

		// Reads back the current playback position in the original register 0 format.
		// (roadedge at 0x9DA0)
		value &= 0xfff0'0000'0000;
		value |= (uint64_t(current_addr) << 12);
		value |= vptr->frac & 0x0fff;

		LOGMASKED(LOG_READBACK_POSITION, "ch %d cur pos %08x final %012llx (%s)\n", m_cur_channel, current_addr, value, machine().describe_context());
	}
	break;

	case L6028_Volume_Env:
		value &= 0xffff'0000'ffff;
		value |= uint64_t(vptr->env_level >> 17) << 16;
		LOGMASKED(LOG_READBACK_VOL, "ch %d read env vol %x => %012llx (%s)\n", m_cur_channel, vptr->env_level >> 17, value, machine().describe_context());
		break;

	case L6028_Filter_Env:
		value &= 0xffff'0000'ffff;
		value |= uint64_t(vptr->flt_level >> 17) << 16;
		LOGMASKED(LOG_READBACK_FILTER, "ch %d read filter cutoff %x => %012llx\n", m_cur_channel, vptr->flt_level >> 17, value);
		break;

	case L6028_Delay:
		// S3000 OS 2.00 reads slot 0 like a playback position at 2a3c0.
		if (!m_cur_channel)
		{
			value = uint64_t(m_delay_pos) << 12;
		}
		break;
	}

	return (value >> (offset * 16)) & 0xffff;
}

void l7a1045_sound_device::voiceregs_w(offs_t offset, uint16_t data)
{
	l7a1045_voice* const vptr = &m_voice[m_cur_channel];
	const uint64_t offset_mask[3] = { 0xffff'ffff'0000ULL, 0xffff'0000'ffffULL, 0x0000'ffff'ffffULL };

	m_stream->update();

	m_regs[m_cur_register][m_cur_channel] &= offset_mask[offset];
	m_regs[m_cur_register][m_cur_channel] |= (uint64_t(data) << (offset * 16));

	LOGMASKED(LOG_REGISTERS, "ch %d reg %x: write %04x offset %d = %012llx\n", m_cur_channel, m_cur_register, data, offset, m_regs[m_cur_register][m_cur_channel]);

	decode_register(m_cur_channel, m_cur_register);

	switch (m_cur_register)
	{
		case L6028_Start:
			// clear the pos on start writes (required for DMA tests on MPC3000, and HNG64 likes to leave voices keyed on and just write new parameters)
			vptr->pos = 0;
			vptr->frac = 0;
			vptr->history_count = 0;
			// clear the filter state too
			vptr->l = vptr->b = 0;

			if (offset == 2)
			{
				m_regs[L6028_Loop_Start][m_cur_channel] = 0;
				if (BIT(data, 8))
					m_armed |= 1 << m_cur_channel;
				else
					m_armed &= ~(1 << m_cur_channel);
			}
			break;

		case L6028_End:
			if (offset == 2)
			{
				recalc_loop_start(m_cur_channel);
			}
			break;

		case L6028_Volume_Env:
			// MPC3000 writes timed 0 to offset 0 to silence
			if (offset == 0 && data == 0)
			{
				m_key &= ~(1 << m_cur_channel);
			}
			break;
	}
}

void l7a1045_sound_device::decode_register(int channel, int reg)
{
	l7a1045_voice* const vptr = &m_voice[channel];

	switch (reg)
	{
		// sample start address
		case L6028_Start:
			vptr->start = (m_regs[L6028_Start][channel] >> 12) & 0x00ff'ffff;
			vptr->sample_type = (m_regs[L6028_Start][channel] >> 36) & 0xf;
			break;

		// loop end address and pitch step
		case L6028_End:
			vptr->end = (m_regs[L6028_End][channel] >> 12) & 0x00ff'fff0;
			vptr->step = m_regs[L6028_End][channel] & 0xffff;
			break;

		// loop start
		case L6028_Loop_Start:
			recalc_loop_start(channel);
			break;

		// current envelope volume
		case L6028_Volume_Env:
			vptr->env_level = uint32_t((m_regs[L6028_Volume_Env][channel] >> 16) & 0x3fff) << 17;
			break;

		// envelope target volumes plus step rate
		case L6028_Volume_Env_Target:
			vptr->env_target = (m_regs[L6028_Volume_Env_Target][channel] & 0xffff'0000) >> 16;
			vptr->env_step = m_regs[L6028_Volume_Env_Target][channel] & 0xffff;
			break;

		// reg 5 = current lowpass cutoff frequency
		case L6028_Filter_Env:
			vptr->flt_level = uint32_t((m_regs[L6028_Filter_Env][channel] >> 16) & 0x3fff) << 17;
			break;

		// reg 6 = lowpass cutoff target, resonance, and step rate
		case L6028_Filter_Env_Target:
			vptr->flt_target = (m_regs[L6028_Filter_Env_Target][channel] & 0x7ff0'0000) >> 16;
			vptr->flt_resonance = (m_regs[L6028_Filter_Env_Target][channel] & 0x000f'0000) >> 16;
			vptr->flt_step = m_regs[L6028_Filter_Env_Target][channel] & 0xffff;
			break;

		// voice main volume plus effects routing
		case L6028_Mixer_Params:
			vptr->r_volume = (m_regs[L6028_Mixer_Params][channel] & 0xff);
			vptr->l_volume = (m_regs[L6028_Mixer_Params][channel] >> 8) & 0xff;
			vptr->send_dest = (m_regs[L6028_Mixer_Params][channel] >> 16) & 0xf;
			vptr->send_level = util::sext(m_regs[L6028_Mixer_Params][channel] >> 20, 12);
			break;
	}
}

void l7a1045_sound_device::recalc_loop_start(int channel)
{
	l7a1045_voice *vptr = &m_voice[channel];
	if (BIT(m_regs[L6028_End][channel], 8 + 32))
	{
		const uint32_t length = vptr->end - vptr->start;

		vptr->loop_start = (m_regs[L6028_Loop_Start][channel] & 0xffff'f000) >> 12;
		vptr->loop_start |= (m_regs[L6028_Loop_Start][channel] & 0x000f) << 20;

		vptr->loop_start = vptr->end - vptr->loop_start;
		vptr->loop_frac = 0;
		if (vptr->loop_start > length)
		{
			vptr->loop_start = length;
		}
	}
	else
	{
		const int32_t multiplier = -int32_t(int16_t(m_regs[L6028_Loop_Start][channel] >> 16));
		const int32_t base = int16_t(m_regs[L6028_Loop_Start][channel]);
		const uint32_t length = std::max(base * multiplier, 0);
		vptr->loop_start = length >> 12;
		vptr->loop_frac = length & 0xfff;
	}
}

uint16_t l7a1045_sound_device::control_r()
{
	// the S3000 OSes start the tuning tone by echoing this register after writing 0 to it
	return BIT(m_control, CONTROL_DMA_START) ? m_control : (m_control | (1 << CONTROL_KEY_ON));
}
// bits 0-2 = DMA words a sample, less one
// bit 3 = doubles the DMA words a sample
// bit 4 = with bit 3, voices 0 and 16 take alternate DMA words
// bit 5 = DMA direction (0 = write, 1 = read)
// bit 6 = DMA start
// bit 7 = set when DMA complete?
// bit 8 = key on the armed voices
// bit 15 = busy flag (possibly DMA specifically?)
void l7a1045_sound_device::control_w(uint16_t data)
{
	m_stream->update();

	LOGMASKED(LOG_REGISTERS, "%s: %04x to control (ch %d)\n", tag(), data, m_cur_channel);

	const bool dma_started = !BIT(m_control, CONTROL_DMA_START) && BIT(data, CONTROL_DMA_START);
	m_control = data;

	if (dma_started)
	{
		for (int i = 0; i < NUM_VOICES; i++)
		{
			if (BIT(dma_voices(), i))
			{
				m_voice[i].pos = 0;
				m_voice[i].frac = 0;
			}
		}
	}

	if (BIT(data, CONTROL_KEY_ON))
	{
		const uint32_t started = m_armed;
		m_armed = 0;
		for (int i = 0; i < NUM_VOICES; i++)
		{
			if (BIT(started, i))
			{
				l7a1045_voice &voice = m_voice[i];
				voice.frac = 0;
				voice.pos = 0;
				voice.history_count = 0;
				voice.l = voice.b = 0;
				recalc_loop_start(i);
			}
		}
		m_key |= started;

		l7a1045_voice* const vptr = &m_voice[m_cur_channel];

		LOGMASKED(LOG_KEYON, "ch %d key on start %08x end %08x loop %08x mixer %016llx\n", m_cur_channel, vptr->start, vptr->end, vptr->loop_start, m_regs[L6028_Mixer_Params][m_cur_channel]);
		LOGMASKED(LOG_KEYON, "      raw 0 %012llx 1 %012llx 2 %012llx\n", m_regs[0][m_cur_channel], m_regs[1][m_cur_channel], m_regs[2][m_cur_channel]);
		LOGMASKED(LOG_KEYON, "      raw 3 %012llx 4 %012llx 5 %012llx\n", m_regs[3][m_cur_channel], m_regs[4][m_cur_channel], m_regs[5][m_cur_channel]);
		LOGMASKED(LOG_KEYON, "      raw 6 %012llx 7 %012llx\n", m_regs[6][m_cur_channel], m_regs[7][m_cur_channel]);
	}

	if (BIT(m_control, CONTROL_DMA_START))
	{
		m_dma_word = 0;
		const uint32_t words = ((m_control & 7) + 1) * (BIT(m_control, CONTROL_STEREO) ? 2 : 1);
		const auto time = attotime::from_ticks(768 / words, clock());
		m_dma_timer->adjust(time, 0, time);
	}
	else
	{
		m_dma_latched = false;
		m_dma_timer->adjust(attotime::never);
		m_drq_handler(CLEAR_LINE);
	}
}

void l7a1045_sound_device::master_level_w(uint8_t data)
{
	m_stream->update();
	m_master_level = data & 0x0f;
}

void l7a1045_sound_device::atomic_w(uint16_t data)
{
	LOGMASKED(LOG_REGISTERS, "%s atomic write %04x to reg %x\n", tag(), data, m_cur_register);
	m_stream->update();
	m_regs[m_cur_register][m_cur_channel] = 0;
	decode_register(m_cur_channel, m_cur_register);
}

uint32_t l7a1045_sound_device::dma_voices() const
{
	if (!BIT(m_control, CONTROL_DMA_START))
		return 0;
	return (BIT(m_control, CONTROL_PAIR) && BIT(m_control, CONTROL_STEREO)) ? 0x0001'0001 : 0x0000'0001;
}

l7a1045_sound_device::l7a1045_voice &l7a1045_sound_device::dma_voice()
{
	const bool stereo = BIT(m_control, CONTROL_PAIR) && BIT(m_control, CONTROL_STEREO);
	l7a1045_voice &voice = m_voice[(stereo && BIT(m_dma_word, 0)) ? 16 : 0];
	m_dma_word++;
	return voice;
}

void l7a1045_sound_device::dma_advance(l7a1045_voice &voice)
{
	voice.frac += voice.step;
	voice.pos += voice.frac >> 12;
	voice.frac &= 0x0fff;
	voice.history_count = 0;

	const uint32_t length = voice.end - voice.start;
	if ((voice.end > voice.start) && (voice.pos >= length))
	{
		voice.pos = (voice.loop_start && (voice.loop_start <= length)) ? (length - voice.loop_start) : 0;
	}
}

uint16_t l7a1045_sound_device::dma_r16_cb()
{
	m_stream->update();

	l7a1045_voice &voice = dma_voice();
	const offs_t byteoffs = (voice.start << 1) + (voice.pos << 1);

	m_drq_handler(CLEAR_LINE);

	// DMA shares voice 0's cursor, but obviously is not interpolated
	dma_advance(voice);
	if (voice.sample_type == 1)
	{
		LOGMASKED(LOG_DMA, "%s DMA read ROM @ %08x\n", tag(), byteoffs);
		return m_rom_cache.read_word(byteoffs);
	}

	LOGMASKED(LOG_DMA, "%s DMA read RAM @ %08x\n", tag(), byteoffs);
	return m_cache.read_word(byteoffs);
}

void l7a1045_sound_device::dma_w16_cb(uint16_t data)
{
	m_dma_latch = data;
	m_dma_latched = true;

	m_drq_handler(CLEAR_LINE);
}

void l7a1045_sound_device::dma_commit()
{
	m_stream->update();

	l7a1045_voice &voice = dma_voice();
	const offs_t byteoffs = (voice.start << 1) + (voice.pos << 1);

	if (voice.frac < voice.step)
	{
		if (voice.sample_type == 1)
		{
			m_rom_cache.write_word(byteoffs, m_dma_latch);
			LOGMASKED(LOG_DMA, "%s DMA ROM write %04x to %08x\n", tag(), m_dma_latch, byteoffs);
		}
		else
		{
			m_cache.write_word(byteoffs, m_dma_latch);
			LOGMASKED(LOG_DMA, "%s DMA RAM write %04x to %08x\n", tag(), m_dma_latch, byteoffs);
		}
	}

	dma_advance(voice);
	m_dma_latched = false;
}

TIMER_CALLBACK_MEMBER(l7a1045_sound_device::dma_timer_callback)
{
	if (m_dma_latched)
		dma_commit();

	m_drq_handler(ASSERT_LINE);
}
