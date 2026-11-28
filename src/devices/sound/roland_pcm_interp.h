// license:BSD-3-Clause
// copyright-holders:superctr
// thanks-to: giulioz
/***************************************************************************

    Roland sample player interpolation tables, computed from their formulas

    Two generations, each a windowed sinc at 128 phases.

    LP, GP, XP, EP, XV (one table, from the MB87420's mask ROM on)
    - four taps, as three weights on the differences between successive
      samples
    - h(x) = sinc(x / 2) * (0.4668 + 0.4832 * cos(pi * x / 2)
      + 0.05 * cos(pi * x)), |x| < 2
    - taps a0-a3 = h(1 + t), h(t), h(1 - t), h(2 - t), t = p / 128
    - weight[j][p] = floor(4096 * (a[j + 1] + ... + a3)
      / (h(0) + 2 * h(1)))

    SP-IP (MB87423A: S-770, S-750, S-760, SP-700, DJ-70)
    - the same kernel and taps at t = (p + 1) / 128, as three weights
      on each sample's difference from the first
    - weight[j][p] = floor(8191 * a[j + 1] / (a0 + a1 + a2 + a3))
    - measured on an S-760

***************************************************************************/
#ifndef MAME_SOUND_ROLAND_PCM_INTERP_H
#define MAME_SOUND_ROLAND_PCM_INTERP_H

#pragma once

#include <cmath>
#include <numbers>

class roland_pcm_interp
{
public:
	static void gp_weights(s16 (&weight)[3][128])
	{
		const double unity = h(0.0) + 2.0 * h(1.0);
		for (int p = 0; p < 128; p++)
		{
			double a[4];
			taps(p / 128.0, a);
			for (int j = 0; j < 3; j++)
			{
				double sum = 0.0;
				for (int k = j + 1; k < 4; k++)
					sum += a[k];
				weight[j][p] = s16(std::floor(4096.0 * sum / unity));
			}
		}
	}

	static void sp_weights(s16 (&weight)[3][128])
	{
		for (int p = 0; p < 128; p++)
		{
			double a[4];
			taps((p + 1) / 128.0, a);
			const double total = a[0] + a[1] + a[2] + a[3];
			for (int j = 0; j < 3; j++)
				weight[j][p] = s16(std::floor(8191.0 * a[j + 1] / total));
		}
	}

private:
	static double h(double x)
	{
		x = std::abs(x);
		if (x >= 2.0)
			return 0.0;
		const double u = std::numbers::pi * x / 2.0;
		const double sinc = (x == 0.0) ? 1.0 : std::sin(u) / u;
		return sinc * (0.4668 + 0.4832 * std::cos(u) + 0.05 * std::cos(std::numbers::pi * x));
	}

	static void taps(double t, double (&a)[4])
	{
		a[0] = h(1.0 + t);
		a[1] = h(t);
		a[2] = h(1.0 - t);
		a[3] = h(2.0 - t);
	}
};

#endif // MAME_SOUND_ROLAND_PCM_INTERP_H
