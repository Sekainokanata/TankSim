// From the pressure at the ears to samples of -1..1 (engine independent C++).
//
// Up to 0.8 of the full scale the output is the pressure over the full scale, nothing else: driving, the
// sound inside. A shot is 40 dB louder outside than anything else and no headphones play that next to an
// audible engine. Above 0.8 the gain goes down, two milliseconds ahead of the peak, so that its waveform
// stays whole; 0.8 to 0.98 is what is left for 0 to 40 dB. Behind the peak the gain comes back fast
// (Release): the gas flowing out of the muzzle is 20 to 40 dB below the peak and would be lost with a slow
// one, which leaves a click of the shot (sound/drive_check, view=chase: played 7, 14, 18 dB below full
// scale in the first 25, the next 25 and the next 50 ms; with 50 ms it was 7, 24, 40). Both ears get the
// same gain, so the direction stays.
//
// bLiftQuiet (off): an idling engine is 30 dB and its starter 50 dB below driving, too little for headphones
// in a room. Like an ear that gets used to a quiet place, the gain then goes up slowly, by half of what the
// level of the last second is below -25 dB of the full scale, 24 dB at most, and down within a moment.
//
// Used by UTankVehicleSoundComponent and sound/drive_check. No allocation, no std containers.

#pragma once

#include <cmath>

namespace TankVehicleSound
{
	class FPlayback
	{
	public:
		static constexpr int Rate = 48000, Ahead = 96;      // samples of delay
		static constexpr float Knee = 0.8f, Top = 0.98f;
		static constexpr double Release = 0.008;            // s, time constant of the envelope

		bool bLiftQuiet = false;

		/** One frame in (pressure over the full scale), one frame out, Ahead samples later. */
		void Process(float& Left, float& Right)
		{
			Adapt(Left, Right);
			const float A = std::fmax(std::fabs(Left), std::fabs(Right));
			// highest of the last Ahead + 1 samples: a falling list
			while (Num > 0 && Peaks[(First + Num - 1) % Size].Level <= A)
			{
				--Num;
			}
			Peaks[(First + Num++) % Size] = {A, Time};
			if (Time - Peaks[First].Time > Ahead)
			{
				First = (First + 1) % Size;
				--Num;
			}
			const float High = Peaks[First].Level;
			Envelope = High > Envelope ? High : Envelope + (High - Envelope) * Back;
			// the mean over the time ahead makes the way down smooth and still arrives in time
			const float G = GainOf(Envelope);
			Sum += static_cast<double>(G) - Gains[At];
			Gains[At] = G;
			const float Now = static_cast<float>(Sum / Ahead);
			const float L = Held[At][0], R = Held[At][1];
			Held[At][0] = Left;
			Held[At][1] = Right;
			At = (At + 1) % Ahead;
			++Time;
			Left = L * Now;
			Right = R * Now;
		}

		FPlayback()
		{
			for (float& G : Gains) { G = 1.f; }
		}

		/** Output level of a peak over its own level. */
		static float GainOf(float Level)
		{
			if (Level <= Knee)
			{
				return 1.f;
			}
			const float Db = 20.f * std::log10(Level / Knee);
			const float Range = 20.f * std::log10(Top / Knee);
			return Knee / Level * std::pow(10.f, Range * (1.f - std::exp(-Db / 15.f)) / 20.f);
		}

	private:
		void Adapt(float& Left, float& Right)
		{
			Power += (0.5 * (static_cast<double>(Left) * Left + static_cast<double>(Right) * Right) - Power) / (0.3 * Rate);
			if (Time % 48 == 0)                              // every millisecond
			{
				const double Below = -25.0 - 10.0 * std::log10(Power + 1e-12);
				const double Want = !bLiftQuiet || Below <= 0.0 ? 0.0 : Below < 48.0 ? 0.5 * Below : 24.0;
				LiftDb = std::fmax(std::fmin(Want, LiftDb + 0.006), LiftDb - 0.06);       // 6 dB/s up, 60 dB/s down
				LiftTo = static_cast<float>(std::pow(10.0, LiftDb / 20.0));
			}
			Lift += (LiftTo - Lift) / 48.f;
			Left *= Lift;
			Right *= Lift;
		}

		double Power = 0.0, LiftDb = 0.0;
		float Lift = 1.f, LiftTo = 1.f;
		static constexpr int Size = Ahead + 2;
		struct FPeak { float Level; long long Time; };
		FPeak Peaks[Size] = {};
		int First = 0, Num = 0, At = 0;
		long long Time = 0;
		float Envelope = 0.f;
		float Back = static_cast<float>(1.0 - std::exp(-1.0 / (Release * Rate)));
		float Gains[Ahead];
		float Held[Ahead][2] = {};
		double Sum = Ahead;
	};
}
