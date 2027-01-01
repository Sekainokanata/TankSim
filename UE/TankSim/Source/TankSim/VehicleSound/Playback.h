// From the pressure at the ears to samples of -1..1 (engine independent C++).
//
// The output is the pressure over the full scale, nothing else: driving, the sound inside. A shot is 40 dB
// louder outside than anything else and no headphones play that next to an audible engine. So something above
// the full scale (level of the last milliseconds) makes the ears dull, as real ones: from then on every
// 3 dB above Dull (the level of full speed) are played as 1 dB, and it wears off by 10 dB a second. The
// shot stays a blow that dies away: blast, gas out of the muzzle, echoes, each quieter than the one before
// (sound/drive_check). A limiter with 2 ms of look-ahead keeps what is left of the peak below Top, which
// leaves 1.6 dB for a mixer behind the game. Both ears get the same gain, so the direction stays.
//
// bInside: a shot heard inside with the hatches shut is only above the full scale for a few ms, as the blast comes
// through the gaps, and what follows (the gun and the case ringing) is below it. Turned down for its peak, the
// bang would come out 14 dB weaker and below the case that falls on the floor. So there the peaks alone are
// rounded off, as the middle ear does it, and the rest keeps its level.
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
		static constexpr float Knee = 0.75f, Top = 0.83f;
		static constexpr double Release = 0.005;             // s, time constant of the peak envelope
		static constexpr double Rise = 0.001, Fall = 0.003; // s, of the level
		static constexpr double Dull = -19.0, Awake = -6.0; // dB of the full scale: where the 3 to 1 begins after a shot, and before

		bool bLiftQuiet = false, bInside = false;

		/** One frame in (pressure over the full scale), one frame out, Ahead samples later. */
		void Process(float& Left, float& Right)
		{
			Adapt(Left, Right);
			if (bInside)
			{
				Left = Rounded(Left);
				Right = Rounded(Right);
			}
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
			const float G = std::fmin(GainOf(Envelope), Dulled(0.5 * (static_cast<double>(Left) * Left + static_cast<double>(Right) * Right)));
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

		/** A sample with its peak rounded off below Top. */
		static float Rounded(float X)
		{
			const float A = std::fabs(X);
			return A <= Knee ? X : std::copysign(Knee + (Top - Knee) * std::tanh((A - Knee) / (Top - Knee)), X);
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
		float Dulled(double Square)
		{
			Level += (Square - Level) / ((Square > Level ? Rise : Fall) * Rate);
			if (Time % 12 == 0)                              // every quarter of a millisecond
			{
				const double Db = 10.0 * std::log10(Level + 1e-12);
				From = Db > 0.0 ? Dull : std::fmin(From + 10.0 * 12 / Rate, Awake);
				DullTo = Db > From ? static_cast<float>(std::pow(10.0, (From - Db) / 30.0)) : 1.f;
			}
			return DullTo;
		}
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

		double Level = 0.0, From = Awake;
		float DullTo = 1.f;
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
