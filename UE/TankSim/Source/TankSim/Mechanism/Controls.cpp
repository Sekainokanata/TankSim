#include "Controls.h"

#include <cmath>
#include <cstring>

namespace TigerDrive
{
	namespace
	{
		enum EValue { WheelLarge, WheelSmall, WheelRate, FootTime, HandRate, NeedleTime, OilIdle, OilRun, OilMost, WaterWarm, WaterCooling, WaterAir, LeverTime, VisorRate, VisorLimits, ChokeCold, ChokeHold };

		double Held(double X, double Low, double High) { return X < Low ? Low : X > High ? High : X; }
		double Toward(double X, double To, double Most) { return X + Held(To - X, -Most, Most); }
	}

	const char* const FControls::Names[Channels] = {"wheel", "pedal_brake", "pedal_clutch", "pedal_gas", "gear_select", "direction", "hand_gas",
		"hand_brake", "lever_L", "lever_R", "visor_wheel", "choke", "needle_rev", "needle_speed", "needle_temp", "needle_oil"};
	const char* const FControls::ValueNames[Count] = {"wheel_large", "wheel_small", "wheel_rate", "foot_time", "hand_rate", "needle_time",
		"oil_idle", "oil_run", "oil_most", "water", "water_cooling", "water_air", "lever_time", "visor_rate", "visor_limits", "choke_cold", "choke_hold"};
	const int FControls::Sizes[Count] = {1, 1, 1, 1, 1, 1, 2, 2, 1, 1, 1, 1, 1, 1, 2, 1, 1};

	bool FControls::Set(const char* Name, const double* Numbers, int Number)
	{
		for (int K = 0; K < Count; ++K)
		{
			if (std::strcmp(Name, ValueNames[K]) == 0 && Number == Sizes[K])
			{
				Values[K][0] = Numbers[0];
				Values[K][1] = Number > 1 ? Numbers[1] : 0;
				return bHas[K] = true;
			}
		}
		return false;
	}

	const char* FControls::Missing() const
	{
		for (int K = 0; K < Count; ++K)
		{
			if (!bHas[K])
			{
				return ValueNames[K];
			}
		}
		return nullptr;
	}

	double FControls::OilPressure(double Rpm) const
	{
		const double* const A = Values[OilIdle];
		const double* const B = Values[OilRun];
		// from nothing up to idling, then the line through both points up to the relief valve
		const double P = Rpm < A[0] ? A[1] * Rpm / A[0] : A[1] + (B[1] - A[1]) * (Rpm - A[0]) / (B[0] - A[0]);
		return Held(P, 0, Values[OilMost][0]);
	}

	void FControls::Goals(const FSeen& S, double (&Out)[Channels]) const
	{
		const double Turn = S.Steer == 0 ? 0 : S.Steer % 2 == 1 ? Values[WheelLarge][0] : Values[WheelSmall][0];
		Out[Wheel] = S.Steer > 2 ? -Turn : Turn;
		Out[PedalBrake] = Held(S.Brake, 0, 1);
		// the clutch is the driver's when he moves off or stops; while changing gear the gearbox works it
		Out[PedalClutch] = S.bRuns && S.Gear != 0 && !S.bShifting ? 1 - Held(S.Clutch, 0, 1) : 0;
		const double Hand = Held(S.HandThrottle, 0, 1);
		const double Foot = Held(S.Throttle, 0, 1);
		Out[PedalGas] = Foot > Hand ? Foot : Hand;                    // the hand lever takes the pedal along
		Out[HandGas] = Hand;
		Out[GearSelect] = S.Gear == 0 ? Value[GearSelect] : std::fabs(static_cast<double>(S.Gear)) - 1;      // in neutral it stays where it is
		Out[Direction] = S.Gear > 0 ? 1 : S.Gear < 0 ? -1 : 0;
		for (int K = HandBrake; K <= VisorWheel; ++K)
		{
			Out[K] = Value[K];                                        // by Reach()
		}
		Out[Choke] = ChokeLeft > 0 ? 1 : 0;
		Out[NeedleRev] = S.Rpm;
		Out[NeedleSpeed] = std::fabs(S.Kmh);
		Out[NeedleTemp] = S.bHeat ? S.Water : Water;
		Out[NeedleOil] = S.bHeat ? S.Oil : OilPressure(S.Rpm);
	}

	void FControls::Place(const FSeen& Seen)
	{
		Water = Values[WaterWarm][0];
		ChokeLeft = 0;
		double To[Channels];
		Goals(Seen, To);
		std::memcpy(Value, To, sizeof(To));
	}

	void FControls::Reach(double Dt, const FHands& Hands)
	{
		const double Most = Dt / Values[LeverTime][0];
		Value[HandBrake] = Toward(Value[HandBrake], Hands.bHandBrake ? 1 : 0, Most);
		Value[LeverLeft] = Toward(Value[LeverLeft], Held(Hands.Lever[0], 0, 1), Most);
		Value[LeverRight] = Toward(Value[LeverRight], Held(Hands.Lever[1], 0, 1), Most);
		Value[VisorWheel] = Held(Value[VisorWheel] + Held(Hands.Visor, -1, 1) * Values[VisorRate][0] * Dt, Values[VisorLimits][0], Values[VisorLimits][1]);
	}

	double FControls::VisorOpen() const
	{
		// both shields go with cams, half a turn from closed to open
		const double Way = (Value[VisorWheel] - Values[VisorLimits][0]) / (Values[VisorLimits][1] - Values[VisorLimits][0]);
		return 0.5 - 0.5 * std::cos(Held(Way, 0, 1) * 3.14159265358979323846);
	}

	void FControls::Step(double Dt, const FSeen& Seen)
	{
		// warm again in a tenth of the time that it takes to cool
		const bool bOn = Seen.Rpm > 300;
		const double Goal = Values[bOn ? WaterWarm : WaterAir][0];
		Water += (Goal - Water) * (1 - std::exp(-Dt / (Values[WaterCooling][0] * (bOn ? 0.1 : 1.0))));
		// with a cold engine the lever of the starting device is pulled while the starter turns, and goes back soon after the engine runs
		if (Seen.bStarts)
		{
			ChokeLeft = ChokeLeft > 0 || (Seen.bHeat ? Seen.Water : Water) < Values[ChokeCold][0] ? Values[ChokeHold][0] : 0;
		}
		else
		{
			ChokeLeft = Seen.bRuns && ChokeLeft > Dt ? ChokeLeft - Dt : 0;
		}
		double To[Channels];
		Goals(Seen, To);
		const double Foot = 1 - std::exp(-Dt / Values[FootTime][0]), Needle = 1 - std::exp(-Dt / Values[NeedleTime][0]);
		for (int K = 0; K < Channels; ++K)
		{
			if (K == Wheel)
			{
				Value[K] = Toward(Value[K], To[K], Values[WheelRate][0] * Dt);
			}
			else if (K == Choke)
			{
				Value[K] = Toward(Value[K], To[K], Dt / Values[LeverTime][0]);
			}
			else if (K == GearSelect || K == Direction)
			{
				Value[K] = Toward(Value[K], To[K], Values[HandRate][0] * Dt);
			}
			else
			{
				Value[K] += (To[K] - Value[K]) * (K >= NeedleRev ? Needle : Foot);
			}
		}
	}
}
