// What the driver has in hand and under foot, and what the instruments show: from the state of the vehicle to the
// channels of the rig (cad/tiger_cad/controls.py). It only shows; nothing here acts on the vehicle.
// No Unreal in here; sim/controls_check runs it alone.
//
// Not modelled: the heat of the engine (the gauge starts warm and cools when the engine stands), the hand brake and the
// two levers of the brakes, which the vehicle does not use (their channels stay at 0).

#pragma once

namespace TigerDrive
{
	/** What Controls.cpp looks at. */
	struct FSeen
	{
		int Gear = 0;                        // -4..8
		int Steer = 0;                       // 0 straight, 1 left large, 2 left small, 3 right large, 4 right small
		bool bShifting = false;              // the gearbox opens the clutch by itself
		bool bRuns = true;                   // the engine is on and not just starting
		double Throttle = 0, HandThrottle = 0, Brake = 0;     // 0..1
		double Clutch = 1;                   // 0 open .. 1 closed
		double Rpm = 0;
		double Kmh = 0;
	};

	class FControls
	{
	public:
		enum EChannel { Wheel, PedalBrake, PedalClutch, PedalGas, GearSelect, Direction, HandGas, NeedleRev, NeedleSpeed, NeedleTemp, NeedleOil, Channels };
		/** Names in the rig file, in the order of EChannel. */
		static const char* const Names[Channels];

		/** One value of "controls" in the rig file; false: unknown, or not this many numbers. */
		bool Set(const char* Name, const double* Numbers, int Number);
		/** The first value that is missing, or null. */
		const char* Missing() const;
		/** At once as it would be after a while. */
		void Place(const FSeen& Seen);
		void Step(double Seconds, const FSeen& Seen);

		double Value[Channels] = {};         // deg, 0..1, gear less one, -1..1, rpm, km/h, deg C, kg/cm2

		/** kg/cm2 at this speed of the engine. */
		double OilPressure(double Rpm) const;

	private:
		void Goals(const FSeen& Seen, double (&Out)[Channels]) const;
		static constexpr int Count = 12;
		static const char* const ValueNames[Count];
		static const int Sizes[Count];
		double Values[Count][2] = {};
		bool bHas[Count] = {};
		double Water = 0;
	};
}
