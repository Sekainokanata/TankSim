// What the driver has in hand and under foot, and what the instruments show: from the state of the vehicle to the
// channels of the rig (cad/tiger_cad/controls.py). Reach() moves what he pulls by hand; TigerMechanism gives the hand brake
// and the two emergency steering levers to the brakes. All the rest only shows.
// No Unreal in here; sim/controls_check runs it alone.
//
// The heat of the engine comes from outside (FSeen::bHeat). Without it the gauge of the water starts warm and cools while
// the engine stands, and the oil pressure goes with the speed of the engine alone.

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
		bool bStarts = false;                // the starter turns it
		double Throttle = 0, HandThrottle = 0, Brake = 0;     // 0..1
		double Clutch = 1;                   // 0 open .. 1 closed
		double Rpm = 0;
		double Kmh = 0;
		bool bHeat = false;                  // the two below are known
		double Water = 0, Oil = 0;           // deg C, kg/cm2
	};

	/** What the driver wants of the levers beside his seat and of the handwheel of the visor. */
	struct FHands
	{
		bool bHandBrake = false;
		double Lever[2] = {};                // 0..1, emergency steering, left and right
		double Visor = 0;                    // -1..1, turns the wheel: + clockwise, which opens the shields
	};

	class FControls
	{
	public:
		enum EChannel { Wheel, PedalBrake, PedalClutch, PedalGas, GearSelect, Direction, HandGas, HandBrake, LeverLeft, LeverRight, VisorWheel, Choke, NeedleRev, NeedleSpeed, NeedleTemp, NeedleOil, Channels };
		/** Names in the rig file, in the order of EChannel. */
		static const char* const Names[Channels];

		/** One value of "controls" in the rig file; false: unknown, or not this many numbers. */
		bool Set(const char* Name, const double* Numbers, int Number);
		/** The first value that is missing, or null. */
		const char* Missing() const;
		/** At once as it would be after a while. */
		void Place(const FSeen& Seen);
		void Step(double Seconds, const FSeen& Seen);
		/** The hands on the levers and the wheel, before Step. */
		void Reach(double Seconds, const FHands& Hands);
		/** Width of the slit between the shields: 0 closed .. 1 wide open. */
		double VisorOpen() const;

		double Value[Channels] = {};         // deg, 0..1, gear less one, -1..1, 0..1, deg, 0..1, rpm, km/h, deg C, kg/cm2

		/** kg/cm2 at this speed of the engine. */
		double OilPressure(double Rpm) const;

	private:
		void Goals(const FSeen& Seen, double (&Out)[Channels]) const;
		static constexpr int Count = 17;
		static const char* const ValueNames[Count];
		static const int Sizes[Count];
		double Values[Count][2] = {};
		bool bHas[Count] = {};
		double Water = 0;
		double ChokeLeft = 0;                // s, until the lever of the starting device goes back
	};
}
