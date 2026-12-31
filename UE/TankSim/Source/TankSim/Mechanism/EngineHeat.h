// The heat of the engine: temperatures of cooling water and oil, warming up, climbing, fans and radiators, standing
// afterwards; the pressure of the oil, and the friction of cold oil. No Unreal in here; sim/heat_check runs it alone.
// All numbers come from cad/tiger_cad/engine_heat.py (cad/params/engine_heat.yaml).
//
// Heat is kept in seven places: the hot metal round the combustion chambers, the rest of the engine, the water round the
// cylinders and heads, that below (oil cooler, pump, crankcase), the water in the right and in the left radiator, and the oil.
// The water runs in one ring (D 656/21 p. 44): cylinders > right radiator > left radiator > oil cooler > pump > cylinders;
// the regulator leads a part of it past the radiators. When the pump stands, the water round the hot metal boils first.
//
//   fuel       Fuel x (torque curve + friction) is the work on the pistons, as in FDrive::Drivetrain; the fuel burnt for it
//              follows from the efficiency at that load. The rest goes into the metal, by a power of the fuel, and out with the exhaust
//   radiators  air of the fans against the resistance of grilles, ducts and cores; the cores by their number of transfer units
//   boiling    at 105 deg C the safety valve opens and what heat is too much leaves as steam. The radiators cool less as
//              they get empty; once they are, the engine keeps boiling at 105 deg C and Lost stays (damage is not modelled)
// Not modelled: the speed of the vehicle on the air through the grilles (below 1 % of the fans), hot air that goes round
// from the rear grilles to the front ones, the exhaust heating the engine bay.

#pragma once

namespace TigerDrive
{
	/** What EngineHeat.cpp looks at. */
	struct FHeatSeen
	{
		double Rpm = 0;
		double Torque = 0;                   // N m, FDrive::EngineTorque. Not used: it follows from Fuel, and so the fans count once
		double Fuel = 0;                     // 0..1, FDrive::Fuel
		bool bIgnition = true;
		int Fans = 1;                        // 0 clutches of the fans out, 1 and 2 their stage
		double Speed = 0;                    // m/s. Not used, see above
		double Air = 20;                     // deg C
		double Regulator = -1;               // 1 all water through the radiators, 0 none, < 0 the driver keeps 80 to 85 deg C
	};

	class FEngineHeat
	{
	public:
		/** One value by its name in engine_heat.py; false: unknown, or not this many numbers. */
		bool Set(const char* Name, const double* Numbers, int Number);
		/** The first value that is missing, or null. */
		const char* Missing() const;
		/** All as cold as the air, or warm as after a drive. Fills up the water. */
		void Place(double Air, bool bWarm);
		/** Any length; long ones are cut into parts of a tenth of a second. */
		void Step(double Seconds, const FHeatSeen& Seen);

		// for the instruments and the driving model
		double Water = 0;                    // deg C, where it leaves the engine
		double Oil = 0;                      // deg C
		double OilPressure = 0;              // kg/cm2, behind the filter, where the gauge is
		double ColdDrag = 0;                 // N m more friction than with warm oil
		bool Overheated = false;             // from 95 deg C, until 92
		bool Boiling = false;                // steam leaves through the safety valve
		double Lost = 0;                     // L of water, as steam

		// for whoever wants to know more
		enum EPlace { Hot, Block, Jacket, Lower, Right, Left, Sump, Places };
		double Heat[Places] = {};            // deg C
		double Lever = 1;                    // of the regulator, as Regulator
		double AirFlow = 0;                  // kg/s through both radiators
		double FanFlow = 0;                  // m3/s of one fan
		double Litres = 0;                   // of fuel, since Place
		/** Where the heat went since Place, in J: Fuel = Work + Exhaust + Air + Surface + Steam + what is stored. */
		struct FBook { double Fuel = 0, Work = 0, Exhaust = 0, Air = 0, Surface = 0, Steam = 0; } Book;
		double Stored() const;               // J, against 0 deg C

	private:
		enum EValue { CurveRpm, CurveNm, Friction, FuelLoad, FuelWork, FuelLitre, Metal, ToOil, Store, HotWater, HotBlock, BlockWater, BlockOil, Run,
			OilCooler, Surface, WaterFlow, WaterHeat, WaterLitres, Boil, HotMark, CoreAir, CoreWater, FanRatio, FanCurve, FansPerRadiator, AirWay, Chimney,
			OilThick, OilPress, OilDrag, Keep, LeverRate, Warm, Count };
		static constexpr int Most = 16;      // numbers of one value
		static const char* const ValueNames[Count];
		static const int Sizes[Count];       // 0: a table of any length up to Most

		double V(EValue Which, int K = 0) const { return Values[Which][K]; }
		double Table(EValue X, EValue Y, double At) const;
		double Thickness(double Degrees) const;          // of the oil, mm2/s
		void Blow(const FHeatSeen& Seen);                // AirFlow, FanFlow, Take
		void Part(double Dt, const FHeatSeen& Seen);
		void Show(double Rpm);

		double Values[Count][Most] = {};
		int Numbers[Count] = {};
		double Take = 0;                     // W/K that the air takes from one radiator
	};
}
