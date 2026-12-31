#include "EngineHeat.h"

#include <cmath>
#include <cstring>

namespace TigerDrive
{
	namespace
	{
		constexpr double ToRad = 3.14159265358979323846 / 30, Zero = 273.15;      // rpm > rad/s, deg C > K
		constexpr double AirAtZero = 353.0, AirCp = 1006, Gravity = 9.81;      // density of air x K, J/kg/K, m/s2
		constexpr double Longest = 0.1;                                           // s, one part of a step
		constexpr double Stalled = 50;                                            // rpm, below it nothing burns

		double Within(double X, double Low, double High) { return X < Low ? Low : X > High ? High : X; }
	}

	const char* const FEngineHeat::ValueNames[Count] = {"curve_rpm", "curve_nm", "friction", "fuel_load", "fuel_work", "fuel_litre", "metal", "to_oil",
		"store", "hot_water", "hot_block", "block_water", "block_oil", "run", "oil_cooler", "surface", "water_flow", "water_heat", "water_litres", "boil", "hot_mark",
		"core_air", "core_water", "fan_ratio", "fan_curve", "fans_per_radiator", "air_way", "chimney", "oil_thick", "oil_pressure", "oil_drag", "keep",
		"lever_rate", "warm"};
	const int FEngineHeat::Sizes[Count] = {0, 0, 2, 0, 0, 1, 3, 2, 7, 2, 1, 2, 2, 2, 2, 2, 2, 1, 2, 2, 2, 2, 2, 2, 2, 1, 4, 1, 2, 5, 3, 2, 1, 7};

	bool FEngineHeat::Set(const char* Name, const double* InNumbers, int Number)
	{
		for (int K = 0; K < Count; ++K)
		{
			if (std::strcmp(Name, ValueNames[K]) == 0 && (Sizes[K] ? Number == Sizes[K] : Number > 1 && Number <= Most))
			{
				for (int L = 0; L < Number; ++L)
				{
					Values[K][L] = InNumbers[L];
				}
				Numbers[K] = Number;
				return true;
			}
		}
		return false;
	}

	const char* FEngineHeat::Missing() const
	{
		for (int K = 0; K < Count; ++K)
		{
			if (Numbers[K] == 0)
			{
				return ValueNames[K];
			}
		}
		return Numbers[CurveRpm] != Numbers[CurveNm] ? ValueNames[CurveNm] : Numbers[FuelLoad] != Numbers[FuelWork] ? ValueNames[FuelWork] : nullptr;
	}

	double FEngineHeat::Table(EValue X, EValue Y, double At) const
	{
		int K = 0;
		while (K < Numbers[X] - 2 && At > Values[X][K + 1])
		{
			++K;
		}
		const double Share = Within((At - Values[X][K]) / (Values[X][K + 1] - Values[X][K]), 0, 1);
		return Values[Y][K] + (Values[Y][K + 1] - Values[Y][K]) * Share;
	}

	double FEngineHeat::Thickness(double Degrees) const
	{
		// Walther; the oil is solid enough at -40 deg C
		return std::pow(10, std::pow(10, V(OilThick) - V(OilThick, 1) * std::log10(Within(Degrees, -40, 200) + Zero))) - 0.7;
	}

	double FEngineHeat::Stored() const
	{
		double Sum = 0;
		for (int K = 0; K < Places; ++K)
		{
			Sum += V(Store, K) * Heat[K];
		}
		return Sum;
	}

	void FEngineHeat::Place(double Air, bool bWarm)
	{
		for (int K = 0; K < Places; ++K)
		{
			Heat[K] = bWarm ? V(Warm, K) : Air;
		}
		Lever = bWarm ? 0.5 : 1;
		Lost = Litres = 0;
		AirFlow = FanFlow = Take = 0;
		Overheated = Boiling = false;
		Book = FBook();
		Show(0);
	}

	void FEngineHeat::Blow(const FHeatSeen& Seen)
	{
		const double Flow = AirFlow / 2;                                          // one radiator, as it was
		const double Behind = Within(Seen.Air + (Flow > 1e-6 ? Take / (Flow * AirCp) : 1) * ((Heat[Right] + Heat[Left]) / 2 - Seen.Air), -60, 150);
		const double Cold = AirAtZero / (Seen.Air + Zero), Warmed = AirAtZero / (Behind + Zero);
		const double Turns = Seen.Fans > 0 ? V(FanRatio, Seen.Fans > 1 ? 1 : 0) * Within(Seen.Rpm, 0, 6000) / 60 : 0;
		// pressure of the fan and of the warm air that rises = resistance; both with the square of the flow behind the core
		const double Push = Warmed * V(FanCurve) * Turns * Turns + (Cold > Warmed ? Gravity * V(Chimney) * (Cold - Warmed) : 0);
		const double Ahead = Warmed / Cold;                                       // the flow before the core over that behind it
		const double Square = Warmed * V(FanCurve, 1) + V(AirWay) * Cold * Ahead * Ahead + V(AirWay, 1) * Warmed * Warmed * 2 / (Cold + Warmed) + V(AirWay, 2) * Warmed;
		const double Slow = V(AirWay, 3);
		FanFlow = 2 * Push / (Slow + std::sqrt(Slow * Slow + 4 * Square * Push));
		AirFlow = 2 * V(FansPerRadiator) * FanFlow * Warmed;
	}

	void FEngineHeat::Part(double Dt, const FHeatSeen& Seen)
	{
		const double Rpm = Seen.Rpm > 0 ? Seen.Rpm : 0, W = Rpm * ToRad;
		const double Speed = std::pow(Rpm / V(Run), V(Run, 1));

		// the heat of the fuel and of the friction
		const double Loss = Rpm > 1 ? V(Friction) + V(Friction, 1) * Rpm : 0;
		const double Fuel = Seen.bIgnition && Rpm > Stalled ? Within(Seen.Fuel, 0, 1) : 0;
		const double Pistons = Fuel * (Table(CurveRpm, CurveNm, Rpm) + Loss) * W;
		const double Burnt = Pistons / Table(FuelLoad, FuelWork, Fuel);
		const double Wall = Burnt > 0 ? Within(V(Metal) * V(Metal, 1) * std::pow(Burnt / V(Metal), V(Metal, 2)), 0, 0.9 * (Burnt - Pistons)) : 0;
		const double Rub = Rpm > 1 ? (Loss + ColdDrag) * W : 0;

		// the driver's hand on the regulator
		const double Wanted = Seen.Regulator < 0 ? (Heat[Jacket] - V(Keep)) / (V(Keep, 1) - V(Keep)) : Seen.Regulator;
		const double Far = V(LeverRate) * Dt;
		Lever = Seen.Regulator < 0 ? Within(Lever + Within(Within(Wanted, 0, 1) - Lever, -Far, Far), 0, 1) : Within(Wanted, 0, 1);

		// water, W/K: by the pump, or by itself while it stands
		const double Pumped = V(WaterFlow) * Rpm, Rises = V(WaterFlow, 1) * Within(Heat[Jacket] - Heat[Left], 0, 100);
		const double Flow = (Pumped > Rises ? Pumped : Rises) * V(WaterHeat), Through = Flow * Lever;
		// what the air takes from one radiator; less when water is missing
		const double Air = AirFlow / 2 * AirCp;
		const double Inside = V(CoreWater) * std::pow(Through / V(WaterHeat), 0.8) + V(CoreWater, 1);
		const double Outside = V(CoreAir) * std::pow(AirFlow / 2, V(CoreAir, 1));
		const double Full = Within(1 - Lost / V(WaterLitres, 1), 0, 1);
		Take = Full * Air * (1 - std::exp(-Inside * Outside / (Inside + Outside) / (Air + 1e-9)));
		const double Leaves = Take + V(Surface, 1);
		// the water cools on its way down: this mean of inlet and outlet gives the outlet of a counted number of transfer units
		const double Units = Leaves / (Through + 1e-9);
		const double Share = Units > 50 ? 1 / Units : Units < 1e-3 ? 0.5 : 1 / Units - 1 / (std::exp(Units) - 1);

		// heat balance at the end of the part, linear in the temperatures; every flow of heat appears twice, so nothing gets lost
		double A[Places][Places + 1] = {};
		auto Holds = [&](int K, double Gain) { A[K][K] += V(Store, K) / Dt; A[K][Places] += V(Store, K) / Dt * Heat[K] + Gain; };
		auto Between = [&](int K, int L, double G) { A[K][K] += G; A[K][L] -= G; A[L][L] += G; A[L][K] -= G; };
		auto Carries = [&](int From, int To, double G) { A[To][To] += G; A[To][From] -= G; };      // water in, water out
		auto Outwards = [&](int K, double G) { A[K][K] += G; A[K][Places] += G * Seen.Air; };
		auto Runs = [&](EValue K) { return V(K, 1) + (V(K) - V(K, 1)) * Speed; };
		Holds(Hot, Wall * (1 - V(ToOil, 1)) + Rub * (1 - V(ToOil)));
		Holds(Block, 0);
		Holds(Jacket, 0);
		Holds(Lower, 0);
		Holds(Right, 0);
		Holds(Left, 0);
		Holds(Sump, Wall * V(ToOil, 1) + Rub * V(ToOil));
		Between(Hot, Jacket, Runs(HotWater));
		Between(Hot, Block, V(HotBlock));
		Between(Block, Lower, Runs(BlockWater));
		Between(Block, Sump, Runs(BlockOil));
		Outwards(Block, V(Surface));
		Carries(Jacket, Right, Through);
		Carries(Right, Left, Through);
		Carries(Left, Lower, Through);
		Carries(Jacket, Lower, Flow - Through);
		Carries(Lower, Jacket, Flow);
		for (int K = Right; K <= Left; ++K)
		{
			const int Before = K == Right ? Jacket : Right;                       // the water comes from there
			A[K][K] += Leaves * (1 - Share);
			A[K][Before] += Leaves * Share;
			A[K][Places] += Leaves * Seen.Air;
		}
		// oil cooler: between the oil and the mixed water behind the radiators
		const double Cooler = V(OilCooler) * Speed / (1 + Thickness(Heat[Sump]) / V(OilCooler, 1));
		A[Sump][Sump] += Cooler;
		A[Sump][Left] -= Cooler * Lever;
		A[Sump][Jacket] -= Cooler * (1 - Lever);
		A[Lower][Sump] -= Cooler;
		A[Lower][Left] += Cooler * Lever;
		A[Lower][Jacket] += Cooler * (1 - Lever);

		double T[Places];
		auto Solve = [&]()
		{
			double M[Places][Places + 1];
			std::memcpy(M, A, sizeof(M));
			for (int K = 0; K < Places; ++K)                                      // the diagonal is the largest
			{
				for (int L = K + 1; L < Places; ++L)
				{
					const double F = M[L][K] / M[K][K];
					for (int C = K + 1; C <= Places; ++C) { M[L][C] -= F * M[K][C]; }
				}
			}
			for (int K = Places - 1; K >= 0; --K)
			{
				T[K] = M[K][Places];
				for (int C = K + 1; C < Places; ++C) { T[K] -= M[K][C] * T[C]; }
				T[K] /= M[K][K];
			}
		};
		Solve();
		double Steam = 0;
		if (T[Jacket] > V(Boil))
		{
			// the water stays at the boiling point; what its balance has too much is steam
			double Row[Places + 1];
			std::memcpy(Row, A[Jacket], sizeof(Row));
			for (double& X : A[Jacket]) { X = 0; }
			A[Jacket][Jacket] = 1;
			A[Jacket][Places] = V(Boil);
			Solve();
			Steam = Row[Places];
			for (int C = 0; C < Places; ++C) { Steam -= Row[C] * T[C]; }
			Lost = Within(Lost + Steam * Dt / V(Boil, 1), 0, V(WaterLitres, 1));    // 1 kg is 1 L
		}
		Boiling = Boiling || Steam > 0;

		Litres += Burnt / V(FuelLitre) * Dt;
		Book.Fuel += Burnt * Dt;
		Book.Work += (Pistons - Rub) * Dt;
		Book.Exhaust += (Burnt - Pistons - Wall) * Dt;
		Book.Steam += Steam * Dt;
		Book.Surface += V(Surface) * (T[Block] - Seen.Air) * Dt;
		for (int K = Right; K <= Left; ++K)
		{
			const double Mean = T[K] + Share * (T[K == Right ? Jacket : Right] - T[K]);
			Book.Air += Leaves * (Mean - Seen.Air) * Dt;
		}
		std::memcpy(Heat, T, sizeof(T));
	}

	void FEngineHeat::Show(double Rpm)
	{
		Water = Heat[Jacket];
		Oil = Heat[Sump];
		const double Thick = Thickness(Oil);
		// the pump against the bearings, until the valve in the filter opens
		const double Free = V(OilPress) * Within(Rpm, 0, 6000) * std::pow(Thick / Thickness(V(OilPress, 4)), V(OilPress, 1)), Valve = V(OilPress, 2);
		OilPressure = Free < Valve ? Free : Valve + V(OilPress, 3) * (1 - Valve / Free);
		const double More = V(OilDrag) * (std::pow(Thick / Thickness(V(OilDrag, 2)), V(OilDrag, 1)) - 1);
		ColdDrag = More > 0 ? More : 0;
		Overheated = Water > V(HotMark, Overheated ? 1 : 0);
	}

	void FEngineHeat::Step(double Seconds, const FHeatSeen& Seen)
	{
		if (!(Seconds > 0))
		{
			return;
		}
		const int Parts = Seconds > Longest ? static_cast<int>(std::ceil(Within(Seconds, 0, 86400) / Longest - 1e-9)) : 1;
		Boiling = false;
		for (int K = 0; K < Parts; ++K)
		{
			if (K % 10 == 0)
			{
				Blow(Seen);
			}
			Part(Within(Seconds, 0, 86400) / Parts, Seen);
			Show(Seen.Rpm);
		}
	}
}
