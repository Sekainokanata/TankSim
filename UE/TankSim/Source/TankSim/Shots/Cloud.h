// Smoke of the gun and dust, as air that moves: the flow around the ground and the tank is solved on a grid.
//
// Engine independent C++ (no UE types), checked outside Unreal by sim/shot_check. Frame and units as Ballistics.h.
//
// What is modelled
//   puffs    the first hundredths of a second, too fast for the grid: gas that leaves the barrel (emptying of a vessel) goes
//            forward and through the two windows of the muzzle brake, mixes with air and slows down with its momentum kept
//   air      velocity on a grid of cubes, incompressible, carried along by itself; heat lifts it, dust weighs on it; the wind
//            blows through; ground and tank are solid
//   smoke    fine enough to go where the air goes
//   dust     raised from the ground where air sweeps over it (the wave of the blast, then the flow on the grid); sinks slowly
//   light    how much of the sun comes through to each cube
// The grid follows the wind, and its cubes grow as the cloud does, so it ends as a coarse haze that thins out.
// Not modelled: the shock itself (its wind over the ground is), eddies smaller than a cube, wet air.

#pragma once

#include "Ballistics.h"

#include <functional>
#include <vector>

namespace Shot
{
	/** A ball of gas or dust with its motion. */
	struct FPuff
	{
		FVec Place, Speed;
		double Radius = 0;                       // m, of a ball with the same volume
		double Air = 0;                          // kg, all that moves with it
		double Heat = 0;                         // J over the air around
		double Smoke = 0, Dust = 0;              // kg
		/** Goes on for this time and mixes with the air it meets. Ground: its height there; without it there is no wind either.
		 *  Free: part of its surface where the air is not that of other puffs; Around: speed of the air at its surface against the wind. */
		void Step(const FParams& P, double Dt, double Ground = -1e9, double Free = 1, const FVec& Around = FVec());
	};

	/** Many puffs go on for this time. Where they overlap they mix with each other instead of with fresh air: the shots of a burst become one jet. */
	void Together(const FParams& P, FPuff* Puffs, const double* Grounds, int Count, double Dt, FDice& Dice);

	/** Gas that a shot leaves behind: forward and through the windows, after so much time that it can go on the grid. */
	struct FMuzzleGas
	{
		FPuff Puff[3];                           // forward, left, right
		double Time = 0;                         // s since the shell left
		double Momentum = 0, Heat = 0;           // N s and J of all gas, for the checks
		double Blast = 0;                        // J in the wave
		double Empty = 0;                        // s until the barrel has lost nine tenths of the gas
	};
	/** Slowest: m/s; the fastest puff is as slow as that at the end. */
	FMuzzleGas Discharge(const FParams& P, const FVec& Tip, const FVec& Bore, const FVec& Left, double Slowest);

	/** Gas of one shot of the machine gun, a metre before it, in parts that go a little apart. */
	constexpr int MachineParts = 4;
	constexpr double JetAhead = 6, JetWide = 1;   // m; room that a cloud of the machine gun needs from the start
	void MachinePuffs(const FParams& P, const FVec& Tip, const FVec& Bore, FDice& Dice, FPuff (&Out)[MachineParts]);

	/** Dust, and the gas of a burst, that an impact throws into the air: Count balls with the speeds that the soil has. Charge: kg TNT. */
	void Splash(const FParams& P, const FHit& Hit, double Charge, const FVec& Normal, int Soil, int Count, FDice& Dice, std::vector<FPuff>& Out);

	/** Lets them go on until all are slower than this, so that they can go on the grid; gives the time (s). */
	double Settle(const FParams& P, std::vector<FPuff>& Puffs, double Slowest, double Ground);

	/** Kilograms of dust on each m2 that the wave of a blast of this energy raises at this distance. */
	double BlastDust(const FParams& P, double Joule, double Distance, int Soil);

	/** Heights and kinds of the ground around, points one step apart, taken once. */
	struct FGroundPatch
	{
		double X0 = 0, Y0 = 0, Grid = 1;
		int Nx = 0, Ny = 0;
		std::vector<float> Height;               // Ny rows of Nx
		std::vector<unsigned char> Kind;
		double At(double X, double Y) const;
		int KindAt(double X, double Y) const;
	};

	/** A box that air can not enter: the tank. */
	struct FBox
	{
		FVec Middle, X, Y, Z;                    // X, Y, Z: unit
		FVec Half;
	};

	class FCloud
	{
	public:
		static constexpr int Nx = 72, Ny = 72, Nz = 40, Size = Nx * Ny * Nz;
		/** Runs Body(0) .. Body(Count - 1), in any order, at once if it can. */
		using FParallel = std::function<void(int, const std::function<void(int)>&)>;

		/** Air at rest with the wind, around Middle. Side: of a cube, m. */
		void Begin(const FParams& P, const FGroundPatch& Ground, const FVec& Middle, double Side, unsigned Seed);
		/** For Begin: a grid that holds these puffs and where they will be a moment later, with cubes not smaller than Side. */
		static void Room(const FParams& P, const FGroundPatch& Ground, const std::vector<FPuff>& Puffs, FVec& Middle, double& Side);
		void Add(const FPuff& Puff);
		/** Dust in the lowest cubes, by the wave of a blast there. */
		void AddBlast(const FVec& Place, double Joule);
		/** Where the tank stands now. */
		void Boxes(const std::vector<FBox>& There) { Tank = There; }
		/** Goes on by this time, in as many steps as it needs, at most Most of them; gives the time it has done. */
		double Run(double Seconds, int Most, const FParallel& Parallel);
		/** Light from the sun; Sun: unit, towards it. Call before reading Look. */
		void Shine(const FVec& Sun);

		bool Over() const { return bOver; }
		double Time() const { return Clock; }
		int Steps() const { return Stepped; }    // since Begin
		double Cell() const { return H; }
		/** Corner of the grid (m); it moves with the wind. */
		FVec Corner() const { return Origin; }
		double SmokeMass() const, DustMass() const;       // kg
		double Fastest() const;                  // m/s, against the ground
		FVec SpeedAt(const FVec& X) const;

		/** For the picture, x first, then y, then z: light taken out by smoke and by dust (1/m), sun that arrives (0..1), temperature (K over the air). */
		struct FLook { float Smoke, Dust, Sun, Hot; };
		const std::vector<FLook>& Look() const { return Picture; }
		/** The cubes that hold anything to see: from, to (not included); after Shine. */
		int Filled[2][3] = {};

		/** Of the last step, for the checks: largest divergence that is left, 1/s. */
		double Leak = 0;

	private:
		friend class FCloudPlan;                 // the same on the graphics card, from the first state on
		enum { VelX, VelY, VelZ, Light, Smoke, Dust, Fields };      // m/s in the frame of the grid; 1 - density over that of the air around; kg/m3; kg/m3
		static int At(int I, int J, int K) { return I + Nx * (J + Ny * K); }
		FVec Centre(int I, int J, int K) const { return {Origin.X + (I + 0.5) * H, Origin.Y + (J + 0.5) * H, Origin.Z + (K + 0.5) * H}; }
		FVec Around(int I, int J, int K) const;               // the wind there, in the frame of the grid
		void MarkSolid();
		void Carry(double Dt, const FParallel& Parallel);
		void Curl(double Dt, const FParallel& Parallel);
		void Push(double Dt, const FParallel& Parallel);
		void Solve(const FParallel& Parallel);
		void Raise(double Dt);
		void Search();
		void Soften(float FLook::* Of);
		void Fit();
		void Regrid(double Side, const FVec& From);

		struct FLevel
		{
			int Nx = 0, Ny = 0, Nz = 0;          // with one more cube all round
			std::vector<float> P, Next, B;       // pressure x time / density; the right side x the square of the cube
			std::vector<float> Open, Share;      // 1 where there is air; 1 / number of open neighbours
			int At(int I, int J, int K) const { return I + Nx * (J + Ny * K); }
		};
		static void Neighbours(FLevel& L);
		static void Smooth(FLevel& L, int Times, const FParallel& Parallel);
		void Cycle(size_t Level, const FParallel& Parallel);

		FParams P;
		FGroundPatch Land;
		std::vector<FBox> Tank;
		std::vector<float> F[Fields], G[Fields];
		std::vector<float> Whole, Forth;          // the fields of each cube side by side, for Carry
		struct FSpot { int N = 0; float A = 0, B = 0, C = 0; };     // between eight cubes
		std::vector<FSpot> Origins;              // where the air of each cube was a step ago
		std::vector<unsigned char> Solid;
		std::vector<int> Floor;                  // lowest cube with air of each column
		std::vector<float> Loose;                // kg/m2 of dust that lies ready, on a grid of Land
		std::vector<FLevel> Levels;
		std::vector<FLook> Picture;
		FVec Origin, Frame;                      // m; m/s of the grid
		double H = 0.2, Clock = 0;
		int Stepped = 0;
		bool bOver = true;
		FDice Dice;
	};
}
