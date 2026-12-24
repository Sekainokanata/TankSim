// Projectiles of the Tiger: flight through the air, the way through the ground or off it again, and what they throw up.
//
// Engine independent C++ (no UE types), checked outside Unreal by sim/shot_check. All numbers come from
// cad/params/shots.yaml by way of cad/build_shots.py (Content/TankSim/Shots/shots.txt), with their sources there.
//
// Frame: right-handed, Z up, SI units, angles in radians, as in TigerDrive.h; Z is the height above the sea.
//
// What is modelled
//   flight   point mass with the drag curve of the shell over the Mach number, fitted to the firing table; air that gets
//            thinner and colder with height; wind; the drift of a spinning shell; the spread of the gun
//   ground   the shell as a rigid body in the plane of its path. Every patch of its skin that moves into the soil feels
//            strength + inertia of the soil, less near the surface, which gives way upward. So a flat hit turns the nose up
//            and the shell comes out again; a steep one stays in. Nothing decides on a ricochet beforehand
//   crater   the soil along the path takes up the energy; what lies shallow is thrown out. A burst: volume by its charge
//   thrown   speeds by the scaling of craters (fast from the middle, slow at the rim), clods and grains with drag

#pragma once

#include <vector>

namespace Shot
{
	constexpr double Gravity = 9.81;
	constexpr double Pi = 3.14159265358979323846;

	struct FVec
	{
		double X = 0, Y = 0, Z = 0;
		FVec() = default;
		FVec(double InX, double InY, double InZ) : X(InX), Y(InY), Z(InZ) {}
		FVec operator+(const FVec& B) const { return {X + B.X, Y + B.Y, Z + B.Z}; }
		FVec operator-(const FVec& B) const { return {X - B.X, Y - B.Y, Z - B.Z}; }
		FVec operator*(double S) const { return {X * S, Y * S, Z * S}; }
		double Dot(const FVec& B) const { return X * B.X + Y * B.Y + Z * B.Z; }
		FVec Cross(const FVec& B) const { return {Y * B.Z - Z * B.Y, Z * B.X - X * B.Z, X * B.Y - Y * B.X}; }
		double Size() const;
		FVec Unit() const;                       // X axis when there is no direction
	};

	/** Random numbers that are the same on every machine. */
	struct FDice
	{
		unsigned State = 1;
		explicit FDice(unsigned Seed = 1) : State(Seed * 2654435761u + 12345u) {}
		double Flat();                           // 0..1
		double Normal();
	};

	enum { Hard, Field, Soft, SoilKinds };       // as TigerDrive.h
	enum { ArmourPiercing, HighExplosive, Machine, MachineTracer, ShellKinds };
	constexpr int DragPoints = 12;

	struct FShell
	{
		double Mass = 0, Calibre = 0, Length = 0, Nose = 0, Speed = 0;
		double Mach[DragPoints] = {}, Drag[DragPoints] = {};
		int Points = 0;
		double DriftFactor = 0;                  // sideways acceleration over g, at the muzzle
		double SpreadWide = 0, SpreadHigh = 0;   // standard deviation, rad
		double Tracer = 0, TracerPower = 0;      // s, cd
		double Charge = 0;                       // kg TNT
		double FuzeDelay = 0, FuzeForce = 0;     // s; deceleration that sets it off, in g
	};

	struct FSoil
	{
		double Density = 0, Strength = 0, Inertia = 0, Friction = 0;    // pressure = Strength + Inertia * Density * v^2
		double Open = 0;                         // calibres of depth after which the surface no longer gives way
		double PerVolume = 0;                    // J that a shell spends for each m3 it breaks out
		double PerCharge = 0;                    // m3 of crater for each kg TNT on the surface
		double Dust = 0;                         // part of the thrown soil that stays in the air
		double Clod = 0;                         // m, largest piece
		double Rise = 0;                         // kg of dust per kg of air that sweeps over it
		double Loose = 0;                        // kg/m2 that lie ready
	};

	struct FParams
	{
		FShell Shell[ShellKinds];
		FSoil Soil[SoilKinds];
		double AirDensity = 0, AirTemperature = 0;      // at sea level, K
		double Wind[2] = {};                     // m/s towards X and Y, 10 m above the ground
		double Rough = 0;                        // m, roughness of the land for the wind
		double ThrownEnergy = 0;                 // part of the spent energy that the thrown soil gets
		double ThrownSlope = 0;                  // exponent of the speed over the place in the crater
		double Carried = 0;                      // part of the lost momentum along the ground that the thrown soil gets
		// the gun: gas that follows the shell (Muzzle.h)
		double GunCharge = 0, GunHeat = 0, GunLoss = 0, GunVolume = 0, GunBore = 0, GasGamma = 0, GasR = 0;
		double GunSmoke = 0, GunBurn = 0, GunBlast = 0, GunHot = 0, SideShare = 0, SideAngle = 0, WindowBack = 0;
		double MgCharge = 0, MgSmoke = 0, MgHeat = 0, MgRate = 0, MgBelt = 0, MgChange = 0, MgTracerEach = 0, MgUnsteady = 0;
		double GunWhite = 0, BurstWhite = 0;     // part of the light that a grain of the smoke sends on and does not swallow
		double SmokeOptics = 0, DustOptics = 0;  // m2/kg of light taken out
		double DustSink = 0;                     // m/s
		double DustThreshold = 0;                // m/s of wind close to the ground
		double BurstSmoke = 0, BurstHeat = 0;    // kg per kg TNT; part of the energy left as heat

		bool Set(const char* Name, const double* Values, int Count);
		const char* Missing() const;             // name of a value that is not there yet
		/** Wind at a height above the ground. */
		FVec WindAt(double Above) const;
		double Density(double Height) const;
		double SoundSpeed(double Height) const;
	private:
		std::vector<bool> Have;
	};

	struct FFlight
	{
		int Kind = 0;
		FVec Place, Speed;
		double Time = 0;
		double Muzzle = 1;                       // m/s
		bool bTumbles = false;                   // after a ricochet: much more drag, no drift
		void Step(const FParams& P, double Dt, double Ground);
		double MachNumber(const FParams& P) const;
	};

	/** Direction with the spread of the gun. */
	FVec Aim(const FShell& S, const FVec& Bore, FDice& Dice);

	struct FCrater
	{
		FVec Place;                              // middle, on the surface
		FVec Along;                              // unit, on the surface
		double Length = 0, Radius = 0, Depth = 0, Volume = 0;    // Length: of the straight middle part
		/** Depth at a point (m, seen from above). */
		double At(double X, double Y) const;
		/** From the middle line to where the ground is untouched. */
		double Edge() const { return 1.2247 * Radius; }
	};

	struct FHit
	{
		bool bLeaves = false;                    // comes out again
		FVec Place, Speed;                       // where and how, or where it lies
		double Time = 0;                         // in the ground
		double Deepest = 0;
		double Spent = 0;                        // J
		bool bBursts = false;                    // in the ground; when it leaves: BurstIn > 0 says when it does
		double BurstIn = -1;                     // s after the end of the way in the ground, < 0: never
		FCrater Crater;
		double Thrown = 0;                       // kg
		double ThrownPart = 0;                   // m3 of the volume that is thrown
		FVec Drift;                              // m/s that all of it moves along the ground
		double ThrownJoule = 0;
	};

	/** The way through the ground. Normal: of the surface. */
	FHit Enter(const FParams& P, const FFlight& F, const FVec& Normal, int Soil);
	/** A charge at this depth below the surface (m; above it: < 0). */
	FHit Burst(const FParams& P, double Charge, const FVec& Place, const FVec& Normal, double Depth, int Soil);

	struct FPiece
	{
		FVec Place, Speed;
		double Size = 0;                         // m
		double Mass = 0;                         // kg that it stands for
		double Spin = 0;                         // rad/s
	};

	/** Pieces of the thrown soil; Count of them stand for all of it between the two sizes. */
	void Throw(const FParams& P, const FHit& Hit, const FVec& Normal, int Soil, int Count, double Smallest, double Largest,
		FDice& Dice, std::vector<FPiece>& Out);
	/** Flight of a piece with drag; Air: the wind there. */
	void Fly(const FParams& P, FPiece& Piece, const FVec& Air, double Dt);
}
