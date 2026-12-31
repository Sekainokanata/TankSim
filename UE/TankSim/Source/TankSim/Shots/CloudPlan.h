// What the graphics card has to do for a cloud (Cloud.h): the passes of UE/TankSim/Shaders/ShotCloud.ush one after the other, with their
// numbers. No Unreal here: sim/shot_check runs the same passes with a C++ compiler and compares them with FCloud.
//
// FCloud sets the first state up, with the puffs and the dust of the blast. From then on the card keeps the air to itself; only four
// times four sums come back, some frames late: how fast the air is (for the length of the steps) and how far the cloud reaches
// (for a wider grid).

#pragma once

#include "Cloud.h"

namespace Shot
{
	/** Names and order as in ShotCloud.usf. */
	enum ECloudKernel
	{
		CloudFloor, CloudSolid, CloudOpen, CloudShare, CloudCurl, CloudTurn, CloudPush, CloudDiverge, CloudSmooth, CloudZero, CloudRestrict, CloudProlong,
		CloudProject, CloudForth, CloudCarry, CloudRegrid, CloudColumns, CloudRows, CloudTotal, CloudScale, CloudLook, CloudSoft, CloudSun, CloudPicture, CloudGive,
		CloudFineBegin, CloudStir, CloudFineGive, CloudFinePush, CloudFineForth, CloudFineCarry, CloudFineDown, CloudFineRegrid, CloudFineSun, CloudKernels
	};

	struct FCloudPass
	{
		static constexpr int Slots = 32;         // of four numbers
		int Kernel = 0;
		int Count[3] = {};                       // threads
		float C[4 * Slots] = {};                 // CloudC
	};

	/** What the card begins with. */
	struct FCloudStart
	{
		std::vector<float> Air;                  // four for each cube: speed, light
		std::vector<float> Matter;               // two: smoke, dust
		std::vector<float> Heights;              // of the ground
		std::vector<int> Kinds, Loose;           // of the ground; dust that lies ready, 10 mg/m2
	};

	class FCloudPlan
	{
	public:
		static constexpr int Levels = 4, AllCubes = 267407;       // of the pressure, with one more cube all round
		static constexpr int Sums = 4 + 4 * FCloud::Ny + 3 * FCloud::Nx * FCloud::Ny;      // of four numbers; the first four come back

		static constexpr int Finer = 2;                           // small cubes of smoke and dust along a cube of the air; the picture has them too

		/** Goes on from here instead of the cloud. */
		void Begin(const FCloud& From, FCloudStart& Out);
		void Boxes(const std::vector<FBox>& There) { Tank = There; }
		/** More air with its motion, from the next Run on, in parts that overlap: the smoke of the machine gun comes shot by shot. */
		void Give(const FPuff* Parts, int Count);
		/** So far inside the grid (cubes) that it can go on there. */
		bool Holds(const FVec& Place, double Cubes) const;
		/** Passes for so much time, in at most Most steps, and for a picture at the end. Gives the time. */
		double Run(double Seconds, int Most, const FVec& Sun, std::vector<FCloudPass>& Out);
		/** The sums that the passes up to this mark left (Mark after Run), four times four numbers. False: they can not be true and change nothing. */
		bool Hear(const float* Numbers, int Of);
		/** The next Run begins with a wider grid. */
		void Wider() { bNear = true; }

		/** Of the sums of the last Run; 0 when it made none, then there is nothing to read back. */
		int Mark() const { return bSummed ? Number : 0; }
		bool Over() const { return bOver; }
		double Time() const { return Clock; }
		double Cell() const { return H; }
		FVec Corner() const { return Origin; }
		int Steps() const { return Stepped; }
		/** Where there may be anything to see, in cubes from the corner: what was heard last, and as far as it can have gone since. */
		void Reach(FVec& Low, FVec& High) const;

		/** Heard last. */
		double SmokeMass = 0, DustMass = 0, Fastest = 0, Thick = 0;
		bool bFine = true;                       // before Begin; false: smoke and dust on the cubes of the air, as FCloud
		int Margin = 6;                          // cubes; closer to the border the grid grows. The sums come late, so more than in FCloud

	private:
		struct FMark { int Number; double Clock, H; FVec Origin; };
		FCloudPass Make(int Kernel, int X, int Y, int Z) const;
		void Level(FCloudPass& Pass, int Slot, int Level) const;
		void Solids(std::vector<FCloudPass>& Out) const;
		void Pressure(std::vector<FCloudPass>& Out, int AtLevel) const;
		void Add(std::vector<FCloudPass>& Out, int Kernel) const;
		void AddFine(std::vector<FCloudPass>& Out, int Kernel, int From, int To, double Last = 0) const;
		void AddSums(std::vector<FCloudPass>& Out, double Volumes);

		FParams P;
		FGroundPatch Land;
		std::vector<FBox> Tank;
		FVec Origin, Frame, SunWay;
		double H = 0.2, Clock = 0, Dt = 0;
		int Number = 0, Grown = 0, Stepped = 0;  // sums asked for; the first ones of the present grid
		struct FWave { FVec Along, Way; double Phase, Rate; };     // of the eddies between the cubes: radians for each cube, part of the speed, radians, radians for each cube of way
		std::vector<FWave> Waves;
		int Half = 0;                            // of the fine cubes that counts
		double LastVolumes = 0;                  // of the last sums, 0: there are none
		bool bOver = true, bFirst = true, bSummed = false;
		struct FGift { FPuff Puff; double Sigma; };
		std::vector<FGift> Given;                // for the next Run
		struct FNews { int Number; double Clock; FVec Place; double Half; };
		std::vector<FNews> News;                 // puffs that are in no sum yet: from this one on they are
		std::vector<FMark> Marks;                // that have not been heard yet
		FMark Heard = {0, 0, 1, {}};
		double Low[3] = {}, High[3] = {};        // of the cloud, cubes of the grid of Heard
		double MiddleX = 0, MiddleY = 0;         // cubes
		bool bNear = false;
	};
}
