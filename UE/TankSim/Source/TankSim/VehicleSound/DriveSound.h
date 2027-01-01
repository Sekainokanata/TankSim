// From the driving model to the sound of the vehicle (engine independent C++).
//
// The game gives one moment per frame: where the vehicle is, how fast crank and sprockets turn, what
// the driver and the wheels do, and where the listener is. The sound needs the same per block of 256
// samples, made ahead of time on another thread. FTimeline keeps the last moments and reads between
// them, a little behind the game, so that uneven frame times are not heard.
//
// Used by UTankVehicleSoundComponent and sound/drive_check.

#pragma once

#include "tanksnd/tanksnd_c.h"

namespace TigerDrive
{
	class FDrive;
	struct FInput;
}

namespace DriveSound
{
	/** The ground (m, z of the world) at places evenly spaced on the straight line from the vehicle's origin to the listener. */
	struct FLand
	{
		static constexpr int Most = 129;          // tanksnd works with so many
		int Num = 0;                              // 0: level ground
		double Length = 0;                        // m
		float High[Most] = {};
		double At(double Distance) const;
	};

	struct FMoment
	{
		double Time = 0;                          // s, running on with the game's frames
		tanksnd_vehicle_input Input = {};
		tanksnd_vehicle_motion Motion = {};
		double HitAge[2][10] = {};                // s before Time, of Motion.hit
		tanksnd_vehicle_listener Listener = {};   // height over the ground at the vehicle; from Next: over the ground below it, where there is a Land
		double Floor = 0;                         // of the ground at the vehicle, m, z of the world
		FLand Land;                               // from Next: Land.Most places as far as the listener
		bool bListenerFollows = false;            // the listener is a camera tied to the vehicle
		int Squeal = TANKSND_SQUEAL_DRY;          // state of the tracks' pins and teeth, TANKSND_SQUEAL_*
		int FanStage = 1;                         // 0: their clutches are out
		int Engine = TANKSND_ENGINE_RUN;          // TANKSND_ENGINE_*
		double HandCrankRpm = 0;                  // of the inertia starter; stays while the lever is in
		bool bFires = false;                      // the main gun is fired in this frame; from Next: now
		tanksnd_vehicle_shot Shot = {};           // the elevation is always filled in
		struct FMachineGun
		{
			bool bFires = false;                  // the trigger is pressed
			double BeltChange = 0;                // s until a new belt lies in it, 0: there is one
		};
		FMachineGun Coax, Hull;
		double HullAim[2] = {};                   // of the machine gun in the hull against the vehicle: rad, + = left, + = up
		static constexpr int MaxImpacts = 8;
		int NumImpacts = 0;                       // projectiles that arrived in this frame; from Next: now
		tanksnd_hit Impacts[MaxImpacts] = {};
		double ImpactAge[MaxImpacts] = {};        // s before Time
		/** False when there are too many for one frame. */
		bool AddImpact(const tanksnd_hit& Impact, double Age);
	};

	/** What the vehicle and the driver do now; the turret and the listener stay with the caller. */
	void Read(const TigerDrive::FDrive& Drive, const TigerDrive::FInput& In, FMoment& Out);

	/** Steering positions of the driving model (0 straight, 1 left large ...) -> TANKSND_STEER_*. */
	int SteerOf(int Steer);

	/** One thread at a time. No allocation. */
	class FTimeline
	{
	public:
		/** The listener is given this many blocks late, to meet the sounds of the same moment (FTankVehicleSound). */
		explicit FTimeline(int InListenerLag) : ListenerLag(InListenerLag < MaxLag ? InListenerLag : MaxLag) {}

		void Add(const FMoment& Moment);

		/** The values at the end of the next block. False as long as there is nothing to play. */
		bool Next(FMoment& Out);

		/** Seconds played since the last moment came: large when the game stands still. */
		double Waiting() const { return SinceAdd; }

		/** Behind the last moment (s): two to three frames, so that there is one on both sides. */
		static constexpr double Behind = 0.045;

	private:
		static constexpr int Size = 32, MaxLag = 4;
		static constexpr double Gap = 0.3;        // a longer hole is a new start
		const FMoment& At(long long I) const { return Moments[I % Size]; }
		void Between(const FMoment& A, const FMoment& B, double U, FMoment& Out) const;
		void PlaceListener(FMoment& M, bool bCut, const FLand& From, const FLand& To, double U);
		void Hits(long long From, FMoment& Out);

		FMoment Moments[Size];
		long long Num = 0, Index = -1;            // added; the one that was passed last
		double Now = 0, SinceAdd = 0;
		int ListenerLag = 0;
		tanksnd_vehicle_listener Late[MaxLag + 1] = {};
		int LateNum = 0;
		bool bShot = false, bPulled[2] = {};      // since the last block; triggers of Coax, Hull
		tanksnd_vehicle_shot Shot = {};
		int NumImpacts = 0;
		tanksnd_hit Impacts[FMoment::MaxImpacts] = {};
		double Distance = -1;
	};
}
