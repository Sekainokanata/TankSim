// Sound of the whole tank, block by block (engine independent C++).
//
// Joins the two halves of the sound that are kept apart by origin:
//   - ThirdParty/tanksnd (tanksnd_vehicle_*): drivetrain, tracks, auxiliaries, the outdoor
//     propagation and the baked interior;
//   - HL230Sound (../EngineSound): exhaust and intake of the engine.
// The drivetrain's crank gives the engine models their speed and load; the exhaust outlets, the
// intake and everything else then go through one mix to the two ears.
//
// Used by UTankVehicleSoundComponent (UE) and sound/vehicle_check (stand-alone check against the
// Python scenes). Construction allocates; ProcessBlock allocates nothing. No std containers and no
// exceptions here (UE Live Coding), the library reports errors as text.

#pragma once

#include "tanksnd/tanksnd_c.h"

namespace HL230Sound
{
	class FExhaustModel;
	class FIntakeModel;
}

namespace TankVehicleSound
{
	constexpr int BlockSize = TANKSND_BLOCK;

	struct FSettings
	{
		const char* DataDir = nullptr;        // ThirdParty/tanksnd/data (UTF-8)
		const char* InteriorDir = nullptr;    // the baked bank (index.json, ir_*.f32); null = no interior
		const char* Crew = "driver";          // commander, gunner, loader, driver, radio_operator
		const char* HatchState = "closed";    // the first of the states: closed, open, commander_open
		int StartGear = 0;
		double StartRpm = 800.0;
		unsigned long long Seed = 7;
		bool bAllHatchStates = false;         // load all baked states (about 60 MB of memory each) for SetHatches
	};

	class FTankVehicleSound
	{
	public:
		FTankVehicleSound() = default;
		~FTankVehicleSound();
		FTankVehicleSound(const FTankVehicleSound&) = delete;
		FTankVehicleSound& operator=(const FTankVehicleSound&) = delete;

		/** False on failure; Error() says why. A missing interior bank is not a failure (HasInterior). */
		bool Init(const FSettings& Settings);
		const char* Error() const { return ErrorText; }
		bool HasInterior() const { return Interior != nullptr; }
		int InteriorPoints() const { return NumInteriorPoints; }

		/** One block of BlockSize samples: ear pressures in Pa. */
		void ProcessBlock(const tanksnd_vehicle_input& In, const tanksnd_vehicle_listener& Listener, float* Left, float* Right);

		/**
		 * The same, two blocks later, with the stages of three consecutive blocks at the same time:
		 * drivetrain and tracks / engine, auxiliaries / hearing. RunStages must call
		 * Job(Context, 0..NumStages - 1), in any order or at once, and return when all are done. Do not mix with ProcessBlock.
		 */
		using FJob = void (*)(void* Context, int Index);
		void ProcessBlockParallel(const tanksnd_vehicle_input& In, const tanksnd_vehicle_listener& Listener, float* Left, float* Right,
			void (*RunStages)(void* RunContext, FJob Job, void* Context), void* RunContext);
		static constexpr int ParallelLatencyBlocks = 2;
		static constexpr int NumStages = 4;

		/** Between blocks, on the thread that calls ProcessBlock. */
		bool Fire(const tanksnd_vehicle_shot& Shot) { return tanksnd_vehicle_fire(Vehicle, &Shot) == 0; }
		/** The trigger of the coaxial machine gun, elevation in rad; seconds until a new belt lies in it, 0 when there is one. */
		bool SetCoax(bool bTrigger, double BeltChange, double Elevation)
		{
			return tanksnd_vehicle_coax(Vehicle, bTrigger ? 1 : 0, Elevation) == 0 && tanksnd_vehicle_coax_belt(Vehicle, BeltChange) == 0;
		}
		/** The same of the one in the hull; its direction against the vehicle in rad, + = left, + = up. */
		bool SetHullGun(bool bTrigger, double BeltChange, double Yaw, double Pitch)
		{
			return tanksnd_vehicle_bow_mg(Vehicle, bTrigger ? 1 : 0, Yaw, Pitch) == 0 && tanksnd_vehicle_bow_mg_belt(Vehicle, BeltChange) == 0;
		}
		/** The ground from the vehicle to the listener (m, any datum), evenly spaced; Num 0: level. The listener's height is then the one over its own ground. */
		void SetLand(const float* High, int Num)
		{
			if (Num >= 2 || bHilly)
			{
				tanksnd_vehicle_set_terrain(Vehicle, High, Num);
			}
			bHilly = Num >= 2;
		}
		/** TANKSND_SQUEAL_*, dB on top of the data's squeal.gain_db. */
		void SetSqueal(int State, double GainDb) { tanksnd_vehicle_set_squeal(Vehicle, State, GainDb); }
		/** A projectile arrives. False without the data or when there are too many at a time. */
		bool Impact(const tanksnd_hit& Hit) { return tanksnd_vehicle_hit(Vehicle, &Hit) == 0; }
		/** Stage 1 or 2 of the cooling fans; 0: their clutches are out, they run down and are silent. */
		void SetFanStage(int Stage)
		{
			if (Stage > 0) { tanksnd_vehicle_set_fan_stage(Vehicle, Stage); }
			tanksnd_vehicle_set_fans(Vehicle, Stage > 0 ? 1 : 0);
		}
		bool SetHatches(const char* State, double FadeSeconds = 0.3);
		void SetHeadset(bool bOn);
		/** TANKSND_ENGINE_*: only while the host moves the vehicle (tanksnd_vehicle_follow). */
		void SetEngine(int What, double HandCrankRpm = 0)
		{
			if (What == TANKSND_ENGINE_HAND_CRANK || What == TANKSND_ENGINE_HAND_LEVER)
			{
				tanksnd_vehicle_set_hand_crank(Vehicle, HandCrankRpm);
			}
			tanksnd_vehicle_engine(Vehicle, What);
		}
		tanksnd_vehicle* Get() const { return Vehicle; }

		/** The state at the end of the block that was heard last. */
		struct FState
		{
			double Rpm = 0.0, Load = 0.0;
			double CrankAngle = 0.0;          // 0..720, as AEngineCrankDriver
			double Speed = 0.0;               // m/s
			double Pose[3] = {0.0, 0.0, 0.0}; // x, y (m), yaw (rad, + = left), tanksnd world
			int Gear = 0, FanStage = 1;       // stage 0: clutches out
			double FanSpeed = 0.0;            // rad/s, of the fans on the left
			long long FiredCount = 0;
		};
		const FState& State() const { return Heard; }
		// With tanksnd_vehicle_follow(Get(), motion) before every block the host moves the vehicle (DriveSound.h).

	private:
		void SetError(const char* Text);
		struct FFrame
		{
			FState State;
			float ExhaustL[BlockSize] = {}, ExhaustR[BlockSize] = {}, Intake[BlockSize] = {};
		};
		void Begin(int Frame, const tanksnd_vehicle_input& In);
		void Engine(int Frame);
		void Auxiliaries(int Frame) { tanksnd_vehicle_auxiliaries(Vehicle, Frame); }
		void Hear(int Frame, const tanksnd_vehicle_listener& Listener, float* Left, float* Right);
		static void RunStage(void* Context, int Index);
		static bool Burns(void* Context);

		tanksnd_data* Data = nullptr;
		tanksnd_vehicle* Vehicle = nullptr;
		tanksnd_interior_bank* Bank = nullptr;
		tanksnd_interior* Interior = nullptr;
		HL230Sound::FExhaustModel* Exhaust = nullptr;
		HL230Sound::FIntakeModel* Intake = nullptr;
		int NumInteriorPoints = 0;
		bool bHilly = false;
		FFrame Frames[TANKSND_VEHICLE_FRAMES];
		FState Heard;
		// cylinders whose burning is decided while the engine starts; the engine stage only
		static constexpr unsigned MaxCylinders = 256;
		bool Cylinders[MaxCylinders] = {};
		unsigned Decided = 0, Used = 0;
		int Ignition = -1;
		long long BlockIndex = 0;             // blocks begun by ProcessBlockParallel
		char ErrorText[256] = {};
	};
}
