#include "TankVehicleSound.h"

#include "../EngineSound/HL230ExhaustModel.h"
#include "../EngineSound/HL230IntakeModel.h"

#include <cstdio>

namespace TankVehicleSound
{
	namespace
	{
		constexpr double Pi = 3.14159265358979323846;
	}

	FTankVehicleSound::~FTankVehicleSound()
	{
		tanksnd_vehicle_destroy(Vehicle);
		if (Interior)
		{
			tanksnd_interior_destroy(Interior);
		}
		if (Bank)
		{
			tanksnd_interior_bank_free(Bank);
		}
		if (Data)
		{
			tanksnd_data_free(Data);
		}
		delete Intake;
		delete Exhaust;
	}

	void FTankVehicleSound::SetError(const char* Text)
	{
		std::snprintf(ErrorText, sizeof(ErrorText), "%s", Text);
	}

	bool FTankVehicleSound::Init(const FSettings& S)
	{
		if (tanksnd_api_version() != TANKSND_API_VERSION)
		{
			SetError("tanksnd.lib is older than its header: rebuild ThirdParty/tanksnd");
			return false;
		}
		Data = tanksnd_data_load(S.DataDir, ErrorText, sizeof(ErrorText));
		if (!Data)
		{
			return false;
		}
		Vehicle = tanksnd_vehicle_create(Data, S.StartGear, S.StartRpm, S.Seed, ErrorText, sizeof(ErrorText));
		if (!Vehicle)
		{
			return false;
		}
		tanksnd_vehicle_separate_auxiliaries(Vehicle, 1);
		if (S.InteriorDir)
		{
			const char* States[3] = {S.HatchState, nullptr, nullptr};
			int NumStates = 1;
			if (S.bAllHatchStates)
			{
				NumStates = 0;   // null list = every state in the files
			}
			Bank = tanksnd_interior_bank_load(S.InteriorDir, S.Crew, NumStates ? States : nullptr, NumStates, ErrorText, sizeof(ErrorText));
			if (Bank)
			{
				const int StateIndex = tanksnd_interior_state_index(Bank, S.HatchState);
				Interior = tanksnd_interior_create(Bank, StateIndex < 0 ? 0 : StateIndex);
				NumInteriorPoints = tanksnd_vehicle_set_interior(Vehicle, Interior, Bank);
			}
		}

		HL230Sound::FParams P = HL230Sound::DefaultParams();
		P.SampleRate = TANKSND_SAMPLE_RATE;
		Exhaust = new HL230Sound::FExhaustModel(P);
		Intake = new HL230Sound::FIntakeModel(P, HL230Sound::DefaultIntakeParams());
		Exhaust->Burns = &FTankVehicleSound::Burns;
		Exhaust->BurnsContext = this;
		// fill the pipes at the starting speed (v1entry: 0.6 s)
		Exhaust->Rpm = Intake->Rpm = S.StartRpm;
		for (int I = 0; I < TANKSND_SAMPLE_RATE * 6 / 10; ++I)
		{
			Exhaust->ProcessSample();
			Intake->ProcessSample();
		}
		return true;
	}

	void FTankVehicleSound::Begin(int Frame, const tanksnd_vehicle_input& In)
	{
		tanksnd_vehicle_begin(Vehicle, Frame, &In);
		FState& S = Frames[Frame].State;
		const tanksnd_drivetrain* D = tanksnd_vehicle_drivetrain(Vehicle);
		S.Speed = tanksnd_drivetrain_vehicle_speed(D)[BlockSize - 1];
		S.Gear = tanksnd_drivetrain_gear(D);
		S.FanStage = tanksnd_vehicle_fans(Vehicle) ? tanksnd_vehicle_fan_stage(Vehicle) : 0;
		S.FanSpeed = tanksnd_vehicle_fan_speed(Vehicle, 0);
		tanksnd_vehicle_pose(Vehicle, S.Pose);
	}

	/** The next cylinder of the exhaust: in the order of the starting engine, which has as many of them per turn. */
	bool FTankVehicleSound::Burns(void* Context)
	{
		FTankVehicleSound& S = *static_cast<FTankVehicleSound*>(Context);
		if (S.Ignition < 0)
		{
			return S.Ignition == -1;
		}
		if (S.Used == S.Decided)
		{
			return S.Decided > 0 && S.Cylinders[(S.Decided - 1) % MaxCylinders];
		}
		return S.Cylinders[S.Used++ % MaxCylinders];
	}

	void FTankVehicleSound::Engine(int Frame)
	{
		FFrame& F = Frames[Frame];
		const int* Fired = nullptr;
		Ignition = tanksnd_vehicle_ignition(Vehicle, Frame, &Fired);
		Exhaust->bIdleStop = Ignition != -1;
		if (Ignition < 0)
		{
			Decided = Used = 0;
		}
		for (int I = 0; I < Ignition; ++I)
		{
			Cylinders[Decided++ % MaxCylinders] = Fired[I] != 0;
		}
		const double* Omega = tanksnd_vehicle_engine_omega(Vehicle, Frame);
		const double* EngineLoad = tanksnd_vehicle_v1_load(Vehicle, Frame);
		const double K = Exhaust->Rho0 / (4.0 * Pi);      // dU/dt of an outlet -> Pa*m at 1 m
		for (int I = 0; I < BlockSize; ++I)
		{
			Exhaust->Rpm = Intake->Rpm = Omega[I] > 0.0 ? Omega[I] * 30.0 / Pi : 0.0;
			Exhaust->Load = Intake->Load = EngineLoad[I];
			Exhaust->ProcessSample();
			// bank 0 (cylinders 1-6) feeds the right-hand muffler (D 655/31c p.62, v1entry BANK0_SIDE)
			F.ExhaustR[I] = static_cast<float>(K * Exhaust->DUDt[0]);
			F.ExhaustL[I] = static_cast<float>(K * Exhaust->DUDt[1]);
			F.Intake[I] = static_cast<float>(Intake->ProcessSample());
		}
		F.State.Rpm = Exhaust->Rpm;
		F.State.Load = Exhaust->Load;
		F.State.CrankAngle = Exhaust->Theta;
		F.State.FiredCount = Exhaust->FiredCount;
	}

	void FTankVehicleSound::Hear(int Frame, const tanksnd_vehicle_listener& Listener, float* Left, float* Right)
	{
		FFrame& F = Frames[Frame];
		tanksnd_vehicle_render(Vehicle, Frame, F.ExhaustL, F.ExhaustR, F.Intake, &Listener, Left, Right);
	}

	void FTankVehicleSound::ProcessBlock(const tanksnd_vehicle_input& In, const tanksnd_vehicle_listener& Listener, float* Left, float* Right)
	{
		Begin(0, In);
		Engine(0);
		Auxiliaries(0);
		Hear(0, Listener, Left, Right);
		Heard = Frames[0].State;
	}

	namespace
	{
		struct FStages
		{
			FTankVehicleSound* Sound;
			const tanksnd_vehicle_input* In;
			const tanksnd_vehicle_listener* Listener;
			float* Left;
			float* Right;
			long long Block;
		};
	}

	void FTankVehicleSound::RunStage(void* Context, int Index)
	{
		const FStages& S = *static_cast<const FStages*>(Context);
		const int Behind = Index == 3 ? 1 : Index;   // blocks; the auxiliaries need what Begin left, as the engine
		const int Frame = static_cast<int>((S.Block + TANKSND_VEHICLE_FRAMES - Behind) % TANKSND_VEHICLE_FRAMES);
		if (Index == 0)
		{
			S.Sound->Begin(Frame, *S.In);
		}
		else if (Index == 1 && S.Block >= 1)
		{
			S.Sound->Engine(Frame);
		}
		else if (Index == 2 && S.Block >= 2)
		{
			S.Sound->Hear(Frame, *S.Listener, S.Left, S.Right);
		}
		else if (Index == 3 && S.Block >= 1)
		{
			S.Sound->Auxiliaries(Frame);
		}
	}

	void FTankVehicleSound::ProcessBlockParallel(const tanksnd_vehicle_input& In, const tanksnd_vehicle_listener& Listener, float* Left,
		float* Right, void (*RunStages)(void* RunContext, FJob Job, void* Context), void* RunContext)
	{
		FStages Stages{this, &In, &Listener, Left, Right, BlockIndex};
		if (BlockIndex < ParallelLatencyBlocks)
		{
			for (int I = 0; I < BlockSize; ++I)
			{
				Left[I] = Right[I] = 0.f;
			}
		}
		RunStages(RunContext, &FTankVehicleSound::RunStage, &Stages);
		if (BlockIndex >= ParallelLatencyBlocks)
		{
			Heard = Frames[(BlockIndex + 1) % TANKSND_VEHICLE_FRAMES].State;
		}
		++BlockIndex;
	}

	bool FTankVehicleSound::SetHatches(const char* State, double FadeSeconds)
	{
		const int I = Bank ? tanksnd_interior_state_index(Bank, State) : -1;
		if (I < 0)
		{
			return false;
		}
		tanksnd_interior_set_state(Interior, I, FadeSeconds);
		return true;
	}

	void FTankVehicleSound::SetHeadset(bool bOn)
	{
		if (Interior)
		{
			tanksnd_interior_set_headset(Interior, bOn ? 1 : 0, 1, 1);
		}
	}
}
