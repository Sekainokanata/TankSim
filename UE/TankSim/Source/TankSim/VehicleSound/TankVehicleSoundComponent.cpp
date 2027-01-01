#include "TankVehicleSoundComponent.h"

#include "DriveSound.h"
#include "Playback.h"
#include "TankVehicleSound.h"
#include "VehicleScene.h"

#include "Async/ParallelFor.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"
#include "HAL/Runnable.h"
#include "HAL/RunnableThread.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Misc/ScopeLock.h"
#include "Sound/SoundGenerator.h"

#include <atomic>
#include <cmath>

DEFINE_LOG_CATEGORY_STATIC(LogVehicleSound, Log, All);

namespace VehicleSoundConsole
{
	constexpr float UseProperty = -100.f;
	static TAutoConsoleVariable<float> Throttle(TEXT("TankSim.VehicleSound.Throttle"), UseProperty, TEXT("0..1, -100 = the component's property"));
	static TAutoConsoleVariable<float> Clutch(TEXT("TankSim.VehicleSound.Clutch"), UseProperty, TEXT("Clutch pedal 0..1 (1 = down), -100 = property"));
	static TAutoConsoleVariable<float> Gear(TEXT("TankSim.VehicleSound.Gear"), UseProperty, TEXT("-1 reverse, 0 neutral, 1..8, -100 = property"));
	static TAutoConsoleVariable<float> FanStage(TEXT("TankSim.VehicleSound.FanStage"), UseProperty, TEXT("Cooling fan stage 1 or 2, 0 = clutches out, -100 = property"));
	static TAutoConsoleVariable<float> Inside(TEXT("TankSim.VehicleSound.Inside"), UseProperty, TEXT("1 = at the crew position, 0 = at the camera, -100 = property"));
	static TAutoConsoleVariable<float> Traverse(TEXT("TankSim.VehicleSound.Traverse"), UseProperty, TEXT("Traverse pedal -1..1, -100 = property"));

	static float Get(const TAutoConsoleVariable<float>& Variable, float Property)
	{
		const float V = Variable.GetValueOnGameThread();
		return V > UseProperty + 1.f ? V : Property;
	}

	template <class F>
	static void ForEachComponent(UWorld* World, F&& Function)
	{
		if (!World)
		{
			return;
		}
		for (TActorIterator<AActor> It(World); It; ++It)
		{
			TInlineComponentArray<UTankVehicleSoundComponent*> Found(*It);
			for (UTankVehicleSoundComponent* C : Found)
			{
				Function(C);
			}
		}
	}

	static FAutoConsoleCommandWithWorldAndArgs Capture(TEXT("TankSim.VehicleSound.Capture"),
		TEXT("Write the next N seconds as played (Pa, float WAV) to Saved/VehicleSound/capture.wav"),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
		{
			const float Seconds = Args.Num() > 0 ? FCString::Atof(*Args[0]) : 5.f;
			ForEachComponent(World, [Seconds](UTankVehicleSoundComponent* C) { C->StartCapture(Seconds, TEXT("capture")); });
		}));

	static FAutoConsoleCommandWithWorldAndArgs Scene(TEXT("TankSim.VehicleSound.Scene"),
		TEXT("Play a scene file from a fresh start and write its clip to Saved/VehicleSound/<name>.wav"),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
		{
			if (Args.Num() > 0)
			{
				const FString File = FString::Join(Args, TEXT(" "));
				ForEachComponent(World, [&File](UTankVehicleSoundComponent* C) { C->PlayScene(File); });
			}
		}));
}

// ------------------------------------------------------------------ worker

/** Owns the model; makes blocks ahead of the audio thread. */
class FVehicleSoundWorker : public FRunnable
{
public:
	/** What the game thread sets. */
	struct FControls
	{
		tanksnd_vehicle_input Input = {};
		tanksnd_vehicle_listener Listener = {};
		int32 Gear = 0;
		int32 FanStage = 1;
		int32 Ground = TANKSND_PROP_GROUND_GRASS;
		int32 Hatches = 0;
		int32 Squeal = TANKSND_SQUEAL_DRY;       // from the game when it moves the vehicle
		float SquealDb = 0.f;
		bool bHeadset = false;
		bool bHold = true;
	};
	struct FConfig
	{
		FString DataDir, InteriorDir;
		FString Crew;
		bool bAllHatchStates = true;
		double StartRpm = 800.0;
		int32 BlocksAhead = 10;
		double Pose[3] = {0.0, 0.0, 0.0};
		bool bFollow = false;                    // the game moves the vehicle
	};
	struct FStatus
	{
		TankVehicleSound::FTankVehicleSound::FState State;
		bool bReady = false, bInterior = false;
		float WorkMs = 0.f, WorstMs = 0.f;      // per block, last second
		int32 InteriorPoints = 0;
		int64 Blocks = 0;
	};
	struct FCapture
	{
		TArray<float> Samples;                   // interleaved, Pa
		FString Name;
		int32 Silent = 0;                        // samples that were missing while it ran
	};

	FVehicleSoundWorker(const FConfig& InConfig, const FControls& InControls)
		: Config(InConfig), Controls(InControls)
	{
		Ring.SetNumZeroed(RingFrames * 2);
		Wake = FPlatformProcess::GetSynchEventFromPool(false);
		Thread.Reset(FRunnableThread::Create(this, TEXT("TankVehicleSound"), 0, TPri_AboveNormal));
	}

	virtual ~FVehicleSoundWorker() override
	{
		Shutdown();
		FPlatformProcess::ReturnSynchEventToPool(Wake);
	}

	void Shutdown()
	{
		bStop = true;
		Wake->Trigger();
		if (Thread)
		{
			Thread->WaitForCompletion();
			Thread.Reset();
		}
	}

	// ---- game thread
	void SetControls(const FControls& In)
	{
		FScopeLock Lock(&ControlLock);
		Controls = In;
	}
	void AddMoment(const DriveSound::FMoment& Moment)
	{
		FScopeLock Lock(&ControlLock);
		if (NewMoments.Num() < 64)               // nobody takes them while the data are loaded
		{
			NewMoments.Add(Moment);
		}
		else
		{
			NewMoments.Last() = Moment;
		}
	}
	FStatus GetStatus() const
	{
		FScopeLock Lock(&ControlLock);
		return Status;
	}
	void PlayScene(TUniquePtr<TankVehicleSound::FVehicleScene> Scene, const FString& Name)
	{
		FScopeLock Lock(&ControlLock);
		PendingScene = MoveTemp(Scene);
		PendingSceneName = Name;
	}
	void StartCapture(int32 Frames, const FString& Name)
	{
		BeginCapture(Frames, Name, ReadPos.load());
	}
	bool TakeCapture(FCapture& Out)
	{
		if (!bCaptureDone.exchange(false))
		{
			return false;
		}
		FScopeLock Lock(&CaptureLock);
		Out = MoveTemp(Capture);
		Capture = FCapture();
		return true;
	}
	std::atomic<float> FullScalePa{20.f};
	std::atomic<bool> bLiftQuiet{false};
	std::atomic<bool> bHeardInside{false};
	std::atomic<int64> MissingFrames{0};
	std::atomic<float> PlayedDb{0.f};
	std::atomic<float> Peak{0.f};                // of the full scale, since it was last taken

	// ---- audio thread
	void Read(float* Out, int32 NumFrames)
	{
		const uint64 R = ReadPos.load(std::memory_order_relaxed);
		const uint64 Available = WritePos.load(std::memory_order_acquire) - R;
		const int32 Num = static_cast<int32>(FMath::Min<uint64>(Available, NumFrames));
		const float Target = 1.f / FMath::Max(FullScalePa.load(), 0.1f);
		if (Gain <= 0.f)
		{
			Gain = Target;
		}
		Playback.bLiftQuiet = bLiftQuiet.load();
		Playback.bInside = bHeardInside.load();
		double Sum = 0.0;
		float Highest = Peak.load();
		for (int32 I = 0; I < Num; ++I)
		{
			Gain += (Target - Gain) * (1.f / (0.1f * TANKSND_SAMPLE_RATE));
			const uint64 At = ((R + I) & (RingFrames - 1)) * 2;
			for (int32 C = 0; C < 2; ++C)
			{
				const float P = Ring[At + C];
				Sum += static_cast<double>(P) * P;
				Highest = FMath::Max(Highest, FMath::Abs(P * Gain));
				Out[2 * I + C] = P * Gain;
			}
			Playback.Process(Out[2 * I], Out[2 * I + 1]);
		}
		Peak = Highest;
		for (int32 I = Num * 2; I < NumFrames * 2; ++I)
		{
			Out[I] = 0.f;
		}
		if (bCapturing.load(std::memory_order_acquire))
		{
			const uint64 Start = CaptureStart;
			for (int32 I = 0; I < Num && CaptureFill < CaptureFrames; ++I)
			{
				if (R + I >= Start)
				{
					const uint64 At = ((R + I) & (RingFrames - 1)) * 2;
					Capture.Samples[2 * CaptureFill] = Ring[At];
					Capture.Samples[2 * CaptureFill + 1] = Ring[At + 1];
					++CaptureFill;
				}
			}
			if (R + NumFrames > Start)
			{
				Capture.Silent += NumFrames - Num;
			}
			if (CaptureFill >= CaptureFrames)
			{
				bCapturing = false;
				bCaptureDone = true;
			}
		}
		if (bPlaying && Num < NumFrames)
		{
			MissingFrames += NumFrames - Num;
		}
		PlayedDb = static_cast<float>(10.0 * std::log10(FMath::Max(Sum / FMath::Max(2 * Num, 1), 1e-14) / 4e-10));
		ReadPos.store(R + Num, std::memory_order_release);
		Wake->Trigger();
	}

	// ---- worker thread
	virtual uint32 Run() override
	{
		using namespace TankVehicleSound;
		TUniquePtr<FTankVehicleSound> Sound = Make(Config.StartRpm);
		if (Sound)
		{
			tanksnd_vehicle_set_pose(Sound->Get(), Config.Pose);
		}
		TUniquePtr<FVehicleScene> Scene;
		FString SceneName;
		FControls Now;
		tanksnd_vehicle_input Input = {};
		tanksnd_vehicle_listener Listener = {};
		float Left[BlockSize], Right[BlockSize];
		double WorkSum = 0.0, WorkWorst = 0.0;
		int32 WorkCount = 0;
		DriveSound::FTimeline Timeline(FTankVehicleSound::ParallelLatencyBlocks);
		DriveSound::FMoment Moment;
		TArray<DriveSound::FMoment> Taken;
		float Fade = 0.f, FadeTo = 0.f;
		bool bAsleep = true;
		while (!bStop && Sound)
		{
			{
				FScopeLock Lock(&ControlLock);
				Now = Controls;
				Swap(Taken, NewMoments);
				if (PendingScene)
				{
					Scene = MoveTemp(PendingScene);
					SceneName = PendingSceneName;
				}
			}
			for (const DriveSound::FMoment& M : Taken)
			{
				Timeline.Add(M);
			}
			Taken.Reset();
			if (!SceneName.IsEmpty())
			{
				// fresh model, run-up without sound, then the clip in real time
				bPlaying = false;
				Sound.Reset();
				Sound = Make(800.0);
				Applied = FApplied();
				if (!Sound)
				{
					break;
				}
				Scene->Prepare(*Sound);
				SceneCapture = SceneName;
				SceneName.Reset();
			}
			if (WritePos.load() - ReadPos.load(std::memory_order_acquire) >= static_cast<uint64>(Config.BlocksAhead) * BlockSize)
			{
				Wake->Wait(5);
				continue;
			}
			const bool bFollows = Config.bFollow && !Scene;
			if (bFollows)
			{
				// silence before the game gives something and when it stops
				const bool bPlay = Timeline.Next(Moment) && Timeline.Waiting() < 0.25;
				FadeTo = bPlay ? 1.f : 0.f;
				if (!bPlay && Fade <= 0.f)
				{
					FMemory::Memzero(Left);
					FMemory::Memzero(Right);
					Push(Left, Right, BlockSize);
					bAsleep = true;
					continue;
				}
				if (bAsleep)
				{
					Moment.Motion.drive.jump = 1;
					bAsleep = false;
				}
			}
			const double T0 = FPlatformTime::Seconds();
			if (Scene)
			{
				tanksnd_vehicle_follow(Sound->Get(), nullptr);
				if (!Scene->Next(*Sound, Input, Listener))
				{
					Scene.Reset();                 // back to the controls, from the state the scene ended in
					tanksnd_vehicle_set_pose(Sound->Get(), Config.Pose);
					Applied = FApplied();
					continue;
				}
				if (Scene->InClip() && !SceneCapture.IsEmpty())
				{
					BeginCapture(static_cast<int32>(Scene->ClipBlocks()) * BlockSize, SceneCapture, WritePos.load());
					SceneCapture.Reset();
				}
			}
			else if (bFollows)
			{
				Now.FanStage = Moment.FanStage;
				Now.Squeal = Moment.Squeal;
				Apply(*Sound, Now);
				tanksnd_vehicle_follow(Sound->Get(), &Moment.Motion);
				if (Moment.Listener.inside == 0)
				{
					Sound->SetLand(Moment.Land.High, Moment.Land.Num);
				}
				if (Moment.bFires)
				{
					Sound->Fire(Moment.Shot);
				}
				Sound->SetCoax(Moment.Coax.bFires, Moment.Coax.BeltChange, Moment.Shot.elevation);
				Sound->SetHullGun(Moment.Hull.bFires, Moment.Hull.BeltChange, Moment.HullAim[0], Moment.HullAim[1]);
				for (int32 K = 0; K < Moment.NumImpacts; ++K)
				{
					Sound->Impact(Moment.Impacts[K]);
				}
				if (Applied.Engine != Moment.Engine)
				{
					Sound->SetEngine(Moment.Engine, Moment.HandCrankRpm);
					Applied.Engine = Moment.Engine;
				}
				Input = Moment.Input;
				Listener = Moment.Listener;
			}
			else
			{
				Apply(*Sound, Now);
				Sound->SetCoax(false, 0.0, 0.0);
				Sound->SetHullGun(false, 0.0, 0.0, 0.0);
				Input = Now.Input;
				Smooth(Listener, Now.Listener);
			}
			Sound->ProcessBlockParallel(Input, Listener, Left, Right, &RunStages, nullptr);
			if (bFollows)
			{
				constexpr float Step = 1.f / (0.1f * TANKSND_SAMPLE_RATE);
				for (int32 I = 0; I < BlockSize; ++I)
				{
					Fade = FMath::Clamp(FadeTo, Fade - Step, Fade + Step);
					Left[I] *= Fade;
					Right[I] *= Fade;
				}
			}
			Push(Left, Right, BlockSize);
			bPlaying = true;

			const double Ms = (FPlatformTime::Seconds() - T0) * 1000.0;
			WorkSum += Ms;
			WorkWorst = FMath::Max(WorkWorst, Ms);
			if (++WorkCount >= 188)
			{
				FScopeLock Lock(&ControlLock);
				Status.WorkMs = static_cast<float>(WorkSum / WorkCount);
				Status.WorstMs = static_cast<float>(WorkWorst);
				WorkSum = WorkWorst = 0.0;
				WorkCount = 0;
			}
			FScopeLock Lock(&ControlLock);
			Status.State = Sound->State();
			++Status.Blocks;
		}
		return 0;
	}

private:
	static constexpr int32 RingFrames = 1 << 14;   // 0.34 s

	struct FApplied
	{
		int32 Gear = MIN_int32, FanStage = -1, Ground = -1, Hatches = -1, Headset = -1, Hold = -1, Engine = TANKSND_ENGINE_RUN, Squeal = -1;
		float SquealDb = 0.f;
	};

	static void RunStages(void*, TankVehicleSound::FTankVehicleSound::FJob Job, void* Context)
	{
		ParallelFor(TEXT("TankVehicleSound"), TankVehicleSound::FTankVehicleSound::NumStages, 1, [Job, Context](int32 Index) { Job(Context, Index); }, EParallelForFlags::Unbalanced);
	}

	static const char* HatchName(int32 Index)
	{
		static const char* const Names[] = {"closed", "commander_open", "open"};
		return Names[FMath::Clamp(Index, 0, 2)];
	}

	TUniquePtr<TankVehicleSound::FTankVehicleSound> Make(double Rpm)
	{
		using namespace TankVehicleSound;
		const double T0 = FPlatformTime::Seconds();
		TUniquePtr<FTankVehicleSound> Sound = MakeUnique<FTankVehicleSound>();
		const FTCHARToUTF8 Data(*Config.DataDir), InteriorPath(*Config.InteriorDir), CrewName(*Config.Crew);
		const bool bBank = FPaths::FileExists(Config.InteriorDir / TEXT("index.json"));
		FSettings S;
		S.DataDir = Data.Get();
		S.InteriorDir = bBank ? InteriorPath.Get() : nullptr;
		S.Crew = CrewName.Get();
		S.StartRpm = Rpm;
		S.bAllHatchStates = Config.bAllHatchStates;
		{
			FScopeLock Lock(&ControlLock);
			S.HatchState = HatchName(Controls.Hatches);
		}
		if (!Sound->Init(S))
		{
			UE_LOG(LogVehicleSound, Error, TEXT("vehicle sound not started: %s (data %s)"), UTF8_TO_TCHAR(Sound->Error()), *Config.DataDir);
			return nullptr;
		}
		if (!bBank)
		{
			UE_LOG(LogVehicleSound, Warning, TEXT("no baked interior in %s (tools/bake_interior.py): only the outside is played"), *Config.InteriorDir);
		}
		else if (!Sound->HasInterior())
		{
			UE_LOG(LogVehicleSound, Warning, TEXT("interior bank not loaded: %s"), UTF8_TO_TCHAR(Sound->Error()));
		}
		UE_LOG(LogVehicleSound, Log, TEXT("vehicle sound ready in %.1f s, %d interior points, crew %s"), FPlatformTime::Seconds() - T0,
			Sound->InteriorPoints(), *Config.Crew);
		FScopeLock Lock(&ControlLock);
		Status.bReady = true;
		Status.bInterior = Sound->HasInterior();
		Status.InteriorPoints = Sound->InteriorPoints();
		return Sound;
	}

	void Apply(TankVehicleSound::FTankVehicleSound& Sound, const FControls& C)
	{
		tanksnd_vehicle* V = Sound.Get();
		if (!Config.bFollow && Applied.Gear != C.Gear)
		{
			tanksnd_vehicle_request_gear(V, C.Gear);
			Applied.Gear = C.Gear;
		}
		if (Applied.FanStage != C.FanStage)
		{
			Sound.SetFanStage(C.FanStage);        // the drivetrain's load and the fans' sound together
			Applied.FanStage = C.FanStage;
		}
		if (Applied.Ground != C.Ground)
		{
			tanksnd_vehicle_set_ground(V, C.Ground);
			Applied.Ground = C.Ground;
		}
		if (Applied.Squeal != C.Squeal || Applied.SquealDb != C.SquealDb)
		{
			Sound.SetSqueal(C.Squeal, C.SquealDb);
			Applied.Squeal = C.Squeal;
			Applied.SquealDb = C.SquealDb;
		}
		if (Applied.Hold != static_cast<int32>(C.bHold))
		{
			tanksnd_vehicle_hold_pose(V, C.bHold);
			Applied.Hold = C.bHold;
		}
		if (Applied.Hatches != C.Hatches)
		{
			if (Applied.Hatches >= 0 && !Sound.SetHatches(HatchName(C.Hatches)))
			{
				UE_LOG(LogVehicleSound, Warning, TEXT("hatch state %s is not loaded"), UTF8_TO_TCHAR(HatchName(C.Hatches)));
			}
			Applied.Hatches = C.Hatches;
		}
		if (Applied.Headset != static_cast<int32>(C.bHeadset))
		{
			if (Applied.Headset >= 0 || C.bHeadset)
			{
				Sound.SetHeadset(C.bHeadset);
			}
			Applied.Headset = C.bHeadset;
		}
	}

	/** The camera moves once per frame: glide there (20 ms), jump only when it was cut to another place. */
	void Smooth(tanksnd_vehicle_listener& L, const tanksnd_vehicle_listener& To)
	{
		double D2 = 0.0;
		for (int32 I = 0; I < 3; ++I)
		{
			D2 += FMath::Square(To.pos[I] - L.pos[I]);
		}
		const double A = D2 > 25.0 ? 1.0 : static_cast<double>(TankVehicleSound::BlockSize) / (0.02 * TANKSND_SAMPLE_RATE + TankVehicleSound::BlockSize);
		double N = 0.0;
		for (int32 I = 0; I < 3; ++I)
		{
			L.pos[I] += A * (To.pos[I] - L.pos[I]);
			L.left[I] += A * (To.left[I] - L.left[I]);
			N += L.left[I] * L.left[I];
		}
		N = std::sqrt(N);
		for (double& X : L.left)
		{
			X = N > 1e-6 ? X / N : 0.0;
		}
		L.inside = To.inside;
	}

	void Push(const float* Left, const float* Right, int32 Num)
	{
		const uint64 W = WritePos.load(std::memory_order_relaxed);
		for (int32 I = 0; I < Num; ++I)
		{
			const uint64 At = ((W + I) & (RingFrames - 1)) * 2;
			Ring[At] = Left[I];
			Ring[At + 1] = Right[I];
		}
		WritePos.store(W + Num, std::memory_order_release);
	}

	void BeginCapture(int32 Frames, const FString& Name, uint64 Start)
	{
		if (bCapturing || Frames <= 0)
		{
			return;
		}
		FScopeLock Lock(&CaptureLock);
		Capture = FCapture();
		Capture.Name = Name;
		Capture.Samples.SetNumZeroed(Frames * 2);
		CaptureFrames = Frames;
		CaptureFill = 0;
		CaptureStart = Start;
		bCaptureDone = false;
		bCapturing.store(true, std::memory_order_release);
	}

	const FConfig Config;
	mutable FCriticalSection ControlLock;
	FControls Controls;
	FStatus Status;
	TUniquePtr<TankVehicleSound::FVehicleScene> PendingScene;
	FString PendingSceneName;
	TArray<DriveSound::FMoment> NewMoments;

	FApplied Applied;
	FString SceneCapture;

	TArray<float> Ring;
	std::atomic<uint64> WritePos{0}, ReadPos{0};
	std::atomic<bool> bPlaying{false};
	float Gain = 0.f;
	TankVehicleSound::FPlayback Playback;          // audio thread

	FCriticalSection CaptureLock;
	FCapture Capture;
	int32 CaptureFrames = 0, CaptureFill = 0;
	uint64 CaptureStart = 0;
	std::atomic<bool> bCapturing{false}, bCaptureDone{false};

	std::atomic<bool> bStop{false};
	FEvent* Wake = nullptr;
	TUniquePtr<FRunnableThread> Thread;
};

/** The audio thread's side: copies from the worker's ring. */
class FVehicleSoundGenerator : public ISoundGenerator
{
public:
	explicit FVehicleSoundGenerator(const TSharedPtr<FVehicleSoundWorker, ESPMode::ThreadSafe>& InWorker) : Worker(InWorker) {}
	virtual int32 OnGenerateAudio(float* OutAudio, int32 NumSamples) override
	{
		Worker->Read(OutAudio, NumSamples / 2);
		return NumSamples;
	}
	virtual int32 GetNumChannels() const override { return 2; }
	virtual int32 GetDesiredNumSamplesToRenderPerCallback() const override { return 512; }

private:
	TSharedPtr<FVehicleSoundWorker, ESPMode::ThreadSafe> Worker;
};

// ------------------------------------------------------------------ component

UTankVehicleSoundComponent::UTankVehicleSoundComponent(const FObjectInitializer& ObjectInitializer)
	: Super(ObjectInitializer)
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.TickGroup = TG_PostPhysics;
	NumChannels = 2;
	bAutoActivate = false;     // BeginPlay starts it once the worker exists
	bAllowSpatialization = false;
}

bool UTankVehicleSoundComponent::Init(int32& SampleRate)
{
	NumChannels = 2;
	SampleRate = TANKSND_SAMPLE_RATE;      // UE converts when its mixer runs at another rate
	return true;
}

ISoundGeneratorPtr UTankVehicleSoundComponent::CreateSoundGenerator(const FSoundGeneratorInitParams& InParams)
{
	if (!Worker)
	{
		return nullptr;
	}
	if (FMath::RoundToInt(InParams.SampleRate) != TANKSND_SAMPLE_RATE)
	{
		UE_LOG(LogVehicleSound, Warning, TEXT("the generator runs at %.0f Hz instead of 48000: the pitch is wrong"), InParams.SampleRate);
	}
	return MakeShared<FVehicleSoundGenerator, ESPMode::ThreadSafe>(Worker);
}

void UTankVehicleSoundComponent::BeginPlay()
{
	static const TCHAR* const CrewNames[] = {TEXT("commander"), TEXT("gunner"), TEXT("loader"), TEXT("driver"), TEXT("radio_operator")};
	const AActor* Owner = GetOwner();
	StartLocation = Owner ? Owner->GetActorLocation() : FVector::ZeroVector;
	FVehicleSoundWorker::FConfig Config;
	// the packaged game has them beside the program (TankSim.Build.cs)
	const FString DefaultData = FPlatformProperties::RequiresCookedData() ? FString(FPlatformProcess::BaseDir()) / TEXT("tanksnd")
		: FPaths::ProjectDir() / TEXT("../../ThirdParty/tanksnd/data");
	Config.DataDir = DataDirectory.IsEmpty() ? FPaths::ConvertRelativePathToFull(DefaultData) : DataDirectory;
	Config.InteriorDir = InteriorDirectory.IsEmpty() ? Config.DataDir / TEXT("interior") : InteriorDirectory;
	Config.Crew = CrewNames[FMath::Clamp(static_cast<int32>(Crew), 0, 4)];
	Config.bAllHatchStates = bLoadAllHatchStates;
	Config.StartRpm = StartRpm;
	Config.bFollow = bFollowVehicle;
	Config.BlocksAhead = FMath::Clamp(BlocksAhead, 3, 40);
	Config.Pose[0] = StartLocation.X / 100.0;
	Config.Pose[1] = -StartLocation.Y / 100.0;
	Config.Pose[2] = Owner ? -FMath::DegreesToRadians(Owner->GetActorRotation().Yaw) : 0.0;
	FVehicleSoundWorker::FControls Controls;
	Controls.Hatches = static_cast<int32>(Hatches);
	Worker = MakeShared<FVehicleSoundWorker, ESPMode::ThreadSafe>(Config, Controls);
	Super::BeginPlay();
	Start();
}

void UTankVehicleSoundComponent::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
	Stop();
	if (Worker)
	{
		Worker->Shutdown();      // the generator may keep the ring a little longer
		Worker.Reset();
	}
	Super::EndPlay(EndPlayReason);
}

/** A value changed in the Details panel during play registers the component anew: the engine stops the
 *  sound then, and only BeginPlay would start it. The worker lives on, so TickComponent starts it again. */
void UTankVehicleSoundComponent::OnUnregister()
{
	Super::OnUnregister();
	if (Worker)      // EndPlay takes the worker away first
	{
		RestartIn = 0.1f;      // the old generator has let go of the ring by then
	}
}

void UTankVehicleSoundComponent::FollowVehicle(const DriveSound::FMoment& Moment)
{
	if (Worker)
	{
		bInsideNow = Moment.Listener.inside != 0;
		Worker->AddMoment(Moment);
	}
}

void UTankVehicleSoundComponent::StartCapture(float Seconds, const FString& Name)
{
	if (Worker)
	{
		Worker->StartCapture(FMath::RoundToInt(FMath::Clamp(Seconds, 0.1f, 120.f) * TANKSND_SAMPLE_RATE), Name);
	}
}

void UTankVehicleSoundComponent::PlayScene(const FString& File)
{
	FString Text;
	TUniquePtr<TankVehicleSound::FVehicleScene> Scene = MakeUnique<TankVehicleSound::FVehicleScene>();
	if (!Worker || !FFileHelper::LoadFileToString(Text, *File) || !Scene->Parse(TCHAR_TO_UTF8(*Text)))
	{
		UE_LOG(LogVehicleSound, Error, TEXT("scene %s cannot be played"), *File);
		return;
	}
	UE_LOG(LogVehicleSound, Log, TEXT("scene %s"), *File);
	Worker->PlayScene(MoveTemp(Scene), FPaths::GetBaseFilename(File));
}

/** 32-bit float WAV, stereo, 48 kHz; the samples are Pa. */
static bool WriteFloatWav(const FString& Path, const TArray<float>& Samples)
{
	TArray64<uint8> Wav;
	const uint32 DataBytes = static_cast<uint32>(Samples.Num()) * 4;
	Wav.Reserve(DataBytes + 64);
	auto Put32 = [&Wav](uint32 V) { for (int32 B = 0; B < 4; ++B) { Wav.Add(static_cast<uint8>(V >> (8 * B))); } };
	auto Put16 = [&Wav](uint32 V) { Wav.Add(static_cast<uint8>(V)); Wav.Add(static_cast<uint8>(V >> 8)); };
	Wav.Append(reinterpret_cast<const uint8*>("RIFF"), 4); Put32(36 + DataBytes);
	Wav.Append(reinterpret_cast<const uint8*>("WAVEfmt "), 8); Put32(16); Put16(3); Put16(2);
	Put32(TANKSND_SAMPLE_RATE); Put32(TANKSND_SAMPLE_RATE * 8); Put16(8); Put16(32);
	Wav.Append(reinterpret_cast<const uint8*>("data"), 4); Put32(DataBytes);
	Wav.Append(reinterpret_cast<const uint8*>(Samples.GetData()), DataBytes);
	return FFileHelper::SaveArrayToFile(Wav, *Path);
}

void UTankVehicleSoundComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
	if (!Worker)
	{
		return;
	}
	if (RestartIn >= 0.f && (RestartIn -= DeltaTime) < 0.f)
	{
		Stop();
		Start();
	}
	using namespace VehicleSoundConsole;
	FVehicleSoundWorker::FControls C;
	C.Input.driver.throttle = FMath::Clamp(Get(VehicleSoundConsole::Throttle, Throttle), 0.f, 1.f);
	C.Input.driver.clutch_pedal = FMath::Clamp(Get(Clutch, ClutchPedal), 0.f, 1.f);
	C.Input.driver.brake_l = FMath::Clamp(BrakeLeft, 0.f, 1.f);
	C.Input.driver.brake_r = FMath::Clamp(BrakeRight, 0.f, 1.f);
	C.Input.driver.steer = static_cast<int>(Steer);      // the same order as TANKSND_STEER_*
	C.Input.traverse_pedal = FMath::Clamp(Get(Traverse, TraversePedal), -1.f, 1.f);
	C.Input.turret_azimuth = FMath::DegreesToRadians(TurretAzimuthDeg);
	C.Input.smoke_fan = bSmokeExtractor ? 1 : 0;
	C.Gear = FMath::Clamp(FMath::RoundToInt(Get(VehicleSoundConsole::Gear, static_cast<float>(Gear))), -1, 8);
	C.FanStage = FMath::Clamp(FMath::RoundToInt(Get(VehicleSoundConsole::FanStage, static_cast<float>(FanStage))), 0, 2);
	C.Ground = static_cast<int32>(Ground);               // the same order as TANKSND_PROP_GROUND_*
	C.Hatches = static_cast<int32>(Hatches);
	C.bHeadset = bHeadset;
	C.SquealDb = SquealDb;
	C.bHold = !bMoveActor;
	const bool bInside = bFollowVehicle ? bInsideNow : Get(Inside, bListenerInside ? 1.f : 0.f) > 0.5f;
	C.Listener.inside = bInside ? 1 : 0;
	C.Listener.left[1] = 1.0;
	const APlayerController* Player = GetWorld() ? GetWorld()->GetFirstPlayerController() : nullptr;
	if (Player)
	{
		FVector Location, Front, RightAxis;
		Player->GetAudioListenerPosition(Location, Front, RightAxis);
		// tanksnd world: metres, right-handed, z = 0 on the ground the tank stands on
		C.Listener.pos[0] = Location.X / 100.0;
		C.Listener.pos[1] = -Location.Y / 100.0;
		C.Listener.pos[2] = FMath::Max((Location.Z - StartLocation.Z) / 100.0, 0.1);
		C.Listener.left[0] = -RightAxis.X;
		C.Listener.left[1] = RightAxis.Y;
		C.Listener.left[2] = -RightAxis.Z;
	}
	Worker->SetControls(C);

	const FVehicleSoundWorker::FStatus S = Worker->GetStatus();
	Worker->bHeardInside = bInside && S.bInterior;
	Worker->FullScalePa = bInside && S.bInterior ? InsideFullScalePa : OutsideFullScalePa;
	Worker->bLiftQuiet = bLiftQuiet;
	EngineRpm = static_cast<float>(S.State.Rpm);
	EngineLoad = static_cast<float>(S.State.Load);
	SpeedKmh = static_cast<float>(S.State.Speed * 3.6);
	CurrentGear = S.State.Gear;
	FanSpeed = static_cast<float>(S.State.FanSpeed);
	LevelDb = Worker->PlayedDb;
	MissingSamples = Worker->MissingFrames;
	WorkShare = S.WorkMs * TANKSND_SAMPLE_RATE / (1000.f * TANKSND_BLOCK);
	bReady = S.bReady;
	bHasInterior = S.bInterior;
	PeakTime += DeltaTime;
	if (PeakTime >= 1.f)
	{
		PeakTime = 0.f;
		PeakOfFullScale = Worker->Peak.exchange(0.f);
	}
	if (bMoveActor && !bFollowVehicle && S.Blocks > 2 && GetOwner())
	{
		FRotator Rotation = GetOwner()->GetActorRotation();
		Rotation.Yaw = -FMath::RadiansToDegrees(S.State.Pose[2]);
		GetOwner()->SetActorLocationAndRotation(FVector(S.State.Pose[0] * 100.0, -S.State.Pose[1] * 100.0, StartLocation.Z), Rotation);
	}

	FVehicleSoundWorker::FCapture Done;
	if (Worker->TakeCapture(Done))
	{
		const FString Path = FPaths::ConvertRelativePathToFull(FPaths::ProjectSavedDir() / TEXT("VehicleSound") / Done.Name + TEXT(".wav"));
		const bool bOk = WriteFloatWav(Path, Done.Samples);
		UE_LOG(LogVehicleSound, Log, TEXT("capture %s: %s (%d frames, %d missing)"), bOk ? TEXT("written") : TEXT("FAILED"), *Path,
			Done.Samples.Num() / 2, Done.Silent);
	}

	if (bShowDebug && S.bReady)
	{
		const FString Text = FString::Printf(
			TEXT("tank sound  %.0f rpm  load %.2f  gear %d  %.1f km/h  fan %d  %s  %.0f dB  block %.2f ms (worst %.2f of 5.33)  missing %lld"),
			S.State.Rpm, S.State.Load, S.State.Gear, S.State.Speed * 3.6, S.State.FanStage, bInside && S.bInterior ? TEXT("inside") : TEXT("outside"),
			Worker->PlayedDb.load(), S.WorkMs, S.WorstMs, static_cast<long long>(Worker->MissingFrames.load()));
		if (GEngine)
		{
			GEngine->AddOnScreenDebugMessage(static_cast<uint64>(GetUniqueID()), 0.f, FColor::Cyan, Text);
		}
		StatTime += DeltaTime;
		if (StatTime >= 1.f)
		{
			StatTime = 0.f;
			UE_LOG(LogVehicleSound, Log, TEXT("%s"), *Text);
		}
	}
}

// ---------------------------------------------------------------------- actor

ATankVehicleSoundActor::ATankVehicleSoundActor()
{
	VehicleOrigin = CreateDefaultSubobject<USceneComponent>(TEXT("VehicleOrigin"));
	RootComponent = VehicleOrigin;
	VehicleSound = CreateDefaultSubobject<UTankVehicleSoundComponent>(TEXT("VehicleSound"));
	VehicleSound->SetupAttachment(VehicleOrigin);
}
