#include "HL230EngineSoundComponent.h"

#include "../EngineCrankDriver.h"
#include "HL230ExhaustModel.h"
#include "HL230IntakeModel.h"

#include "Engine/Engine.h"
#include "EngineUtils.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"
#include "Misc/App.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Sound/SoundGenerator.h"

#include <atomic>
#include <cmath>

DEFINE_LOG_CATEGORY_STATIC(LogEngineSound, Log, All);

static TAutoConsoleVariable<float> CVarEngineLoad(
	TEXT("TankSim.EngineLoad"),
	-1.f,
	TEXT("HL 230 engine load for the exhaust sound, 0 = no load (idle) .. 1 = full throttle. -1 = use the Load property."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarEngineSoundCapture(
	TEXT("TankSim.EngineSoundCapture"),
	0.f,
	TEXT("Write the next N seconds of the engine sound output to Saved/EngineSound/ue_capture_<rpm>rpm.wav (resets to 0)."),
	ECVF_Default);

// ------------------------------------------------------------------ generator

/** Runs the exhaust model and/or the intake model on the audio render thread. */
class FHL230SoundGenerator : public ISoundGenerator
{
public:
	FHL230SoundGenerator(float SampleRate, EHL230SoundPart InPart)
		: Part(InPart)
	{
		HL230Sound::FParams P = HL230Sound::DefaultParams();
		P.SampleRate = SampleRate;
		OutScale = P.UeReferenceDistance / P.UeFullScalePressure;  // p(1 m) / full scale
		// The exhaust model always runs: it owns the crank angle, the firing count and the clock.
		// Its output is only used when the part includes the exhaust.
		Model = MakeUnique<HL230Sound::FExhaustModel>(P);
		if (Part != EHL230SoundPart::Exhaust)
		{
			Intake = MakeUnique<HL230Sound::FIntakeModel>(P, HL230Sound::DefaultIntakeParams());
		}
		bPlayExhaust = Part != EHL230SoundPart::Intake;
	}

	/** Game thread: speed, load and the crank driver's angle at time Stamp (FPlatformTime). */
	void SetDriveState(double InRpm, double InLoad, double DriverAngle, double Stamp)
	{
		SynthCommand([this, InRpm, InLoad, DriverAngle, Stamp]()
		{
			TargetRpm = InRpm;
			Model->Load = InLoad;
			if (Intake)
			{
				Intake->Load = InLoad;
			}
			SyncAngle = DriverAngle;
			SyncRpm = InRpm;
			SyncTime = Stamp;
			bHasSync = true;
		});
	}

	/** Game thread: record the next Samples of output. */
	void StartCapture(int32 Samples)
	{
		TArray<float> Buffer;
		Buffer.SetNumZeroed(Samples);
		CaptureReady.store(false);
		SynthCommand([this, Buffer = MoveTemp(Buffer)]() mutable
		{
			Capture = MoveTemp(Buffer);
			CaptureFill = 0;
			bCapturing = true;
		});
	}

	/** Game thread: the finished capture, once. */
	bool TakeCapture(TArray<float>& Out)
	{
		if (!CaptureReady.exchange(false))
		{
			return false;
		}
		Out = MoveTemp(Capture);
		return true;
	}

	virtual int32 OnGenerateAudio(float* OutAudio, int32 NumSamples) override
	{
		HL230Sound::FExhaustModel& M = *Model;
		// Audio clock: samples generated / fs plus a smoothed offset to FPlatformTime. The mixer
		// renders several blocks back to back, so the wall clock at render time jitters by a
		// whole device buffer; the sample count does not.
		const double Wall = FPlatformTime::Seconds();
		const double ClockEst = Wall - static_cast<double>(SampleClock) / M.Fs;
		if (!bClockInit)
		{
			ClockOffset = ClockEst;
			bClockInit = true;
		}
		else
		{
			ClockOffset += 0.01 * (ClockEst - ClockOffset);  // about 0.5 s time constant at 256-sample blocks
		}
		const double Now = static_cast<double>(SampleClock) / M.Fs + ClockOffset;
		SampleClock += NumSamples;
		// phase lock to the crank driver: where its crank is now, from the last reference
		double Extra = 0.0;
		if (bHasSync)
		{
			const double Predicted = SyncAngle + SyncRpm * 6.0 * (Now - SyncTime);
			double Err = std::fmod(Predicted - M.Theta, 720.0);
			if (Err >= 360.0) { Err -= 720.0; }
			if (Err < -360.0) { Err += 720.0; }
			if (!bLocked || std::abs(Err) > 180.0)
			{
				double Snapped = std::fmod(Predicted, 720.0);
				M.Theta = Snapped < 0.0 ? Snapped + 720.0 : Snapped;
				if (Intake)
				{
					Intake->Theta = M.Theta;  // both models on the same crank angle
				}
				bLocked = true;
				Snaps.fetch_add(1);
				Err = 0.0;
			}
			else
			{
				// remove a tenth of the error per block, never more than 5 % of the block's own travel
				const double Travel = std::max(M.Rpm, TargetRpm) * 6.0 / M.Fs * NumSamples;
				const double Corr = FMath::Clamp(0.1 * Err, -0.05 * Travel, 0.05 * Travel);
				Extra = Corr / NumSamples;
			}
			PhaseErrorDeg.store(static_cast<float>(Err));
		}
		const double Rpm0 = M.Rpm;
		const double Rpm1 = TargetRpm;
		double SumSq = 0.0;
		for (int32 I = 0; I < NumSamples; ++I)
		{
			M.Rpm = Rpm0 + (Rpm1 - Rpm0) * (I + 1) / NumSamples;
			const double Exhaust = M.ProcessSample(Extra);
			double P1m = bPlayExhaust ? Exhaust : 0.0;
			if (Intake)
			{
				// INTERFACE.md 7: the same rpm, load and extra angle as the exhaust, every sample
				Intake->Rpm = M.Rpm;
				Intake->Load = M.Load;
				P1m += Intake->ProcessSample(Extra);
			}
			SumSq += P1m * P1m;
			const double X = P1m * OutScale;
			const float Y = static_cast<float>(std::tanh(X));  // soft limit above full scale
			OutAudio[I] = Y;
			if (bCapturing)
			{
				Capture[CaptureFill++] = Y;
				if (CaptureFill >= Capture.Num())
				{
					bCapturing = false;
					CaptureReady.store(true);
				}
			}
		}
		FiredCount.store(M.FiredCount);
		LastFired.store(M.LastFired);
		const double Rms = std::sqrt(SumSq / FMath::Max(NumSamples, 1));
		LevelDb.store(static_cast<float>(20.0 * std::log10(FMath::Max(Rms, 1e-9) / 20e-6)));
		return NumSamples;
	}

	virtual int32 GetNumChannels() const override { return 1; }
	virtual int32 GetDesiredNumSamplesToRenderPerCallback() const override { return 256; }

	std::atomic<int64> FiredCount{0};
	std::atomic<int32> LastFired{0};
	std::atomic<int32> Snaps{0};
	std::atomic<float> PhaseErrorDeg{0.f};
	std::atomic<float> LevelDb{0.f};  // SPL 1 m from this part's source (outlets or grille), last block
	std::atomic<bool> CaptureReady{false};

	const EHL230SoundPart Part;

private:
	TUniquePtr<HL230Sound::FExhaustModel> Model;
	TUniquePtr<HL230Sound::FIntakeModel> Intake;
	bool bPlayExhaust = true;
	double OutScale = 1.0;
	double TargetRpm = 0.0;
	double SyncAngle = 0.0, SyncRpm = 0.0, SyncTime = 0.0;
	bool bHasSync = false;
	bool bLocked = false;
	int64 SampleClock = 0;
	double ClockOffset = 0.0;
	bool bClockInit = false;
	TArray<float> Capture;
	int32 CaptureFill = 0;
	bool bCapturing = false;
};

// ------------------------------------------------------------------ component

static const TCHAR* PartLabel(EHL230SoundPart Part)
{
	switch (Part)
	{
	case EHL230SoundPart::Intake: return TEXT("intake");
	case EHL230SoundPart::ExhaustAndIntake: return TEXT("exhaust + intake");
	default: return TEXT("exhaust");
	}
}

UHL230EngineSoundComponent::UHL230EngineSoundComponent(const FObjectInitializer& ObjectInitializer)
	: Super(ObjectInitializer)
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.TickGroup = TG_PostPhysics;  // after the crank driver (TG_PrePhysics)
	NumChannels = 1;
	bAutoActivate = true;
}

bool UHL230EngineSoundComponent::Init(int32& SampleRate)
{
	NumChannels = 1;
	return true;
}

ISoundGeneratorPtr UHL230EngineSoundComponent::CreateSoundGenerator(const FSoundGeneratorInitParams& InParams)
{
	TSharedPtr<FHL230SoundGenerator, ESPMode::ThreadSafe> Gen =
		MakeShared<FHL230SoundGenerator, ESPMode::ThreadSafe>(InParams.SampleRate, Part);
	{
		FScopeLock Lock(&GeneratorLock);
		Generator = Gen;
	}
	UE_LOG(LogEngineSound, Log, TEXT("%s: %s model started at %.0f Hz"), *GetName(), PartLabel(Part), InParams.SampleRate);
	return Gen;
}

TSharedPtr<FHL230SoundGenerator, ESPMode::ThreadSafe> UHL230EngineSoundComponent::GetGenerator() const
{
	FScopeLock Lock(&GeneratorLock);
	return Generator;
}

void UHL230EngineSoundComponent::BeginPlay()
{
	if (bPhysicalDistanceFalloff)
	{
		bOverrideAttenuation = true;
		FSoundAttenuationSettings& A = AttenuationOverrides;
		A.bAttenuate = true;
		A.bSpatialize = true;
		A.DistanceAlgorithm = EAttenuationDistanceModel::NaturalSound;
		A.AttenuationShape = EAttenuationShape::Sphere;
		A.AttenuationShapeExtents = FVector(100.f, 0.f, 0.f);  // full level within 1 m (the model's reference)
		A.FalloffDistance = 30000.f;                             // to 301 m
		A.dBAttenuationAtMax = -50.f;                            // about 20 log10(301): a point source
	}
	if (!CrankDriver && GetWorld())
	{
		for (TActorIterator<AEngineCrankDriver> It(GetWorld()); It; ++It)
		{
			CrankDriver = *It;
			break;
		}
	}
	if (CrankDriver)
	{
		CrankDriver->OnCylinderFired.AddDynamic(this, &UHL230EngineSoundComponent::HandleCylinderFired);
	}
	else
	{
		UE_LOG(LogEngineSound, Warning, TEXT("%s: no EngineCrankDriver in the level, the engine stays silent"), *GetName());
	}
	Super::BeginPlay();
	Start();
}

void UHL230EngineSoundComponent::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
	if (CrankDriver)
	{
		CrankDriver->OnCylinderFired.RemoveDynamic(this, &UHL230EngineSoundComponent::HandleCylinderFired);
	}
	Super::EndPlay(EndPlayReason);
}

float UHL230EngineSoundComponent::GetEffectiveLoad() const
{
	const float Override = CVarEngineLoad.GetValueOnGameThread();
	return FMath::Clamp(Override >= 0.f ? Override : Load, 0.f, 1.f);
}

void UHL230EngineSoundComponent::SendState(bool bFromFiring)
{
	if (!CrankDriver)
	{
		return;
	}
	if (TSharedPtr<FHL230SoundGenerator, ESPMode::ThreadSafe> Gen = GetGenerator())
	{
		// The driver's angle belongs to the start of this frame: it advanced by DeltaTime =
		// CurrentTime - LastTime. FApp::GetCurrentTime() is that moment on the FPlatformTime clock.
		Gen->SetDriveState(CrankDriver->GetEffectiveRpm(), GetEffectiveLoad(), CrankDriver->CycleAngleDeg,
			FApp::GetCurrentTime());
	}
}

void UHL230EngineSoundComponent::HandleCylinderFired(int32 Cylinder, float CycleAngleDeg)
{
	// The notification is the phase reference: the crank was at this cylinder's firing TDC
	// (CycleAngleDeg) at some moment of the driver's step from LastTime to CurrentTime. The driver
	// broadcasts before it stores the new angle, so its CycleAngleDeg is still the angle at LastTime,
	// and the firing happened (firing angle - that angle) / angular speed later.
	LastNotifiedCylinder = Cylinder;
	++NotifiedThisSecond;
	if (!CrankDriver)
	{
		return;
	}
	const double Rpm = CrankDriver->GetEffectiveRpm();
	TSharedPtr<FHL230SoundGenerator, ESPMode::ThreadSafe> Gen = GetGenerator();
	if (Gen && Rpm > 1.0)
	{
		const double Since = FMath::Fmod(static_cast<double>(CycleAngleDeg) - CrankDriver->CycleAngleDeg + 720.0, 720.0);
		const double FiredAt = FApp::GetLastTime() + Since / (Rpm * 6.0);
		Gen->SetDriveState(Rpm, GetEffectiveLoad(), CycleAngleDeg, FiredAt);
	}
}

void UHL230EngineSoundComponent::PollCapture()
{
	const float Request = CVarEngineSoundCapture.GetValueOnGameThread();
	TSharedPtr<FHL230SoundGenerator, ESPMode::ThreadSafe> Gen = GetGenerator();
	if (!Gen)
	{
		return;
	}
	if (Request > 0.f && CaptureSecondsRequested <= 0.f)
	{
		CaptureSecondsRequested = Request;
		CVarEngineSoundCapture->Set(0.f, ECVF_SetByConsole);
		const int32 Rate = 48000;
		Gen->StartCapture(FMath::RoundToInt(Request * Rate));
		UE_LOG(LogEngineSound, Log, TEXT("capturing %.1f s of engine sound"), Request);
	}
	TArray<float> Samples;
	if (CaptureSecondsRequested > 0.f && Gen->TakeCapture(Samples))
	{
		CaptureSecondsRequested = 0.f;
		const int32 Rate = 48000;
		TArray<uint8> Wav;
		auto Put32 = [&Wav](uint32 V) { for (int32 B = 0; B < 4; ++B) { Wav.Add(static_cast<uint8>(V >> (8 * B))); } };
		auto Put16 = [&Wav](uint16 V) { Wav.Add(static_cast<uint8>(V)); Wav.Add(static_cast<uint8>(V >> 8)); };
		const uint32 DataBytes = static_cast<uint32>(Samples.Num()) * 2;
		Wav.Append(reinterpret_cast<const uint8*>("RIFF"), 4); Put32(36 + DataBytes);
		Wav.Append(reinterpret_cast<const uint8*>("WAVEfmt "), 8); Put32(16); Put16(1); Put16(1);
		Put32(Rate); Put32(Rate * 2); Put16(2); Put16(16);
		Wav.Append(reinterpret_cast<const uint8*>("data"), 4); Put32(DataBytes);
		for (float S : Samples)
		{
			Put16(static_cast<uint16>(static_cast<int16>(FMath::RoundToInt(FMath::Clamp(S, -1.f, 1.f) * 32767.f))));
		}
		const int32 RpmNow = CrankDriver ? FMath::RoundToInt(CrankDriver->GetEffectiveRpm()) : 0;
		const TCHAR* Suffix = Part == EHL230SoundPart::Intake ? TEXT("_intake")
			: Part == EHL230SoundPart::ExhaustAndIntake ? TEXT("_exhaust_intake") : TEXT("");
		const FString Path = FPaths::ProjectSavedDir() / TEXT("EngineSound") /
			FString::Printf(TEXT("ue_capture_%04drpm%s.wav"), RpmNow, Suffix);
		const bool bOk = FFileHelper::SaveArrayToFile(Wav, *Path);
		UE_LOG(LogEngineSound, Log, TEXT("engine sound capture %s: %s"), bOk ? TEXT("written") : TEXT("FAILED"),
			*FPaths::ConvertRelativePathToFull(Path));
	}
}

void UHL230EngineSoundComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
	SendState(false);
	PollCapture();

	TSharedPtr<FHL230SoundGenerator, ESPMode::ThreadSafe> Gen = GetGenerator();
	StatTime += DeltaTime;
	if (StatTime >= 1.f)
	{
		NotifiedPerSecond = FMath::RoundToInt(NotifiedThisSecond / StatTime);
		const int64 Fired = Gen ? Gen->FiredCount.load() : 0;
		AudioFiredPerSecond = FMath::RoundToInt((Fired - AudioFiredAtLastStat) / StatTime);
		AudioFiredAtLastStat = Fired;
		NotifiedThisSecond = 0;
		StatTime = 0.f;
		if (bShowDebug && Gen)
		{
			UE_LOG(LogEngineSound, Log,
				TEXT("%s: rpm %.0f load %.2f: notified firings %d/s, audio firings %d/s, last cylinder notified %d / audio %d, phase error %.1f deg, snaps %d, %.1f dB at 1 m"),
				PartLabel(Part), CrankDriver ? CrankDriver->GetEffectiveRpm() : 0.f, GetEffectiveLoad(), NotifiedPerSecond,
				AudioFiredPerSecond, LastNotifiedCylinder, Gen->LastFired.load(), Gen->PhaseErrorDeg.load(),
				Gen->Snaps.load(), Gen->LevelDb.load());
		}
	}
	if (bShowDebug && GEngine && Gen)
	{
		GEngine->AddOnScreenDebugMessage(static_cast<uint64>(GetUniqueID()), 0.f, FColor::Cyan,
			FString::Printf(TEXT("%s sound  load %.2f   audio firings %d/s (notified %d/s)   cyl %d/%d   lock %.1f deg   %.0f dB @1 m"),
				PartLabel(Part), GetEffectiveLoad(), AudioFiredPerSecond, NotifiedPerSecond, Gen->LastFired.load(), LastNotifiedCylinder,
				Gen->PhaseErrorDeg.load(), Gen->LevelDb.load()));
	}
}

// ---------------------------------------------------------------------- actor

AHL230EngineSoundActor::AHL230EngineSoundActor()
{
	EngineSound = CreateDefaultSubobject<UHL230EngineSoundComponent>(TEXT("EngineSound"));
	RootComponent = EngineSound;

	IntakeSound = CreateDefaultSubobject<UHL230EngineSoundComponent>(TEXT("IntakeSound"));
	IntakeSound->SetupAttachment(EngineSound);
	IntakeSound->Part = EHL230SoundPart::Intake;
	IntakeSound->SetRelativeLocation(FVector(134.0, 0.0, -11.0));
	IntakeSound->bShowDebug = false;  // the exhaust component already shows the lock and firings
}
