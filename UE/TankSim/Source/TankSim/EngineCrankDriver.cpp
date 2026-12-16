#include "EngineCrankDriver.h"

#include "Engine/Engine.h"
#include "HAL/IConsoleManager.h"
#include "LevelSequenceActor.h"
#include "LevelSequencePlayer.h"
#include "MovieSceneSequencePlayer.h"

DEFINE_LOG_CATEGORY_STATIC(LogEngineCrank, Log, All);

static TAutoConsoleVariable<float> CVarEngineRpm(
	TEXT("TankSim.EngineRpm"),
	-1.f,
	TEXT("Crankshaft speed of the HL 230 in rpm. -1 = use the Rpm property of EngineCrankDriver."),
	ECVF_Default);

AEngineCrankDriver::AEngineCrankDriver()
{
	PrimaryActorTick.bCanEverTick = true;
	PrimaryActorTick.TickGroup = TG_PrePhysics;

	// cylinder 1..12 -> firing TDC (deg); order 1-8-5-10-3-7-6-11-2-9-4-12
	const int32 Order[12] = {1, 8, 5, 10, 3, 7, 6, 11, 2, 9, 4, 12};
	FiringAngleDeg.SetNumZeroed(12);
	for (int32 K = 0; K < 12; ++K)
	{
		FiringAngleDeg[Order[K] - 1] = 30.f + 60.f * K;
	}
}

float AEngineCrankDriver::GetEffectiveRpm() const
{
	const float Override = CVarEngineRpm.GetValueOnGameThread();
	return FMath::Clamp(Override >= 0.f ? Override : Rpm, 0.f, 3500.f);
}

float AEngineCrankDriver::GetCylinderPhaseDeg(int32 Cylinder) const
{
	if (!FiringAngleDeg.IsValidIndex(Cylinder - 1))
	{
		return 0.f;
	}
	return FMath::Fmod(CycleAngleDeg - FiringAngleDeg[Cylinder - 1] + 720.f, 720.f);
}

void AEngineCrankDriver::BeginPlay()
{
	Super::BeginPlay();
	Angle = 0.0;
	CycleAngleDeg = 0.f;
	if (CrankSequenceActor)
	{
		if (UMovieSceneSequencePlayer* Player = CrankSequenceActor->GetSequencePlayer())
		{
			Player->Pause();  // this actor sets the position from now on
		}
	}
	else
	{
		UE_LOG(LogEngineCrank, Warning, TEXT("%s: CrankSequenceActor is not set"), *GetName());
	}
	ApplyToSequence();
}

void AEngineCrankDriver::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);

	const float CurRpm = GetEffectiveRpm();
	const double Prev = Angle;
	Angle += CurRpm * 6.0 * DeltaSeconds;  // rpm * 360 / 60 deg per second

	// every firing TDC passed in (Prev, Angle], in order, even several per tick
	if (Angle > Prev && (OnCylinderFired.IsBound() || bShowDebug))
	{
		struct FFire { double At; int32 Cyl; };
		TArray<FFire, TInlineAllocator<16>> Fired;
		const double CycleStart = FMath::FloorToDouble(Prev / 720.0) * 720.0;
		for (double Base = CycleStart; Base <= Angle; Base += 720.0)
		{
			for (int32 C = 0; C < FiringAngleDeg.Num(); ++C)
			{
				const double At = Base + FiringAngleDeg[C];
				if (At > Prev && At <= Angle)
				{
					Fired.Add({At, C + 1});
				}
			}
		}
		Fired.Sort([](const FFire& A, const FFire& B) { return A.At < B.At; });
		for (const FFire& F : Fired)
		{
			OnCylinderFired.Broadcast(F.Cyl, static_cast<float>(FMath::Fmod(F.At, 720.0)));
		}
		StatFirings += Fired.Num();
	}

	Angle = FMath::Fmod(Angle, 720.0 * 1000.0);  // keep the double small, whole cycles only
	CycleAngleDeg = static_cast<float>(FMath::Fmod(Angle, 720.0));
	ApplyToSequence();

	if (bShowDebug)
	{
		StatTime += DeltaSeconds;
		if (StatTime >= 1.f)
		{
			FiringsLastSecond = FMath::RoundToInt(StatFirings / StatTime);
			UE_LOG(LogEngineCrank, Log, TEXT("rpm %.0f, cycle angle %.1f deg, firings %d /s (expected %.1f)"),
				CurRpm, CycleAngleDeg, FiringsLastSecond, CurRpm / 2.f * 12.f / 60.f);
			StatTime = 0.f;
			StatFirings = 0;
		}
		if (GEngine)
		{
			GEngine->AddOnScreenDebugMessage(static_cast<uint64>(GetUniqueID()), 0.f, FColor::Yellow,
				FString::Printf(TEXT("HL 230  %.0f rpm   cycle %.0f deg   firings %d /s"),
					CurRpm, CycleAngleDeg, FiringsLastSecond));
		}
	}
}

void AEngineCrankDriver::ApplyToSequence()
{
	if (!CrankSequenceActor || SequenceBaseRpm <= 0.f)
	{
		return;
	}
	UMovieSceneSequencePlayer* Player = CrankSequenceActor->GetSequencePlayer();
	if (!Player)
	{
		return;
	}
	if (Player->IsPlaying())
	{
		Player->Pause();  // auto play of the sequence actor must not move it on its own
	}
	// the sequence covers 720 deg in 720 / (6 * SequenceBaseRpm) seconds
	const double Seconds = CycleAngleDeg / (6.0 * SequenceBaseRpm);
	const FFrameTime Frame = Player->GetFrameRate().AsFrameTime(Seconds);
	Player->SetPlaybackPosition(FMovieSceneSequencePlaybackParams(Frame, EUpdatePositionMethod::Jump));
}
