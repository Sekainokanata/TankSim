#include "TankTry.h"

#include "../Mechanism/TigerMechanism.h"

#include "Camera/CameraComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "HAL/FileManager.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformMisc.h"
#include "HAL/PlatformTime.h"
#include "Kismet/GameplayStatics.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "ProfilingDebugging/CsvProfiler.h"
#include "RenderCore.h"
#include "RHI.h"
#include "ShaderPipelineCache.h"
#include "TimerManager.h"
#include "UnrealClient.h"
#include "UObject/UObjectIterator.h"
#if PLATFORM_WINDOWS
#include "Windows/WindowsHWrapper.h"
#endif

DEFINE_LOG_CATEGORY_STATIC(LogTankTry, Log, All);

namespace
{
	constexpr double TryWait = 20.0, TryWaitMost = 300.0;      // s, for shaders, plants and sound
	constexpr double TrySettle = 3.0, TryMeasure = 6.0, TryPicture = 0.5;      // s
	constexpr double TryMoved = 10.0;                          // s, for the plants around another view
	const TCHAR* const Plain = TEXT("plain");

	UCameraComponent* VehicleCamera(const UWorld* World)
	{
		for (TActorIterator<ATigerMechanism> It(World); It; ++It)
		{
			return It->FindComponentByClass<UCameraComponent>();
		}
		return nullptr;
	}

	/** s since somebody used the mouse or the keys, also in other windows; -1: not known. */
	double SinceInput()
	{
#if PLATFORM_WINDOWS
		LASTINPUTINFO Info = {};
		Info.cbSize = sizeof(Info);
		if (::GetLastInputInfo(&Info))
		{
			return (::GetTickCount() - Info.dwTime) / 1000.0;
		}
#endif
		return -1.0;
	}
}

bool UTankTry::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game;
}

TStatId UTankTry::GetStatId() const
{
	RETURN_QUICK_DECLARE_CYCLE_STAT(UTankTry, STATGROUP_Tickables);
}

void UTankTry::OnWorldBeginPlay(UWorld& World)
{
	Super::OnWorldBeginPlay(World);
	Step = EStep::Off;
	FString File;
	TArray<FString> Lines;
	if (!FParse::Value(FCommandLine::Get(), TEXT("TankTry="), File))
	{
		return;
	}
	if (!FFileHelper::LoadFileToStringArray(Lines, *File))
	{
		UE_LOG(LogTankTry, Error, TEXT("cannot read %s"), *File);
		FPlatformMisc::RequestExit(false);
		return;
	}
	Order.Reset();
	Order.Add({Plain, {}, 0});
	Views.Reset();
	Views.AddDefaulted();
	for (const FString& Line : Lines)
	{
		FTry Try;
		FString All;
		TArray<FString> Words;
		Line.ParseIntoArrayWS(Words);
		if (Words.Num() == 7 && Words[0] == TEXT("view"))
		{
			FTryView& View = Views.AddDefaulted_GetRef();
			View.Name = Words[1];
			View.Place = FVector(FCString::Atod(*Words[2]), FCString::Atod(*Words[3]), FCString::Atod(*Words[4]));
			View.Yaw = FCString::Atod(*Words[5]);
			View.Pitch = FCString::Atod(*Words[6]);
			Order.Add({Plain, {}, Views.Num() - 1});
			continue;
		}
		if (Line.TrimStart().StartsWith(TEXT("#")) || !Line.Split(TEXT("|"), &Try.Name, &All))
		{
			continue;
		}
		Try.Name.TrimStartAndEndInline();
		TArray<FString> Parts;
		All.ParseIntoArray(Parts, TEXT(";"));
		for (const FString& Part : Parts)
		{
			FString Name, Value;
			if (Part.TrimStartAndEnd().Split(TEXT(" "), &Name, &Value))
			{
				Try.Values.Emplace(Name, Value.TrimStartAndEnd());
			}
		}
		Try.View = Views.Num() - 1;
		Order.Add(MoveTemp(Try));
		Order.Add({Plain, {}, Views.Num() - 1});
	}
	if (!FParse::Value(FCommandLine::Get(), TEXT("TankTryOut="), Folder))
	{
		Folder = FPaths::ProjectSavedDir() / TEXT("Bench") / TEXT("try_") + UGameplayStatics::GetCurrentLevelName(&World, true);
	}
	Folder = FPaths::ConvertRelativePathToFull(Folder);
	IFileManager::Get().MakeDirectory(*Folder, true);
	if (FPaths::FileExists(Folder / TEXT("tries.jsonl")))      // never two runs in one folder
	{
		UE_LOG(LogTankTry, Error, TEXT("%s has a measurement already, take another folder"), *Folder);
		FPlatformMisc::RequestExit(false);
		return;
	}
	// the parts of the card's time in the files
	if (IConsoleVariable* const Card = IConsoleManager::Get().FindConsoleVariable(TEXT("r.GPUCsvStatsEnabled")))
	{
		Card->Set(1, ECVF_SetByConsole);
	}
	Now = 0;
	Were.Reset();
	Began = Since = FPlatformTime::Seconds();
	Step = EStep::Wait;
}

/** The mechanism puts its camera in place before, in every frame; the view is taken from it afterwards. */
void UTankTry::Look()
{
	UCameraComponent* const Camera = VehicleCamera(GetWorld());
	if (!Camera || !Order.IsValidIndex(Now) || Order[Now].View == 0)
	{
		return;
	}
	const FTryView& View = Views[Order[Now].View];
	const FRotator Heading(0.0, Usual.Rotator().Yaw, 0.0);
	FVector Eye = Usual.GetLocation() + Heading.RotateVector(100.0 * FVector(View.Place.X, View.Place.Y, 0.0));
	FHitResult Hit;
	if (GetWorld()->LineTraceSingleByObjectType(Hit, Eye + FVector(0.0, 0.0, 10000.0), Eye - FVector(0.0, 0.0, 10000.0), FCollisionObjectQueryParams(ECC_WorldStatic)))
	{
		Eye.Z = Hit.ImpactPoint.Z;
	}
	Eye.Z += 100.0 * View.Place.Z;
	Camera->SetWorldLocationAndRotation(Eye, FRotator(View.Pitch, Heading.Yaw + View.Yaw, 0.0));
}

bool UTankTry::SetPlants(const FString& What, const FString& Value)
{
	FString Start = Value, How;
	Value.Split(TEXT(" "), &Start, &How);
	int32 Found = 0;
	for (TObjectIterator<UInstancedStaticMeshComponent> It; It; ++It)
	{
		UInstancedStaticMeshComponent* const Plants = *It;
		if (Plants->GetWorld() != GetWorld() || !Plants->IsRegistered() || !Plants->GetStaticMesh() || !Plants->GetStaticMesh()->GetName().StartsWith(Start))
		{
			continue;
		}
		Changed.Add({Plants, Plants->IsVisible(), Plants->CastShadow != 0, static_cast<uint8>(Plants->ShadowCacheInvalidationBehavior)});
		if (What == TEXT("plants.hide"))
		{
			Plants->SetVisibility(false);
		}
		else if (How == TEXT("off"))
		{
			Plants->SetCastShadow(false);
		}
		else
		{
			Plants->ShadowCacheInvalidationBehavior = How == TEXT("rigid") ? EShadowCacheInvalidationBehavior::Rigid : EShadowCacheInvalidationBehavior::Auto;
			Plants->MarkRenderStateDirty();
		}
		++Found;
	}
	return Found > 0;
}

void UTankTry::Set(const FTry& Try)
{
	Unknown.Reset();
	for (const TPair<FString, FString>& Pair : Try.Values)
	{
		if (Pair.Key.StartsWith(TEXT("plants.")))
		{
			if (!SetPlants(Pair.Key, Pair.Value))
			{
				Unknown.Add(Pair.Key + TEXT(" ") + Pair.Value);
			}
		}
		else if (IConsoleVariable* const Var = IConsoleManager::Get().FindConsoleVariable(*Pair.Key))
		{
			Were.Emplace(Pair.Key, Var->GetString());
			Var->Set(*Pair.Value, ECVF_SetByConsole);
			if (Var->GetString() == Were.Last().Value)
			{
				Unknown.Add(Pair.Key + TEXT(" stays ") + Were.Last().Value);       // it had this value, or it cannot be changed while running
			}
		}
		else
		{
			Unknown.Add(Pair.Key);
		}
	}
}

void UTankTry::Restore()
{
	for (const TPair<FString, FString>& Pair : Were)
	{
		if (IConsoleVariable* const Var = IConsoleManager::Get().FindConsoleVariable(*Pair.Key))
		{
			Var->Set(*Pair.Value, ECVF_SetByConsole);
		}
	}
	Were.Reset();
	for (int32 K = Changed.Num() - 1; K >= 0; --K)             // the first state last
	{
		if (UInstancedStaticMeshComponent* const Plants = Changed[K].Plants.Get())
		{
			Plants->SetVisibility(Changed[K].bSeen);
			Plants->SetCastShadow(Changed[K].bShadow);
			Plants->ShadowCacheInvalidationBehavior = static_cast<EShadowCacheInvalidationBehavior>(Changed[K].Kept);
			Plants->MarkRenderStateDirty();
		}
	}
	Changed.Reset();
}

void UTankTry::Begin()
{
	Frames.Reset();
	Render = Gpu = Game = 0.0;
#if CSV_PROFILER
	FCsvProfiler::Get()->BeginCapture(-1, Folder, FString::Printf(TEXT("%02d.csv"), Now));
#endif
}

void UTankTry::Write()
{
#if CSV_PROFILER
	FCsvProfiler::Get()->EndCapture();
#endif
	const double N = FMath::Max(Frames.Num(), 1);
	double Sum = 0.0;
	for (const double Ms : Frames)
	{
		Sum += Ms;
	}
	Frames.Sort();
	FVector2D Size = FVector2D::ZeroVector;
	if (GEngine && GEngine->GameViewport)
	{
		GEngine->GameViewport->GetViewportSize(Size);
	}
	const FString Line = FString::Printf(
		TEXT("{\"k\": %d, \"name\": \"%s\", \"view\": \"%s\", \"csv\": \"%02d.csv\", \"frames\": %d, \"ms\": %.4f, \"p99_ms\": %.3f, \"game_ms\": %.3f, \"render_ms\": %.3f, \"gpu_ms\": %.3f, ")
		TEXT("\"viewport\": \"%.0f x %.0f\", \"input_s_ago\": %.1f, \"unknown\": \"%s\"}\n"),
		Now, *Order[Now].Name, *Views[Order[Now].View].Name, Now, Frames.Num(), Sum / N, Frames.Num() > 0 ? Frames[FMath::Min(Frames.Num() - 1, Frames.Num() * 99 / 100)] : 0.0,
		Game / N, Render / N, Gpu / N, Size.X, Size.Y, SinceInput(), *FString::Join(Unknown, TEXT(", ")));
	FFileHelper::SaveStringToFile(Line, *(Folder / TEXT("tries.jsonl")), FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM, &IFileManager::Get(), FILEWRITE_Append);
	UE_LOG(LogTankTry, Display, TEXT("%d of %d: %s"), Now + 1, Order.Num(), *Line);
}

void UTankTry::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);
	if (Step == EStep::Off)
	{
		return;
	}
	const double Time = FPlatformTime::Seconds();
	switch (Step)
	{
	case EStep::Wait:
		if (Time - Began > TryWait && (FShaderPipelineCache::NumPrecompilesRemaining() == 0 || Time - Began > TryWaitMost))
		{
			if (const UCameraComponent* const Camera = VehicleCamera(GetWorld()))
			{
				Usual = Camera->GetComponentTransform();
			}
			Set(Order[Now]);
			Since = Time;
			Step = EStep::Settle;
		}
		break;
	case EStep::Settle:
		if (Time - Since > (Now > 0 && Order[Now].View != Order[Now - 1].View ? TryMoved : TrySettle))
		{
			Begin();
			Since = Time;
			Step = EStep::Measure;
		}
		break;
	case EStep::Measure:
		Frames.Add(1000.0 * (Time - Before));
		Game += FPlatformTime::ToMilliseconds(GGameThreadTime);
		Render += FPlatformTime::ToMilliseconds(GRenderThreadTime);
		Gpu += FPlatformTime::ToMilliseconds(RHIGetGPUFrameCycles());
		if (Time - Since > TryMeasure)
		{
			Write();
			// a picture with the setting still on, to compare
			FScreenshotRequest::RequestScreenshot(Folder / FString::Printf(TEXT("%02d.png"), Now), false, false);
			Since = Time;
			Step = EStep::Picture;
		}
		break;
	case EStep::Picture:
		if (Time - Since > TryPicture)
		{
			Restore();
			++Now;
			if (Now == Order.Num())
			{
				// the profiler writes its last file
				Step = EStep::Off;
				FTimerHandle Later;
				GetWorld()->GetTimerManager().SetTimer(Later, FTimerDelegate::CreateLambda([] { FPlatformMisc::RequestExit(false); }), 3.f, false);
				break;
			}
			Set(Order[Now]);
			Since = Time;
			Step = EStep::Settle;
		}
		break;
	default:
		break;
	}
	Before = Time;
	if (Step != EStep::Off)
	{
		Look();
	}
}
