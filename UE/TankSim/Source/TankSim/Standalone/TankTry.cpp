#include "TankTry.h"

#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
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
#if PLATFORM_WINDOWS
#include "Windows/WindowsHWrapper.h"
#endif

DEFINE_LOG_CATEGORY_STATIC(LogTankTry, Log, All);

namespace
{
	constexpr double TryWait = 20.0, TryWaitMost = 300.0;      // s, for shaders, plants and sound
	constexpr double TrySettle = 3.0, TryMeasure = 6.0, TryPicture = 0.5;      // s
	const TCHAR* const Plain = TEXT("plain");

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
	Order.Add({Plain, {}});
	for (const FString& Line : Lines)
	{
		FTry Try;
		FString All;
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
		Order.Add(MoveTemp(Try));
		Order.Add({Plain, {}});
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

void UTankTry::Set(const FTry& Try)
{
	Unknown.Reset();
	for (const TPair<FString, FString>& Pair : Try.Values)
	{
		if (IConsoleVariable* const Var = IConsoleManager::Get().FindConsoleVariable(*Pair.Key))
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
		TEXT("{\"k\": %d, \"name\": \"%s\", \"csv\": \"%02d.csv\", \"frames\": %d, \"ms\": %.4f, \"p99_ms\": %.3f, \"game_ms\": %.3f, \"render_ms\": %.3f, \"gpu_ms\": %.3f, ")
		TEXT("\"viewport\": \"%.0f x %.0f\", \"input_s_ago\": %.1f, \"unknown\": \"%s\"}\n"),
		Now, *Order[Now].Name, Now, Frames.Num(), Sum / N, Frames.Num() > 0 ? Frames[FMath::Min(Frames.Num() - 1, Frames.Num() * 99 / 100)] : 0.0,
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
			Set(Order[Now]);
			Since = Time;
			Step = EStep::Settle;
		}
		break;
	case EStep::Settle:
		if (Time - Since > TrySettle)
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
}
