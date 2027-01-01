#include "TankStandalone.h"

#include "../Mechanism/TigerMechanism.h"

#include "Dom/JsonObject.h"
#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformMisc.h"
#include "HAL/PlatformTime.h"
#include "Kismet/GameplayStatics.h"
#include "Misc/App.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "RenderCore.h"
#include "RHI.h"
#include "Serialization/JsonSerializer.h"
#include "Serialization/JsonWriter.h"
#include "ProfilingDebugging/CsvProfiler.h"
#include "ShaderPipelineCache.h"
#include "UnrealClient.h"

DEFINE_LOG_CATEGORY_STATIC(LogTankStandalone, Log, All);

namespace
{
	const TCHAR* const GameLevels[] = {TEXT("Tunisia"), TEXT("Tiger131")};

	double Ms(uint32 Cycles) { return FPlatformTime::ToMilliseconds(Cycles); }

	/** The first part lets the shaders, the pictures and the sound settle. */
	const struct { const TCHAR* Name; double Seconds; float Throttle; } BenchParts[] = {
		{TEXT("settle"), 20.0, 0.f},
		{TEXT("stand"), 20.0, 0.f},
		{TEXT("drive"), 60.0, 1.f},
	};
	constexpr double LongestWait = 300.0;     // s, for the shaders before the measurement
	constexpr double Stuck = 60.0;            // s without any shader done: not worth a line on the screen any more
	constexpr uint64 LineKey = 0x54535031;    // of the line on the screen
}

bool UTankStandalone::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game;
}

TStatId UTankStandalone::GetStatId() const
{
	RETURN_QUICK_DECLARE_CYCLE_STAT(UTankStandalone, STATGROUP_Tickables);
}

void UTankStandalone::OnWorldBeginPlay(UWorld& World)
{
	Super::OnWorldBeginPlay(World);
	bBench = FParse::Param(FCommandLine::Get(), TEXT("TankBench"));
	bPictures = FParse::Param(FCommandLine::Get(), TEXT("TankBenchPictures"));
	Now = INDEX_NONE;
	Began = Changed = Since = Told = FPlatformTime::Seconds();
	Left = 0;
	bLeft = false;
	Frames.SetNum(UE_ARRAY_COUNT(BenchParts));
	FastestKmh.Init(0.0, UE_ARRAY_COUNT(BenchParts));
}

void UTankStandalone::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);
	Prepared();
	if (FPlatformProperties::RequiresCookedData())
	{
		Keys();
	}
	if (bBench)
	{
		Bench();
	}
}

/**
 * At the very first start the driver builds the shaders for a minute or more while the game runs already. The engine leaves out what is not
 * ready yet, such as the smoke of the guns: say so.
 */
void UTankStandalone::Prepared()
{
	const double Time = FPlatformTime::Seconds();
	const int32 Still = static_cast<int32>(FShaderPipelineCache::NumPrecompilesRemaining());
	Changed = Still != Left ? Time : Changed;
	Since = Still > 0 && Left == 0 ? Time : Since;
	Left = Still;
	if (Left > 0 && Time - Since > 3.0)            // a few that come while driving are done sooner
	{
		if (!bLeft || Time - Told > 10.0)
		{
			UE_LOG(LogTankStandalone, Display, TEXT("%.0f s after the start of the level: %d shaders are not ready"), Time - Began, Left);
			Told = Time;
			bLeft = true;
		}
		if (GEngine && Time - Changed < Stuck)
		{
			GEngine->AddOnScreenDebugMessage(LineKey, 0.5f, FColor::White,
				FString::Printf(TEXT("first start: the graphics card still prepares %d shaders, until then smoke and other things may be missing"), Left));
		}
	}
	else if (Left == 0 && bLeft)
	{
		UE_LOG(LogTankStandalone, Display, TEXT("%.0f s after the start of the level: all shaders are ready"), Time - Began);
		bLeft = false;
	}
}

void UTankStandalone::Keys()
{
	UWorld* const World = GetWorld();
	const APlayerController* const Player = World ? World->GetFirstPlayerController() : nullptr;
	if (!Player)
	{
		return;
	}
	if (Player->WasInputKeyJustPressed(EKeys::Escape))
	{
		FPlatformMisc::RequestExit(false);
	}
	else if (Player->WasInputKeyJustPressed(EKeys::F6))
	{
		const FString Here = UGameplayStatics::GetCurrentLevelName(World, true);
		UGameplayStatics::OpenLevel(World, FName(FString(TEXT("/Game/TankSim/Maps/")) + (Here == GameLevels[0] ? GameLevels[1] : GameLevels[0])));
	}
}

void UTankStandalone::Bench()
{
	const double Time = FPlatformTime::Seconds();
	ATigerMechanism* Tiger = nullptr;
	for (TActorIterator<ATigerMechanism> It(GetWorld()); It; ++It)
	{
		Tiger = *It;
		break;
	}
	if (Now == INDEX_NONE)
	{
		if (Left > 0 && Time - Began < LongestWait)
		{
			return;
		}
		Now = 0;
		PartStart = Before = Time;
		Waited = Time - Began;
		LeftAtStart = Left;
		return;
	}
	Frames[Now].Add({Before - PartStart, 1000.0 * (Time - Before), Ms(GGameThreadTime), Ms(GRenderThreadTime), Ms(GRHIThreadTime), Ms(RHIGetGPUFrameCycles())});
	// for what only shows while moving; the frame after it is a long one, so not in a measurement to be compared with others
	constexpr double PictureEvery = 12.0;
	const int32 Picture = FMath::FloorToInt32((Time - PartStart) / PictureEvery);
	FString File;
	if (bPictures && Picture > FMath::FloorToInt32((Before - PartStart) / PictureEvery) && FParse::Value(FCommandLine::Get(), TEXT("TankBenchOut="), File))
	{
		FScreenshotRequest::RequestScreenshot(FPaths::ConvertRelativePathToFull(FPaths::GetBaseFilename(File, false)
			+ FString::Printf(TEXT("_%s_%d.png"), BenchParts[Now].Name, Picture)), false, false);
	}
	Before = Time;
	if (Tiger)
	{
		FastestKmh[Now] = FMath::Max(FastestKmh[Now], static_cast<double>(Tiger->GetSpeedKmh()));
	}
#if CSV_PROFILER
	// what a frame is made of while driving: sim/standalone/parts.py <file>.csv. It ends early, as the file is written in the frames after that
	const double ToCome = Now == UE_ARRAY_COUNT(BenchParts) - 1 ? BenchParts[Now].Seconds - (Time - PartStart) : 0.0;
	if (!bCapture && ToCome > 10.0 && FParse::Param(FCommandLine::Get(), TEXT("TankBenchParts")) && FParse::Value(FCommandLine::Get(), TEXT("TankBenchOut="), File))
	{
		if (IConsoleVariable* const Card = IConsoleManager::Get().FindConsoleVariable(TEXT("r.GPUCsvStatsEnabled")))
		{
			Card->Set(1, ECVF_SetByConsole);
		}
		File = FPaths::ConvertRelativePathToFull(File);
		FCsvProfiler::Get()->BeginCapture(-1, FPaths::GetPath(File), FPaths::GetBaseFilename(File) + TEXT("_drive.csv"));
		bCapture = true;
	}
	else if (bCapture && ToCome < 5.0)
	{
		FCsvProfiler::Get()->EndCapture();
		bCapture = false;
	}
#endif
	if (Time - PartStart < BenchParts[Now].Seconds)
	{
		return;
	}
	++Now;
	PartStart = Time;
	if (Now == UE_ARRAY_COUNT(BenchParts))
	{
		bBench = false;
		Finish();
		return;
	}
	if (Tiger)
	{
		Tiger->Throttle = BenchParts[Now].Throttle;
	}
}

void UTankStandalone::Finish()
{
	const FString Level = UGameplayStatics::GetCurrentLevelName(GetWorld(), true);
	const TSharedRef<FJsonObject> Root = MakeShared<FJsonObject>();
	FVector2D Size = FVector2D::ZeroVector;
	if (GEngine && GEngine->GameViewport)
	{
		GEngine->GameViewport->GetViewportSize(Size);
	}
	Root->SetStringField(TEXT("level"), Level);
	Root->SetStringField(TEXT("build"), LexToString(FApp::GetBuildConfiguration()));
	Root->SetBoolField(TEXT("packaged"), FPlatformProperties::RequiresCookedData());
	Root->SetStringField(TEXT("viewport"), FString::Printf(TEXT("%.0f x %.0f"), Size.X, Size.Y));
	Root->SetNumberField(TEXT("waited_for_shaders_s"), Waited);
	Root->SetNumberField(TEXT("shaders_not_ready"), LeftAtStart);
	for (int32 K = 0; K < Frames.Num(); ++K)
	{
		TArray<FSample>& List = Frames[K];
		if (List.Num() == 0)
		{
			continue;
		}
		FSample Sum{};
		int32 Over33 = 0, Over100 = 0;
		for (const FSample& F : List)
		{
			Sum.Ms += F.Ms;
			Sum.Game += F.Game;
			Sum.Render += F.Render;
			Sum.Rhi += F.Rhi;
			Sum.Gpu += F.Gpu;
			Over33 += F.Ms > 33.0 ? 1 : 0;
			Over100 += F.Ms > 100.0 ? 1 : 0;
		}
		List.Sort([](const FSample& A, const FSample& B) { return A.Ms > B.Ms; });
		const double N = List.Num();
		const TSharedRef<FJsonObject> Part = MakeShared<FJsonObject>();
		Part->SetNumberField(TEXT("frames"), N);
		Part->SetNumberField(TEXT("fps"), 1000.0 * N / Sum.Ms);
		Part->SetNumberField(TEXT("mean_ms"), Sum.Ms / N);
		Part->SetNumberField(TEXT("p99_ms"), List[List.Num() / 100].Ms);
		Part->SetNumberField(TEXT("over_33_ms"), Over33);
		Part->SetNumberField(TEXT("over_100_ms"), Over100);
		TArray<TSharedPtr<FJsonValue>> Longest;
		for (int32 I = 0; I < FMath::Min(5, List.Num()); ++I)
		{
			Longest.Add(MakeShared<FJsonValueString>(FString::Printf(TEXT("%.1f ms at %.1f s"), List[I].Ms, List[I].Start)));
		}
		Part->SetArrayField(TEXT("longest"), Longest);
		Part->SetNumberField(TEXT("game_ms"), Sum.Game / N);
		Part->SetNumberField(TEXT("render_ms"), Sum.Render / N);
		Part->SetNumberField(TEXT("rhi_ms"), Sum.Rhi / N);
		Part->SetNumberField(TEXT("gpu_ms"), Sum.Gpu / N);
		Part->SetNumberField(TEXT("fastest_kmh"), FastestKmh[K]);
		Root->SetObjectField(BenchParts[K].Name, Part);
	}
	FString File;
	if (!FParse::Value(FCommandLine::Get(), TEXT("TankBenchOut="), File))
	{
		File = FPaths::ProjectSavedDir() / TEXT("Bench") / Level + TEXT(".json");
	}
	FString Text;
	FJsonSerializer::Serialize(Root, TJsonWriterFactory<>::Create(&Text));
	const bool bSaved = FFileHelper::SaveStringToFile(Text, *File);
	UE_LOG(LogTankStandalone, Display, TEXT("bench %s %s\n%s"), bSaved ? TEXT("saved to") : TEXT("NOT saved to"), *FPaths::ConvertRelativePathToFull(File), *Text);
	FPlatformMisc::RequestExit(false);
}
