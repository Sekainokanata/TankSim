#include "TigerShots.h"

#include "../Mechanism/TigerDrive.h"
#include "Async/ParallelFor.h"
#include "Ballistics.h"
#include "Camera/PlayerCameraManager.h"
#include "Cloud.h"
#include "CloudPlan.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/DirectionalLight.h"
#include "Engine/StaticMesh.h"
#include "Engine/TextureRenderTargetVolume.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/PlayerController.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Misc/ScopeExit.h"
#include "RHICommandList.h"
#include "RenderingThread.h"
#include "ShaderPipelineCache.h"
#include "ShotCard.h"
#include "Tasks/Task.h"
#include "TextureResource.h"

#include <atomic>
#include <vector>

namespace
{
	constexpr int32 CloudCount = 8;               // that can be drawn
	constexpr int32 Finer = Shot::FCloudPlan::Finer;         // cubes of the pictures along one of the air
	const FIntVector PictureSize(Finer * Shot::FCloud::Nx, Finer * Shot::FCloud::Ny, Finer * Shot::FCloud::Nz);
	constexpr int32 CloudsAtWork = 4, CloudsOnCard = 6;      // the oldest of more than these fades away
	constexpr double JetCube = 0.1, JetCubeMost = 0.3;       // m; a longer burst of the machine gun begins another cloud, the old one is too coarse for its jet
	constexpr int32 BallCount = 1000, ClodCount = 3000, TracerCount = 64;
	constexpr double CubeSeen = 0.0002;           // the first cubes of a cloud, over its distance: about half a pixel in the gun sight
	constexpr double CloudRange = 1500.0;         // m from the eye; hits beyond it are small round clouds
	constexpr double SunLux = 100000.0 / 8.0;     // the level's sun has 8 where the real one has 100,000 lx
	constexpr double Longest = 60.0;              // s of flight
	const FVector Muzzle(3.368, 0.0, 2.195);      // m, vehicle frame: end of the brake (cad/params/vehicle_frame.yaml)
	const FVector CoaxMuzzle(-0.447, -0.455, 2.265);       // cad: in_mg34, D 656/22 Bild 31
	const FVector HullBall(0.342, -0.460, 1.620), HullMuzzle(0.583, -0.460, 1.620);       // docs/controls_cad_2026-12-30.md; it swings about the ball
	constexpr int32 MachineGuns = static_cast<int32>(ETigerMachineGun::Count);
	const TCHAR* const ShellNames[Shot::ShellKinds] = {TEXT("Pzgr. 39"), TEXT("Sprgr."), TEXT("s.S."), TEXT("L'spur")};

	Shot::FVec ToShot(const FVector& V) { return {V.X / 100.0, -V.Y / 100.0, V.Z / 100.0}; }
	FVector ToWorld(const Shot::FVec& V) { return FVector(V.X, -V.Y, V.Z) * 100.0; }
	Shot::FVec Direction(const FVector& V) { return {V.X, -V.Y, V.Z}; }

	/** Bodies for the clouds, in the vehicle frame: x from, to, half width, z from, to (m). Turret: turns with it; gun: also up. Up to the front
	 *  plate, and the nose below it: the machine gun fires over the nose. No more than five (FCloudPlan::Solids). */
	struct FBody { double X0, X1, Half, Z0, Z1; int32 With; };
	constexpr FBody Bodies[] = {{-4.96, 0.36, 1.57, 0.90, 1.80, 0}, {-4.96, 1.167, 0.96, 0.47, 1.38, 0}, {-4.6, 0.9, 1.70, 0.0, 0.95, 0},
		{-3.1, -0.75, 1.10, 1.80, 2.625, 1}, {-0.75, 3.3, 0.10, 2.10, 2.29, 2}};

	struct FShellFlight
	{
		Shot::FFlight F;
		Shot::FVec Start;
		double BurstIn = -1.0;
		double Flown = 0.0;                       // s since the gun
	};

	struct FClod
	{
		Shot::FPiece Piece;
		FQuat Turn = FQuat::Identity;
		FVector Axis = FVector::UpVector;
		FVector Shape = FVector::OneVector;       // no two are alike
		Shot::FVec Plane, Normal;                 // of the ground where it came from
		int32 Slot = 0;
	};

	/** One state of a cloud, ready for the graphics card. */
	struct FCloudFrame
	{
		double Time = 0, Side = 1;
		Shot::FVec Corner;
		Shot::FVec Low, High;                     // where there is anything to see, in cubes from the corner
		TArray<FFloat16Color> Texels;
	};

	struct FCloudWork
	{
		Shot::FCloud Flow;                        // only the first state when the graphics card goes on with it
		FCloudFrame Next;
		bool bOnCard = false;
		Shot::FCloudPlan Plan;
		Shot::FCloudStart First;
		FShotCardPtr Card;
		int32 Jet = -1;                           // of this machine gun: its next shots go into it, and those of the other one if they are in reach
		TArray<Shot::FPuff> Later;                // of these shots, MachineParts each, for the next state
		UE::Tasks::FTask Job;
		bool bJob = false, bUsed = false, bOver = false;
		int32 Frames = 0;                         // received; the last one is in texture Frames % 2
		FCloudFrame Shown[2];                     // without the texels
		double Clock = 0;                         // since its beginning
		double ShownTime = 0;
		double Start = 0;                         // s, of the first state; before it the cloud grows like a jet out of Origin
		Shot::FVec Origin;
		double White = 1;                         // of its smoke
		double Fade = 1, FadeRate = 0;
		double Slowest = 0;                       // ms of one state, that may take several steps
		double Spent[3] = {};                     // ms for steps, ms for pictures, number of steps
	};

	/** The parameters of M_ShotCloud, and those of M_ShotShadow, that has them for each cloud. */
	struct FCloudNames
	{
		FName Vol[2], Corner[2], Side[2], BoxLow, BoxHigh, Blend, Shade;
		explicit FCloudNames(const FString& More)
			: Vol{FName(*(TEXT("VolA") + More)), FName(*(TEXT("VolB") + More))}, Corner{FName(*(TEXT("CornerA") + More)), FName(*(TEXT("CornerB") + More))},
			Side{FName(*(TEXT("SideA") + More)), FName(*(TEXT("SideB") + More))}, BoxLow(*(TEXT("BoxLow") + More)), BoxHigh(*(TEXT("BoxHigh") + More)),
			Blend(*(TEXT("Blend") + More)), Shade(*(TEXT("Shade") + More))
		{
		}
	};
	/** -1: of M_ShotCloud. */
	const FCloudNames& NamesOf(int32 Cloud)
	{
		static const TArray<FCloudNames> All = []
		{
			TArray<FCloudNames> Out;
			Out.Emplace(FString());
			for (int32 K = 0; K < CloudCount; ++K)
			{
				Out.Emplace(FString::FromInt(K));
			}
			return Out;
		}();
		return All[Cloud + 1];
	}

	/** On so many cores, behind everything else. The parts are short: more cores mostly wait for each other, and the game waits for them. */
	Shot::FCloud::FParallel InParallel(int32 Cores)
	{
		return [Cores](int Count, const std::function<void(int)>& Body)
		{
			std::atomic<int> Next{0};
			ParallelFor(FMath::Clamp(Cores, 1, Count), [&Next, &Body, Count](int32)
			{
				for (int K = Next++; K < Count; K = Next++)
				{
					Body(K);
				}
			}, EParallelForFlags::BackgroundPriority);
		};
	}

	void Pack(Shot::FCloud& Flow, const Shot::FVec& Sun, FCloudFrame& Out)
	{
		Flow.Shine(Sun);
		Out.Time = Flow.Time();
		Out.Side = Flow.Cell();
		Out.Corner = Flow.Corner();
		Out.Low = {static_cast<double>(Flow.Filled[0][0]), static_cast<double>(Flow.Filled[0][1]), static_cast<double>(Flow.Filled[0][2])};
		Out.High = {static_cast<double>(Flow.Filled[1][0]), static_cast<double>(Flow.Filled[1][1]), static_cast<double>(Flow.Filled[1][2])};
		// the picture has smaller cubes: what lies between
		constexpr int32 Count[3] = {Shot::FCloud::Nx, Shot::FCloud::Ny, Shot::FCloud::Nz}, Stride[3] = {1, Shot::FCloud::Nx, Shot::FCloud::Nx * Shot::FCloud::Ny};
		struct FBetween { int32 A, B; float Part; };
		TArray<FBetween> Along[3];
		for (int32 Axis = 0; Axis < 3; ++Axis)
		{
			for (int32 K = 0; K < Finer * Count[Axis]; ++K)
			{
				const float X = FMath::Clamp((static_cast<float>(K) + 0.5f) / Finer - 0.5f, 0.f, static_cast<float>(Count[Axis] - 1));
				const int32 First = FMath::Min(static_cast<int32>(X), Count[Axis] - 2);
				Along[Axis].Add({First * Stride[Axis], (First + 1) * Stride[Axis], X - static_cast<float>(First)});
			}
		}
		Out.Texels.Reset(PictureSize.X * PictureSize.Y * PictureSize.Z);
		const std::vector<Shot::FCloud::FLook>& Look = Flow.Look();
		for (const FBetween& Z : Along[2])
		{
			for (const FBetween& Y : Along[1])
			{
				for (const FBetween& X : Along[0])
				{
					FLinearColor Sum(0.f, 0.f, 0.f, 0.f);
					for (int32 K = 0; K < 8; ++K)
					{
						const float Part = (K & 1 ? X.Part : 1.f - X.Part) * (K & 2 ? Y.Part : 1.f - Y.Part) * (K & 4 ? Z.Part : 1.f - Z.Part);
						const Shot::FCloud::FLook& L = Look[static_cast<size_t>((K & 1 ? X.B : X.A) + (K & 2 ? Y.B : Y.A) + (K & 4 ? Z.B : Z.A))];
						Sum += FLinearColor(L.Smoke, L.Dust, L.Sun, L.Hot) * Part;
					}
					Out.Texels.Add(FFloat16Color(Sum));
				}
			}
		}
	}

	ShotCard::FStart Packed(const Shot::FCloudStart& From)
	{
		static_assert(sizeof(FVector4f) == 4 * sizeof(float) && sizeof(FVector2f) == 2 * sizeof(float) && sizeof(int32) == sizeof(int));
		ShotCard::FStart Out;
		Out.Grid = FIntVector(Shot::FCloud::Nx, Shot::FCloud::Ny, Shot::FCloud::Nz);
		Out.Finer = Finer;
		Out.AllCubes = Shot::FCloudPlan::AllCubes;
		Out.Sums = Shot::FCloudPlan::Sums;
		Out.Air.Append(reinterpret_cast<const FVector4f*>(From.Air.data()), static_cast<int32>(From.Air.size() / 4));
		Out.Matter.Append(reinterpret_cast<const FVector2f*>(From.Matter.data()), static_cast<int32>(From.Matter.size() / 2));
		Out.Heights.Append(From.Heights.data(), static_cast<int32>(From.Heights.size()));
		Out.Kinds.Append(From.Kinds.data(), static_cast<int32>(From.Kinds.size()));
		Out.Loose.Append(From.Loose.data(), static_cast<int32>(From.Loose.size()));
		return Out;
	}

	/** The next state, for the picture of this frame: the graphics card has it done before it draws. */
	void RunOnCard(FCloudWork& C, double Seconds, int32 Most, const Shot::FVec& Sun, UTextureRenderTargetVolume* const (&Targets)[2])
	{
		const double From = FPlatformTime::Seconds();
		const int32 Before = C.Plan.Steps();
		std::vector<Shot::FCloudPass> Todo;
		C.Plan.Run(Seconds, Most, Sun, Todo);
		TArray<ShotCard::FPass> Passes;
		Passes.SetNum(static_cast<int32>(Todo.size()));
		for (int32 K = 0; K < Passes.Num(); ++K)
		{
			const Shot::FCloudPass& Q = Todo[static_cast<size_t>(K)];
			static_assert(sizeof(Q.C) == sizeof(Passes[K].C));
			Passes[K].Kernel = Q.Kernel;
			Passes[K].Count = FIntVector(Q.Count[0], Q.Count[1], Q.Count[2]);
			FMemory::Memcpy(Passes[K].C, Q.C, sizeof(Q.C));
		}
		++C.Frames;
		FCloudFrame& To = C.Shown[C.Frames % 2];
		To.Time = C.Plan.Time();
		To.Side = C.Plan.Cell();
		To.Corner = C.Plan.Corner();
		C.Plan.Reach(To.Low, To.High);
		if (C.Frames == 1)
		{
			C.Shown[0] = C.Shown[1];
		}
		ShotCard::Run(C.Card, MoveTemp(Passes), C.Plan.Mark(), Targets[C.Frames % 2]->GameThread_GetRenderTargetResource());
		C.Spent[0] = 1000.0 * (FPlatformTime::Seconds() - From);
		C.Spent[1] = 0.0;
		C.Spent[2] = C.Plan.Steps() - Before;
		C.Slowest = FMath::Max(C.Slowest, C.Spent[0]);
	}

	void Send(UTextureRenderTargetVolume* Target, TArray<FFloat16Color> Texels)
	{
		FTextureRenderTargetResource* Resource = Target ? Target->GameThread_GetRenderTargetResource() : nullptr;
		if (!Resource)
		{
			return;
		}
		ENQUEUE_RENDER_COMMAND(TigerCloudPut)([Resource, Texels = MoveTemp(Texels)](FRHICommandListImmediate& RHICmdList)
		{
			FRHITexture* Texture = Resource->TextureRHI;
			if (!Texture)
			{
				return;
			}
			const uint32 Row = static_cast<uint32>(PictureSize.X) * sizeof(FFloat16Color);
			RHICmdList.Transition(FRHITransitionInfo(Texture, ERHIAccess::Unknown, ERHIAccess::CopyDest));
			RHICmdList.UpdateTexture3D(Texture, 0, FUpdateTextureRegion3D(0, 0, 0, 0, 0, 0, PictureSize.X, PictureSize.Y, PictureSize.Z),
				Row, Row * static_cast<uint32>(PictureSize.Y), reinterpret_cast<const uint8*>(Texels.GetData()));
			RHICmdList.Transition(FRHITransitionInfo(Texture, ERHIAccess::CopyDest, ERHIAccess::SRVMask));
		});
	}
}

struct FTigerShotsState
{
	Shot::FParams P;
	TFunction<int32(const AActor*, double, double)> Kind;
	TigerDrive::FRuts* Ruts = nullptr;
	Shot::FDice Dice;

	TArray<FShellFlight> Shells;
	TArray<FClod> Flying;
	int32 NextClod = 0;
	int32 Drawn[2] = {};                          // streaks and small clouds of the last frame
	TArray<Shot::FPuff> Puffs;
	TArray<double> PuffGround, PuffAge, PuffWhite;
	double Cost = 0;                              // ms of the game thread for a frame, the mean of the last ones
	double Spent[3] = {};                         // of all clouds: ms for steps, ms for pictures, steps
	TArray<TUniquePtr<FCloudWork>> Clouds;
	double Waited = 0;                            // s, until the engine has the shaders to draw them
	bool bCanDraw = false, bSaid = false;

	int32 Loaded = Shot::ArmourPiercing, Wanted = Shot::ArmourPiercing, Fired = Shot::ArmourPiercing;
	bool bFire = false;
	struct FMachineGun
	{
		int32 Belt = 0, Count = 0;                // rounds in the belt; fired
		double Change = 0;                        // s until the new belt lies in the gun
		double NextRound = 0;                     // s
		bool bFires = false;
		Shot::FVec Muzzle;                        // of the last frame
	};
	FMachineGun Machine[MachineGuns];

	int32 Impacts = 0;
	FTigerImpact Last;
	bool bPose = false;
	Shot::FVec Tip;                               // of the last frame, for the speed of the vehicle

	Shot::FGroundPatch Land, Coming;              // around the vehicle; the one that is being felt
	int32 Felt = -1;
	Shot::FVec LandMiddle;
};

UTigerShots::UTigerShots()
{
	PrimaryComponentTick.bCanEverTick = false;
}

bool UTigerShots::Load()
{
	if (State)
	{
		return true;
	}
	TSharedPtr<FTigerShotsState> S = MakeShared<FTigerShotsState>();
	TArray<FString> Lines;
	const FString Path = FPaths::Combine(FPaths::ProjectContentDir(), TEXT("TankSim/Shots/shots.txt"));
	if (!FFileHelper::LoadFileToStringArray(Lines, *Path))
	{
		UE_LOG(LogTemp, Error, TEXT("TigerShots: cannot read %s (cad/build_shots.py)"), *Path);
		return false;
	}
	for (const FString& Line : Lines)
	{
		TArray<FString> Words;
		Line.ParseIntoArrayWS(Words);
		if (Words.Num() < 2)
		{
			continue;
		}
		TArray<double> Numbers;
		for (int32 K = 1; K < Words.Num(); ++K)
		{
			Numbers.Add(FCString::Atod(*Words[K]));
		}
		if (!S->P.Set(TCHAR_TO_ANSI(*Words[0]), Numbers.GetData(), Numbers.Num()))
		{
			UE_LOG(LogTemp, Error, TEXT("TigerShots: %s: not understood: %s"), *Path, *Line);
			return false;
		}
	}
	if (const char* Name = S->P.Missing())
	{
		UE_LOG(LogTemp, Error, TEXT("TigerShots: %s has no %s"), *Path, ANSI_TO_TCHAR(Name));
		return false;
	}
	for (FTigerShotsState::FMachineGun& M : S->Machine)
	{
		M.Belt = FMath::RoundToInt32(S->P.MgBelt);
	}
	State = S;
	return true;
}

const Shot::FParams* UTigerShots::Values() const
{
	return State ? &State->P : nullptr;
}

// ------------------------------------------------------------- helpers ----

namespace
{
	bool Trace(const UWorld& World, const FVector& From, const FVector& To, FHitResult& Hit)
	{
		return World.LineTraceSingleByObjectType(Hit, From, To, FCollisionObjectQueryParams(ECC_WorldStatic),
			FCollisionQueryParams(SCENE_QUERY_STAT(TigerShots), true));
	}

	int32 KindOf(const FTigerShotsState& S, const FHitResult& Hit)
	{
		const AActor* Actor = Hit.GetActor();
		const Shot::FVec At = ToShot(Hit.ImpactPoint);
		const int32 Kind = S.Kind ? S.Kind(Actor, At.X, At.Y) : 0;
		if (Kind == 0 && Actor && !Actor->ActorHasTag(TEXT("SoilLand")) && !Actor->ActorHasTag(TEXT("SoilFirm")) && !Actor->ActorHasTag(TEXT("SoilHard")))
		{
			// the hills around the land are one mesh of kilometres: fields as well
			const UPrimitiveComponent* Part = Hit.GetComponent();
			return Part && Part->Bounds.SphereRadius > 50000.0 ? static_cast<int32>(Shot::Field) : 0;
		}
		return FMath::Clamp(Kind, 0, Shot::SoilKinds - 1);
	}

	bool IsGround(const AActor* Actor)
	{
		return Actor && (Actor->ActorHasTag(TEXT("SoilLand")) || Actor->ActorHasTag(TEXT("SoilFirm")));
	}

	void FeelPoint(const FTigerShotsState& S, const UWorld& World, Shot::FGroundPatch& Patch, int32 N, double Middle)
	{
		const double X = Patch.X0 + (N % Patch.Nx) * Patch.Grid, Y = Patch.Y0 + (N / Patch.Nx) * Patch.Grid;
		FHitResult Hit;
		const bool bHit = Trace(World, ToWorld({X, Y, Middle + 200.0}), ToWorld({X, Y, Middle - 200.0}), Hit);
		Patch.Height[static_cast<size_t>(N)] = static_cast<float>(bHit ? Hit.ImpactPoint.Z / 100.0 : Middle);
		Patch.Kind[static_cast<size_t>(N)] = static_cast<unsigned char>(bHit ? KindOf(S, Hit) : 0);
	}

	Shot::FGroundPatch Empty(const Shot::FVec& Middle, int32 Points, double Grid)
	{
		Shot::FGroundPatch Patch;
		Patch.Nx = Patch.Ny = Points;
		Patch.Grid = Grid;
		Patch.X0 = Middle.X - (Points - 1) * Grid / 2;
		Patch.Y0 = Middle.Y - (Points - 1) * Grid / 2;
		Patch.Height.assign(static_cast<size_t>(Points * Points), 0.f);
		Patch.Kind.assign(static_cast<size_t>(Points * Points), 0);
		return Patch;
	}

	/** A point or a direction of the vehicle frame, which turns with the turret (1), the gun (2) or the machine gun in the hull (3). */
	FVector Turned(const FTigerGunPose& Gun, FVector V, int32 With, bool bPoint)
	{
		if (With == 3)
		{
			const FVector O = bPoint ? HullBall : FVector::ZeroVector, R = V - O;
			const double C = FMath::Cos(Gun.HullPitch), S = FMath::Sin(Gun.HullPitch), Cy = FMath::Cos(Gun.HullYaw), Sy = FMath::Sin(Gun.HullYaw);
			const double X = C * R.X - S * R.Z;
			return O + FVector(Cy * X - Sy * R.Y, Sy * X + Cy * R.Y, S * R.X + C * R.Z);
		}
		if (With == 2)
		{
			const FVector O = bPoint ? Gun.Trunnion : FVector::ZeroVector;
			const double C = FMath::Cos(Gun.Elevation), S = FMath::Sin(Gun.Elevation);
			const FVector R = V - O;
			V = O + FVector(C * R.X - S * R.Z, R.Y, S * R.X + C * R.Z);
		}
		if (With >= 1)
		{
			const double C = FMath::Cos(Gun.Traverse), S = FMath::Sin(Gun.Traverse), X = V.X - (bPoint ? Gun.AxisX : 0.0);
			V = FVector((bPoint ? Gun.AxisX : 0.0) + C * X - S * V.Y, S * X + C * V.Y, V.Z);
		}
		return V;
	}

	Shot::FVec PointOf(const FTigerGunPose& Gun, const FVector& V, int32 With)
	{
		const FVector T = Turned(Gun, V, With, true);
		return ToShot(Gun.Vehicle.TransformPosition(FVector(T.X, -T.Y, T.Z) * 100.0));
	}

	Shot::FVec WayOf(const FTigerGunPose& Gun, const FVector& V, int32 With)
	{
		const FVector T = Turned(Gun, V, With, false);
		return Direction(Gun.Vehicle.TransformVectorNoScale(FVector(T.X, -T.Y, T.Z)));
	}

	std::vector<Shot::FBox> BoxesOf(const FTigerGunPose& Gun)
	{
		std::vector<Shot::FBox> Out;
		for (const FBody& B : Bodies)
		{
			Shot::FBox Q;
			Q.Middle = PointOf(Gun, FVector((B.X0 + B.X1) / 2, 0, (B.Z0 + B.Z1) / 2), B.With);
			Q.X = WayOf(Gun, FVector(1, 0, 0), B.With);
			Q.Y = WayOf(Gun, FVector(0, 1, 0), B.With);
			Q.Z = WayOf(Gun, FVector(0, 0, 1), B.With);
			Q.Half = {(B.X1 - B.X0) / 2, B.Half, (B.Z1 - B.Z0) / 2};
			Out.push_back(Q);
		}
		return Out;
	}

	/** Instances have moved: the engine sends those that changed to what it draws already. "Render state dirty" would make all of them anew in every frame. */
	void Moved(UInstancedStaticMeshComponent& Part)
	{
		Part.UpdateBounds();
		Part.MarkRenderTransformDirty();
	}

	/** A cloud that is not there stands deep below the world, and is not hidden: the engine prepares the shaders of what is to be seen, and draws nothing
	 *  of it until they are ready. After the first start of the packaged game that takes a while; hidden boxes would only begin with it at the first shot. */
	void Park(UStaticMeshComponent& Box)
	{
		Box.SetWorldLocationAndRotation(FVector(0, 0, -100000.0), FQuat::Identity);
		Box.SetWorldScale3D(FVector(0.01));
	}

	ADirectionalLight* SunIn(const UWorld& World)
	{
		TActorIterator<ADirectionalLight> It(&World);
		return It ? *It : nullptr;
	}

	/** Towards the sun. */
	Shot::FVec SunOf(const UWorld& World)
	{
		if (const ADirectionalLight* Sun = SunIn(World))
		{
			return Direction(-Sun->GetActorForwardVector());
		}
		return Shot::FVec(0.3, 0.3, 0.9).Unit();
	}

	FVector EyeOf(const UWorld& World)
	{
		const APlayerController* Player = World.GetFirstPlayerController();
		return Player && Player->PlayerCameraManager ? Player->PlayerCameraManager->GetCameraLocation() : FVector::ZeroVector;
	}

	/** The crater goes into the ground that the tracks press as well: the same points, only ever deeper. */
	void Dig(TigerDrive::FRuts& Ruts, const Shot::FCrater& C)
	{
		constexpr double Cell = TigerDrive::FRuts::Grid;
		const double Reach = C.Length / 2 + C.Edge();
		for (int32 I = FMath::CeilToInt32((C.Place.X - Reach) / Cell); I * Cell <= C.Place.X + Reach; ++I)
		{
			for (int32 J = FMath::CeilToInt32((C.Place.Y - Reach) / Cell); J * Cell <= C.Place.Y + Reach; ++J)
			{
				const double Depth = C.At(I * Cell, J * Cell);
				if (Depth > 1e-4)                    // the flat rim as well: the next tile has to go on where this one ends
				{
					Ruts.Press(I * Cell, J * Cell, 1.0, 0.0, 0.02, Depth);
				}
			}
		}
	}

	FCloudWork* FreeCloud(FTigerShotsState& S, bool bOnCard)
	{
		int32 Working = 0;
		FCloudWork* Free = nullptr;
		FCloudWork* Oldest = nullptr;
		for (const TUniquePtr<FCloudWork>& C : S.Clouds)
		{
			if (!C->bUsed)
			{
				Free = Free ? Free : C.Get();
				continue;
			}
			if (C->FadeRate == 0.0)
			{
				++Working;
				Oldest = !Oldest || C->Clock > Oldest->Clock ? C.Get() : Oldest;
			}
		}
		if (Oldest && Working >= (bOnCard ? CloudsOnCard : CloudsAtWork))
		{
			Oldest->FadeRate = 0.5;
		}
		if (Free)
		{
			Free->bUsed = true;
			Free->bOver = false;
			Free->Frames = 0;
			Free->Clock = Free->ShownTime = Free->Slowest = 0.0;
			Free->Fade = 1.0;
			Free->FadeRate = 0.0;
			Free->Jet = -1;
			Free->Later.Reset();
		}
		return Free;
	}

	/** The first state: puffs in still air. Blast: J, 0: none. Beside the game. Finest: m, of a cube. For a jet the puffs only say how much room it needs. */
	void BeginCloud(FCloudWork& C, bool bOnCard, const Shot::FParams& P, const Shot::FGroundPatch& Land, double Finest, std::vector<Shot::FPuff> Puffs,
		double Start, const Shot::FVec& Origin, double Blast, std::vector<Shot::FBox> Tank, const Shot::FVec& Sun, unsigned Seed)
	{
		C.bOnCard = bOnCard;
		C.Start = Start;
		C.Origin = Origin;
		C.bJob = true;
		C.Job = UE::Tasks::Launch(TEXT("TigerCloudBegin"), [&C, P, Land, Finest, Puffs = std::move(Puffs), Origin, Blast, Tank = std::move(Tank), Sun, Seed]
		{
			Shot::FVec Middle = Origin;
			double Side = Finest;
			Shot::FCloud::Room(P, Land, Puffs, Middle, Side);
			C.Flow.Boxes(Tank);
			C.Flow.Begin(P, Land, Middle, Side, Seed);
			if (Blast > 0)
			{
				C.Flow.AddBlast(Origin, Blast);
			}
			for (const Shot::FPuff& Q : Puffs)
			{
				if (C.Jet < 0)
				{
					C.Flow.Add(Q);
				}
			}
			if (C.bOnCard)
			{
				C.Plan.Boxes(Tank);
				C.Plan.Begin(C.Flow, C.First);
			}
			else
			{
				Pack(C.Flow, Sun, C.Next);
			}
		}, UE::Tasks::ETaskPriority::BackgroundNormal);
	}

	/** Clean air for a moment, so that the driver builds the shaders now and not at the first shot. */
	void WarmCard(const Shot::FParams& P, UTextureRenderTargetVolume* const (&Targets)[2])
	{
		FCloudWork C;
		C.Flow.Begin(P, Shot::FGroundPatch(), Shot::FVec(0, 0, 2), 0.2, 1);
		C.Plan.Begin(C.Flow, C.First);
		C.Card = ShotCard::Begin(Packed(C.First));
		Shot::FPuff Nothing;
		Nothing.Place = Shot::FVec(0, 0, 2);
		Nothing.Air = 1e-3;
		Nothing.Radius = 0.1;
		C.Plan.Give(&Nothing, 1);
		C.Plan.Wider();
		RunOnCard(C, 0.02, 1, Shot::FVec(0, 0, 1), Targets);
		ShotCard::End(C.Card);
	}

	/** The cloud that the machine gun fires into: the one it has, or another one where that is too far away, too coarse or over. */
	FCloudWork* JetCloud(FTigerShotsState& S, int32 Which, const Shot::FVec& Tip, const Shot::FVec& Bore, const Shot::FPuff (&Gas)[Shot::MachineParts], const Shot::FVec& Sun)
	{
		for (const TUniquePtr<FCloudWork>& C : S.Clouds)
		{
			if (C->bUsed && C->Jet >= 0 && C->FadeRate == 0.0 && (C->Frames == 0 ? C->Jet == Which : (!C->Plan.Over() && C->Plan.Cell() < JetCubeMost && C->Plan.Holds(Tip + Bore, 6.0))))
			{
				return C.Get();
			}
		}
		FCloudWork* C = FreeCloud(S, true);
		if (C)
		{
			C->Jet = Which;
			C->White = S.P.GunWhite;
			std::vector<Shot::FPuff> Room(Gas, Gas + Shot::MachineParts);
			Room.push_back(Gas[0]);
			Room.back().Place = Tip + Bore * Shot::JetAhead;
			Room.back().Speed = Shot::FVec();
			Room.back().Radius = Shot::JetWide;
			BeginCloud(*C, true, S.P, S.Land, JetCube, std::move(Room), 0.0, Tip, 0.0, {}, Sun, S.Dice.State);
		}
		return C;
	}
}

// ----------------------------------------------------------- from outside ----

void UTigerShots::Begin(TFunction<int32(const AActor*, double, double)> Kind, TigerDrive::FRuts* Ruts)
{
	Clear();
	UWorld* World = GetWorld();
	AActor* Owner = GetOwner();
	if (!World || !World->IsGameWorld() || !Owner || !Load())
	{
		return;
	}
	State->Kind = MoveTemp(Kind);
	State->Ruts = Ruts;
	if (Balls)
	{
		return;
	}
	auto Material = [](const TCHAR* Name)
	{
		const FString Path = FString::Printf(TEXT("/Game/TankSim/Shots/%s.%s"), Name, Name);
		UMaterialInterface* Found = LoadObject<UMaterialInterface>(nullptr, *Path);
		UE_CLOG(!Found, LogTemp, Error, TEXT("TigerShots: %s is missing (cad/ue/ue_shots.py)"), *Path);
		return Found;
	};
	UStaticMesh* Sphere = LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Sphere.Sphere"));
	UStaticMesh* Cube = LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cube.Cube"));
	UStaticMesh* Stone = LoadObject<UStaticMesh>(nullptr, TEXT("/Game/TankSim/Terrain/Meshes/stone_1/stone_1/StaticMeshes/stone_1.stone_1"), nullptr, LOAD_NoWarn | LOAD_Quiet);
	auto Set = [Owner](UStaticMesh* Mesh, UMaterialInterface* Look, int32 Count, int32 Floats)
	{
		UInstancedStaticMeshComponent* Part = NewObject<UInstancedStaticMeshComponent>(Owner, NAME_None, RF_Transient);
		Part->SetStaticMesh(Mesh);
		if (Look)
		{
			Part->SetMaterial(0, Look);
		}
		Part->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		Part->SetCastShadow(false);
		Part->SetVisibleInRayTracing(false);         // too small and too short to be missed in reflected light
		Part->SetMobility(EComponentMobility::Movable);
		Part->SetNumCustomDataFloats(Floats);
		Part->RegisterComponent();
		TArray<FTransform> None;
		None.Init(FTransform(FQuat::Identity, FVector(0, 0, -100000.0), FVector::ZeroVector), Count);
		Part->AddInstances(None, false, true);
		return Part;
	};
	Balls = Set(Sphere, Material(TEXT("M_ShotBall")), BallCount, 7);
	UE_CLOG(!Stone, LogTemp, Warning, TEXT("TigerShots: no stone_1 (terrain/ue/ue_tunisia.py): clods are round"));
	Clods = Set(Stone ? Stone : Sphere, Material(TEXT("M_ShotClod")), ClodCount, 1);
	Clods->SetCastShadow(true);
	Tracers = Set(Sphere, Material(TEXT("M_ShotTracer")), TracerCount, 3);

	UMaterialInterface* CloudLook = Material(TEXT("M_ShotCloud"));
	UMaterialInterface* Shade = Material(TEXT("M_ShotShadow"));
	CloudShade = Shade ? UMaterialInstanceDynamic::Create(Shade, this) : nullptr;
	for (int32 K = 0; K < CloudCount; ++K)
	{
		for (int32 N = 0; N < 2; ++N)
		{
			UTextureRenderTargetVolume* Target = NewObject<UTextureRenderTargetVolume>(this, NAME_None, RF_Transient);
			Target->ClearColor = FLinearColor::Transparent;
			Target->Filter = TF_Bilinear;
			Target->SRGB = false;
			Target->Init(PictureSize.X, PictureSize.Y, PictureSize.Z, PF_FloatRGBA);
			Target->UpdateResourceImmediate(true);
			CloudTextures.Add(Target);
		}
		UStaticMeshComponent* Box = NewObject<UStaticMeshComponent>(Owner, NAME_None, RF_Transient);
		Box->SetStaticMesh(Cube);
		Box->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		Box->SetCastShadow(false);
		Box->SetMobility(EComponentMobility::Movable);
		CloudBoxes.Add(Box);
		UMaterialInstanceDynamic* Look = CloudLook ? UMaterialInstanceDynamic::Create(CloudLook, this) : nullptr;
		if (Look)
		{
			Look->SetTextureParameterValue(NamesOf(-1).Vol[0], CloudTextures[2 * K]);
			Look->SetTextureParameterValue(NamesOf(-1).Vol[1], CloudTextures[2 * K + 1]);
			Box->SetMaterial(0, Look);
		}
		Park(*Box);
		Box->RegisterComponent();
		CloudLooks.Add(Look);
		if (CloudShade)
		{
			CloudShade->SetTextureParameterValue(NamesOf(K).Vol[0], CloudTextures[2 * K]);
			CloudShade->SetTextureParameterValue(NamesOf(K).Vol[1], CloudTextures[2 * K + 1]);
		}
		State->Clouds.Add(MakeUnique<FCloudWork>());
	}
	// for good, not only while there are clouds: a light that changes is made anew, with all its shadows
	ADirectionalLight* const Sun = SunIn(*World);
	ULightComponent* const Light = Sun ? Sun->GetLightComponent() : nullptr;
	if (CloudShade && Light && !Light->LightFunctionMaterial)
	{
		Light->SetLightFunctionFadeDistance(1e7f);
		Light->SetLightFunctionDisabledBrightness(1.f);
		Light->SetLightFunctionMaterial(CloudShade);
		Shaded = Light;
	}
	if (bCloudsOnCard && ShotCard::Works())
	{
		WarmCard(State->P, {CloudTextures[0], CloudTextures[1]});
	}
}

void UTigerShots::Clear()
{
	if (!State)
	{
		return;
	}
	for (const TUniquePtr<FCloudWork>& C : State->Clouds)
	{
		if (C->bJob)
		{
			C->Job.Wait();
		}
		C->bJob = C->bUsed = false;
		ShotCard::End(C->Card);
	}
	for (int32 K = 0; K < CloudBoxes.Num(); ++K)
	{
		Park(*CloudBoxes[K]);
		if (CloudShade)
		{
			CloudShade->SetScalarParameterValue(NamesOf(K).Shade, 0.f);
		}
	}
	State->Shells.Reset();
	State->Flying.Reset();
	State->Puffs.Reset();
	State->PuffGround.Reset();
	State->PuffAge.Reset();
	State->PuffWhite.Reset();
	TArray<FTransform> None;
	for (UInstancedStaticMeshComponent* Part : {Balls.Get(), Clods.Get(), Tracers.Get()})
	{
		if (Part)
		{
			None.Init(FTransform(FQuat::Identity, FVector(0, 0, -100000.0), FVector::ZeroVector), Part->GetInstanceCount());
			Part->BatchUpdateInstancesTransforms(0, None, true, true, true);
		}
	}
	State->Loaded = State->Wanted = Shot::ArmourPiercing;
	for (FTigerShotsState::FMachineGun& M : State->Machine)
	{
		M = FTigerShotsState::FMachineGun();
		M.Belt = FMath::RoundToInt32(State->P.MgBelt);
	}
	State->bFire = State->bPose = false;
	State->Impacts = 0;
	State->Land = Shot::FGroundPatch();
	State->Felt = -1;
	State->Ruts = nullptr;
}

void UTigerShots::EndPlay(const EEndPlayReason::Type Reason)
{
	Clear();
	if (IsValid(Shaded) && Shaded->LightFunctionMaterial.Get() == CloudShade.Get())
	{
		Shaded->SetLightFunctionMaterial(nullptr);
	}
	Shaded = nullptr;
	State.Reset();
	Super::EndPlay(Reason);
}

void UTigerShots::Fire()
{
	if (State && Balls)
	{
		State->bFire = true;
		State->Fired = State->Loaded;
	}
}

const char* UTigerShots::FiredAmmo() const
{
	return State && State->Fired == Shot::HighExplosive ? "Sprgr" : "Pzgr39";      // stay where they are: another thread reads them
}

bool UTigerShots::Fires(ETigerMachineGun Which) const
{
	return State && State->Machine[static_cast<int32>(Which)].bFires;
}

double UTigerShots::BeltChange(ETigerMachineGun Which) const
{
	return State ? FMath::Max(State->Machine[static_cast<int32>(Which)].Change, 0.0) : 0.0;
}

void UTigerShots::NextShell()
{
	if (State)
	{
		State->Wanted = State->Wanted == Shot::ArmourPiercing ? Shot::HighExplosive : Shot::ArmourPiercing;
	}
}

FString UTigerShots::Status() const
{
	if (!State)
	{
		return FString();
	}
	const FTigerShotsState& S = *State;
	FString Out = FString::Printf(TEXT("gun: %s"), ShellNames[S.Loaded]);
	if (S.Wanted != S.Loaded)
	{
		Out += FString::Printf(TEXT(", then %s"), ShellNames[S.Wanted]);
	}
	for (int32 K = 0; K < MachineGuns; ++K)
	{
		const FTigerShotsState::FMachineGun& M = S.Machine[K];
		const TCHAR* const Name = K == 0 ? TEXT("machine gun") : TEXT("hull machine gun");
		Out += M.Change > 0.0 ? FString::Printf(TEXT("   %s: new belt in %.0f s"), Name, M.Change) : FString::Printf(TEXT("   %s: %d rounds"), Name, M.Belt);
	}
	if (S.Impacts > 0)
	{
		Out += FString::Printf(TEXT("   last hit: %s %.0f m, %.2f s, %.0f m/s%s"), ShellNames[S.Last.Shell], S.Last.Distance, S.Last.Flight, S.Last.Speed,
			S.Last.bBurst ? TEXT(", burst") : S.Last.bBounced ? TEXT(", bounced off") : TEXT(""));
	}
	return Out;
}

TArray<double> UTigerShots::GetShotState() const
{
	if (!State)
	{
		return {};
	}
	const FTigerShotsState& S = *State;
	double Working = 0, Slowest = 0;
	for (const TUniquePtr<FCloudWork>& C : S.Clouds)
	{
		Working += C->bUsed ? 1 : 0;
		Slowest = FMath::Max(Slowest, C->Slowest);
	}
	const Shot::FVec At = ToShot(S.Last.Place);
	return {static_cast<double>(S.Shells.Num()), static_cast<double>(S.Impacts), Working, static_cast<double>(S.Flying.Num()), static_cast<double>(S.Last.Shell),
		S.Last.Distance, S.Last.Flight, S.Last.Speed, S.Last.bBounced ? 1.0 : 0.0, S.Last.bBurst ? 1.0 : 0.0, At.X, At.Y, At.Z, Slowest,
		S.Cost, S.Spent[2] > 0.0 ? S.Spent[0] / S.Spent[2] : 0.0, S.Spent[1], S.Spent[2], static_cast<double>(S.Puffs.Num()),
		bCloudsOnCard && ShotCard::Works() ? 1.0 : 0.0, static_cast<double>(S.Machine[0].Count), static_cast<double>(S.Machine[1].Count)};
}

// ------------------------------------------------------ run of the time ----

void UTigerShots::Move(double Seconds, const FTigerGunPose& Gun, bool bCoaxTrigger, bool bHullTrigger)
{
	UWorld* World = GetWorld();
	if (!State || !Balls || !World || Seconds <= 0.0)
	{
		return;
	}
	FTigerShotsState& S = *State;
	const double Began = FPlatformTime::Seconds();
	ON_SCOPE_EXIT { S.Cost += 0.05 * (1000.0 * (FPlatformTime::Seconds() - Began) - S.Cost); };
	const Shot::FParams& P = S.P;
	const FVector Eye = EyeOf(*World);
	const Shot::FVec Tip = PointOf(Gun, Muzzle, 2), Bore = WayOf(Gun, FVector(1, 0, 0), 2), Left = WayOf(Gun, FVector(0, 1, 0), 2);
	const Shot::FVec Along = S.bPose ? (Tip - S.Tip) * (1.0 / Seconds) : Shot::FVec();
	const bool bWasPose = S.bPose;
	S.Tip = Tip;
	S.bPose = true;

	const bool bCard = bCloudsOnCard && ShotCard::Works();

	// ---- the ground around, a few points in each frame
	constexpr int32 Points = 57;
	if (S.Felt < 0 && (S.Land.Nx == 0 || (Tip - S.LandMiddle).Size() > 20.0))
	{
		S.Coming = Empty(Tip, Points, 2.5);
		S.LandMiddle = Tip;
		S.Felt = 0;
	}
	if (S.Felt >= 0)
	{
		// the first time at once, so that the first shot finds it
		const int32 To = S.Land.Nx == 0 ? Points * Points : FMath::Min(S.Felt + 200, Points * Points);
		for (; S.Felt < To; ++S.Felt)
		{
			FeelPoint(S, *World, S.Coming, S.Felt, S.LandMiddle.Z);
		}
		if (S.Felt >= Points * Points)
		{
			S.Land = S.Coming;
			S.Felt = -1;
		}
	}

	// ---- the guns
	auto Shoot = [&](int32 Kind, const Shot::FVec& From, const Shot::FVec& Way, const Shot::FVec& Carried, double Late)
	{
		const Shot::FShell& Shell = P.Shell[Kind];
		FShellFlight Q;
		Q.F.Kind = Kind;
		Q.F.Place = From;
		Q.F.Muzzle = Shell.Speed;
		Q.F.Speed = Shot::Aim(Shell, Way, S.Dice) * Shell.Speed + Carried;
		Q.Start = From;
		Q.Flown = -Late;                              // leaves so much later within this frame
		S.Shells.Add(Q);
	};
	if (S.bFire)
	{
		S.bFire = false;
		Shoot(S.Loaded, Tip, Bore, Along, 0.0);
		S.Loaded = S.Wanted;
		if (FCloudWork* C = FreeCloud(S, bCard))
		{
			C->White = P.GunWhite;
			const Shot::FMuzzleGas Gas = Shot::Discharge(P, Tip, Bore, Left, 40.0);
			BeginCloud(*C, bCard, P, S.Land, 0.22, {Gas.Puff[0], Gas.Puff[1], Gas.Puff[2]}, Gas.Time, Tip, Gas.Blast, BoxesOf(Gun), SunOf(*World), S.Dice.State);
		}
	}
	for (int32 Which = 0; Which < MachineGuns; ++Which)
	{
		FTigerShotsState::FMachineGun& M = S.Machine[Which];
		const bool bHull = Which == static_cast<int32>(ETigerMachineGun::Hull);
		const Shot::FVec From = PointOf(Gun, bHull ? HullMuzzle : CoaxMuzzle, bHull ? 3 : 2);
		const Shot::FVec Carried = bWasPose ? (From - M.Muzzle) * (1.0 / Seconds) : Shot::FVec();
		M.Muzzle = From;
		if (M.Change > 0.0 && (M.Change -= Seconds) <= 0.0)
		{
			M.Belt = FMath::RoundToInt32(P.MgBelt);
		}
		M.bFires = (bHull ? bHullTrigger : bCoaxTrigger) && M.Change <= 0.0 && M.Belt > 0;
		if (M.bFires)
		{
			const Shot::FVec Way = WayOf(Gun, FVector(1, 0, 0), bHull ? 3 : 2);
			for (; M.NextRound < Seconds && M.Belt > 0; M.NextRound += 1.0 / P.MgRate)
			{
				const bool bTracer = ++M.Count % FMath::Max(FMath::RoundToInt32(P.MgTracerEach), 1) == 0;
				Shoot(bTracer ? Shot::MachineTracer : Shot::Machine, From, Way, Carried, M.NextRound);
				Shot::FPuff Gas[Shot::MachineParts];
				Shot::MachinePuffs(P, From, Way, S.Dice, Gas);
				if (FCloudWork* C = bCard && bSolveClouds ? JetCloud(S, Which, From, Way, Gas, SunOf(*World)) : nullptr)
				{
					C->Later.Append(Gas, Shot::MachineParts);
				}
				else
				{
					for (const Shot::FPuff& Q : Gas)
					{
						S.Puffs.Add(Q);
						S.PuffGround.Add(S.Land.At(From.X, From.Y));
						S.PuffAge.Add(0.0);
						S.PuffWhite.Add(P.GunWhite);
					}
				}
				if (--M.Belt == 0)
				{
					M.Change = P.MgChange;
				}
			}
		}
		M.NextRound = FMath::Max(M.NextRound - Seconds, 0.0);
	}

	// ---- shells
	TArray<FClod> New;
	auto Throw = [&](const Shot::FHit& Hit, const Shot::FVec& Normal, int32 Soil, double Charge, bool bLarge)
	{
		if (Hit.Thrown <= 0.0 && Charge <= 0.0)
		{
			return;
		}
		const double Away = (ToWorld(Hit.Crater.Place) - Eye).Size() / 100.0;
		// a piece counts when it can be seen: half a thousandth of the distance
		const double Smallest = FMath::Max(bLarge ? 0.015 : 0.004, 0.0005 * Away);
		std::vector<Shot::FPiece> Pieces;
		Shot::Throw(P, Hit, Normal, Soil, bLarge ? 260 : 5, Smallest, 1.0, S.Dice, Pieces);
		for (const Shot::FPiece& Piece : Pieces)
		{
			FClod Q;
			Q.Piece = Piece;
			Q.Axis = FVector(S.Dice.Normal(), S.Dice.Normal(), S.Dice.Normal()).GetSafeNormal(1e-6, FVector::UpVector);
			Q.Turn = FQuat(Q.Axis, 6.0 * S.Dice.Flat());
			Q.Shape = FVector(0.75 + 0.5 * S.Dice.Flat(), 0.75 + 0.5 * S.Dice.Flat(), 0.75 + 0.5 * S.Dice.Flat());
			Q.Plane = Hit.Crater.Place;
			Q.Normal = Normal;
			Q.Slot = S.NextClod;
			S.NextClod = (S.NextClod + 1) % ClodCount;
			Clods->SetCustomDataValue(Q.Slot, 0, static_cast<float>(Soil), false);
			New.Add(Q);
		}
		std::vector<Shot::FPuff> Puffs;
		const Shot::FVec Middle = Hit.Thrown > 0.0 ? Hit.Crater.Place : Hit.Place;
		FCloudWork* C = bLarge && Away < CloudRange ? FreeCloud(S, bCard) : nullptr;
		Shot::FHit From = Hit;
		if (Hit.Thrown <= 0.0)
		{
			// a burst high above the ground: only its gas, all round
			From.Crater.Place = Hit.Place;
			From.Crater.Radius = 0.3;
			From.Crater.Depth = 0.05;
			From.Thrown = 1e-3;
			From.ThrownJoule = 1.0;
		}
		Shot::Splash(P, From, Charge, Normal, Soil, C ? 144 : bLarge ? 12 : 3, S.Dice, Puffs);
		if (C)
		{
			C->White = P.BurstWhite;
			const double Ground = Hit.Crater.Place.Z;
			const double Start = Shot::Settle(P, Puffs, 40.0, Hit.Thrown > 0.0 ? Ground : -1e9);
			Shot::FGroundPatch Patch = Empty(Middle, 25, 2.5);
			for (int32 N = 0; N < Patch.Nx * Patch.Ny; ++N)
			{
				FeelPoint(S, *World, Patch, N, Middle.Z);
			}
			BeginCloud(*C, bCard, P, Patch, FMath::Max(Charge > 0.0 ? 0.16 : 0.12, CubeSeen * Away), std::move(Puffs), Start, Middle, Charge * 4.184e6, {}, SunOf(*World), S.Dice.State);
		}
		else
		{
			for (const Shot::FPuff& Q : Puffs)
			{
				S.Puffs.Add(Q);
				S.PuffGround.Add(Middle.Z);
				S.PuffAge.Add(0.0);
				S.PuffWhite.Add(P.BurstWhite);
			}
		}
	};
	auto Impact = [&](FShellFlight& Q, const FHitResult& Hit, double Late)
	{
		const int32 Soil = KindOf(S, Hit);
		const Shot::FVec Normal = Direction(Hit.ImpactNormal);
		const double Speed = Q.F.Speed.Size();
		Q.F.Place = ToShot(Hit.ImpactPoint);
		const Shot::FHit H = Shot::Enter(P, Q.F, Normal, Soil);
		const bool bLarge = Q.F.Kind == Shot::ArmourPiercing || Q.F.Kind == Shot::HighExplosive;
		Throw(H, Normal, Soil, H.bBursts ? P.Shell[Q.F.Kind].Charge : 0.0, bLarge);
		if (bLarge && S.Ruts && Soil != Shot::Hard && IsGround(Hit.GetActor()) && H.Crater.Volume > 0.0)
		{
			Dig(*S.Ruts, H.Crater);
		}
		S.Last = FTigerImpact();
		S.Last.Shell = Q.F.Kind;
		S.Last.Soil = Soil;
		S.Last.Place = Hit.ImpactPoint;
		S.Last.Distance = (Q.F.Place - Q.Start).Size();
		S.Last.Flight = Q.Flown;
		S.Last.Speed = Speed;
		S.Last.bBounced = H.bLeaves;
		S.Last.bBurst = H.bBursts;
		S.Last.Late = FMath::Max(Late, 0.0);
		S.Last.Normal = Hit.ImpactNormal;
		S.Last.Leaves = H.bLeaves ? ToWorld(H.Speed) / 100.0 : FVector::ZeroVector;
		S.Last.Depth = H.bBursts ? (Q.F.Place - H.Place).Dot(Normal) : 0.0;
		S.Last.InGround = H.Time;
		S.Last.Thrown = H.ThrownPart;
		S.Last.ThrownJoule = H.ThrownJoule;
		++S.Impacts;
		OnImpact.Broadcast(S.Last);
		if (H.bLeaves)
		{
			Q.F.Place = H.Place + Normal * 0.05;
			Q.F.Speed = H.Speed;
			Q.F.bTumbles = true;
			Q.BurstIn = H.BurstIn;
		}
		return H.bLeaves;
	};
	TArray<FTransform> Streaks;
	TArray<FVector> Lights;
	for (int32 K = S.Shells.Num() - 1; K >= 0; --K)
	{
		FShellFlight& Q = S.Shells[K];
		double Rest = Seconds;
		if (Q.Flown < 0.0)
		{
			Rest += Q.Flown;
			Q.Flown = 0.0;
		}
		const Shot::FVec Before = Q.F.Place;
		bool bFlies = true;
		for (int32 Steps = 0; Rest > 1e-6 && bFlies && Steps < 64; ++Steps)
		{
			double Dt = FMath::Min(Rest, 1.0 / 60.0);
			if (Q.BurstIn >= 0.0)
			{
				Dt = FMath::Min(Dt, FMath::Max(Q.BurstIn, 1e-4));
			}
			const Shot::FFlight Was = Q.F;
			Q.F.Step(P, Dt, S.Last.Place.Z / 100.0);
			FHitResult Hit;
			if (Trace(*World, ToWorld(Was.Place), ToWorld(Q.F.Place), Hit))
			{
				Q.Flown += Dt * Hit.Time;
				Rest -= Dt * FMath::Max(static_cast<double>(Hit.Time), 0.01);
				Q.F.Speed = Was.Speed + (Q.F.Speed - Was.Speed) * Hit.Time;
				bFlies = Impact(Q, Hit, Rest);
				continue;
			}
			Q.Flown += Dt;
			Rest -= Dt;
			if (Q.BurstIn >= 0.0 && (Q.BurstIn -= Dt) <= 0.0)
			{
				// after a bounce, in the air
				FHitResult Below;
				const bool bBelow = Trace(*World, ToWorld(Q.F.Place), ToWorld(Q.F.Place - Shot::FVec(0, 0, 10)), Below);
				const Shot::FVec Up = bBelow ? Direction(Below.ImpactNormal) : Shot::FVec(0, 0, 1);
				const int32 Soil = bBelow ? KindOf(S, Below) : 0;
				const double Charge = P.Shell[Q.F.Kind].Charge;
				const double Depth = bBelow ? -10.0 * Below.Time : -100.0;
				const Shot::FHit H = Shot::Burst(P, Charge, Q.F.Place, Up, Depth, Soil);
				Throw(H, Up, Soil, Charge, true);
				S.Last.bBurst = true;
				FTigerImpact Burst;
				Burst.Shell = Q.F.Kind;
				Burst.Soil = Soil;
				Burst.Place = ToWorld(Q.F.Place);
				Burst.Distance = (Q.F.Place - Q.Start).Size();
				Burst.Flight = Q.Flown;
				Burst.bBurst = true;
				Burst.Late = FMath::Max(Rest, 0.0);
				Burst.Normal = bBelow ? Below.ImpactNormal : FVector::UpVector;
				Burst.Depth = Depth;
				Burst.Thrown = H.ThrownPart;
				Burst.ThrownJoule = H.ThrownJoule;
				OnImpact.Broadcast(Burst);
				bFlies = false;
			}
		}
		// the light of the tracer on its way in this frame
		const Shot::FShell& Shell = P.Shell[Q.F.Kind];
		const FVector A = ToWorld(Before), B = ToWorld(Q.F.Place);
		if (Shell.TracerPower > 0.0 && Q.Flown < Shell.Tracer && Streaks.Num() < TracerCount && !(B - A).IsNearlyZero())
		{
			const FVector Middle = (A + B) / 2, Look = Middle - Eye, Way = (B - A).GetSafeNormal();
			const double Away = FMath::Max(Look.Size() / 100.0, 1.0), Long = (B - A).Size() / 100.0;
			const double Wide = FMath::Max(0.08, 0.0008 * Away);                         // m; never thinner than a pixel or so
			const double Seen = UE_DOUBLE_PI / 4 * Wide * (Long * FVector::CrossProduct(Way, Look.GetSafeNormal()).Size() + Wide);
			Streaks.Add(FTransform(FRotationMatrix::MakeFromX(Way).ToQuat(), Middle, FVector(FMath::Max(Long, Wide), Wide, Wide)));
			Lights.Add(FVector(1.0, 0.33, 0.08) * (2.2 * Shell.TracerPower / Seen / SunLux));       // red-yellow, as strontium salts burn
		}
		if (!bFlies || Q.Flown > Longest || Q.F.Place.Z < -500.0)
		{
			S.Shells.RemoveAtSwap(K);
		}
	}
	for (int32 K = 0; K < Lights.Num(); ++K)
	{
		for (int32 N = 0; N < 3; ++N)
		{
			Tracers->SetCustomDataValue(K, N, static_cast<float>(Lights[K][N]), false);
		}
	}
	const int32 Streaked = Streaks.Num();
	while (Streaks.Num() < FMath::Max(Streaked, S.Drawn[0]))
	{
		Streaks.Add(FTransform(FQuat::Identity, FVector(0, 0, -100000.0), FVector::ZeroVector));
	}
	if (Streaks.Num() > 0)
	{
		Tracers->BatchUpdateInstancesTransforms(0, Streaks, true, false, true);
		Moved(*Tracers);
	}
	S.Drawn[0] = Streaked;

	// ---- clods
	S.Flying.Append(New);
	const bool bMoved = S.Flying.Num() > 0;
	const FBoxSphereBounds Stone = Clods->GetStaticMesh() ? Clods->GetStaticMesh()->GetBounds() : FBoxSphereBounds(FVector::ZeroVector, FVector(50.0), 50.0);
	const double Size0 = 2.0 * FMath::Pow(FMath::Max(Stone.BoxExtent.X * Stone.BoxExtent.Y * Stone.BoxExtent.Z, 1e-3), 1.0 / 3.0);       // cm, as wide on the average
	for (int32 K = S.Flying.Num() - 1; K >= 0; --K)
	{
		FClod& Q = S.Flying[K];
		for (double Rest = Seconds; Rest > 1e-9; Rest -= 1.0 / 60.0)
		{
			Shot::Fly(P, Q.Piece, P.WindAt(FMath::Max(Q.Piece.Place.Z - Q.Plane.Z, 0.1)), FMath::Min(Rest, 1.0 / 60.0));
		}
		Q.Turn = FQuat(Q.Axis, Q.Piece.Spin * Seconds) * Q.Turn;
		bool bLies = false;
		if (Q.Piece.Speed.Z < 0.0 && (Q.Piece.Place - Q.Plane).Dot(Q.Normal) < 0.5)
		{
			// near the plane of the ground where it came from: now look where the ground really is
			FHitResult Hit;
			const Shot::FVec Over = Q.Piece.Place + Shot::FVec(0, 0, 3);
			if (Trace(*World, ToWorld(Over), ToWorld(Over - Shot::FVec(0, 0, 60)), Hit))
			{
				// the traces do not know the craters and the ruts
				const double Ground = Hit.ImpactPoint.Z / 100.0 - (S.Ruts && IsGround(Hit.GetActor()) ? S.Ruts->Depth(Q.Piece.Place.X, Q.Piece.Place.Y) : 0.0);
				bLies = Q.Piece.Place.Z <= Ground + 0.2 * Q.Piece.Size;
				if (bLies)
				{
					Q.Piece.Place.Z = Ground + 0.2 * Q.Piece.Size;
				}
				else
				{
					Q.Plane = Shot::FVec(Q.Piece.Place.X, Q.Piece.Place.Y, Ground);
					Q.Normal = Shot::FVec(0, 0, 1);
				}
			}
			else
			{
				bLies = true;
			}
		}
		const FVector Scale = Q.Shape * (100.0 * Q.Piece.Size / Size0);
		Clods->UpdateInstanceTransform(Q.Slot, FTransform(Q.Turn, ToWorld(Q.Piece.Place) - Q.Turn.RotateVector(Scale * Stone.Origin), Scale), true, false, true);
		if (bLies)
		{
			S.Flying.RemoveAtSwap(K);
		}
	}
	if (bMoved)
	{
		Moved(*Clods);
	}

	// ---- small round clouds
	for (double Rest = Seconds; Rest > 1e-9 && S.Puffs.Num() > 0; Rest -= 0.02)
	{
		Shot::Together(P, S.Puffs.GetData(), S.PuffGround.GetData(), S.Puffs.Num(), FMath::Min(Rest, 0.02), S.Dice);
	}
	for (int32 K = S.Puffs.Num() - 1; K >= 0; --K)
	{
		const Shot::FPuff& Q = S.Puffs[K];
		S.PuffAge[K] += Seconds;
		// light that it takes away in its middle
		const double Thick = (P.SmokeOptics * Q.Smoke + P.DustOptics * Q.Dust) / (UE_DOUBLE_PI * Q.Radius * Q.Radius / 2);
		if ((Thick < 0.012 && S.PuffAge[K] > 0.2) || S.PuffAge[K] > 30.0)
		{
			S.Puffs.RemoveAtSwap(K);
			S.PuffGround.RemoveAtSwap(K);
			S.PuffAge.RemoveAtSwap(K);
			S.PuffWhite.RemoveAtSwap(K);
		}
	}
	if (S.Puffs.Num() > BallCount)
	{
		const int32 Over = S.Puffs.Num() - BallCount;
		S.Puffs.RemoveAt(0, Over);
		S.PuffGround.RemoveAt(0, Over);
		S.PuffAge.RemoveAt(0, Over);
		S.PuffWhite.RemoveAt(0, Over);
	}
	TArray<FTransform> Places;
	for (int32 K = 0; K < FMath::Max(S.Puffs.Num(), S.Drawn[1]); ++K)
	{
		if (K >= S.Puffs.Num())
		{
			Places.Add(FTransform(FQuat::Identity, FVector(0, 0, -100000.0), FVector::ZeroVector));
			continue;
		}
		const Shot::FPuff& Q = S.Puffs[K];
		const double Sigma = 0.5 * Q.Radius, Room = FMath::Pow(2 * UE_DOUBLE_PI, 1.5) * Sigma * Sigma * Sigma;
		Places.Add(FTransform(FQuat::Identity, ToWorld(Q.Place), FVector(6.0 * Sigma)));             // three sigma to each side
		const float Values[7] = {static_cast<float>(Q.Place.X), static_cast<float>(-Q.Place.Y), static_cast<float>(Q.Place.Z), static_cast<float>(Sigma),
			static_cast<float>(P.SmokeOptics * Q.Smoke / Room), static_cast<float>(P.DustOptics * Q.Dust / Room), static_cast<float>(S.PuffWhite[K])};
		Balls->SetCustomData(K, MakeArrayView(Values, 7), false);
	}
	if (Places.Num() > 0)
	{
		Balls->BatchUpdateInstancesTransforms(0, Places, true, false, true);
		Moved(*Balls);
	}
	S.Drawn[1] = S.Puffs.Num();

	// ---- clouds
	if (!S.bCanDraw && CloudBoxes.Num() > 0)
	{
		S.Waited += Seconds;
		int32 Ready = 0, Used = 0;
		for (int32 K = 0; K < CloudBoxes.Num(); ++K)
		{
			Ready += CloudBoxes[K]->GetSceneProxy() ? 1 : 0;
			Used += S.Clouds[K]->bUsed ? 1 : 0;
		}
		S.bCanDraw = Ready == CloudBoxes.Num();
		if (S.bCanDraw || (Used > 0 && !S.bSaid))
		{
			S.bSaid = true;
			UE_LOG(LogTemp, Display, TEXT("TigerShots: %d of %d clouds can be drawn %.1f s after the start, %d in use, %d shaders on the way"), Ready, CloudBoxes.Num(),
				S.Waited, Used, static_cast<int32>(FShaderPipelineCache::NumPrecompilesRemaining()));
		}
	}
	const Shot::FVec Sun = SunOf(*World);
	if (CloudShade)
	{
		CloudShade->SetVectorParameterValue(TEXT("SunWay"), FLinearColor(static_cast<float>(Sun.X), static_cast<float>(Sun.Y), static_cast<float>(Sun.Z), 0.f));
	}
	for (int32 K = 0; K < S.Clouds.Num(); ++K)
	{
		FCloudWork& C = *S.Clouds[K];
		UStaticMeshComponent* Box = CloudBoxes[K];
		if (!C.bUsed)
		{
			continue;
		}
		if (C.Frames > 0)
		{
			C.Clock += Seconds;
			// late states are caught up slowly; without the next one it has to wait
			const double Latest = C.Shown[C.Frames % 2].Time + C.Start;
			C.ShownTime = FMath::Min(C.ShownTime + Seconds * (C.ShownTime < C.Clock - 0.02 ? 1.15 : 1.0), FMath::Max(Latest, C.ShownTime));
		}
		C.Fade -= C.FadeRate * Seconds;
		const bool bReady = C.bJob && C.Job.IsCompleted();
		const double Until = C.Frames > 0 ? C.Shown[C.Frames % 2].Time + C.Start : 0.0;
		if (C.bOnCard)
		{
			for (const ShotCard::FSums& Sums : ShotCard::Hear(C.Card))
			{
				C.Plan.Hear(Sums.Numbers, Sums.Mark);
			}
			C.bOver = C.Frames > 0 && C.Plan.Over();
			UTextureRenderTargetVolume* const Targets[2] = {CloudTextures[2 * K], CloudTextures[2 * K + 1]};
			if (bReady && C.Frames == 0)
			{
				C.bJob = false;
				C.Card = ShotCard::Begin(Packed(C.First));
				C.First = Shot::FCloudStart();
				RunOnCard(C, 0.0, 0, Sun, Targets);
			}
			else if (C.Frames > 0 && !C.bOver && bSolveClouds && C.ShownTime >= Until - 1e-6)
			{
				const double Now = C.Plan.Time();
				C.Plan.Boxes(BoxesOf(Gun));
				for (int32 N = 0; N + Shot::MachineParts <= C.Later.Num(); N += Shot::MachineParts)
				{
					C.Plan.Give(&C.Later[N], Shot::MachineParts);
				}
				C.Later.Reset();
				RunOnCard(C, Now < 0.3 ? 0.017 : Now < 5.0 ? 0.05 : 0.1, 4, Sun, Targets);
			}
			for (int32 N = 0; N < 3; ++N)
			{
				S.Spent[N] += C.Spent[N];
				C.Spent[N] = 0.0;
			}
		}
		else if (bReady && (C.Frames == 0 || C.ShownTime >= Until - 1e-6))
		{
			C.bJob = false;
			++C.Frames;
			FCloudFrame& To = C.Shown[C.Frames % 2];
			To.Time = C.Next.Time;
			To.Side = C.Next.Side;
			To.Corner = C.Next.Corner;
			To.Low = C.Next.Low;
			To.High = C.Next.High;
			for (int32 N = 0; N < 3; ++N)
			{
				S.Spent[N] += C.Spent[N];
				C.Spent[N] = 0.0;
			}
			Send(CloudTextures[2 * K + C.Frames % 2], MoveTemp(C.Next.Texels));
			C.Next.Texels = TArray<FFloat16Color>();
			if (C.Frames == 1)
			{
				C.Shown[0] = C.Shown[1];
			}
			C.bOver = C.Flow.Over();
		}
		if (C.Frames > 0 && !C.bJob && ((C.bOver && C.ShownTime >= C.Shown[C.Frames % 2].Time + C.Start - 1e-6) || C.Fade <= 0.0))
		{
			C.bUsed = false;
			ShotCard::End(C.Card);
			Park(*Box);
			if (CloudShade)
			{
				CloudShade->SetScalarParameterValue(NamesOf(K).Shade, 0.f);
			}
			continue;
		}
		if (!bSolveClouds && C.Clock > 10.0 && C.FadeRate == 0.0)
		{
			C.FadeRate = 0.5;
		}
		if (!C.bOnCard && C.Frames > 0 && !C.bJob && !C.bOver && bSolveClouds)
		{
			C.Flow.Boxes(BoxesOf(Gun));
			C.bJob = true;
			C.Job = UE::Tasks::Launch(TEXT("TigerCloud"), [&C, Sun, Cores = CloudCores]
			{
				const double Now = C.Flow.Time(), From = FPlatformTime::Seconds();
				const int32 Before = C.Flow.Steps();
				C.Flow.Run(Now < 0.3 ? 0.03 : Now < 5.0 ? 0.05 : 0.1, 6, InParallel(Cores));
				const double Solved = FPlatformTime::Seconds();
				Pack(C.Flow, Sun, C.Next);
				const double End = FPlatformTime::Seconds();
				C.Spent[0] = 1000.0 * (Solved - From);
				C.Spent[1] = 1000.0 * (End - Solved);
				C.Spent[2] = C.Flow.Steps() - Before;
				C.Slowest = FMath::Max(C.Slowest, 1000.0 * (End - From));
			}, UE::Tasks::ETaskPriority::BackgroundNormal);
		}
		UMaterialInstanceDynamic* Look = CloudLooks[K];
		if (C.Frames == 0 || !Look)
		{
			continue;
		}
		const int32 New1 = C.Frames % 2, Old = 1 - New1;
		const FCloudFrame& From = C.Shown[Old];
		const FCloudFrame& To = C.Shown[New1];
		double Mix = 1.0, Grown = 1.0;
		if (C.ShownTime < C.Start)
		{
			// a jet that begins looks the same at every moment, only larger with the root of the time
			Grown = FMath::Clamp(FMath::Sqrt(C.ShownTime / C.Start), 0.15, 1.0);
		}
		else if (To.Time > From.Time)
		{
			Mix = FMath::Clamp((C.ShownTime - C.Start - From.Time) / (To.Time - From.Time), 0.0, 1.0);
		}
		FBox Bounds(ForceInit);
		// the cloud itself, and its shadow
		UMaterialInstanceDynamic* const Both[2] = {Look, CloudShade};
		auto Tell = [&](const FCloudFrame& Q, int32 Which, bool bUse)
		{
			const Shot::FVec Corner = C.Origin * (1.0 - Grown) + Q.Corner * Grown;
			const double Side = Q.Side * Grown;
			for (int32 N = 0; N < 2; ++N)
			{
				if (Both[N])
				{
					const FCloudNames& Names = NamesOf(N == 0 ? -1 : K);
					Both[N]->SetVectorParameterValue(Names.Corner[Which], FLinearColor(static_cast<float>(Corner.X), static_cast<float>(Corner.Y), static_cast<float>(Corner.Z), 0.f));
					Both[N]->SetScalarParameterValue(Names.Side[Which], static_cast<float>(Side));
				}
			}
			if (bUse)
			{
				Bounds += ToWorld(Corner + Q.Low * Side);
				Bounds += ToWorld(Corner + Q.High * Side);
			}
		};
		Tell(C.Shown[0], 0, New1 == 0 || Mix < 1.0);
		Tell(C.Shown[1], 1, New1 == 1 || Mix < 1.0);
		for (int32 N = 0; N < 2; ++N)
		{
			if (Both[N])
			{
				const FCloudNames& Names = NamesOf(N == 0 ? -1 : K);
				Both[N]->SetVectorParameterValue(Names.BoxLow, FLinearColor(FVector(Bounds.Min.X, -Bounds.Max.Y, Bounds.Min.Z) / 100.0));
				Both[N]->SetVectorParameterValue(Names.BoxHigh, FLinearColor(FVector(Bounds.Max.X, -Bounds.Min.Y, Bounds.Max.Z) / 100.0));
				Both[N]->SetScalarParameterValue(Names.Blend, static_cast<float>(New1 == 1 ? Mix : 1.0 - Mix));
			}
		}
		Look->SetScalarParameterValue(TEXT("White"), static_cast<float>(C.White));
		Look->SetScalarParameterValue(TEXT("Fade"), static_cast<float>(FMath::Clamp(C.Fade, 0.0, 1.0)));
		Look->SetScalarParameterValue(TEXT("Dense"), static_cast<float>(1.0 / (Grown * Grown * Grown)));
		const bool bThere = Bounds.GetVolume() > 0.0;
		if (bDrawClouds && bThere)
		{
			Box->SetWorldLocationAndRotation(Bounds.GetCenter(), FQuat::Identity);
			Box->SetWorldScale3D(Bounds.GetSize() / 100.0);
		}
		else
		{
			Park(*Box);
		}
		if (CloudShade)
		{
			CloudShade->SetScalarParameterValue(NamesOf(K).Shade, bDrawClouds && bCloudShadows && bThere ? static_cast<float>(FMath::Clamp(C.Fade, 0.0, 1.0)) : 0.f);
		}
	}
}
