#include "TigerMechanism.h"

#include "TigerBatch.h"
#include "TigerSoil.h"

#include "../Crew/TigerCrew.h"
#include "../Shots/TigerShots.h"
#include "../VehicleSound/DriveSound.h"
#include "../VehicleSound/TankVehicleSoundComponent.h"

#include "Camera/CameraComponent.h"
#include "Camera/PlayerCameraManager.h"
#include "Components/InputComponent.h"
#include "Components/PrimitiveComponent.h"
#include "Dom/JsonObject.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "GameFramework/Pawn.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "TimerManager.h"

#include <algorithm>

DEFINE_LOG_CATEGORY_STATIC(LogTigerMechanism, Log, All);

namespace
{
	const TCHAR* RigFile = TEXT("TankSim/Rig/tiger131_rig.json");

	// CAD: mm, right-handed, Y left. Unreal: cm, left-handed, Y right. A right-hand angle about an axis
	// becomes the negative angle about the mirrored axis.
	FVector ToUE(double X, double Y, double Z) { return FVector(X, -Y, Z); }

	/** 3 x 4 row by row, CAD -> rotation, location (cm) and scale. */
	void ReadFrame(const TArray<TSharedPtr<FJsonValue>>& M, FQuat& Rotation, FVector& Location, FVector& Scale)
	{
		auto At = [&M](int32 R, int32 C) { return M[4 * R + C]->AsNumber(); };
		// columns of F R F, F = diag(1, -1, 1)
		const FVector X(At(0, 0), -At(1, 0), At(2, 0));
		const FVector Y(-At(0, 1), At(1, 1), -At(2, 1));
		const FVector Z(At(0, 2), -At(1, 2), At(2, 2));
		Scale = FVector(X.Size(), Y.Size(), Z.Size());
		Rotation = FRotationMatrix::MakeFromXZ(X, Z).ToQuat();
		Location = ToUE(At(0, 3), At(1, 3), At(2, 3)) / 10.0;
	}

	double DeepestWheel(const TigerDrive::FDrive& Drive)
	{
		double Sink = 0.0;
		for (const auto& Side : Drive.Wheels)
		{
			for (const TigerDrive::FWheel& W : Side)
			{
				Sink = FMath::Max(Sink, W.Sink);
			}
		}
		return Sink;
	}

	double Smooth(double T) { return T * T * (3.0 - 2.0 * T); }

	FTransform ToTransform(const TigerDrive::FVec& O, const TigerDrive::FQuatD& Q)
	{
		return FTransform(FQuat(-Q.X, Q.Y, -Q.Z, Q.W), ToUE(O.X, O.Y, O.Z) * 100.0);
	}
}

/** Heights from line traces from above, kept on a grid and read in between. */
class FTigerGround : public TigerDrive::IGround
{
public:
	FTigerGround(UWorld* InWorld, const FTigerSoil* InSoil, double InAbove) : Above(InAbove), World(InWorld), Kinds(InSoil) { Cells.SetNum(Size * Size); }

	virtual double Height(double X, double Y) override
	{
		const double U = X / Step, V = Y / Step;
		const int32 I = FMath::FloorToInt32(U), J = FMath::FloorToInt32(V);
		const double A = U - I, B = V - J;
		return (1 - A) * ((1 - B) * At(I, J).Z + B * At(I, J + 1).Z) + A * ((1 - B) * At(I + 1, J).Z + B * At(I + 1, J + 1).Z);
	}

	virtual int Soil(double X, double Y) override
	{
		return Kinds ? At(FMath::RoundToInt32(X / Step), FMath::RoundToInt32(Y / Step)).Kind : 0;
	}

	/** Where the traces start (m); from well above the vehicle. */
	double Above = 0;

private:
	static constexpr int32 Size = 256;             // cells kept each way: 25 m, the vehicle is 8 m long
	static constexpr double Step = 0.1;            // m
	struct FCell { int32 I = MIN_int32, J = MIN_int32, Kind = 0; double Z = 0; };

	const FCell& At(int32 I, int32 J)
	{
		FCell& Cell = Cells[(I & (Size - 1)) * Size + (J & (Size - 1))];
		if (Cell.I != I || Cell.J != J)
		{
			Cell.I = I;
			Cell.J = J;
			const FVector Top = ToUE(I * Step, J * Step, Above) * 100.0;
			FHitResult Hit;
			const bool bHit = World.IsValid() && World->LineTraceSingleByObjectType(Hit, Top, Top - FVector(0, 0, 10000),
				FCollisionObjectQueryParams(ECC_WorldStatic), FCollisionQueryParams(SCENE_QUERY_STAT(TigerGround), true));
			Cell.Z = bHit ? Hit.ImpactPoint.Z / 100.0 : Above - 100.0;
			Cell.Kind = bHit && Kinds ? Kinds->Kind(Hit.GetActor(), I * Step, J * Step) : 0;
		}
		return Cell;
	}

	TWeakObjectPtr<UWorld> World;
	const FTigerSoil* Kinds;                       // null: all of it is hard
	TArray<FCell> Cells;
};

struct FTigerImpacts
{
	TArray<FTigerImpact> List;                     // of this frame
};

struct FTigerSoundLand
{
	DriveSound::FLand Land;
	double Time = -1;
};

ATigerMechanism::~ATigerMechanism() = default;

ATigerMechanism::ATigerMechanism(FVTableHelper& Helper) : Super(Helper) {}

ATigerMechanism::ATigerMechanism()
{
	PrimaryActorTick.bCanEverTick = true;
	PrimaryActorTick.TickGroup = TG_PrePhysics;
	RootComponent = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));
	Camera = CreateDefaultSubobject<UCameraComponent>(TEXT("Camera"));
	Camera->SetupAttachment(RootComponent);
	Camera->SetUsingAbsoluteLocation(true);
	Camera->SetUsingAbsoluteRotation(true);
	Camera->SetFieldOfView(60.f);
	Sound = CreateDefaultSubobject<UTankVehicleSoundComponent>(TEXT("Sound"));
	Sound->SetupAttachment(RootComponent);
	Sound->bFollowVehicle = true;
	Sound->bShowDebug = false;
	Sound->bLoadAllHatchStates = false;
	Sound->BlocksAhead = 6;
	Sound->OutsideFullScalePa = 50.f;           // 11 m away: peaks of 35 Pa at 25 km/h, 52 Pa (115 dB) at 38 km/h
	Sound->InsideFullScalePa = 200.f;           // driver's seat: 10-20 Pa rolling, up to 170 Pa in gear changes, more over steps
	Sound->Ground = ETankSoundGround::Soil;
	Shots = CreateDefaultSubobject<UTigerShots>(TEXT("Shots"));
}

// ---------------------------------------------------------------- data ----

double ATigerMechanism::FTable::Read(double X) const
{
	const int32 N = Values.Num();
	double U = X - Start;
	if (Period > 0.0)
	{
		U = FMath::Fmod(U, Period);
		U = (U < 0.0 ? U + Period : U) / Step;
		const int32 I = FMath::FloorToInt32(U);
		const double A = Values[I % N];
		return A + (Values[(I + 1) % N] - A) * (U - I);
	}
	U = FMath::Clamp(U / Step, 0.0, N - 1.0);
	const int32 I = FMath::Min(FMath::FloorToInt32(U), N - 2);
	return Values[I] + (Values[I + 1] - Values[I]) * (U - I);
}

bool ATigerMechanism::Load()
{
	if (bLoaded)
	{
		return true;
	}
	const FString Path = FPaths::Combine(FPaths::ProjectContentDir(), RigFile);
	FString Text;
	TSharedPtr<FJsonObject> Root;
	if (!FFileHelper::LoadFileToString(Text, *Path) ||
		!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text), Root) || !Root.IsValid())
	{
		UE_LOG(LogTigerMechanism, Error, TEXT("cannot read %s: run cad/build_rig.py and mechanism() of cad/ue/ue_tiger131.py"), *Path);
		return false;
	}

	ChannelNames.Reset();
	TMap<FString, int32> Index;
	for (const TSharedPtr<FJsonValue>& V : Root->GetArrayField(TEXT("channels")))
	{
		Index.Add(V->AsString(), ChannelNames.Add(FName(*V->AsString())));
	}
	ChCrank = Index.FindChecked(TEXT("crank"));
	ChFan = Index.FindChecked(TEXT("fan"));
	ChOil = Index.FindChecked(TEXT("oil"));
	ChHand = Index.FindChecked(TEXT("hand"));
	ChElevation = Index.FindChecked(TEXT("elevation"));
	ChRecoil = Index.FindChecked(TEXT("recoil"));
	ChShaft = Index.FindChecked(TEXT("shaft"));
	ChBilge = Index.FindChecked(TEXT("bilge"));
	ChSelector = Index.FindChecked(TEXT("selector"));
	ChAntennaRoll = Index.FindChecked(TEXT("antenna_roll"));
	ChAntennaTilt = Index.FindChecked(TEXT("antenna_tilt"));
	const int32* const Hatch = Index.Find(TEXT("commander_hatch"));
	ChHatch = Hatch ? *Hatch : INDEX_NONE;
	auto ReadValues = [&Root](const TCHAR* Field, const TCHAR* What, auto& Out)
	{
		for (const auto& Pair : Root->GetObjectField(Field)->Values)
		{
			TArray<double> Numbers;
			for (const TSharedPtr<FJsonValue>& V : Pair.Value->AsArray())
			{
				Numbers.Add(V->AsNumber());
			}
			const FString Name(Pair.Key);
			if (!Out.Set(TCHAR_TO_UTF8(*Name), Numbers.GetData(), Numbers.Num()))
			{
				UE_LOG(LogTigerMechanism, Error, TEXT("the rig file has a value for the %s that the program does not know: %s"), What, *Name);
				return false;
			}
		}
		if (const char* Missing = Out.Missing())
		{
			UE_LOG(LogTigerMechanism, Error, TEXT("the rig file lacks the value %s of the %s"), UTF8_TO_TCHAR(Missing), What);
			return false;
		}
		return true;
	};
	bHasControls = Root->HasField(TEXT("controls"));
	if (bHasControls)
	{
		for (int32 K = 0; K < TigerDrive::FControls::Channels; ++K)
		{
			ChControls[K] = Index.FindChecked(FString(UTF8_TO_TCHAR(TigerDrive::FControls::Names[K])));
		}
		ChHullGun[0] = Index.FindChecked(TEXT("hullmg_yaw"));
		ChHullGun[1] = Index.FindChecked(TEXT("hullmg_pitch"));
		Controls = TigerDrive::FControls();
		if (!ReadValues(TEXT("controls"), TEXT("controls"), Controls))
		{
			return false;
		}
	}
	bHasHeat = Root->HasField(TEXT("engine_heat"));
	Heat = TigerDrive::FEngineHeat();
	if (bHasHeat)
	{
		if (!ReadValues(TEXT("engine_heat"), TEXT("heat of the engine"), Heat))
		{
			return false;
		}
		Heat.Place(AirTemperature, !bColdStart);
	}
	{
		const TSharedPtr<FJsonObject> Lever = Root->GetObjectField(TEXT("turret_lever"));
		ConeOpen[0] = Lever->GetArrayField(TEXT("open"))[0]->AsNumber();
		ConeOpen[1] = Lever->GetArrayField(TEXT("open"))[1]->AsNumber();
		ClawsEnter = Lever->GetArrayField(TEXT("claws"))[0]->AsNumber();
		PumpPitch = Lever->GetNumberField(TEXT("claw_pitch"));
		PumpRate = Lever->GetNumberField(TEXT("pump_rate"));
	}

	auto ReadTerms = [&Index](const TSharedPtr<FJsonObject>& O, auto& Out)
	{
		for (const auto& Pair : O->Values)
		{
			Out.Add({Index.FindChecked(FString(Pair.Key)), Pair.Value->AsNumber()});
		}
	};
	auto ReadRows = [](const TArray<TSharedPtr<FJsonValue>>& In, TArray<TArray<double>>& Out)
	{
		Out.Reset();
		for (const TSharedPtr<FJsonValue>& Row : In)
		{
			TArray<double>& To = Out.AddDefaulted_GetRef();
			for (const TSharedPtr<FJsonValue>& V : Row->AsArray())
			{
				To.Add(V->AsNumber());
			}
		}
	};

	Tables.Reset();
	TMap<FString, int32> TableIndex;
	for (const auto& Pair : Root->GetObjectField(TEXT("tables"))->Values)
	{
		const TSharedPtr<FJsonObject> O = Pair.Value->AsObject();
		FTable& T = Tables.AddDefaulted_GetRef();
		T.Start = O->GetNumberField(TEXT("start"));
		T.Step = O->GetNumberField(TEXT("step"));
		T.Period = O->GetNumberField(TEXT("period"));
		for (const TSharedPtr<FJsonValue>& V : O->GetArrayField(TEXT("values")))
		{
			T.Values.Add(V->AsNumber());
		}
		T.Zero = T.Read(0.0);
		TableIndex.Add(FString(Pair.Key), Tables.Num() - 1);
	}

	Movers.Reset();
	for (const auto& Pair : Root->GetObjectField(TEXT("movers"))->Values)
	{
		const TSharedPtr<FJsonObject> O = Pair.Value->AsObject();
		FMover& M = Movers.AddDefaulted_GetRef();
		M.Name = FName(*FString(Pair.Key));
		ReadFrame(O->GetArrayField(TEXT("rest")), M.RestRotation, M.RestLocation, M.RestScale);
		for (const TSharedPtr<FJsonValue>& V : O->GetArrayField(TEXT("joints")))
		{
			const TSharedPtr<FJsonObject> J = V->AsObject();
			FJoint& To = M.Joints.AddDefaulted_GetRef();
			const FString Kind = J->GetStringField(TEXT("kind"));
			To.Kind = Kind == TEXT("rotate") ? EJoint::Rotate : Kind == TEXT("slide") ? EJoint::Slide : EJoint::Scale;
			const TArray<TSharedPtr<FJsonValue>>& P = J->GetArrayField(TEXT("origin"));
			const TArray<TSharedPtr<FJsonValue>>& A = J->GetArrayField(TEXT("axis"));
			To.Origin = ToUE(P[0]->AsNumber(), P[1]->AsNumber(), P[2]->AsNumber()) / 10.0;
			To.Axis = ToUE(A[0]->AsNumber(), A[1]->AsNumber(), A[2]->AsNumber()).GetSafeNormal();
			ReadTerms(J->GetObjectField(TEXT("terms")), To.Terms);
			FString Table;
			if (J->TryGetStringField(TEXT("table"), Table))
			{
				To.Table = TableIndex.FindChecked(Table);
			}
		}
		M.Inputs.Init(TNumericLimits<double>::Max(), M.Joints.Num());
	}

	Tracks.Reset();
	Values = TigerDrive::FParams();
	for (const auto& Pair : Root->GetObjectField(TEXT("drive"))->Values)
	{
		TArray<double> Numbers;
		for (const TSharedPtr<FJsonValue>& V : Pair.Value->AsArray())
		{
			Numbers.Add(V->AsNumber());
		}
		const FString Name(Pair.Key);
		if (!Values.Set(TCHAR_TO_UTF8(*Name), Numbers.GetData(), Numbers.Num()))
		{
			UE_LOG(LogTigerMechanism, Error, TEXT("the rig file has a value the program does not know: %s"), *Name);
			return false;
		}
	}
	if (const char* Missing = Drive.Init(Values))
	{
		UE_LOG(LogTigerMechanism, Error, TEXT("the rig file lacks the value %s"), UTF8_TO_TCHAR(Missing));
		return false;
	}
	for (const TCHAR* const Side : {TEXT("L"), TEXT("R")})
	{
		const TSharedPtr<FJsonObject> O = Root->GetObjectField(TEXT("tracks"))->GetObjectField(FString(TEXT("track_")) + Side);
		FTrack& T = Tracks.AddDefaulted_GetRef();
		ReadTerms(O->GetObjectField(TEXT("terms")), T.Terms);
		for (const TSharedPtr<FJsonValue>& V : O->GetArrayField(TEXT("links")))
		{
			T.Names.Add(FName(*V->AsString()));
		}
		for (const TSharedPtr<FJsonValue>& V : O->GetArrayField(TEXT("rest")))
		{
			FVector Scale;       // 1: links are not scaled
			ReadFrame(V->AsArray(), T.Rotation.AddDefaulted_GetRef(), T.Location.AddDefaulted_GetRef(), Scale);
		}
		TigerDrive::FWheel Row[TigerDrive::Stations];
		for (int32 K = 0; K < TigerDrive::Stations; ++K)
		{
			T.Arms[K] = Index.FindChecked(FString::Printf(TEXT("arm_%s%d"), Side, K + 1));
			Row[K].AxleX = Values.StationX[K];
			Row[K].AxleZ = Values.WheelZ;
		}
		if (T.Names.Num() != TigerDrive::Links || T.Rotation.Num() != TigerDrive::Links || !T.Shape.Update(Values, Row, 0.0))
		{
			UE_LOG(LogTigerMechanism, Error, TEXT("the track of side %s does not close"), Side);
			return false;
		}
		FMemory::Memcpy(T.RestPins, T.Shape.Pins, sizeof(T.RestPins));
	}
	{
		const TSharedPtr<FJsonObject> Gun = Root->GetObjectField(TEXT("gun"));
		const TArray<TSharedPtr<FJsonValue>>& P = Gun->GetArrayField(TEXT("trunnion"));
		Trunnion = FVector(P[0]->AsNumber(), P[1]->AsNumber(), P[2]->AsNumber()) / 1000.0;
		TurretAxisX = Gun->GetNumberField(TEXT("axis_x")) / 1000.0;
	}

	const TSharedPtr<FJsonObject> Hide = Root->GetObjectField(TEXT("covers"));
	const TCHAR* const CoverKeys[2] = {TEXT("shell"), TEXT("fixed")};
	for (int32 K = 0; K < 2; ++K)
	{
		Covers[K].Reset();
		for (const TSharedPtr<FJsonValue>& V : Hide->GetArrayField(CoverKeys[K]))
		{
			Covers[K].Add(FName(*V->AsString()));
		}
	}

	Gears.Reset();
	for (const TSharedPtr<FJsonValue>& V : Root->GetArrayField(TEXT("gears")))
	{
		Gears.Add(static_cast<int32>(V->AsNumber()));
	}
	SteerCount = Root->GetArrayField(TEXT("steers")).Num();
	ReadRows(Root->GetArrayField(TEXT("motion")), MotionRows);
	ReadRows(Root->GetArrayField(TEXT("sides")), SideRows);
	MotionChannels.Reset();
	for (const TSharedPtr<FJsonValue>& V : Root->GetArrayField(TEXT("motion_channels")))
	{
		MotionChannels.Add(Index.FindChecked(V->AsString()));
	}
	ReadRows(Root->GetArrayField(TEXT("rings")), RingRows);
	ClawPitch = Root->GetNumberField(TEXT("claw_pitch"));
	Claws.Reset();
	for (const TSharedPtr<FJsonValue>& Row : Root->GetArrayField(TEXT("claws")))
	{
		TArray<FClaws>& To = Claws.AddDefaulted_GetRef();
		for (const TSharedPtr<FJsonValue>& V : Row->AsArray())
		{
			const TSharedPtr<FJsonObject> O = V->AsObject();
			FClaws& C = To.AddDefaulted_GetRef();
			C.A = Index.FindChecked(O->GetStringField(TEXT("a")));
			C.B = Index.FindChecked(O->GetStringField(TEXT("b")));
			C.At = O->GetNumberField(TEXT("at"));
			ReadTerms(O->GetObjectField(TEXT("turn")), C.Turn);
		}
	}
	RingChannels.Reset();
	for (const TSharedPtr<FJsonValue>& V : Root->GetArrayField(TEXT("ring_channels")))
	{
		RingChannels.Add(Index.FindChecked(V->AsString()));
	}
	for (int32 K = 0; K < 2; ++K)
	{
		FanStages[K] = Root->GetArrayField(TEXT("fan_stages"))[K]->AsNumber();
	}
	MmPerSprocketDeg = Root->GetNumberField(TEXT("track_mm_per_sprocket_deg"));
	const TSharedPtr<FJsonObject> Limits = Root->GetObjectField(TEXT("limits"));
	ElevationMin = Limits->GetArrayField(TEXT("elevation"))[0]->AsNumber();
	ElevationMax = Limits->GetArrayField(TEXT("elevation"))[1]->AsNumber();
	RecoilMax = Limits->GetArrayField(TEXT("recoil"))[1]->AsNumber();
	TraverseMax = Limits->GetNumberField(TEXT("traverse_deg_per_s"));
	for (int32 K = 0; K < 2 && bHasControls; ++K)
	{
		const TArray<TSharedPtr<FJsonValue>>& P = Limits->GetArrayField(K == 0 ? TEXT("hullmg_yaw") : TEXT("hullmg_pitch"));
		HullGunLimits[K] = FVector2D(P[0]->AsNumber(), P[1]->AsNumber());
	}
	HatchMax = ChHatch != INDEX_NONE ? Limits->GetArrayField(TEXT("commander_hatch"))[1]->AsNumber() : 0.0;

	Channels.Init(0.0, ChannelNames.Num());
	ShownGear = 0;
	ShownSteer = ETigerSteer::Straight;
	SetRow(ShownGear, ShownSteer, MotionTo, SidesTo, RingsTo);
	Motion = MotionFrom = MotionTo;
	Sides = SidesFrom = SidesTo;
	RingsFrom = RingsTo;
	Shift = 1.0;
	bLoaded = true;
	return true;
}

void ATigerMechanism::Resolve()
{
	auto Find = [this](FName Name) -> USceneComponent*
	{
		const TObjectPtr<AActor>* Actor = Parts.Find(Name);
		return Actor && *Actor ? (*Actor)->GetRootComponent() : nullptr;
	};
	int32 Missing = 0;
	for (FMover& M : Movers)
	{
		M.Component = Find(M.Name);
		Missing += M.Component.IsValid() ? 0 : 1;
	}
	for (FTrack& T : Tracks)
	{
		T.Links.Reset();
		for (const FName Name : T.Names)
		{
			T.Links.Add(Find(Name));
			Missing += T.Links.Last().IsValid() ? 0 : 1;
		}
	}
	if (Vehicle == nullptr && Movers.Num() > 0)
	{
		const TObjectPtr<AActor>* Part = Parts.Find(Movers[0].Name);
		AActor* Top = Part ? Part->Get() : nullptr;
		while (Top && Top->GetAttachParentActor())
		{
			Top = Top->GetAttachParentActor();
		}
		Vehicle = Top;
		VehicleStart = Top ? Top->GetActorTransform() : FTransform::Identity;
	}
	if (Missing > 0)
	{
		UE_LOG(LogTigerMechanism, Error, TEXT("%d moving parts have no actor: run mechanism() of cad/ue/ue_tiger131.py"), Missing);
	}
}

TArray<FName> ATigerMechanism::GetPartNames()
{
	TSet<FName> Names;
	if (Load())
	{
		for (const FMover& M : Movers)
		{
			Names.Add(M.Name);
		}
		for (const FTrack& T : Tracks)
		{
			Names.Append(T.Names);
		}
		Names.Append(Covers[0]);
		Names.Append(Covers[1]);
	}
	return Names.Array();
}

bool ATigerMechanism::Bind(const TArray<FName>& Names, const TArray<AActor*>& Actors)
{
	bLoaded = false;
	if (Names.Num() != Actors.Num() || !Load())
	{
		return false;
	}
	Modify();
	Parts.Reset();
	Vehicle = nullptr;
	for (int32 K = 0; K < Names.Num(); ++K)
	{
		if (Actors[K])
		{
			Parts.Add(Names[K], Actors[K]);
		}
	}
	Resolve();
	for (const FName Name : GetPartNames())
	{
		if (!Parts.Contains(Name))
		{
			return false;
		}
	}
	return true;
}

TArray<FName> ATigerMechanism::GetChannelNames()
{
	Load();
	return ChannelNames;
}

// -------------------------------------------------------------- motion ----

void ATigerMechanism::SetRow(int32 InGear, ETigerSteer InSteer, TArray<double>& OutMotion, FVector2D& OutSides, TArray<double>& OutRings) const
{
	const int32 Row = Gears.Find(InGear) * SteerCount + FMath::Min(static_cast<int32>(InSteer), SteerCount - 1);
	OutMotion = MotionRows[Row];
	OutSides = FVector2D(SideRows[Row][0], SideRows[Row][1]);
	OutRings = RingRows[Row];
}

double ATigerMechanism::Sum(TArrayView<const FTerm> Terms) const
{
	double X = 0.0;
	for (const FTerm& T : Terms)
	{
		X += T.Factor * Channels[T.Channel];
	}
	return X;
}

void ATigerMechanism::Pose(bool bAll)
{
	for (FMover& M : Movers)
	{
		USceneComponent* Component = M.Component.Get();
		bool bMoved = bAll;
		for (int32 K = 0; K < M.Joints.Num(); ++K)
		{
			const double X = Sum(M.Joints[K].Terms);
			bMoved |= X != M.Inputs[K];
			M.Inputs[K] = X;
		}
		if (!bMoved || !Component)
		{
			continue;
		}
		// J1 * J2 ... * rest, from the right
		FQuat Rotation = M.RestRotation;
		FVector Location = M.RestLocation;
		FVector Scale = M.RestScale;
		for (int32 K = M.Joints.Num() - 1; K >= 0; --K)
		{
			const FJoint& J = M.Joints[K];
			double X = M.Inputs[K];
			if (J.Kind == EJoint::Scale)
			{
				Scale.Z *= Tables[J.Table].Read(X) / Tables[J.Table].Zero;
				continue;
			}
			if (J.Table != INDEX_NONE)
			{
				X = Tables[J.Table].Read(X) - Tables[J.Table].Zero;
			}
			if (J.Kind == EJoint::Slide)
			{
				Location += J.Axis * (X / 10.0);
			}
			else
			{
				const FQuat Turn(J.Axis, -FMath::DegreesToRadians(FMath::Fmod(X, 360.0)));
				Rotation = Turn * Rotation;
				Location = J.Origin + Turn.RotateVector(Location - J.Origin);
			}
		}
		Place(*Component, Rotation.GetNormalized(), Location, Scale);
	}

	for (int32 K = 0; K < Tracks.Num(); ++K)
	{
		PoseTrack(Tracks[K], K, bAll);
	}
	if (bOnGround && Vehicle)
	{
		const FTransform Now = VehiclePlace();
		USceneComponent* Top = Vehicle->GetRootComponent();
		Top->SetRelativeLocation_Direct(Now.GetLocation());
		Top->SetRelativeRotation_Direct(Now.Rotator());
		if (!Batch)
		{
			// moves everything below as well, once
			Top->UpdateComponentToWorld();
		}
	}
	if (Batch)
	{
		Batch->Draw(VehiclePlace());
	}
}

FTransform ATigerMechanism::VehiclePlace() const
{
	return bOnGround ? VehicleStart * ToTransform(Drive.Origin(), Drive.Rotation()) : Vehicle ? Vehicle->GetActorTransform() : FTransform::Identity;
}

/** On the ground the whole vehicle moves afterwards, so the parts do not need to be brought up to date one by one; drawn together, not at all. */
void ATigerMechanism::Place(USceneComponent& Component, const FQuat& Rotation, const FVector& Location, const FVector& Scale)
{
	if (Batch)
	{
		Batch->Move(Component, FTransform(Rotation, Location, Scale));
	}
	if (bOnGround || Batch)
	{
		Component.SetRelativeLocation_Direct(Location);
		Component.SetRelativeRotation_Direct(Rotation.Rotator());
		Component.SetRelativeScale3D_Direct(Scale);
	}
	else
	{
		Component.SetRelativeTransform(FTransform(Rotation, Location, Scale));
	}
}

void ATigerMechanism::PoseTrack(FTrack& T, int32 Side, bool bAll)
{
	using namespace TigerDrive;
	double Inputs[Stations + 1];
	Inputs[Stations] = Sum(T.Terms);
	FWheel Row[Stations];
	for (int32 K = 0; K < Stations; ++K)
	{
		Inputs[K] = Channels[T.Arms[K]];
		const double Lead = Values.PivotX[Side][K] < Values.StationX[K] ? 1.0 : -1.0;
		const double Angle = Values.ArmAngle + Lead * FMath::DegreesToRadians(Inputs[K]);
		Row[K].AxleX = Values.PivotX[Side][K] + Lead * Values.ArmLength * FMath::Cos(Angle);
		Row[K].AxleZ = Values.WheelZ + Values.ArmLength * (FMath::Sin(Values.ArmAngle) - FMath::Sin(Angle));
	}
	if (!bAll && FMemory::Memcmp(Inputs, T.Inputs, sizeof(Inputs)) == 0)
	{
		return;
	}
	FMemory::Memcpy(T.Inputs, Inputs, sizeof(Inputs));
	// links run against their numbers when the sprocket turns forward
	T.Shape.Update(Values, Row, -Inputs[Stations] * UE_DOUBLE_TWO_PI / Values.SprocketTeeth, bOnGround ? &T.Under : nullptr);
	for (int32 K = 0; K < T.Links.Num(); ++K)
	{
		USceneComponent* Component = T.Links[K].Get();
		if (!Component)
		{
			continue;
		}
		const double* A = T.Shape.Pins[K];
		const double* B = T.Shape.Pins[K + 1];
		const double* RestA = T.RestPins[K];
		const double* RestB = T.RestPins[K + 1];
		// turn about the pin: right-hand angle about +Y (left) takes Z to X
		const double Angle = FMath::Atan2(B[0] - A[0], B[1] - A[1]) - FMath::Atan2(RestB[0] - RestA[0], RestB[1] - RestA[1]);
		const FQuat Turn(FVector(0, 1, 0), Angle);
		const FVector From(RestA[0] * 100.0, 0, RestA[1] * 100.0), To(A[0] * 100.0, 0, A[1] * 100.0);
		Place(*Component, (Turn * T.Rotation[K]).GetNormalized(), To + Turn.RotateVector(T.Location[K] - From), FVector::OneVector);
	}
}

float ATigerMechanism::EffectiveRpm() const
{
	static const IConsoleVariable* Override = IConsoleManager::Get().FindConsoleVariable(TEXT("TankSim.EngineRpm"));
	const float Value = Override ? Override->GetFloat() : -1.f;
	return FMath::Clamp(Value >= 0.f ? Value : EngineRpm, 0.f, 3000.f);
}

void ATigerMechanism::StartShift(int32 InGear)
{
	MotionFrom = Motion;
	SidesFrom = Sides;
	for (int32 K = 0; K < RingChannels.Num(); ++K)
	{
		RingsFrom[K] = Channels[RingChannels[K]];
	}
	// a steering change while the gear is still changing does not close the main clutch early
	bGearChange = InGear != ShownGear || (bGearChange && Shift < 1.0);
	SinceShift = 0.0;
	ShownGear = InGear;
	ShownSteer = Steer;
	SetRow(ShownGear, ShownSteer, MotionTo, SidesTo, RingsTo);
	Shift = 0.0;
	LineUp.Reset();
}

// --------------------------------------------------------- on the ground ----

bool ATigerMechanism::BeginDrive()
{
	ResetPose();
	if (!bLoaded || !Vehicle)
	{
		return false;
	}
	const FVector At = VehicleStart.GetLocation() / 100.0;
	const double Yaw = -FMath::DegreesToRadians(VehicleStart.Rotator().Yaw);
	Ground.Reset();
	if (Soil)
	{
		Soil->End();
	}
	Soil = bSoil ? MakeUnique<FTigerSoil>(*GetWorld()) : nullptr;
	Ground = MakeUnique<FTigerGround>(GetWorld(), Soil.Get(), At.Z + 5.0);
	Drive.Place(At.X, -At.Y, Yaw, *Ground);
	if (bColdStart && bHasHeat)
	{
		bIgnition = false;                               // the crew has just got in
		Drive.Crank = 0.0;
	}
	// from here on the actor on top gets the place of the vehicle; keep what it was turned or scaled besides
	VehicleHome = VehicleStart;
	VehicleStart = FTransform(FQuat::Identity, FVector::ZeroVector, VehicleHome.GetScale3D());
	for (int32 Side = 0; Side < 2; ++Side)
	{
		Drive.GroundUnder(Side, *Ground, Tracks[Side].Under);
	}
	bOnGround = true;
	SinceShift = 0.0;
	if (Soil && GetWorld()->IsGameWorld())
	{
		Soil->Begin(*this, SoilMaterial);
		Soil->Update(Drive.Ruts);
	}
	Pose(true);
	return true;
}

TigerDrive::FInput ATigerMechanism::Pedals() const
{
	TigerDrive::FInput In;
	In.Brake = FMath::Clamp(FMath::Max(Brake, KeyBrake), 0.f, 1.f);
	In.Throttle = FMath::Clamp(FMath::Max3(Throttle, KeyThrottle, HandThrottle), 0.f, 1.f) * (1.0 - In.Brake);
	if (bHasControls)
	{
		In.HandBrake = Controls.Value[TigerDrive::FControls::HandBrake];
		In.SideBrake[0] = Controls.Value[TigerDrive::FControls::LeverLeft];
		In.SideBrake[1] = Controls.Value[TigerDrive::FControls::LeverRight];
	}
	In.Gear = ShownGear;
	In.Steer = static_cast<int32>(ShownSteer);
	In.bShifting = bGearChange && Shift < 1.0;
	In.bHold = bAutoShift;
	In.FanStage = FansOn();
	In.ColdDrag = bHasHeat ? Heat.ColdDrag : 0.0;
	In.bIgnition = bIgnition;
	In.StartTime = StartClock;
	In.StartLevel = StartLevel;
	In.bHandCranks = bHandCranks;
	In.HandCrankRpm = HandCrank.Rpm;
	In.Traverse = TraverseRate / TraverseMax;
	In.HandAngle = FMath::DegreesToRadians(Channels[ChHand]);
	In.Elevation = FMath::DegreesToRadians(Channels[ChElevation]);
	In.bTurretDrive = TurretDriveIn();
	return In;
}

void ATigerMechanism::StepDrive(double Seconds)
{
	TigerDrive::FInput In = Pedals();
	if (RecoilClock >= 0.0 && RecoilClock < RecoilSeconds)
	{
		const double Traverse = FMath::DegreesToRadians(Channels[ChOil] + Channels[ChHand]);
		const double Up = FMath::DegreesToRadians(Channels[ChElevation]);
		// what is left of the recoil time, so that the whole impulse arrives with any frame time
		const double Push = Values.GunImpulse / RecoilSeconds * FMath::Min(1.0, (RecoilSeconds - RecoilClock) / Seconds);
		const double C = FMath::Cos(Traverse), S = FMath::Sin(Traverse), Out = Trunnion.X - TurretAxisX;
		In.GunForce = {-Push * FMath::Cos(Up) * C, -Push * FMath::Cos(Up) * S, -Push * FMath::Sin(Up)};
		In.GunPoint = {TurretAxisX + C * Out, S * Out, Trunnion.Z};
	}
	Ground->Above = Drive.Origin().Z + 5.0;
	Drive.Step(Seconds, In, *Ground);
	for (int32 Side = 0; Side < 2; ++Side)
	{
		Drive.GroundUnder(Side, *Ground, Tracks[Side].Under);
		for (int32 K = 0; K < TigerDrive::Stations; ++K)
		{
			Channels[Tracks[Side].Arms[K]] = FMath::RadiansToDegrees(Drive.Wheels[Side][K].Arm);
		}
	}
}

TArray<double> ATigerMechanism::GetDriveState() const
{
	if (!bOnGround)
	{
		return {};
	}
	const TigerDrive::FVec O = Drive.Origin(), X = Drive.Rotation().Rotate({1, 0, 0}), Y = Drive.Rotation().Rotate({0, 1, 0});
	return {O.X, O.Y, O.Z, FMath::Asin(-X.Z), FMath::Asin(Y.Z), FMath::Atan2(X.Y, X.X), Drive.ForwardSpeed(),
		Drive.Crank * 30.0 / UE_DOUBLE_PI, Drive.Clutch, DeepestWheel(Drive), Drive.Compaction, static_cast<double>(Drive.Ruts.Num())};
}

// ------------------------------------------------------- run of the time ----

void ATigerMechanism::Advance(float Seconds)
{
	if (!Load())
	{
		return;
	}
	const double Dt = FMath::Max(Seconds, 0.f) * FMath::Clamp(TimeScale, 0.f, 1.f);
	if (Dt <= 0.0)
	{
		return;
	}
	if (!bIgnition || StartClock >= 0.0)
	{
		Gear = 0;
	}
	if (bHasControls)
	{
		TigerDrive::FHands Pull;
		Pull.bHandBrake = bHandBrake;
		Pull.Lever[0] = FMath::Max(LeftBrakeLever, KeyLever[0]);
		Pull.Lever[1] = FMath::Max(RightBrakeLever, KeyLever[1]);
		Pull.Visor = VisorTurn;
		Controls.Reach(Dt, Pull);
	}
	if (bOnGround)
	{
		SinceShift += Shift < 1.0 ? 0.0 : Dt;
		if (bAutoShift && Gear == ShownGear && SinceShift > 0.4)
		{
			Gear = Drive.ChooseGear(Gear, Pedals());
		}
	}
	const int32 WantGear = FMath::Clamp(Gear, Gears[0], Gears.Last());
	if (WantGear != ShownGear || Steer != ShownSteer)
	{
		StartShift(WantGear);
	}
	// A change of gear, as in the OLVAR: rings out, shafts to the new speeds, claws over gaps, rings in.
	const double Before = Shift;
	if (Shift < 1.0)
	{
		Shift = FMath::Min(Shift + Dt / FMath::Max(ShiftSeconds, 0.01f), 1.0);
	}
	auto Part = [](double X, double From, double To) { return Smooth(FMath::Clamp((X - From) / (To - From), 0.0, 1.0)); };
	// every row of the table keeps all meshes, and so does any mixture of two rows
	const double Mix = Part(Shift, 0.15, 0.6);
	for (int32 K = 0; K < Motion.Num(); ++K)
	{
		Motion[K] = FMath::Lerp(MotionFrom[K], MotionTo[K], Mix);
	}
	Sides = FMath::Lerp(SidesFrom, SidesTo, Mix);
	double Crank = EffectiveRpm() * 6.0 * Dt;            // rpm * 360 / 60, deg
	FVector2D Turned = Sides * Crank;
	const double WasShaft = Turret().ShaftAngle;
	if (!bOnGround)
	{
		const int32 Steps = FMath::CeilToInt32(Dt / 0.002);
		for (int32 K = 0; K < Steps; ++K)
		{
			StandTurret.Step(Values, Dt / Steps, FMath::DegreesToRadians(Crank / Dt), Pedals(), 0.0);
		}
	}
	if (bOnGround)
	{
		const double Was[3] = {Drive.CrankAngle, Drive.SideAngle[0], Drive.SideAngle[1]};
		StepDrive(Dt);
		if (StartClock < 0.0)
		{
			HandCrank.Step(Dt, bHandCranks);
		}
		else if ((StartClock += Dt) >= TigerDrive::StartSeconds(StartLevel))
		{
			bIgnition = TigerDrive::StartCatches(StartLevel);
			Gear = bIgnition && bAutoShift ? 1 : 0;
			StartClock = -1.0;
			StartLevel = -1;
			HandCrank.Rpm = 0.0;                    // the engine has taken what was in the flywheel
		}
		Crank = FMath::RadiansToDegrees(Drive.CrankAngle - Was[0]);
		Turned = FVector2D(FMath::RadiansToDegrees(Drive.SideAngle[0] - Was[1]), FMath::RadiansToDegrees(Drive.SideAngle[1] - Was[2]));
	}
	for (int32 K = 0; K < MotionChannels.Num(); ++K)
	{
		Channels[MotionChannels[K]] += Motion[3 * K] * Crank + Motion[3 * K + 1] * Turned.X + Motion[3 * K + 2] * Turned.Y;
	}
	if (Before < 1.0 && Shift > 0.6)
	{
		// the joined pairs have equal speeds from here on, so what is missing to the next gap stays the same
		const TArray<FClaws>& Pairs = Claws[Gears.Find(ShownGear)];
		if (LineUp.IsEmpty())
		{
			for (const FClaws& C : Pairs)
			{
				const double Off = Channels[C.A] - Channels[C.B] - C.At;
				LineUp.Add(FMath::RoundToDouble(Off / ClawPitch) * ClawPitch - Off);
			}
		}
		const double Step = Part(Shift, 0.6, 0.8) - Part(Before, 0.6, 0.8);
		for (int32 K = 0; K < Pairs.Num(); ++K)
		{
			for (const FTerm& T : Pairs[K].Turn)
			{
				Channels[T.Channel] += T.Factor * LineUp[K] * Step;
			}
		}
	}
	for (int32 K = 0; K < RingChannels.Num(); ++K)
	{
		const bool bStays = RingsFrom[K] == RingsTo[K];
		const double Out = RingsFrom[K] * (1.0 - Part(Shift, 0.0, 0.15));
		Channels[RingChannels[K]] = bStays ? RingsTo[K] : Out + RingsTo[K] * Part(Shift, 0.8, 1.0);
	}
	Channels[ChCrank] += Crank;
	// The slipping clutch takes the fans along and they run out again as the sound has it; where it does not run, in about the same time.
	const double FanGear = FanStages[FMath::Clamp(FanStage, 1, 2) - 1];
	if (Hearing != ETigerHearing::Off && TimeScale >= 0.999f && Sound->bReady && Sound->EngineRpm > 100.f)
	{
		constexpr double FanOverShaft = 124.0 / 110.0 * 70.0 / 66.0;              // D 656/21, as in build_rig.py
		FansTurn = FMath::Clamp(Sound->FanSpeed / (Sound->EngineRpm * UE_DOUBLE_PI / 30.0 * FanGear * FanOverShaft), 0.0, 1.0);
		FansTurn = bFans && FansTurn > 0.97 ? 1.0 : FansTurn;                     // the sound is a little behind
	}
	else
	{
		FansTurn = FMath::Clamp(FansTurn + (bFans ? Dt / 3.0 : -Dt / 10.0), 0.0, 1.0);
	}
	Channels[ChFan] += Crank * FansTurn * FanGear;

	StepTurret(Dt, WasShaft);
	const FVector2D Hands = Crew ? Crew->Turn(Dt) : FVector2D::ZeroVector;       // of the gunner at the sight
	if (Crew && ChHatch != INDEX_NONE)
	{
		Channels[ChHatch] = HatchMax * Smooth(Crew->HatchOpen());
	}
	StepHeat(Dt);
	StepControls(Dt);
	// the gun stops at what stands on the hull: a hand wheel does not move it further in (the oil motor: TigerDrive.cpp)
	const double Low = FMath::DegreesToRadians(Channels[ChElevation]);
	auto Blocked = [&](double Hand) { return FMath::Abs(Values.WayOut(FMath::DegreesToRadians(Channels[ChOil] + Hand), Low)); };
	const double Hand = Channels[ChHand] + (HandTraverseRate + Hands.X) * Dt;
	if (Blocked(Hand) <= Blocked(Channels[ChHand]))
	{
		Channels[ChHand] = Hand;
	}
	const double Floor = FMath::RadiansToDegrees(Values.FloorAt(FMath::DegreesToRadians(Channels[ChOil] + Channels[ChHand])));
	const double Lowest = FMath::Max(ElevationMin, FMath::Min(Floor, Channels[ChElevation]));       // where it lies already, it stays
	Channels[ChElevation] = FMath::Clamp(Channels[ChElevation] + (ElevationRate + Hands.Y) * Dt, Lowest, ElevationMax);
	// the antenna swings with the hull; the gun and the turret push it over
	const TigerDrive::FVec Foot(Values.AntennaFoot[0], Values.AntennaFoot[1], Values.AntennaFoot[2]);
	Antenna.Step(Values, Dt, FMath::DegreesToRadians(Channels[ChOil] + Channels[ChHand]), FMath::DegreesToRadians(Channels[ChElevation]),
		bOnGround ? Drive.PullAt(Foot) : TigerDrive::FVec(0, 0, -9.81));
	Channels[ChAntennaRoll] = FMath::RadiansToDegrees(Antenna.Roll());
	Channels[ChAntennaTilt] = FMath::RadiansToDegrees(Antenna.Tilt());
	if (RecoilClock >= 0.0)
	{
		RecoilClock += Dt;
		const double Back = (RecoilClock - RecoilSeconds) / RunOutSeconds;
		Channels[ChRecoil] = Back <= 0.0 ? RecoilMax * FMath::Sin(UE_DOUBLE_HALF_PI * RecoilClock / RecoilSeconds)
			: RecoilMax * (1.0 - Smooth(FMath::Min(Back, 1.0)));
		RecoilClock = Back >= 1.0 && RecoilClock >= ReloadSeconds ? -1.0 : RecoilClock;
	}
	Pose(false);
	Shots->Move(Dt, GunPose(), bCoaxTrigger, bHullTrigger && bHasControls);
	if (Soil && bOnGround)
	{
		Soil->Update(Drive.Ruts);
	}
}

void ATigerMechanism::StepHeat(double Dt)
{
	if (!bHasHeat)
	{
		return;
	}
	TigerDrive::FHeatSeen Seen;
	Seen.Rpm = bOnGround ? Drive.Crank * 30.0 / UE_DOUBLE_PI : EffectiveRpm();
	Seen.Torque = bOnGround ? Drive.EngineTorque : 0.0;
	Seen.Fuel = bOnGround ? Drive.Fuel : Drive.FuelToTurn(EffectiveRpm(), FansOn(), Heat.ColdDrag);
	Seen.bIgnition = bIgnition || !bOnGround;
	Seen.Fans = FansOn();
	Seen.Speed = bOnGround ? Drive.ForwardSpeed() : 0.0;
	Seen.Air = AirTemperature;
	Seen.Regulator = WaterRegulator;
	Heat.Step(Dt, Seen);
}

TArray<double> ATigerMechanism::GetHeatState() const
{
	if (!bHasHeat)
	{
		return {};
	}
	return {Heat.Water, Heat.Oil, Heat.OilPressure, Heat.ColdDrag, Heat.Lever, Heat.Lost, Heat.Overheated ? 1.0 : 0.0, Heat.Boiling ? 1.0 : 0.0, FansTurn};
}

/** Wheel, pedals, levers and gauges of the driver as he drives; the machine gun in the front plate. */
void ATigerMechanism::StepControls(double Dt)
{
	if (!bHasControls)
	{
		return;
	}
	const TigerDrive::FInput In = Pedals();
	TigerDrive::FSeen Seen;
	Seen.Gear = ShownGear;
	Seen.Steer = static_cast<int32>(Steer);                    // the wheel goes first, the clutches of the steering follow
	Seen.bShifting = In.bShifting;
	Seen.bRuns = bIgnition && StartClock < 0.0;
	Seen.bStarts = StartClock >= 0.0;
	Seen.Throttle = In.Throttle;
	Seen.HandThrottle = bOnGround ? HandThrottle : 0.0;
	Seen.Brake = In.Brake;
	Seen.Clutch = bOnGround ? Drive.Clutch : 1.0;
	Seen.Rpm = bOnGround ? Drive.Crank * 30.0 / UE_DOUBLE_PI : EffectiveRpm();
	Seen.Kmh = GetSpeedKmh();
	Seen.bHeat = bHasHeat;
	Seen.Water = Heat.Water;
	Seen.Oil = Heat.OilPressure;
	if (bControlsPlaced)
	{
		Controls.Step(Dt, Seen);
	}
	else
	{
		Controls.Place(Seen);
		bControlsPlaced = true;
	}
	for (int32 K = 0; K < TigerDrive::FControls::Channels; ++K)
	{
		Channels[ChControls[K]] = Controls.Value[K];
	}
	const FVector2D Swing = FVector2D(HullYawRate, HullPitchRate) + (Crew ? Crew->TurnHullGun(Dt) : FVector2D::ZeroVector);
	HullGunYaw = FMath::Clamp(HullGunYaw + static_cast<float>(Swing.X * Dt), static_cast<float>(HullGunLimits[0].X), static_cast<float>(HullGunLimits[0].Y));
	HullGunPitch = FMath::Clamp(HullGunPitch + static_cast<float>(Swing.Y * Dt), static_cast<float>(HullGunLimits[1].X), static_cast<float>(HullGunLimits[1].Y));
	Channels[ChHullGun[0]] = HullGunYaw;
	Channels[ChHullGun[1]] = HullGunPitch;
}

bool ATigerMechanism::TurretDriveIn() const
{
	return Channels[ChSelector] < ConeOpen[0] / 2 || Channels[ChSelector] > (ConeOpen[1] + 2.0) / 2;
}

/** The turret by its oil gear; the lever, which waits for the shaft before the claws of the bilge pump; the pump. */
void ATigerMechanism::StepTurret(double Dt, double WasShaft)
{
	const TigerDrive::FTurret& Oil = Turret();
	Channels[ChOil] = FMath::RadiansToDegrees(Oil.Angle);
	Channels[ChShaft] = FMath::RadiansToDegrees(Oil.ShaftAngle);
	double& Lever = Channels[ChSelector];
	double To = FMath::Clamp(TurretLever, 0, 2);
	if (Lever <= ClawsEnter && To > ClawsEnter && FMath::Abs(Oil.Shaft) > 3.0)      // rad/s, about 30 rpm
	{
		To = 1.0;
	}
	Lever += FMath::Clamp(To - Lever, -2.5 * Dt, 2.5 * Dt);

	double& Pump = Channels[ChBilge];
	const double Turn = FMath::RadiansToDegrees(Oil.ShaftAngle - WasShaft);
	if (Lever > 1.0)
	{
		// the claws find their gaps, then they turn together
		const bool bIn = Lever >= ClawsEnter;
		Pump += bIn ? Turn : 0.0;
		const double Off = Channels[ChShaft] - Pump;
		Pump += (Off - FMath::RoundToDouble(Off / PumpPitch) * PumpPitch) * (bIn ? 1.0 : (Lever - 1.0) / (ClawsEnter - 1.0));
		BilgeSpeed = bIn ? Turn / Dt : 0.0;
	}
	else
	{
		BilgeSpeed *= FMath::Exp(-Dt / 0.3);
		Pump += BilgeSpeed * Dt;
	}
}

bool ATigerMechanism::SetChannels(const TArray<double>& InValues)
{
	if (!Load() || bOnGround || InValues.Num() != Channels.Num())
	{
		return false;
	}
	Resolve();
	Channels = InValues;
	Pose(true);
	return true;
}

void ATigerMechanism::ResetPose()
{
	if (!Load())
	{
		return;
	}
	Resolve();
	Channels.Init(0.0, ChannelNames.Num());
	ShownGear = 0;
	ShownSteer = ETigerSteer::Straight;
	SetRow(ShownGear, ShownSteer, MotionTo, SidesTo, RingsTo);
	Motion = MotionFrom = MotionTo;
	Sides = SidesFrom = SidesTo;
	RingsFrom = RingsTo;
	Shift = 1.0;
	RecoilClock = -1.0;
	bSoundFire = false;
	bCoaxTrigger = bHullTrigger = false;
	HullGunYaw = HullGunPitch = 0.f;
	bIgnition = true;
	StartClock = -1.0;
	StartLevel = -1;
	HandCrank = TigerDrive::FHandCrank();
	bHandCranks = false;
	WetTracks = 0.0;
	TurretLever = 0;
	StandTurret = TigerDrive::FTurret();
	Antenna = TigerDrive::FAntenna();
	bControlsPlaced = false;
	bFans = true;
	FansTurn = 1.0;
	if (bHasHeat)
	{
		Heat.Place(AirTemperature, !bColdStart);
	}
	bHandBrake = false;
	LeftBrakeLever = RightBrakeLever = VisorTurn = 0.f;
	for (double& Value : Controls.Value)
	{
		Value = 0.0;                                    // the selector too, that stays where it is in neutral
	}
	StandTurret.Shaft = EffectiveRpm() * UE_DOUBLE_PI / 30.0;
	BilgeSpeed = 0.0;
	Shots->Clear();
	if (Soil)
	{
		Soil->End();
	}
	bSoundJump = true;
	bGearChange = false;
	if (bOnGround)
	{
		bOnGround = false;
		VehicleStart = VehicleHome;
		if (Vehicle)
		{
			Vehicle->GetRootComponent()->UpdateComponentToWorld();         // or it seems to stand there already
			Vehicle->SetActorTransform(VehicleStart);
		}
	}
	Pose(true);
}

void ATigerMechanism::Fire()
{
	if (RecoilClock < 0.0)
	{
		RecoilClock = 0.0;
		bSoundFire = true;
		Shots->Fire();
	}
}

TArray<double> ATigerMechanism::GetSoundLand() const
{
	if (!SoundLand || SoundLand->Land.Num < 2)
	{
		return {};
	}
	const DriveSound::FLand& Land = SoundLand->Land;
	return {Land.Length, Land.High[0], Land.High[Land.Num - 1], *std::max_element(Land.High, Land.High + Land.Num), static_cast<double>(Land.Num), WetTracks};
}

void ATigerMechanism::SwitchEngine()
{
	if (!bOnGround || StartClock >= 0.0)
	{
		return;
	}
	if (bHandCranks)
	{
		bHandCranks = false;
	}
	else if (bIgnition)
	{
		bIgnition = false;
		Gear = 0;
		HandThrottle = 0.f;                         // or it drives off by itself after the next start
	}
	else if (Drive.Crank < 1.0)                      // rad/s: the pinion goes in only at standstill
	{
		bIgnition = true;
		StartClock = 0.0;
	}
}

void ATigerMechanism::StartByHand()
{
	if (!bOnGround || StartClock >= 0.0 || bIgnition || Drive.Crank >= 1.0)
	{
		return;
	}
	if (!bHandCranks)
	{
		bHandCranks = true;
		return;
	}
	bHandCranks = false;
	bIgnition = true;
	StartLevel = HandCrank.Level();
	StartClock = 0.0;
}

TArray<double> ATigerMechanism::GetStartState() const
{
	return {HandCrank.Rpm, bHandCranks ? 1.0 : 0.0, StartClock, bIgnition ? 1.0 : 0.0, bOnGround ? Drive.Crank * 30.0 / UE_DOUBLE_PI : EffectiveRpm()};
}

void ATigerMechanism::SetCover(ETigerCover Cover)
{
	if (!Load())
	{
		return;
	}
	CoverNow = Cover;
	if (Batch)
	{
		Batch->Cover(Cover == ETigerCover::All ? 0 : Cover == ETigerCover::NoShell ? 1 : 2);
		return;
	}
	TSet<FName> Hidden;
	if (Cover != ETigerCover::All)
	{
		Hidden.Append(Covers[Cover == ETigerCover::NoShell ? 0 : 1]);
	}
	for (int32 K = 0; K < 2; ++K)
	{
		for (const FName Name : Covers[K])
		{
			const TObjectPtr<AActor>* Actor = Parts.Find(Name);
			if (Actor && *Actor && (*Actor)->GetRootComponent())
			{
				(*Actor)->GetRootComponent()->SetVisibility(!Hidden.Contains(Name), false);
			}
		}
	}
}

void ATigerMechanism::SetBatched(bool bTogether)
{
	if (bTogether == Batch.IsValid() || !GetWorld()->IsGameWorld() || !Load() || !Vehicle)
	{
		return;
	}
	const ETigerCover Cover = CoverNow;
	SetCover(ETigerCover::All);
	if (bTogether)
	{
		TSet<const USceneComponent*> Moving;
		for (const FMover& M : Movers)
		{
			Moving.Add(M.Component.Get());
		}
		for (const FTrack& T : Tracks)
		{
			for (const TWeakObjectPtr<USceneComponent>& Link : T.Links)
			{
				Moving.Add(Link.Get());
			}
		}
		TMap<const AActor*, int32> Bits;
		for (int32 K = 0; K < 2; ++K)
		{
			for (const FName Name : Covers[K])
			{
				if (const TObjectPtr<AActor>* Actor = Parts.Find(Name))
				{
					Bits.FindOrAdd(Actor->Get()) |= 1 << K;
				}
			}
		}
		Batch = MakeUnique<FTigerBatch>(*this, *Vehicle->GetRootComponent(), Moving, [&Bits](const AActor* Actor) { return Bits.FindRef(Actor); }, BatchComponents);
	}
	else
	{
		Batch.Reset();
		Vehicle->GetRootComponent()->UpdateComponentToWorld();
	}
	SetCover(Cover);
}

TArray<double> ATigerMechanism::CheckBatch()
{
	if (!Batch || !Vehicle)
	{
		return {};
	}
	Vehicle->GetRootComponent()->UpdateComponentToWorld();
	return {Batch->Error(), static_cast<double>(Batch->Num()), static_cast<double>(Batch->NumComponents())};
}

float ATigerMechanism::GetSpeedKmh() const
{
	if (!bLoaded)
	{
		return 0.f;
	}
	if (bOnGround)
	{
		return static_cast<float>(Drive.ForwardSpeed() * 3.6);
	}
	return static_cast<float>((Sides.X + Sides.Y) / 2.0 * EffectiveRpm() * 6.0 * MmPerSprocketDeg * 3600.0 / 1e6);
}

// ----------------------------------------------------------- game side ----

void ATigerMechanism::BeginPlay()
{
	Super::BeginPlay();
	ResetPose();
	if (bDrive && BeginDrive() && bAutoShift && Gear == 0)
	{
		Gear = 1;
	}
	SoundImpacts = MakeUnique<FTigerImpacts>();
	SoundLand = MakeUnique<FTigerSoundLand>();
	Shots->OnImpact.AddWeakLambda(this, [this](const FTigerImpact& Impact) { SoundImpacts->List.Add(Impact); });
	BeginShots();
	Crew = MakeUnique<FTigerCrew>(*this, *Camera);
	if (!Shots->Values() || !Crew->Load(*Shots->Values()))
	{
		Crew.Reset();
	}
	SetBatched(bBatch);
	if (bKeys)
	{
		Bindings();
		SetView(bOnGround);
	}
	// a game that starts by itself: dark until the light of the sky knows the clouds (0.8 s) and the plants have grown (about 2 s)
	const APlayerController* Player = GetWorld()->WorldType == EWorldType::Game ? GetWorld()->GetFirstPlayerController() : nullptr;
	if (Player && Player->PlayerCameraManager)
	{
		Player->PlayerCameraManager->StartCameraFade(1.f, 1.f, 2.5f, FLinearColor::Black, false, true);
		FTimerHandle Open;
		GetWorldTimerManager().SetTimer(Open, FTimerDelegate::CreateWeakLambda(Player->PlayerCameraManager.Get(), [Eyes = Player->PlayerCameraManager.Get()]
		{
			Eyes->StartCameraFade(1.f, 0.f, 0.8f, FLinearColor::Black);
		}), 2.5f, false);
	}
}

FTigerGunPose ATigerMechanism::GunPose() const
{
	FTigerGunPose Gun;
	Gun.Vehicle = bOnGround ? VehicleStart * ToTransform(Drive.Origin(), Drive.Rotation()) : VehicleStart;
	Gun.Traverse = FMath::DegreesToRadians(Channels[ChOil] + Channels[ChHand]);
	Gun.Elevation = FMath::DegreesToRadians(Channels[ChElevation]);
	Gun.Trunnion = Trunnion;
	Gun.AxisX = TurretAxisX;
	if (bHasControls)
	{
		Gun.HullYaw = FMath::DegreesToRadians(Channels[ChHullGun[0]]);
		Gun.HullPitch = FMath::DegreesToRadians(Channels[ChHullGun[1]]);
	}
	return Gun;
}

void ATigerMechanism::BeginShots()
{
	Shots->Begin([this](const AActor* Actor, double X, double Y) { return Soil ? Soil->Kind(Actor, X, Y) : 0; }, bOnGround && Soil ? &Drive.Ruts : nullptr);
}

void ATigerMechanism::EndPlay(const EEndPlayReason::Type Reason)
{
	Shots->Clear();
	Crew.Reset();
	Batch.Reset();
	if (Soil)
	{
		Soil->End();
	}
	bOnGround = false;
	Ground.Reset();
	Soil.Reset();
	Super::EndPlay(Reason);
}

void ATigerMechanism::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	DriveKeys(DeltaSeconds);
	Advance(DeltaSeconds);
	MoveCamera(DeltaSeconds);
	SendSound(DeltaSeconds);
	if (bShowStatus && (!Crew || Crew->View() == ETigerCrewView::None))       // the views of the crew have their own lines in the corner
	{
		ShowStatus();
	}
}

/** The state of this frame for the sound; without it the sound fades out. */
void ATigerMechanism::ReadLand(const FVector& Ear, DriveSound::FMoment& M)
{
	DriveSound::FLand& Land = SoundLand->Land;
	const FVector2D From(M.Motion.pose[0], M.Motion.pose[1]), To(Ear.X / 100.0, -Ear.Y / 100.0);
	const double Length = FVector2D::Distance(From, To);
	// every 0.5 m, further away as many places as the sound works with, and then not in each frame
	if (Land.Num < 2 || Length < 64.0 || SoundClock - SoundLand->Time >= 0.05)
	{
		SoundLand->Time = SoundClock;
		Land.Num = FMath::Clamp(FMath::CeilToInt32(Length / 0.5), 2, DriveSound::FLand::Most - 1) + 1;
		Land.Length = Length;
		double Z = M.Floor;                                          // stays where there is no ground
		for (int32 K = 0; K < Land.Num; ++K)
		{
			const FVector2D At = From + (To - From) * K / (Land.Num - 1);
			if (!Soil || !Soil->LandAt(At.X, At.Y, Z))
			{
				const FVector Top(At.X * 100.0, -At.Y * 100.0, FMath::Max(Drive.Origin().Z + 5.0, Ear.Z / 100.0) * 100.0);
				FHitResult Hit;
				if (GetWorld()->LineTraceSingleByObjectType(Hit, Top, Top - FVector(0, 0, 100000.0), FCollisionObjectQueryParams(ECC_WorldStatic),
					FCollisionQueryParams(SCENE_QUERY_STAT(TigerSoundLand), true)))
				{
					Z = Hit.ImpactPoint.Z / 100.0;
				}
			}
			Land.High[K] = static_cast<float>(Z);
		}
	}
	M.Land = Land;
}

void ATigerMechanism::SendSound(float Seconds)
{
	SoundClock += Seconds;
	const bool bFires = bSoundFire;
	bSoundFire = false;
	TArray<FTigerImpact> Impacts;
	if (SoundImpacts)
	{
		Impacts = MoveTemp(SoundImpacts->List);
		SoundImpacts->List.Reset();
	}
	const APlayerController* Player = GetWorld()->IsGameWorld() ? GetWorld()->GetFirstPlayerController() : nullptr;
	if (!Player || !bLoaded || Hearing == ETigerHearing::Off || TimeScale < 0.999f)
	{
		return;
	}
	DriveSound::FMoment M;
	M.Time = SoundClock;
	double Floor = VehicleStart.GetLocation().Z;                      // cm, the ground at the vehicle
	if (bOnGround)
	{
		DriveSound::Read(Drive, Pedals(), M);
		// wet loam on pins and teeth; estimated: it stays for three minutes
		int32 Soft = 0;
		for (const auto& Side : Drive.Wheels)
		{
			for (const TigerDrive::FWheel& Wheel : Side)
			{
				Soft += Wheel.Soil == 2 && Wheel.Load > 0.0 ? 1 : 0;
			}
		}
		WetTracks = Soft >= TigerDrive::Stations ? 180.0 : FMath::Max(WetTracks - Seconds, 0.0);
		M.Squeal = WetTracks > 0.0 ? TANKSND_SQUEAL_WET : TANKSND_SQUEAL_DRY;
		Floor = ToTransform(Drive.Origin(), Drive.Rotation()).TransformPosition(FVector(-160.0, 0.0, 0.0)).Z;
	}
	else
	{
		const FVector At = VehicleStart.GetLocation() / 100.0;
		M.Motion.pose[0] = At.X;
		M.Motion.pose[1] = -At.Y;
		M.Motion.pose[2] = -FMath::DegreesToRadians(VehicleStart.Rotator().Yaw);
		M.Motion.drive.crank = EffectiveRpm() * UE_DOUBLE_PI / 30.0;
		M.Motion.drive.sprocket[0] = Sides.X * M.Motion.drive.crank;
		M.Motion.drive.sprocket[1] = Sides.Y * M.Motion.drive.crank;
		M.Motion.drive.gear = ShownGear;
		for (int32 K = 0; K < TigerDrive::Stations; ++K)
		{
			M.Motion.wheel_load[0][K] = M.Motion.wheel_load[1][K] = 1.0;
		}
		M.Input.driver.throttle = Drive.FuelToTurn(EffectiveRpm(), FansOn(), bHasHeat ? Heat.ColdDrag : 0.0);
		M.Input.driver.clutch_pedal = bGearChange && Shift < 1.0 ? 1.0 : 0.0;
		M.Input.driver.steer = DriveSound::SteerOf(static_cast<int32>(ShownSteer));
		M.FanStage = FansOn();
	}
	M.Motion.drive.jump = bSoundJump ? 1 : 0;
	bSoundJump = false;
	M.Input.traverse_pedal = TurretDriveIn() && (!bOnGround || (bIgnition && StartClock < 0.0)) ? TraverseRate / TraverseMax : 0.0;
	M.Input.turret_azimuth = FMath::DegreesToRadians(Channels[ChOil] + Channels[ChHand]);
	M.bFires = bFires;
	M.Coax = {Shots->Fires(ETigerMachineGun::Coaxial), Shots->BeltChange(ETigerMachineGun::Coaxial)};
	M.Hull = {Shots->Fires(ETigerMachineGun::Hull), Shots->BeltChange(ETigerMachineGun::Hull)};
	if (bHasControls)
	{
		M.HullAim[0] = FMath::DegreesToRadians(Channels[ChHullGun[0]]);
		M.HullAim[1] = FMath::DegreesToRadians(Channels[ChHullGun[1]]);
	}
	for (const FTigerImpact& Impact : Impacts)
	{
		static const char* const Names[] = {"Pzgr39", "Sprgr", "sS", "sS"};
		tanksnd_hit Hit = {};
		Hit.ammo = Names[FMath::Clamp(Impact.Shell, 0, 3)];
		Hit.soil = Impact.Soil;
		Hit.place[0] = Impact.Place.X / 100.0;
		Hit.place[1] = -Impact.Place.Y / 100.0;
		Hit.speed = Impact.Speed;
		if (Impact.bBounced)
		{
			Hit.leaves[0] = Impact.Leaves.X;
			Hit.leaves[1] = -Impact.Leaves.Y;
			Hit.leaves[2] = Impact.Leaves.Z;
		}
		Hit.bursts = Impact.bBurst ? 1 : 0;
		// high in the air the ground below it was not looked for: over the ground at the vehicle
		Hit.depth = Impact.Depth > -99.0 ? Impact.Depth : FMath::Min(-10.0, (Floor - Impact.Place.Z) / 100.0);
		Hit.in_ground_s = Impact.InGround;
		Hit.thrown = Impact.Thrown;
		Hit.thrown_energy = Impact.ThrownJoule;
		M.AddImpact(Hit, Impact.Late);
	}
	M.Shot.ammo = Shots->FiredAmmo();
	M.Shot.turret_azimuth = M.Input.turret_azimuth;
	M.Shot.elevation = FMath::DegreesToRadians(Channels[ChElevation]);

	FVector Ear, Front, Right;
	Player->GetAudioListenerPosition(Ear, Front, Right);
	if (bVehicleView)                                                // of this frame, not of the last one
	{
		Ear = Camera->GetComponentLocation();
		Right = Camera->GetRightVector();
	}
	M.bListenerFollows = bVehicleView;
	M.Listener.inside = Hearing == ETigerHearing::Driver ? 1 : 0;
	M.Listener.pos[0] = Ear.X / 100.0;
	M.Listener.pos[1] = -Ear.Y / 100.0;
	M.Listener.pos[2] = (Ear.Z - Floor) / 100.0;
	M.Floor = Floor / 100.0;
	if (bOnGround && M.Listener.inside == 0)
	{
		ReadLand(Ear, M);
	}
	M.Listener.left[0] = -Right.X;
	M.Listener.left[1] = Right.Y;
	M.Listener.left[2] = -Right.Z;
	Sound->FollowVehicle(M);
}

#if WITH_EDITOR
void ATigerMechanism::PostEditChangeProperty(FPropertyChangedEvent& Event)
{
	Super::PostEditChangeProperty(Event);
	if (Event.GetPropertyName() == GET_MEMBER_NAME_CHECKED(ATigerMechanism, bPreviewInEditor))
	{
		ResetPose();
	}
}
#endif

/** Keys that are held, only while the camera is at the vehicle. */
void ATigerMechanism::DriveKeys(float Seconds)
{
	const APlayerController* Player = bKeys && GetWorld()->IsGameWorld() ? GetWorld()->GetFirstPlayerController() : nullptr;
	const bool bHeld = Player && bVehicleView && bOnGround;
	auto Down = [&](const FKey& Key) { return bHeld && Player->IsInputKeyDown(Key); };
	auto Foot = [&](float& Pedal, bool bPressed, float Time)
	{
		Pedal = FMath::Clamp(Pedal + (bPressed ? Seconds : -2.f * Seconds) / Time, 0.f, 1.f);
	};
	Foot(KeyThrottle, Down(EKeys::W), 0.5f);
	Foot(KeyBrake, Down(EKeys::S), 0.4f);
	KeyLever[0] = Down(EKeys::Q) ? 1.f : 0.f;          // Controls.cpp gives the pull its time
	KeyLever[1] = Down(EKeys::E) ? 1.f : 0.f;
	const bool bLeft = Down(EKeys::A), bRight = Down(EKeys::D);
	if (bLeft != bRight)
	{
		const bool bSmall = Down(EKeys::LeftShift) || Down(EKeys::RightShift) || Gear == 0;
		Steer = bLeft ? (bSmall ? ETigerSteer::LeftSmall : ETigerSteer::LeftLarge)
			: (bSmall ? ETigerSteer::RightSmall : ETigerSteer::RightLarge);
		bKeySteer = true;
	}
	else if (bKeySteer)
	{
		Steer = ETigerSteer::Straight;
		bKeySteer = false;
	}
}

void ATigerMechanism::SetView(bool bAtVehicle)
{
	APlayerController* Player = GetWorld()->GetFirstPlayerController();
	if (!Player)
	{
		return;
	}
	APawn* Pawn = Player->GetPawn();
	if (bVehicleView && !bAtVehicle && Pawn)
	{
		// the free camera goes on from here
		Pawn->SetActorLocation(Camera->GetComponentLocation());
		Player->SetControlRotation(Camera->GetComponentRotation());
	}
	bVehicleView = bAtVehicle;
	SetCrewView(0);
	ViewCentre = FVector::ZeroVector;
	MoveCamera(0.f);                                   // also takes the view
	if (!bAtVehicle && Pawn)
	{
		Player->SetViewTarget(Pawn);
		Pawn->EnableInput(Player);
	}
}

void ATigerMechanism::MoveCamera(float Seconds)
{
	APlayerController* Player = bVehicleView ? GetWorld()->GetFirstPlayerController() : nullptr;
	if (!Player || !Vehicle)
	{
		return;
	}
	if (Player->GetViewTarget() != this)               // the pawn came later and took the view
	{
		Player->SetViewTarget(this);
		if (APawn* Pawn = Player->GetPawn())
		{
			Pawn->DisableInput(Player);
			Pawn->SetActorHiddenInGame(true);       // the grey ball of the default pawn
		}
	}
	float X = 0.f, Y = 0.f;
	Player->GetInputMouseDelta(X, Y);
	if (Crew && Crew->View() != ETigerCrewView::None)
	{
		Crew->Move(Seconds, GunPose(), *Player, X, Y, FString::Printf(TEXT("%s%s\nturret %.1f deg   gun %.1f deg   gear %d   %.0f km/h   %.0f rpm%s"), *Shots->Status(),
			RecoilClock >= 0.0 ? TEXT("   loading") : TEXT(""), Channels[ChOil] + Channels[ChHand], Channels[ChElevation], ShownGear, GetSpeedKmh(),
			bOnGround ? Drive.Crank * 30.0 / UE_DOUBLE_PI : static_cast<double>(EffectiveRpm()), *EngineText()));
		return;
	}
	ViewYaw += 2.0 * X;
	ViewPitch = FMath::Clamp(ViewPitch + 2.0 * Y, -80.0, 5.0);
	// follows heading and place, but not every nod of the hull
	const FTransform At = bOnGround ? ToTransform(Drive.Origin(), Drive.Rotation()) : VehicleStart;
	const FVector Middle = At.TransformPosition(FVector(-160.0, 0.0, 130.0));
	const double Blend = Seconds > 0.f && !ViewCentre.IsZero() ? 1.0 - FMath::Exp(-Seconds / 0.15) : 1.0;
	ViewCentre = FVector(Middle.X, Middle.Y, FMath::Lerp(ViewCentre.Z, Middle.Z, Blend));
	const double Heading = At.TransformVectorNoScale(FVector::ForwardVector).Rotation().Yaw;
	const FRotator Look(ViewPitch, Heading + ViewYaw, 0.0);
	FVector Eye = ViewCentre - Look.Vector() * ViewDistance;
	FHitResult Hit;
	if (GetWorld()->LineTraceSingleByObjectType(Hit, ViewCentre, Eye, FCollisionObjectQueryParams(ECC_WorldStatic)))
	{
		Eye = Hit.ImpactPoint + Hit.ImpactNormal * 20.0;
	}
	Camera->SetWorldLocationAndRotation(Eye, Look);
}

void ATigerMechanism::CalcCamera(float DeltaTime, FMinimalViewInfo& OutResult)
{
	Super::CalcCamera(DeltaTime, OutResult);
	if (Crew)
	{
		Crew->Clip(OutResult);
	}
}

void ATigerMechanism::SetCrewLook(double Right, double Up)
{
	if (Crew)
	{
		Crew->LookTo(-Right, Up);
	}
}

void ATigerMechanism::SetCrewView(int32 View)
{
	if (!Crew)
	{
		return;
	}
	const ETigerCrewView To = static_cast<ETigerCrewView>(FMath::Clamp(View, 0, static_cast<int32>(ETigerCrewView::Count) - 1));
	if (To != ETigerCrewView::None && !bVehicleView)
	{
		SetView(true);
	}
	const ETigerCrewView Was = Crew->View();
	if (To == Was)
	{
		return;
	}
	if (Was == ETigerCrewView::None)
	{
		HearingBefore = Hearing;
	}
	Crew->Go(To);
	bCoaxTrigger = bHullTrigger = false;               // the button may come up in another view
	if (Hearing != ETigerHearing::Off)
	{
		Hearing = To == ETigerCrewView::None ? HearingBefore
			: Crew->Outside() || !Sound->bHasInterior ? ETigerHearing::Outside : ETigerHearing::Driver;
	}
	ViewCentre = FVector::ZeroVector;
	MoveCamera(0.f);
}

void ATigerMechanism::StepCrewView(int32 By)
{
	constexpr int32 Views = static_cast<int32>(ETigerCrewView::Count) - 1;
	const int32 Now = Crew ? static_cast<int32>(Crew->View()) : 0;
	SetCrewView(Now == 0 ? 1 : (Now - 1 + By + Views) % Views + 1);
}

bool ATigerMechanism::InSight() const
{
	return Crew && Crew->View() == ETigerCrewView::Sight;
}

void ATigerMechanism::SetSight(bool bMachineGun, double Range)
{
	if (Crew)
	{
		Crew->SetRange(bMachineGun ? Sight::MachineGun : Sight::Gun, Range);
	}
}

TArray<double> ATigerMechanism::GetCrewState() const
{
	return Crew ? Crew->State() : TArray<double>();
}

void ATigerMechanism::KeySteer(bool bLeft)
{
	const ETigerSteer Large = bLeft ? ETigerSteer::LeftLarge : ETigerSteer::RightLarge;
	const ETigerSteer Small = bLeft ? ETigerSteer::LeftSmall : ETigerSteer::RightSmall;
	if (Steer == ETigerSteer::Straight)
	{
		Steer = Large;
	}
	else
	{
		Steer = Steer == Large || Steer == Small ? Small : ETigerSteer::Straight;
	}
}

void ATigerMechanism::Bindings()
{
	APlayerController* Player = GetWorld()->GetFirstPlayerController();
	if (!Player)
	{
		return;
	}
	EnableInput(Player);
	if (!InputComponent)
	{
		return;
	}
	auto On = [this](FKey Key, EInputEvent Event, TFunction<void()> Do)
	{
		FInputKeyBinding Binding(FInputChord(Key), Event);
		Binding.bConsumeInput = true;
		Binding.KeyDelegate.GetDelegateForManualSet().BindWeakLambda(this, MoveTemp(Do));
		InputComponent->KeyBindings.Add(MoveTemp(Binding));
	};
	const FKey Digits[8] = {EKeys::One, EKeys::Two, EKeys::Three, EKeys::Four, EKeys::Five, EKeys::Six, EKeys::Seven, EKeys::Eight};
	for (int32 K = 0; K < 8; ++K)
	{
		On(Digits[K], IE_Pressed, [this, K] { Gear = K + 1; });
	}
	On(EKeys::V, IE_Pressed, [this] { SetView(!bVehicleView || (Crew && Crew->View() != ETigerCrewView::None)); });
	auto Shifted = [this]
	{
		const APlayerController* Now = GetWorld()->GetFirstPlayerController();
		return Now && (Now->IsInputKeyDown(EKeys::LeftShift) || Now->IsInputKeyDown(EKeys::RightShift));
	};
	On(EKeys::C, IE_Pressed, [this, Shifted] { StepCrewView(Shifted() ? -1 : 1); });
	On(EKeys::Z, IE_Pressed, [this] { if (InSight()) { Crew->NextScale(); } });
	auto AtHullGun = [this] { return Crew && Crew->View() == ETigerCrewView::HullSight; };
	On(EKeys::LeftMouseButton, IE_Pressed, [this, AtHullGun]
	{
		if (InSight()) { Fire(); }
		if (AtHullGun()) { bHullTrigger = true; }
	});
	On(EKeys::LeftMouseButton, IE_Released, [this, AtHullGun] { if (AtHullGun()) { bHullTrigger = false; } });
	On(EKeys::RightMouseButton, IE_Pressed, [this] { if (InSight()) { bCoaxTrigger = true; } });
	On(EKeys::RightMouseButton, IE_Released, [this] { bCoaxTrigger = false; });
	auto Scroll = [this](int32 Up)
	{
		if (InSight())
		{
			Crew->Click(Up);
		}
		else if (!Crew || Crew->View() == ETigerCrewView::None)
		{
			ViewDistance = FMath::Clamp(ViewDistance * FMath::Pow(1.15, static_cast<double>(-Up)), 350.0, 6000.0);
		}
	};
	On(EKeys::MouseScrollUp, IE_Pressed, [Scroll] { Scroll(1); });
	On(EKeys::MouseScrollDown, IE_Pressed, [Scroll] { Scroll(-1); });
	On(EKeys::G, IE_Pressed, [this] { bAutoShift = !bAutoShift; });
	On(EKeys::Home, IE_Pressed, [this, Shifted]
	{
		const bool bWasOnGround = bOnGround;
		bColdStart = Shifted();
		ResetPose();
		HandThrottle = 0.f;
		if (bWasOnGround && BeginDrive() && bAutoShift) { Gear = 1; }
		BeginShots();
	});
	On(EKeys::N, IE_Pressed, [this] { Gear = 0; });
	On(EKeys::R, IE_Pressed, [this] { Gear = Gear < 0 && Gear > -4 ? Gear - 1 : -1; });
	On(EKeys::U, IE_Pressed, [this] { KeySteer(true); });
	On(EKeys::O, IE_Pressed, [this] { KeySteer(false); });
	for (const EInputEvent Event : {IE_Pressed, IE_Repeat})
	{
		On(EKeys::PageUp, Event, [this]
		{
			(bOnGround ? HandThrottle : EngineRpm) = bOnGround ? FMath::Min(HandThrottle + 0.1f, 1.f) : FMath::Min(EngineRpm + 100.f, 3000.f);
		});
		On(EKeys::PageDown, Event, [this]
		{
			(bOnGround ? HandThrottle : EngineRpm) = bOnGround ? FMath::Max(HandThrottle - 0.1f, 0.f) : FMath::Max(EngineRpm - 100.f, 0.f);
		});
	}
	auto Hold = [&On](FKey Key, float& Value, float Rate)
	{
		float* To = &Value;                      // a property of this actor, which owns the binding
		On(Key, IE_Pressed, [To, Rate] { *To = Rate; });
		On(Key, IE_Released, [To] { *To = 0.f; });
	};
	Hold(EKeys::J, TraverseRate, 6.f);
	Hold(EKeys::L, TraverseRate, -6.f);
	Hold(EKeys::Comma, HandTraverseRate, 0.5f);
	Hold(EKeys::Period, HandTraverseRate, -0.5f);
	Hold(EKeys::I, ElevationRate, 2.f);
	Hold(EKeys::K, ElevationRate, -2.f);
	On(EKeys::F, IE_Pressed, [this] { Fire(); });
	On(EKeys::Y, IE_Pressed, [this] { Shots->NextShell(); });
	On(EKeys::SpaceBar, IE_Pressed, [this] { bCoaxTrigger = true; });
	On(EKeys::SpaceBar, IE_Released, [this] { bCoaxTrigger = false; });
	On(EKeys::Enter, IE_Pressed, [this] { bHullTrigger = true; });
	On(EKeys::Enter, IE_Released, [this] { bHullTrigger = false; });
	Hold(EKeys::Left, HullYawRate, 10.f);              // the radio operator moves it by shoulder and head: a guess
	Hold(EKeys::Right, HullYawRate, -10.f);
	Hold(EKeys::Up, HullPitchRate, 10.f);
	Hold(EKeys::Down, HullPitchRate, -10.f);
	On(EKeys::End, IE_Pressed, [this] { bHandBrake = !bHandBrake; });
	Hold(EKeys::Insert, VisorTurn, 1.f);
	Hold(EKeys::Delete, VisorTurn, -1.f);
	On(EKeys::X, IE_Pressed, [this, Shifted] { if (Shifted()) { StartByHand(); } else { SwitchEngine(); } });
	On(EKeys::P, IE_Pressed, [this] { TurretLever = (TurretLever + 1) % 3; });
	On(EKeys::B, IE_Pressed, [this, Shifted]
	{
		if (!Shifted())
		{
			bFans = !bFans;
		}
		else if (!bOnGround || Drive.Crank < 1.0)        // the gears of the fan drive are changed by hand in the engine bay
		{
			FanStage = FanStage == 1 ? 2 : 1;
		}
	});
	On(EKeys::M, IE_Pressed, [this]
	{
		Hearing = Hearing == ETigerHearing::Off ? ETigerHearing::Outside
			: Hearing == ETigerHearing::Outside && Sound->bHasInterior ? ETigerHearing::Driver : ETigerHearing::Off;
	});
	On(EKeys::T, IE_Pressed, [this] { TimeScale = TimeScale > 0.5f ? 0.1f : TimeScale > 0.05f ? 0.01f : 1.f; });
	On(EKeys::H, IE_Pressed, [this] { SetCover(static_cast<ETigerCover>((static_cast<int32>(CoverNow) + 1) % 3)); });
}

FString ATigerMechanism::EngineText() const
{
	if (StartClock >= 0.0)
	{
		return TEXT(" (starting)");
	}
	if (bIgnition)
	{
		return FString();
	}
	return HandCrank.Rpm < 0.5 ? FString(TEXT(" (off)")) : FString::Printf(TEXT(" (off, hand crank %.0f rpm%s)"), HandCrank.Rpm,
		HandCrank.Enough() ? TEXT(", fast enough: pull the lever") : TEXT(""));
}

/** What the driver reads on his gauges, and what goes wrong with the cooling. */
FString ATigerMechanism::HeatText() const
{
	if (!bHasHeat)
	{
		return FString();
	}
	const FString Lost = Heat.Lost >= 0.5 ? FString::Printf(TEXT(", %.0f l of water lost"), Heat.Lost) : FString();
	return FString::Printf(TEXT("   engine: water %.0f C  oil %.0f C  %.1f kg/cm2%s%s"), Heat.Water, Heat.Oil, Heat.OilPressure,
		Heat.Boiling ? TEXT("  BOILING") : Heat.Overheated ? TEXT("  TOO HOT") : TEXT(""), *Lost);
}

void ATigerMechanism::ShowStatus() const
{
	if (!GEngine || !bLoaded)
	{
		return;
	}
	static const TCHAR* const SteerText[5] = {TEXT("straight"), TEXT("left, large radius"), TEXT("left, small radius"),
		TEXT("right, large radius"), TEXT("right, small radius")};
	const FString GearText = ShownGear == 0 ? FString(TEXT("N")) : ShownGear > 0 ? FString::FromInt(ShownGear)
		: FString::Printf(TEXT("R%d"), -ShownGear);
	const double Rpm = bOnGround ? Drive.Crank * 30.0 / UE_DOUBLE_PI : EffectiveRpm();
	const double Left = bOnGround ? Drive.Side[0] * 30.0 / UE_DOUBLE_PI : Sides.X * Rpm;
	const double Right = bOnGround ? Drive.Side[1] * 30.0 / UE_DOUBLE_PI : Sides.Y * Rpm;
	const TigerDrive::FInput Now = Pedals();
	const FString Levers = Now.SideBrake[0] > 0.05 || Now.SideBrake[1] > 0.05
		? FString::Printf(TEXT("  emergency levers L %.0f %% R %.0f %%"), 100.0 * Now.SideBrake[0], 100.0 * Now.SideBrake[1]) : FString();
	const FString Feet = !bOnGround ? FString(TEXT("on the stand")) : FString::Printf(TEXT("throttle %.0f %%  brake %.0f %%%s%s  clutch %.0f %%%s"),
		100.f * FMath::Max3(Throttle, KeyThrottle, HandThrottle), 100.f * FMath::Max(Brake, KeyBrake),
		bHandBrake ? TEXT("  HAND BRAKE") : TEXT(""), *Levers, 100.0 * Drive.Clutch,
		bAutoShift ? TEXT("  shifts by itself") : TEXT(""));
	const FString Heard = Hearing == ETigerHearing::Off ? FString(TEXT("off")) : TimeScale < 0.999f ? FString(TEXT("off in slow motion"))
		: !Sound->bReady ? FString(TEXT("loading"))
		: FString::Printf(TEXT("%s %.0f dB"), Hearing == ETigerHearing::Driver ? TEXT("driver's seat") : TEXT("outside"), Sound->LevelDb);
	GEngine->AddOnScreenDebugMessage(static_cast<uint64>(GetUniqueID()), 0.f, FColor::Yellow, FString::Printf(
		TEXT("engine %.0f rpm%s   gear %s   %s   %.1f km/h   sprockets L %.1f  R %.1f rpm   %s   turret %.1f deg   gun %.1f deg%s   fan stage %d%s   time x%g   sound %s"),
		Rpm, *EngineText(), *GearText, SteerText[static_cast<int32>(ShownSteer)], GetSpeedKmh(), Left, Right, *Feet,
		Channels[ChOil] + Channels[ChHand], Channels[ChElevation], RecoilClock >= 0.0 ? TEXT(", loading") : TEXT(""), FMath::Clamp(FanStage, 1, 2), bFans ? TEXT("") : TEXT(" (off)"), TimeScale, *Heard));

	const TigerDrive::FTurret& T = Turret();
	const double Lever = Channels[ChSelector];
	const FString Coupled = TurretLever == 2 && Lever < ClawsEnter ? FString(TEXT("waits until the shaft stands"))
		: Lever >= ConeOpen[1] ? FString::Printf(TEXT("bilge pump %.0f rpm, no water"), FMath::Abs(BilgeSpeed) / 6.0 * PumpRate)
		: TurretDriveIn() ? FString(TEXT("turret")) : FString(TEXT("off"));
	FString Below;
	if (bOnGround)
	{
		static const TCHAR* const Kind[TigerDrive::Soils] = {TEXT("hard"), TEXT("field"), TEXT("soft soil")};
		const TigerDrive::FWheel& Middle = Drive.Wheels[0][TigerDrive::Stations / 2];
		Below = FString::Printf(TEXT("   ground %s, tracks %.0f mm in it, ruts take %.1f kN"), Kind[FMath::Clamp(Middle.Soil, 0, TigerDrive::Soils - 1)],
			1000.0 * DeepestWheel(Drive), Drive.Compaction / 1000.0);
	}
	// the engine keeps the messages by the low 32 bits of the key
	GEngine->AddOnScreenDebugMessage(static_cast<uint64>(GetUniqueID() ^ 0x40000000u), 0.f, FColor::Yellow, FString::Printf(
		TEXT("turret drive: %s   %.1f deg/s   oil %.0f bar%s%s"), *Coupled, FMath::RadiansToDegrees(T.Rate), FMath::Abs(T.Pressure) / 1e5,
		T.Relief != 0.0 ? TEXT(" (safety valve open)") : TEXT(""), *(Below + HeatText())));
	GEngine->AddOnScreenDebugMessage(static_cast<uint64>(GetUniqueID() ^ 0x20000000u), 0.f, FColor::Yellow, Shots->Status());
}
