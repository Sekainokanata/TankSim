#include "Mechanism/TigerMechanism.h"

#include "Components/InputComponent.h"
#include "Components/PrimitiveComponent.h"
#include "Dom/JsonObject.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"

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

	double Smooth(double T) { return T * T * (3.0 - 2.0 * T); }
}

ATigerMechanism::ATigerMechanism()
{
	PrimaryActorTick.bCanEverTick = true;
	PrimaryActorTick.TickGroup = TG_PrePhysics;
	RootComponent = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));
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
	ChLeft = Index.FindChecked(TEXT("fd_L_carrier"));
	ChRight = Index.FindChecked(TEXT("fd_R_carrier"));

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
	for (const auto& Pair : Root->GetObjectField(TEXT("paths"))->Values)
	{
		const TSharedPtr<FJsonObject> O = Pair.Value->AsObject();
		FTrack& T = Tracks.AddDefaulted_GetRef();
		T.StepsPerPitch = static_cast<int32>(O->GetIntegerField(TEXT("steps")));
		ReadTerms(O->GetObjectField(TEXT("terms")), T.Terms);
		for (const TSharedPtr<FJsonValue>& V : O->GetArrayField(TEXT("links")))
		{
			T.Names.Add(FName(*V->AsString()));
		}
		for (const TSharedPtr<FJsonValue>& V : O->GetArrayField(TEXT("matrices")))
		{
			FVector Scale;       // 1: links are not scaled
			ReadFrame(V->AsArray(), T.Rotation.AddDefaulted_GetRef(), T.Location.AddDefaulted_GetRef(), Scale);
		}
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
	ReadRows(Root->GetArrayField(TEXT("speeds")), SpeedRows);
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

	Channels.Init(0.0, ChannelNames.Num());
	ShownGear = 0;
	ShownSteer = ETigerSteer::Straight;
	SetRow(ShownGear, ShownSteer, RatesTo, RingsTo);
	Rates = RatesFrom = RatesTo;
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

void ATigerMechanism::SetRow(int32 InGear, ETigerSteer InSteer, TArray<double>& OutRates, TArray<double>& OutRings) const
{
	const int32 Row = Gears.Find(InGear) * SteerCount + FMath::Min(static_cast<int32>(InSteer), SteerCount - 1);
	OutRates = SpeedRows[Row];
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
		Component->SetRelativeTransform(FTransform(Rotation.GetNormalized(), Location, Scale));
	}

	for (FTrack& T : Tracks)
	{
		const double Travel = Sum(T.Terms);
		if (!bAll && Travel == T.Input)
		{
			continue;
		}
		T.Input = Travel;
		const int32 N = T.Location.Num();
		for (int32 K = 0; K < T.Links.Num(); ++K)
		{
			USceneComponent* Component = T.Links[K].Get();
			if (!Component)
			{
				continue;
			}
			double U = FMath::Fmod((K + Travel) * T.StepsPerPitch, static_cast<double>(N));
			U = U < 0.0 ? U + N : U;
			const int32 I = FMath::FloorToInt32(U);
			const int32 A = I % N, B = (I + 1) % N;
			const double F = U - I;
			Component->SetRelativeTransform(FTransform(
				FQuat::FastLerp(T.Rotation[A], T.Rotation[B], F).GetNormalized(),
				FMath::Lerp(T.Location[A], T.Location[B], F)));
		}
	}
}

float ATigerMechanism::EffectiveRpm() const
{
	static const IConsoleVariable* Override = IConsoleManager::Get().FindConsoleVariable(TEXT("TankSim.EngineRpm"));
	const float Value = Override ? Override->GetFloat() : -1.f;
	return FMath::Clamp(Value >= 0.f ? Value : EngineRpm, 0.f, 3000.f);
}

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
	const int32 WantGear = FMath::Clamp(Gear, Gears[0], Gears.Last());
	if (WantGear != ShownGear || Steer != ShownSteer)
	{
		RatesFrom = Rates;
		for (int32 K = 0; K < RingChannels.Num(); ++K)
		{
			RingsFrom[K] = Channels[RingChannels[K]];
		}
		ShownGear = WantGear;
		ShownSteer = Steer;
		SetRow(ShownGear, ShownSteer, RatesTo, RingsTo);
		Shift = 0.0;
		LineUp.Reset();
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
	const double Crank = EffectiveRpm() * 6.0 * Dt;      // rpm * 360 / 60, deg
	for (int32 K = 0; K < Rates.Num(); ++K)
	{
		Rates[K] = FMath::Lerp(RatesFrom[K], RatesTo[K], Mix);
		Channels[K] += Rates[K] * Crank;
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
	Channels[ChFan] += Crank * FanStages[FMath::Clamp(FanStage, 1, 2) - 1];

	Channels[ChOil] += FMath::Clamp<double>(TraverseRate, -TraverseMax, TraverseMax) * Dt;
	Channels[ChHand] += HandTraverseRate * Dt;
	Channels[ChElevation] = FMath::Clamp(Channels[ChElevation] + ElevationRate * Dt, ElevationMin, ElevationMax);
	if (RecoilClock >= 0.0)
	{
		RecoilClock += Dt;
		const double Back = (RecoilClock - RecoilSeconds) / RunOutSeconds;
		Channels[ChRecoil] = Back <= 0.0 ? RecoilMax * FMath::Sin(UE_DOUBLE_HALF_PI * RecoilClock / RecoilSeconds)
			: RecoilMax * (1.0 - Smooth(FMath::Min(Back, 1.0)));
		RecoilClock = Back >= 1.0 ? -1.0 : RecoilClock;
	}
	Pose(false);
}

bool ATigerMechanism::SetChannels(const TArray<double>& Values)
{
	if (!Load() || Values.Num() != Channels.Num())
	{
		return false;
	}
	Resolve();
	Channels = Values;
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
	SetRow(ShownGear, ShownSteer, RatesTo, RingsTo);
	Rates = RatesFrom = RatesTo;
	RingsFrom = RingsTo;
	Shift = 1.0;
	RecoilClock = -1.0;
	Pose(true);
}

void ATigerMechanism::Fire()
{
	if (RecoilClock < 0.0)
	{
		RecoilClock = 0.0;
	}
}

void ATigerMechanism::SetCover(ETigerCover Cover)
{
	if (!Load())
	{
		return;
	}
	CoverNow = Cover;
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

float ATigerMechanism::GetSpeedKmh() const
{
	if (!bLoaded)
	{
		return 0.f;
	}
	// the two final drives are counted outwards, so they turn opposite ways when driving straight
	const double PerCrank = (Rates[ChLeft] - Rates[ChRight]) / 2.0;
	return static_cast<float>(PerCrank * EffectiveRpm() * 6.0 * MmPerSprocketDeg * 3600.0 / 1e6);
}

// ----------------------------------------------------------- game side ----

void ATigerMechanism::BeginPlay()
{
	Super::BeginPlay();
	ResetPose();
	if (bKeys)
	{
		Bindings();
	}
}

void ATigerMechanism::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	Advance(DeltaSeconds);
	if (bShowStatus)
	{
		ShowStatus();
	}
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
	On(EKeys::N, IE_Pressed, [this] { Gear = 0; });
	On(EKeys::R, IE_Pressed, [this] { Gear = Gear < 0 && Gear > -4 ? Gear - 1 : -1; });
	On(EKeys::U, IE_Pressed, [this] { KeySteer(true); });
	On(EKeys::O, IE_Pressed, [this] { KeySteer(false); });
	for (const EInputEvent Event : {IE_Pressed, IE_Repeat})
	{
		On(EKeys::PageUp, Event, [this] { EngineRpm = FMath::Min(EngineRpm + 100.f, 3000.f); });
		On(EKeys::PageDown, Event, [this] { EngineRpm = FMath::Max(EngineRpm - 100.f, 0.f); });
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
	On(EKeys::B, IE_Pressed, [this] { FanStage = FanStage == 1 ? 2 : 1; });
	On(EKeys::T, IE_Pressed, [this] { TimeScale = TimeScale > 0.5f ? 0.1f : TimeScale > 0.05f ? 0.01f : 1.f; });
	On(EKeys::H, IE_Pressed, [this] { SetCover(static_cast<ETigerCover>((static_cast<int32>(CoverNow) + 1) % 3)); });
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
	const double Rpm = EffectiveRpm();
	GEngine->AddOnScreenDebugMessage(static_cast<uint64>(GetUniqueID()), 0.f, FColor::Yellow, FString::Printf(
		TEXT("engine %.0f rpm   gear %s   %s   %.1f km/h   sprockets L %.1f  R %.1f rpm   turret %.1f deg   gun %.1f deg   fan stage %d   time x%g"),
		Rpm, *GearText, SteerText[static_cast<int32>(ShownSteer)], GetSpeedKmh(),
		Rates[ChLeft] * Rpm, -Rates[ChRight] * Rpm, Channels[ChOil] + Channels[ChHand],
		Channels[ChElevation], FMath::Clamp(FanStage, 1, 2), TimeScale));
}
