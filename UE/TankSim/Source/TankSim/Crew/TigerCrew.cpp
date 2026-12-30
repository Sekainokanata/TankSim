#include "TigerCrew.h"

#include "Camera/CameraComponent.h"
#include "Camera/CameraTypes.h"
#include "Camera/PlayerCameraManager.h"
#include "Components/PointLightComponent.h"
#include "Engine/GameViewportClient.h"
#include "Engine/Scene.h"
#include "Engine/World.h"
#include "Framework/Application/SlateApplication.h"
#include "GameFramework/PlayerController.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Rendering/DrawElements.h"
#include "Rendering/SlateRenderer.h"
#include "Styling/CoreStyle.h"
#include "Widgets/SLeafWidget.h"
#include "Widgets/SOverlay.h"
#include "Widgets/Text/STextBlock.h"

DEFINE_LOG_CATEGORY_STATIC(LogTigerCrew, Log, All);

namespace
{
	const TCHAR* CrewFile = TEXT("TankSim/Crew/crew.txt");
	constexpr double Filled = 0.48;               // radius of the field, part of the height of the screen
	constexpr double PlateSpeed = 240.0;          // deg/s that the range plate turns at most

	FVector ToUE(const FVector& M) { return FVector(M.X, -M.Y, M.Z) * 100.0; }

	FVector2f To2(double X, double Y) { return FVector2f(static_cast<float>(X), static_cast<float>(Y)); }

	/** Half of the field of the sight against its distance. */
	double Slope(const Sight::FSight& S) { return FMath::Tan(S.Radius() / Sight::MilPerRad); }
}

/** The two plates of the sight, the light that the stepped hole lets through, and the dark around. */
class SGunSight : public SLeafWidget
{
public:
	SLATE_BEGIN_ARGS(SGunSight) {}
	SLATE_END_ARGS()

	void Construct(const FArguments&, TSharedPtr<FTigerSightState> InState)
	{
		State = InState;
		SetVisibility(EVisibility::HitTestInvisible);
		ForceVolatile(true);
	}

	virtual int32 OnPaint(const FPaintArgs& Args, const FGeometry& Geometry, const FSlateRect& Culling, FSlateWindowElementList& Out,
		int32 Layer, const FWidgetStyle& Style, bool bParentEnabled) const override
	{
		const FSlateResourceHandle Handle = FSlateApplication::Get().GetRenderer()->GetResourceHandle(*FCoreStyle::Get().GetBrush("GenericWhiteBox"));
		if (!State || !State->bPicture || !Handle.IsValid())
		{
			return Layer;
		}
		const FSlateShaderResourceProxy* Proxy = Handle.GetResourceProxy();
		FMesh Mesh;
		Mesh.Transform = Geometry.GetAccumulatedRenderTransform();
		Mesh.White = Proxy ? Proxy->StartUV + Proxy->SizeUV * 0.5f : FVector2f::ZeroVector;
		const FVector2f Size(Geometry.GetLocalSize());
		Mesh.Middle = Size * 0.5f;
		const Sight::FSight& S = State->Optic;
		const double Edge = Filled * Size.Y;
		Mesh.Focal = Edge / Slope(S);
		Mesh.Point = 1.0 / FMath::Max(Geometry.Scale, 0.01f);

		// light, then the dark around
		constexpr int32 Around = 128;
		constexpr int32 Rings = 24;
		int32 Before = INDEX_NONE;
		for (int32 R = 0; R <= Rings + 2; ++R)
		{
			const double Part = FMath::Min(static_cast<double>(R) / Rings, 1.0);
			const double Radius = R <= Rings ? Part * Edge : R == Rings + 1 ? Edge + 1.5 * Mesh.Point : Size.Size();
			const double Dark = R <= Rings ? 1.0 - FMath::Pow(S.Light(Part * S.Radius()), 1.0 / 2.2) : 1.0;
			const int32 First = Mesh.Verts.Num();
			for (int32 K = 0; K < Around; ++K)
			{
				const double A = UE_DOUBLE_TWO_PI * K / Around;
				Mesh.Add(Mesh.Middle + To2(FMath::Cos(A) * Radius, FMath::Sin(A) * Radius), Dark);
			}
			for (int32 K = 0; K < Around && Before != INDEX_NONE; ++K)
			{
				const int32 L = (K + 1) % Around;
				Mesh.Quad(Before + K, Before + L, First + L, First + K);
			}
			Before = First;
		}

		const double C = FMath::Cos(FMath::DegreesToRadians(State->Turn)), N = FMath::Sin(FMath::DegreesToRadians(State->Turn));
		const double Down = S.Drop(State->Turn), Width = S.Stroke;
		for (const Sight::FStroke& P : S.Plate)
		{
			Mesh.Draw(P, Width, [&](const Sight::FPoint& Q) { return Sight::FPoint{Q.X * C - Q.Y * N, Q.X * N + Q.Y * C}; });
		}
		for (const Sight::FStroke& P : S.Spikes)
		{
			Mesh.Draw(P, Width, [&](const Sight::FPoint& Q) { return Sight::FPoint{Q.X, FMath::Max(Q.Y - Down, -S.Radius())}; });
		}
		for (const Sight::FStroke& P : S.Pointer)
		{
			Mesh.Draw(P, Width, [&](const Sight::FPoint& Q) { return Q; });
		}
		FSlateDrawElement::MakeCustomVerts(Out, Layer, Handle, Mesh.Verts, Mesh.Indices, nullptr, 0, 0);
		return Layer + 1;
	}

protected:
	virtual FVector2D ComputeDesiredSize(float) const override { return FVector2D(1.0, 1.0); }

private:
	/** Triangles in black with soft edges. */
	struct FMesh
	{
		TArray<FSlateVertex> Verts;
		TArray<SlateIndex> Indices;
		FSlateRenderTransform Transform;
		FVector2f White = FVector2f::ZeroVector, Middle = FVector2f::ZeroVector;
		double Focal = 1, Point = 1;              // in the units of the widget: of an angle, of a point of the screen

		int32 Add(const FVector2f& At, double Dark)
		{
			const FColor Black(0, 0, 0, static_cast<uint8>(FMath::RoundToInt32(255.0 * FMath::Clamp(Dark, 0.0, 1.0))));
			return Verts.Add(FSlateVertex::Make<ESlateVertexRounding::Disabled>(Transform, At, White, Black));
		}

		void Triangle(int32 A, int32 B, int32 C)
		{
			Indices.Add(static_cast<SlateIndex>(A));
			Indices.Add(static_cast<SlateIndex>(B));
			Indices.Add(static_cast<SlateIndex>(C));
		}

		void Quad(int32 A, int32 B, int32 C, int32 D)
		{
			Triangle(A, B, C);
			Triangle(A, C, D);
		}

		FVector2f Place(const Sight::FPoint& P) const
		{
			// as the camera shows it: by the tangent
			return Middle + To2(Focal * FMath::Tan(P.X / Sight::MilPerRad), -Focal * FMath::Tan(P.Y / Sight::MilPerRad));
		}

		template <typename T>
		void Draw(const Sight::FStroke& S, double Width, T Moved)
		{
			TArray<FVector2f, TInlineAllocator<16>> At;
			for (const Sight::FPoint& P : S.Points) { At.Add(Place(Moved(P))); }
			if (S.bFilled)
			{
				const int32 First = Verts.Num();
				for (const FVector2f& P : At) { Add(P, 0.97); }
				for (int32 K = 1; K + 1 < At.Num(); ++K) { Triangle(First, First + K, First + K + 1); }
				if (At.Num() > 0)
				{
					const FVector2f Start = At[0];
					At.Add(Start);
				}
			}
			// thinner than a point: a point wide, and lighter
			const double Real = 0.5 * Width / Sight::MilPerRad * Focal, Half = FMath::Max(Real, 0.5 * Point), Dark = 0.97 * FMath::Min(1.0, Real / Half);
			for (int32 K = 0; K + 1 < At.Num(); ++K)
			{
				const FVector2f Along = (At[K + 1] - At[K]).GetSafeNormal(), Side(-Along.Y, Along.X);
				const FVector2f A = At[K] - Along * static_cast<float>(0.5 * Half), B = At[K + 1] + Along * static_cast<float>(0.5 * Half);
				const float In = static_cast<float>(FMath::Max(Half - 0.5 * Point, 0.0)), Off = static_cast<float>(Half + 0.5 * Point);
				const double Offs[4] = {-Off, -In, In, Off};
				int32 V[4][2];
				for (int32 Q = 0; Q < 4; ++Q)
				{
					const double Shade = Q == 1 || Q == 2 ? Dark : 0.0;
					V[Q][0] = Add(A + Side * static_cast<float>(Offs[Q]), Shade);
					V[Q][1] = Add(B + Side * static_cast<float>(Offs[Q]), Shade);
				}
				for (int32 Q = 0; Q < 3; ++Q) { Quad(V[Q][0], V[Q][1], V[Q + 1][1], V[Q + 1][0]); }
			}
		}
	};

	TSharedPtr<FTigerSightState> State;
};

FTigerCrew::FTigerCrew(AActor& InOwner, UCameraComponent& InCamera) : Owner(&InOwner), Camera(&InCamera) {}

FTigerCrew::~FTigerCrew()
{
	Go(ETigerCrewView::None);
}

bool FTigerCrew::Load(const Shot::FParams& Shots)
{
	const FString Path = FPaths::Combine(FPaths::ProjectContentDir(), CrewFile);
	TArray<FString> Lines;
	if (!FFileHelper::LoadFileToStringArray(Lines, *Path))
	{
		UE_LOG(LogTigerCrew, Error, TEXT("cannot read %s (cad/build_crew.py)"), *Path);
		return false;
	}
	Sight::FValues V;
	for (const FString& Line : Lines)
	{
		TArray<FString> Words;
		Line.ParseIntoArrayWS(Words);
		if (Words.Num() < 2 || Words[0].StartsWith(TEXT("#")))
		{
			continue;
		}
		std::vector<double> Numbers;
		for (int32 K = 1; K < Words.Num(); ++K)
		{
			Numbers.push_back(FCString::Atod(*Words[K]));
		}
		V.Set(TCHAR_TO_UTF8(*Words[0]), Numbers);
	}

	TSharedPtr<FTigerSightState> Fresh = MakeShared<FTigerSightState>();
	bool bGood = Fresh->Optic.Init(V, Shots) && Hands.Init(V);
	bGood = bGood && V.Has("sight.objective", 3) && V.Has("sight.hole_front", 4) && V.Has("sight.hole_rear", 1) && V.Has("sight.glare", 1);
	bGood = bGood && V.Has("view.wide", 1) && V.Has("view.near", 1) && V.Has("view.hatch_time", 1) && V.Has("driver.lamp_at", 3) && V.Has("driver.slit", 2) && V.Has("driver.back", 3) && V.Has("driver.back_forward", 1) && V.Has("driver.back_exposure", 1)
		&& V.Has("view.slit_exposure", 1) && V.Has("view.lamps", 12);
	if (bGood)
	{
		const std::vector<double>& O = V.List("sight.objective");
		Objective = FVector(O[0], O[1], O[2]);
		Pupil = V.One("sight.pupil");
		Glare = V.One("sight.glare");
		// The wall around the hole is nearer than anything the sight can show: what it takes away is in Light(). 4 cm beyond its front.
		ClipSight = 100.0 * (V.One("sight.hole_rear") + V.List("sight.hole_front")[3] - O[0] + 0.04);
		Wide = V.One("view.wide");
		ClipNear = V.One("view.near");
		HatchSeconds = FMath::Max(V.One("view.hatch_time"), 0.01);
		SlitExposure = V.One("view.slit_exposure");
		BackExposure = V.One("driver.back_exposure");
		const std::vector<double>& L = V.List("view.lamps");
		LampPlaces.Reset();
		for (size_t K = 0; K < 4; ++K) { LampPlaces.Add(FVector(L[3 * K], L[3 * K + 1], L[3 * K + 2])); }
		const std::vector<double>& D = V.List("driver.lamp_at");
		LampPlaces.Add(FVector(D[0], D[1], D[2]));
		FSeat& Driver = Seats[static_cast<int32>(ETigerCrewView::Driver)];
		const std::vector<double>& B = V.List("driver.back");
		Driver.bBack = true;
		Driver.Back = FVector(B[0], B[1], B[2]);
		Driver.BackForward = V.One("driver.back_forward");
		for (size_t K = 0; K < 2; ++K) { Driver.Slit[K] = V.List("driver.slit")[K]; }
	}
	static const char* const Names[] = {"", "", "gunner", "commander", "hatch", "loader", "driver"};
	for (int32 K = static_cast<int32>(ETigerCrewView::Gunner); K < static_cast<int32>(ETigerCrewView::Count) && bGood; ++K)
	{
		const std::string Name = std::string(Names[K]) + ".";
		bGood = V.Has(Name + "frame", 1) && V.Has(Name + "pivot", 3) && V.Has(Name + "forward", 1) && V.Has(Name + "stoop", 1)
			&& V.Has(Name + "yaw", 2) && V.Has(Name + "pitch", 2) && V.Has(Name + "look", 2)
			&& V.Has(Name + "lamp", 2) && V.Has(Name + "white", 1);
		if (bGood)
		{
			FSeat& S = Seats[K];
			const std::vector<double>& P = V.List(Name + "pivot");
			S.bTurret = V.One(Name + "frame") > 0.5;
			S.Pivot = FVector(P[0], P[1], P[2]);
			S.Forward = V.One(Name + "forward");
			S.Stoop = V.One(Name + "stoop");
			S.White = V.One(Name + "white");
			for (size_t Q = 0; Q < 2; ++Q)
			{
				S.Yaw[Q] = V.List(Name + "yaw")[Q];
				S.Pitch[Q] = V.List(Name + "pitch")[Q];
				S.Look[Q] = V.List(Name + "look")[Q];
				S.Lamp[Q] = V.List(Name + "lamp")[Q];
			}
		}
	}
	if (!bGood)
	{
		UE_LOG(LogTigerCrew, Error, TEXT("%s lacks %s (cad/build_crew.py)"), *Path, UTF8_TO_TCHAR(V.Missing.c_str()));
		return false;
	}
	Fresh->Turn = Fresh->Optic.TurnFor(Scale, Ranges[Scale]);
	Shown = Fresh;
	return true;
}

void FTigerCrew::Go(ETigerCrewView To)
{
	UCameraComponent* Cam = Camera.Get();
	if (To == Now || !Shown || !Cam)
	{
		return;
	}
	if (Now == ETigerCrewView::None)
	{
		OutsideFov = Cam->FieldOfView;
	}
	const FSeat& S = Seats[static_cast<int32>(To)];
	Now = To;
	Yaw = S.Look[0];
	Pitch = S.Look[1];
	Hands.Stop();

	FPostProcessSettings Look;
	if (To == ETigerCrewView::Sight)
	{
		// light that strays in the many lenses, as bright as this part of a grey field
		Look.bOverride_ColorOffset = true;
		Look.ColorOffset = FVector4(0, 0, 0, 0.18 * Glare);
		Look.bOverride_VignetteIntensity = true;
		Look.VignetteIntensity = 0.f;
		// sharp far away; the muzzle is close and not
		Look.bOverride_DepthOfFieldFocalDistance = true;
		Look.DepthOfFieldFocalDistance = 100000.f;
		Look.bOverride_DepthOfFieldSensorWidth = true;
		Look.DepthOfFieldSensorWidth = 24.576f;
		Look.bOverride_DepthOfFieldFstop = true;
	}
	if (To != ETigerCrewView::None && To != ETigerCrewView::Sight)
	{
		// eyes get used to the yellow light of the lamps, as far as they see nothing else
		Look.bOverride_WhiteTemp = true;
		Look.WhiteTemp = static_cast<float>(S.White);
	}
	Cam->PostProcessSettings = Look;
	if (To == ETigerCrewView::None)
	{
		Cam->SetFieldOfView(OutsideFov);
	}
	Light(To);
	Shown->bPicture = To == ETigerCrewView::Sight;
	Shown->Text.Reset();
	ShowCorner(To != ETigerCrewView::None);
	const UWorld* World = Cam->GetWorld();
	const APlayerController* Player = World ? World->GetFirstPlayerController() : nullptr;
	if (Player && Player->PlayerCameraManager)
	{
		Player->PlayerCameraManager->SetGameCameraCutThisFrame();
	}
}

/** The lamps around him as this one of the crew needs them. */
void FTigerCrew::Light(ETigerCrewView For)
{
	const FSeat& Seat = Seats[static_cast<int32>(For)];
	const bool bOn = Seat.Lamp[0] > 0.0;
	AActor* Actor = Owner.Get();
	if (bOn && Lamps.IsEmpty() && Actor)
	{
		for (int32 K = 0; K < LampPlaces.Num(); ++K)
		{
			UPointLightComponent* Lamp = NewObject<UPointLightComponent>(Actor);
			Lamp->SetMobility(EComponentMobility::Movable);
			Lamp->SetupAttachment(Actor->GetRootComponent());
			Lamp->SetUsingAbsoluteLocation(true);
			Lamp->SetIntensityUnits(ELightUnits::Lumens);
			Lamp->SetAttenuationRadius(400.f);
			Lamp->SetSourceRadius(2.f);
			Lamp->SetUseTemperature(true);
			Lamp->RegisterComponent();
			Actor->AddInstanceComponent(Lamp);
			Lamps.Add(Lamp);
		}
	}
	for (int32 K = 0; K < Lamps.Num(); ++K)
	{
		if (UPointLightComponent* Lamp = Lamps[K].Get())
		{
			const bool bNear = (K == LampPlaces.Num() - 1) == (For == ETigerCrewView::Driver);
			Lamp->SetIntensity(static_cast<float>(Seat.Lamp[0]));
			Lamp->SetTemperature(static_cast<float>(Seat.Lamp[1]));
			Lamp->SetVisibility(bOn && bNear);
		}
	}
}

/** The text in the corner, and the picture of the sight behind it. */
void FTigerCrew::ShowCorner(bool bOn)
{
	const UWorld* World = Camera.IsValid() ? Camera->GetWorld() : nullptr;
	UGameViewportClient* Viewport = World ? World->GetGameViewport() : nullptr;
	if (!Viewport || bOn == Widget.IsValid())
	{
		return;
	}
	if (!bOn)
	{
		Viewport->RemoveViewportWidgetContent(Widget.ToSharedRef());
		Widget.Reset();
		return;
	}
	const TSharedPtr<FTigerSightState> Drawn = Shown;
	Widget = SNew(SOverlay)
		.Visibility(EVisibility::HitTestInvisible)
		+ SOverlay::Slot()
		[
			SNew(SGunSight, Drawn)
		]
		+ SOverlay::Slot()
		.HAlign(HAlign_Left)
		.VAlign(VAlign_Bottom)
		.Padding(FMargin(12.f))
		[
			SNew(STextBlock)
			.Font(FCoreStyle::GetDefaultFontStyle("Regular", 11))
			.ColorAndOpacity(FLinearColor(0.75f, 0.62f, 0.2f))
			.Text_Lambda([Drawn] { return FText::FromString(Drawn->Text); })
		];
	Viewport->AddViewportWidgetContent(Widget.ToSharedRef(), 5);
}

FVector2D FTigerCrew::Screen() const
{
	FVector2D Size(16.0, 9.0);
	const UWorld* World = Camera.IsValid() ? Camera->GetWorld() : nullptr;
	if (UGameViewportClient* Viewport = World ? World->GetGameViewport() : nullptr)
	{
		Viewport->GetViewportSize(Size);
	}
	return Size.X > 1.0 && Size.Y > 1.0 ? Size : FVector2D(16.0, 9.0);
}

FVector2D FTigerCrew::Turn(double Dt)
{
	const double To = Now == ETigerCrewView::Hatch ? 1.0 : 0.0;
	Open += FMath::Clamp(To - Open, -Dt / HatchSeconds, Dt / HatchSeconds);
	if (Now != ETigerCrewView::Sight)
	{
		return FVector2D::ZeroVector;
	}
	const double Plate = Shown->Optic.TurnFor(Scale, Ranges[Scale]);
	Shown->Turn += FMath::Clamp(Plate - Shown->Turn, -PlateSpeed * Dt, PlateSpeed * Dt);
	Hands.Step(Dt);
	return FVector2D(Hands.Rate[0], Hands.Rate[1]);
}

void FTigerCrew::Move(double Seconds, const FTigerGunPose& Gun, APlayerController& Player, double MouseX, double MouseY, const FString& Below)
{
	UCameraComponent* Cam = Camera.Get();
	if (!Cam || Now == ETigerCrewView::None)
	{
		return;
	}
	const FVector Axis(Gun.AxisX, 0.0, 0.0);      // of the turret, m
	const FQuat Traverse(FVector::UpVector, -Gun.Traverse);
	const FVector2D Size = Screen();
	if (Now == ETigerCrewView::Sight)
	{
		Hands.Want(-0.12 * MouseX, 0.12 * MouseY);
		const FQuat Aim = Traverse * FQuat(FVector(0, 1, 0), -Gun.Elevation);
		const FVector Eye = ToUE(Axis) + Traverse.RotateVector(ToUE(Gun.Trunnion - Axis)) + Aim.RotateVector(ToUE(Objective));
		Cam->SetWorldLocationAndRotation(Gun.Vehicle.TransformPosition(Eye), Gun.Vehicle.GetRotation() * Aim);
		const double Half = 0.5 * Size.X / Size.Y * Slope(Shown->Optic) / Filled;       // tangent, to the side of the screen
		Cam->SetFieldOfView(static_cast<float>(FMath::RadiansToDegrees(2.0 * FMath::Atan(Half))));
		// the opening of the front lens
		Cam->PostProcessSettings.DepthOfFieldFstop = static_cast<float>(0.024576 / (2.0 * Half) / (2.0 * Pupil));

		const Sight::FSight& S = Shown->Optic;
		const double Range = S.RangeAt(Shown->Turn);
		Shown->Text = (S.ScaleAt(Shown->Turn) == Sight::Gun
			? FString::Printf(TEXT("8.8 cm: %.0f m   (Sprgr.: %.0f m)"), Range, S.Reach(Shot::HighExplosive, S.Drop(Shown->Turn)))
			: FString::Printf(TEXT("M.G.: %.0f m"), Range)) + TEXT("\n") + Below;
		return;
	}

	Shown->Text = Below;
	const FSeat& S = Seats[static_cast<int32>(Now)];
	Yaw -= 2.0 * MouseX;
	Yaw = S.Yaw[1] - S.Yaw[0] >= 360.0 ? FMath::UnwindDegrees(Yaw) : FMath::Clamp(Yaw, S.Yaw[0], S.Yaw[1]);
	Pitch = FMath::Clamp(Pitch + 2.0 * MouseY, S.Pitch[0], S.Pitch[1]);
	const FVector Aside(FMath::Cos(FMath::DegreesToRadians(Yaw)), FMath::Sin(FMath::DegreesToRadians(Yaw)), 0.0);
	// Forward < 0, for the driver: the head goes to the other side, so that he goes on looking through the visor.
	const double Nod = S.bBack ? FMath::Clamp(Pitch, -S.Slit[1], S.Slit[1]) : Pitch;
	const double Part = Away(S);
	FVector Eye = FMath::Lerp(S.Pivot + Aside * S.Forward + FVector(0.0, 0.0, -S.Stoop * FMath::Tan(FMath::DegreesToRadians(Nod))), S.Back + Aside * S.BackForward, Part);
	if (Now == ETigerCrewView::Commander || Now == ETigerCrewView::Driver)
	{
		// The dark wall fills most of the picture; without a limit the land in the slit would burn out. With the head back the eyes get used to the dark.
		Cam->PostProcessSettings.bOverride_AutoExposureMinBrightness = true;
		Cam->PostProcessSettings.AutoExposureMinBrightness = static_cast<float>(FMath::Lerp(SlitExposure, S.bBack ? BackExposure : SlitExposure, Part));
	}
	if (Now == ETigerCrewView::Hatch)
	{
		// up through the hole when the lid is out of the way
		const FVector Low = Seats[static_cast<int32>(ETigerCrewView::Commander)].Pivot;
		Eye = FMath::Lerp(Low, Eye, FMath::SmoothStep(0.55, 1.0, Open));
	}
	const FQuat Frame = S.bTurret ? Traverse : FQuat::Identity;
	const FVector Pivot = S.bTurret ? Axis : FVector::ZeroVector;
	const FQuat Look = Frame * FQuat(FVector::UpVector, -FMath::DegreesToRadians(Yaw)) * FQuat(FVector(0, 1, 0), -FMath::DegreesToRadians(Pitch));
	Cam->SetWorldLocationAndRotation(Gun.Vehicle.TransformPosition(ToUE(Pivot) + Frame.RotateVector(ToUE(Eye - Pivot))), Gun.Vehicle.GetRotation() * Look);
	Cam->SetFieldOfView(static_cast<float>(Wide));
	for (int32 K = 0; K < Lamps.Num(); ++K)
	{
		if (Lamps[K].IsValid())
		{
			const bool bTurret = K < Lamps.Num() - 1;
			Lamps[K]->SetWorldLocation(Gun.Vehicle.TransformPosition(bTurret ? ToUE(Axis) + Traverse.RotateVector(ToUE(LampPlaces[K] - Axis)) : ToUE(LampPlaces[K])));
		}
	}
}

void FTigerCrew::LookTo(double Left, double Up)
{
	Yaw = Left;
	Pitch = Up;                                     // Move() keeps them in the limits
}

double FTigerCrew::Away(const FSeat& Seat) const
{
	const double Over = FMath::Max(FMath::Abs(Yaw) - Seat.Slit[0], FMath::Abs(Pitch) - Seat.Slit[1]);
	return Seat.bBack ? FMath::SmoothStep(0.0, 15.0, Over) : 0.0;
}

void FTigerCrew::Clip(FMinimalViewInfo& Info) const
{
	if (Now != ETigerCrewView::None)
	{
		Info.PerspectiveNearClipPlane = static_cast<float>(Now == ETigerCrewView::Sight ? ClipSight : ClipNear);
	}
}

void FTigerCrew::Click(int32 Clicks)
{
	SetRange(Scale, FMath::RoundToDouble(Ranges[Scale] / 50.0 + Clicks) * 50.0);
}

void FTigerCrew::SetRange(Sight::EScale InScale, double Range)
{
	if (Shown)
	{
		Scale = InScale;
		Ranges[Scale] = FMath::Clamp(Range, 0.0, Shown->Optic.LastRange(Scale));
	}
}

void FTigerCrew::NextScale()
{
	Scale = Scale == Sight::Gun ? Sight::MachineGun : Sight::Gun;
}

TArray<double> FTigerCrew::State() const
{
	if (!Shown || !Camera.IsValid())
	{
		return {};
	}
	const double Down = Shown->Optic.Drop(Shown->Turn);
	const FVector Eye = Camera->GetComponentLocation();
	const FVector Over = Camera->GetComponentQuat().RotateVector(FVector(1.0, 0.0, -FMath::Tan(Down / Sight::MilPerRad)).GetSafeNormal());
	return {static_cast<double>(Now), static_cast<double>(Shown->Optic.ScaleAt(Shown->Turn)), Shown->Optic.RangeAt(Shown->Turn), Down,
		Eye.X, Eye.Y, Eye.Z, Over.X, Over.Y, Over.Z};
}
