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
	constexpr double Filled = 0.48;               // radius of the field of the TZF 9b, part of the height of the screen
	constexpr double PlateSpeed = 240.0;          // deg/s that the range plate turns at most

	FVector ToUE(const FVector& M) { return FVector(M.X, -M.Y, M.Z) * 100.0; }

	FVector2f To2(double X, double Y) { return FVector2f(static_cast<float>(X), static_cast<float>(Y)); }

	/** Half of the field of the sight against its distance. */
	double Slope(const Sight::FPicture& S) { return FMath::Tan(S.Radius() / Sight::MilPerRad); }

	/** Radius of the field, part of the height of the screen. Things look larger in the one sight than in the other by their magnifications. */
	double Part(const Sight::FPicture& S, const Sight::FSight& Large) { return Filled * S.Power() * Slope(S) / (Large.Power() * Slope(Large)); }
}

/** The two plates of the sight, the light that the stepped hole lets through, and the dark around; or the lines of the KZF 2. */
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
		if (!State || (!State->bPicture && !State->bWindow) || !Handle.IsValid())
		{
			return Layer;
		}
		const FSlateShaderResourceProxy* Proxy = Handle.GetResourceProxy();
		FMesh Mesh;
		Mesh.Transform = Geometry.GetAccumulatedRenderTransform();
		Mesh.White = Proxy ? Proxy->StartUV + Proxy->SizeUV * 0.5f : FVector2f::ZeroVector;
		const FVector2f Size(Geometry.GetLocalSize());
		Mesh.Middle = Size * 0.5f;
		if (State->bWindow)
		{
			const double Focal = 0.5 * Size.Y / State->Upright;
			for (int32 R = 0; R < 3; ++R)                 // in the clear, in the dark, beyond the screen
			{
				const double Out01 = R == 0 ? -State->Blur : State->Blur;
				const FVector2f At = R == 2 ? Size : To2(Focal * (State->Window[0] + Out01), Focal * (State->Window[1] + Out01));
				const int32 First = Mesh.Verts.Num();
				for (const FVector2f& Side : {FVector2f(-1, -1), FVector2f(1, -1), FVector2f(1, 1), FVector2f(-1, 1)}) { Mesh.Add(Mesh.Middle + At * Side, R == 0 ? 0.0 : 1.0); }
				for (int32 K = 0; K < 4 && R > 0; ++K) { Mesh.Quad(First - 4 + K, First - 4 + (K + 1) % 4, First + (K + 1) % 4, First + K); }
			}
			FSlateDrawElement::MakeCustomVerts(Out, Layer, Handle, Mesh.Verts, Mesh.Indices, nullptr, 0, 0);
			return Layer + 1;
		}
		const Sight::FSight& Large = State->Optic;
		const Sight::FPicture& S = State->bBall ? static_cast<const Sight::FPicture&>(State->Ball) : Large;
		const double Edge = Part(S, Large) * Size.Y;
		Mesh.Focal = Edge / Slope(S);
		Mesh.Point = 1.0 / FMath::Max(Geometry.Scale, 0.01f);

		// light, then the dark around
		constexpr int32 Around = 128;
		constexpr int32 Rings = 24;
		int32 Before = INDEX_NONE;
		for (int32 R = 0; R <= Rings + 2; ++R)
		{
			const double Out01 = FMath::Min(static_cast<double>(R) / Rings, 1.0);
			const double Radius = R <= Rings ? Out01 * Edge : R == Rings + 1 ? Edge + 1.5 * Mesh.Point : Size.Size();
			const double Dark = R <= Rings ? 1.0 - FMath::Pow(S.Light(Out01 * S.Radius()), 1.0 / 2.2) : 1.0;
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

		const double Width = S.Stroke;
		if (State->bBall)
		{
			const double Right = State->Ball.Right, Low = State->Ball.Down;
			for (const Sight::FStroke& P : S.Spikes)
			{
				// from edge to edge of the round field
				Mesh.Draw(P, Width, [&](const Sight::FPoint& Q)
				{
					const double Y = FMath::Max(Q.Y - Low, -S.Radius()), Wide = FMath::Sqrt(FMath::Max(S.Radius() * S.Radius() - Y * Y, 0.0));
					return Sight::FPoint{FMath::Clamp(Q.X + Right, -Wide - 0.5 * Width, Wide + 0.5 * Width), Y};
				});
			}
			FSlateDrawElement::MakeCustomVerts(Out, Layer, Handle, Mesh.Verts, Mesh.Indices, nullptr, 0, 0);
			return Layer + 1;
		}
		const double C = FMath::Cos(FMath::DegreesToRadians(State->Turn)), N = FMath::Sin(FMath::DegreesToRadians(State->Turn));
		const double Down = Large.Drop(State->Turn);
		for (const Sight::FStroke& P : Large.Plate)
		{
			Mesh.Draw(P, Width, [&](const Sight::FPoint& Q) { return Sight::FPoint{Q.X * C - Q.Y * N, Q.X * N + Q.Y * C}; });
		}
		for (const Sight::FStroke& P : S.Spikes)
		{
			Mesh.Draw(P, Width, [&](const Sight::FPoint& Q) { return Sight::FPoint{Q.X, FMath::Max(Q.Y - Down, -S.Radius())}; });
		}
		for (const Sight::FStroke& P : Large.Pointer)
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
	bool bGood = Fresh->Optic.Init(V, Shots) && Fresh->Ball.Init(V, Fresh->Optic) && Hands.Init(V);
	bGood = bGood && V.Has("ball.at", 3) && V.Has("ball.pupil", 1) && V.Has("ball.fastest", 1) && V.Has("ball.exposure", 1) && V.Has("radio.lamp_at", 3);
	bGood = bGood && V.Has("sight.objective", 3) && V.Has("sight.hole_front", 4) && V.Has("sight.hole_rear", 1) && V.Has("sight.glare", 1);
	bGood = bGood && V.Has("view.wide", 1) && V.Has("view.near", 1) && V.Has("view.hatch_time", 1) && V.Has("driver.lamp_at", 3) && V.Has("driver.slit", 2) && V.Has("driver.back", 3) && V.Has("driver.back_forward", 1) && V.Has("driver.back_exposure", 1)
		&& V.Has("periscope.window", 2) && V.Has("periscope.blur", 1) && V.Has("periscope.wide", 1)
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
		for (const char* Name : {"driver.lamp_at", "radio.lamp_at"})
		{
			const std::vector<double>& D = V.List(Name);
			LampPlaces.Add(FVector(D[0], D[1], D[2]));
		}
		for (int32 K = 0; K < 2; ++K)
		{
			Seats[static_cast<int32>(ETigerCrewView::Driver)].Lamps[K] = 4 + K;
			Seats[static_cast<int32>(ETigerCrewView::Radio)].Lamps[K] = 5 + K;
		}
		const std::vector<double>&At = V.List("ball.at"), &Lens = V.List("ball.objective");
		Ball = FVector(At[0], At[1], At[2]);
		BallObjective = FVector(Lens[0], Lens[1], Lens[2]);
		BallPupil = V.One("ball.pupil");
		BallExposure = V.One("ball.exposure");
		Shoulder.Limit(V.One("ball.fastest"), V.One("ball.fastest"));
		FSeat& Driver = Seats[static_cast<int32>(ETigerCrewView::Driver)];
		const std::vector<double>& B = V.List("driver.back");
		Driver.bBack = true;
		Driver.Back = FVector(B[0], B[1], B[2]);
		Driver.BackForward = V.One("driver.back_forward");
		for (size_t K = 0; K < 2; ++K) { Fresh->Window[K] = V.List("periscope.window")[K]; }
		Fresh->Blur = V.One("periscope.blur");
		Fresh->Upright = FMath::Tan(FMath::DegreesToRadians(0.5 * V.One("periscope.wide"))) * 9.0 / 16.0;
		for (size_t K = 0; K < 2; ++K) { Driver.Slit[K] = V.List("driver.slit")[K]; }
	}
	static const char* const Names[] = {"", "", "gunner", "commander", "hatch", "loader", "driver", "", "radio", "periscope"};
	for (int32 K = static_cast<int32>(ETigerCrewView::Gunner); K < static_cast<int32>(ETigerCrewView::Count) && bGood; ++K)
	{
		if (!*Names[K])                               // a sight, not a seat
		{
			continue;
		}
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
	Shoulder.Stop();
	const bool bSight = To == ETigerCrewView::Sight || To == ETigerCrewView::HullSight;

	FPostProcessSettings Look;
	if (bSight)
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
	if (To == ETigerCrewView::HullSight)
	{
		// the dark ball around the lens lies in the picture too, behind the black; the land shall not burn out for it
		Look.bOverride_AutoExposureMinBrightness = true;
		Look.AutoExposureMinBrightness = static_cast<float>(BallExposure);
	}
	if (To != ETigerCrewView::None && !bSight)
	{
		// eyes get used to the yellow light of the lamps, as far as they see nothing else
		Look.bOverride_WhiteTemp = true;
		Look.WhiteTemp = static_cast<float>(S.White);
	}
	Cam->PostProcessSettings = Look;
	// A sight is scaled to the screen (Through) and needs the angle across as given, on every shape of screen.
	// For the bare eye the engine keeps the angle upright (view.wide is the one across at 16:9), and a wider screen shows more at the sides.
	Cam->bOverrideAspectRatioAxisConstraint = bSight || To == ETigerCrewView::Periscope;
	Cam->AspectRatioAxisConstraint = AspectRatio_MaintainXFOV;
	if (To == ETigerCrewView::None)
	{
		Cam->SetFieldOfView(OutsideFov);
	}
	Light(To);
	Shown->bPicture = bSight;
	Shown->bBall = To == ETigerCrewView::HullSight;
	Shown->bWindow = To == ETigerCrewView::Periscope;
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
			const bool bNear = K >= Seat.Lamps[0] && K < Seat.Lamps[1];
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

FVector2D FTigerCrew::TurnHullGun(double Dt)
{
	if (Now != ETigerCrewView::HullSight)
	{
		return FVector2D::ZeroVector;
	}
	Shoulder.Step(Dt);
	return FVector2D(Shoulder.Rate[0], Shoulder.Rate[1]);
}

void FTigerCrew::Through(const Sight::FPicture& Sight, const FTigerGunPose& Gun, const FVector& Eye, const FQuat& Aim, double Lens)
{
	UCameraComponent* Cam = Camera.Get();
	const FVector2D Size = Screen();
	Cam->SetWorldLocationAndRotation(Gun.Vehicle.TransformPosition(Eye), Gun.Vehicle.GetRotation() * Aim);
	const double Half = 0.5 * Size.X / Size.Y * Slope(Sight) / Part(Sight, Shown->Optic);       // tangent, to the side of the screen
	Cam->SetFieldOfView(static_cast<float>(FMath::RadiansToDegrees(2.0 * FMath::Atan(Half))));
	// the opening of the front lens
	Cam->PostProcessSettings.DepthOfFieldFstop = static_cast<float>(0.024576 / (2.0 * Half) / (2.0 * Lens));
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
	if (Now == ETigerCrewView::Sight)
	{
		Hands.Want(-0.12 * MouseX, 0.12 * MouseY);
		const FQuat Aim = Traverse * FQuat(FVector(0, 1, 0), -Gun.Elevation);
		const FVector Eye = ToUE(Axis) + Traverse.RotateVector(ToUE(Gun.Trunnion - Axis)) + Aim.RotateVector(ToUE(Objective));
		Through(Shown->Optic, Gun, Eye, Aim, Pupil);

		const Sight::FSight& S = Shown->Optic;
		const double Range = S.RangeAt(Shown->Turn);
		Shown->Text = (S.ScaleAt(Shown->Turn) == Sight::Gun
			? FString::Printf(TEXT("8.8 cm: %.0f m   (Sprgr.: %.0f m)"), Range, S.Reach(Shot::HighExplosive, S.Drop(Shown->Turn)))
			: FString::Printf(TEXT("M.G.: %.0f m"), Range)) + TEXT("\n") + Below;
		return;
	}

	if (Now == ETigerCrewView::HullSight)
	{
		Shoulder.Want(-0.12 * MouseX, 0.12 * MouseY);
		const FQuat Aim = FQuat(FVector::UpVector, -Gun.HullYaw) * FQuat(FVector(0, 1, 0), -Gun.HullPitch);
		Through(Shown->Ball, Gun, ToUE(Ball) + Aim.RotateVector(ToUE(BallObjective)), Aim, BallPupil);
		Shown->Text = FString::Printf(TEXT("M.G. in the hull: sight set for %.0f m   %.1f deg to the left, %.1f up\n"), Shown->Ball.Zero,
			FMath::RadiansToDegrees(Gun.HullYaw), FMath::RadiansToDegrees(Gun.HullPitch)) + Below;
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
	const double Gone = Away(S);
	FVector Eye = FMath::Lerp(S.Pivot + Aside * S.Forward + FVector(0.0, 0.0, -S.Stoop * FMath::Tan(FMath::DegreesToRadians(Nod))), S.Back + Aside * S.BackForward, Gone);
	if (Now == ETigerCrewView::Commander || Now == ETigerCrewView::Driver || Now == ETigerCrewView::Radio)
	{
		// The dark wall fills most of the picture; without a limit the land in the slit would burn out. With the head back the eyes get used to the dark.
		Cam->PostProcessSettings.bOverride_AutoExposureMinBrightness = true;
		Cam->PostProcessSettings.AutoExposureMinBrightness = static_cast<float>(Now == ETigerCrewView::Radio ? BackExposure : FMath::Lerp(SlitExposure, S.bBack ? BackExposure : SlitExposure, Gone));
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
	if (Now == ETigerCrewView::Periscope)
	{
		const FVector2D Size = Screen();
		Cam->SetFieldOfView(static_cast<float>(FMath::RadiansToDegrees(2.0 * FMath::Atan(Shown->Upright * Size.X / Size.Y))));
		Shown->Text = FString::Printf(TEXT("Periscope in the driver's hatch: looks %.0f deg to the left\n"), Yaw) + Below;
	}
	else
	{
		Cam->SetFieldOfView(static_cast<float>(Wide));
	}
	for (int32 K = 0; K < Lamps.Num(); ++K)
	{
		if (Lamps[K].IsValid())
		{
			const bool bTurret = K < 4;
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
		Info.PerspectiveNearClipPlane = static_cast<float>(Now == ETigerCrewView::Sight ? ClipSight : Now == ETigerCrewView::HullSight ? 0.5 : ClipNear);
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
	const bool bBall = Now == ETigerCrewView::HullSight;
	const double Down = bBall ? Shown->Ball.Down : Shown->Optic.Drop(Shown->Turn), Right = bBall ? Shown->Ball.Right : 0.0;
	const FVector Eye = Camera->GetComponentLocation();
	const FVector Over = Camera->GetComponentQuat().RotateVector(FVector(1.0, FMath::Tan(Right / Sight::MilPerRad), -FMath::Tan(Down / Sight::MilPerRad)).GetSafeNormal());
	return {static_cast<double>(Now), bBall ? 1.0 : static_cast<double>(Shown->Optic.ScaleAt(Shown->Turn)), bBall ? Shown->Ball.Zero : Shown->Optic.RangeAt(Shown->Turn), Down,
		Eye.X, Eye.Y, Eye.Z, Over.X, Over.Y, Over.Z};
}
