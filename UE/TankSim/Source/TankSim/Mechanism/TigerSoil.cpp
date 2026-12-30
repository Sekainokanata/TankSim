#include "TigerSoil.h"

#include "Components/StaticMeshComponent.h"
#include "Engine/TextureRenderTarget2D.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/Actor.h"
#include "Kismet/KismetRenderingLibrary.h"
#include "Materials/MaterialInterface.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "ProceduralMeshComponent.h"
#include "RHICommandList.h"
#include "RenderingThread.h"
#include "TextureResource.h"

namespace
{
	constexpr int32 Cells = TigerDrive::FRuts::Cells;
	constexpr double Grid = TigerDrive::FRuts::Grid;
	constexpr double Far = 2500.0;                    // m, half the size of the floor
	constexpr int32 PerFrame = 8;                     // tiles

	/** What the material reads: red soft, green pressed, blue hard. */
	FLinearColor Tint(int32 Kind, double Depth)
	{
		return FLinearColor(Kind == 2 ? 1.f : 0.f, static_cast<float>(FMath::Clamp(Depth / 0.12, 0.0, 1.0)), Kind == 0 ? 1.f : 0.f);
	}

	// ---- on land
	constexpr int32 Metres = 4;                       // side of a tile
	constexpr int32 PerMetre = Cells / Metres;
	static_assert(Metres * PerMetre == Cells && PerMetre * Grid == 1.0);
	constexpr int32 PressedPerTile = 8;               // points of RT_Pressed along a tile: 0.5 m
	constexpr int32 Around = 3;                       // cells round a point that push soil up there

	/** Write a square of bytes into a render target of one channel. */
	void Put(UTextureRenderTarget2D* Target, int32 X, int32 Y, int32 Side, TArray<uint8> Bytes)
	{
		FTextureRenderTargetResource* Resource = Target ? Target->GameThread_GetRenderTargetResource() : nullptr;
		if (!Resource || X < 0 || Y < 0 || X + Side > Target->SizeX || Y + Side > Target->SizeY)
		{
			return;
		}
		ENQUEUE_RENDER_COMMAND(TigerSoilPut)([Resource, X, Y, Side, Bytes = MoveTemp(Bytes)](FRHICommandListImmediate& RHICmdList)
		{
			FRHITexture* Texture = Resource->GetRenderTargetTexture();
			if (!Texture)
			{
				return;
			}
			RHICmdList.Transition(FRHITransitionInfo(Texture, ERHIAccess::Unknown, ERHIAccess::CopyDest));
			RHICmdList.UpdateTexture2D(Texture, 0, FUpdateTextureRegion2D(X, Y, 0, 0, Side, Side), Side, Bytes.GetData());
			RHICmdList.Transition(FRHITransitionInfo(Texture, ERHIAccess::CopyDest, ERHIAccess::SRVMask));
		});
	}
}

FTigerSoil::FTigerSoil(const UWorld& World)
{
	for (TActorIterator<AActor> It(&World); It; ++It)
	{
		const bool bSoft = It->ActorHasTag(TEXT("SoilSoft"));
		if (bSoft || It->ActorHasTag(TEXT("SoilHard")))
		{
			const FBox Box = It->GetComponentsBoundingBox(true);
			Areas.Add({FMath::RoundToInt32(Box.Min.X / 100.0 / Size), FMath::RoundToInt32(Box.Max.X / 100.0 / Size),
				FMath::RoundToInt32(-Box.Max.Y / 100.0 / Size), FMath::RoundToInt32(-Box.Min.Y / 100.0 / Size), bSoft ? 2 : 0});
		}
		else if (It->ActorHasTag(TEXT("SoilLand")))
		{
			const FString Name = It->Tags.Num() > 1 ? It->Tags[1].ToString() : FString();       // the label is lost in a packaged game
			const FString Path = FPaths::Combine(FPaths::ProjectContentDir(), TEXT("TankSim/Terrain"), Name + TEXT("_soil.r8"));
			if (FFileHelper::LoadFileToArray(LandKinds, *Path))
			{
				LandHalf = FMath::RoundToInt32(FMath::Sqrt(static_cast<double>(LandKinds.Num()))) / 2;
			}
			if (4 * LandHalf * LandHalf != LandKinds.Num() || LandHalf % Metres != 0)
			{
				UE_LOG(LogTemp, Error, TEXT("TigerSoil: cannot use %s, the land is hard"), *Path);
				LandKinds.Reset();
				LandHalf = 0;
				continue;
			}
			Floor = *It;
			TileMask = LoadObject<UTextureRenderTarget2D>(nullptr, TEXT("/Game/TankSim/Terrain/RT_Tiles.RT_Tiles"));
			Pressed = LoadObject<UTextureRenderTarget2D>(nullptr, TEXT("/Game/TankSim/Terrain/RT_Pressed.RT_Pressed"));
		}
		else if (!OnLand() && It->ActorHasTag(TEXT("SoilFirm")))
		{
			Floor = *It;
			FloorZ = It->GetComponentsBoundingBox(true).Max.Z / 100.0;
		}
	}
}

int32 FTigerSoil::KindOfTile(int32 I, int32 J) const
{
	for (const FArea& A : Areas)
	{
		if (I >= A.I0 && I < A.I1 && J >= A.J0 && J < A.J1)
		{
			return A.Kind;
		}
	}
	return 1;
}

int32 FTigerSoil::KindOnLand(double X, double Y) const
{
	const int32 Column = FMath::FloorToInt32(X + LandHalf), Row = FMath::FloorToInt32(LandHalf - Y);
	const bool bIn = Column >= 0 && Column < 2 * LandHalf && Row >= 0 && Row < 2 * LandHalf;
	return bIn ? LandKinds[Row * 2 * LandHalf + Column] : 0;
}

int32 FTigerSoil::Kind(const AActor* Actor, double X, double Y) const
{
	if (OnLand())
	{
		return Actor && Actor == Floor.Get() ? KindOnLand(X, Y) : 0;
	}
	return Actor && Actor == Floor.Get() ? KindOfTile(FMath::FloorToInt32(X / Size), FMath::FloorToInt32(Y / Size)) : 0;
}

UProceduralMeshComponent* FTigerSoil::NewMesh()
{
	UProceduralMeshComponent* Mesh = NewObject<UProceduralMeshComponent>(Owner.Get(), NAME_None, RF_Transient);
	Mesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	Mesh->SetCastShadow(false);
	Mesh->RegisterComponent();
	return Mesh;
}

void FTigerSoil::Begin(AActor& InOwner, UMaterialInterface* InMaterial)
{
	End();
	if (OnLand())
	{
		if (Floor.IsValid() && InMaterial)
		{
			Owner = &InOwner;
			Material = InMaterial;
			for (const TWeakObjectPtr<UTextureRenderTarget2D>& Target : {TileMask, Pressed})
			{
				if (Target.IsValid())
				{
					UKismetRenderingLibrary::ClearRenderTarget2D(&InOwner, Target.Get(), FLinearColor::Black);
				}
			}
		}
		return;
	}
	UStaticMeshComponent* From = Floor.IsValid() ? Floor->FindComponentByClass<UStaticMeshComponent>() : nullptr;
	if (!From || !InMaterial)
	{
		return;
	}
	Owner = &InOwner;
	Material = InMaterial;
	UStaticMeshComponent* Copy = NewObject<UStaticMeshComponent>(&InOwner, NAME_None, RF_Transient);
	Copy->SetStaticMesh(From->GetStaticMesh());
	Copy->SetMaterial(0, From->GetMaterial(0));
	Copy->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	Copy->SetCastShadow(false);
	Copy->RegisterComponent();
	FTransform Place = From->GetComponentTransform();
	Place.AddToTranslation(FVector(0, 0, -60.0));
	Copy->SetWorldTransform(Place);
	Below = Copy;
	From->SetVisibility(false);
	Sheet = NewMesh();
	DrawSheet();
}

void FTigerSoil::End()
{
	if (OnLand() && Owner.IsValid())
	{
		for (const TWeakObjectPtr<UTextureRenderTarget2D>& Target : {TileMask, Pressed})
		{
			if (Target.IsValid())
			{
				UKismetRenderingLibrary::ClearRenderTarget2D(Owner.Get(), Target.Get(), FLinearColor::Black);
			}
		}
		Owner.Reset();
	}
	for (const TWeakObjectPtr<UProceduralMeshComponent>& Tile : Tiles)
	{
		if (Tile.IsValid())
		{
			Tile->DestroyComponent();
		}
	}
	Tiles.Reset();
	Places.Reset();
	Stale.Reset();
	if (Sheet.IsValid())
	{
		Sheet->DestroyComponent();
	}
	if (Below.IsValid())
	{
		Below->DestroyComponent();
		if (UStaticMeshComponent* From = Floor.IsValid() ? Floor->FindComponentByClass<UStaticMeshComponent>() : nullptr)
		{
			From->SetVisibility(true);
		}
	}
	Sheet.Reset();
	Below.Reset();
}

void FTigerSoil::Update(TigerDrive::FRuts& Ruts)
{
	if (OnLand() ? !Owner.IsValid() : !Sheet.IsValid())
	{
		return;
	}
	bool bPlaces = false;
	for (int32 K = 0; K < Ruts.Num(); ++K)
	{
		TigerDrive::FRuts::FTile& Tile = Ruts.Tile(K);
		const FIntPoint At(Tile.I, Tile.J);
		if (K == Places.Num())
		{
			Places.Add(At);
			Stale.Add(true);
			Tiles.Add(NewMesh());
			bPlaces = true;
		}
		else if (Places[K] != At)
		{
			if (OnLand())
			{
				ShowTile(Places[K], false);
			}
			Places[K] = At;                           // the oldest one went to a new place
			bPlaces = true;
		}
		else if (!Tile.bChanged)
		{
			continue;
		}
		Tile.bChanged = false;
		// the last row of the tiles before it lies on this one
		for (int32 N = 0; N < Places.Num(); ++N)
		{
			const FIntPoint D = At - Places[N];
			Stale[N] = Stale[N] || (D.X >= 0 && D.X <= 1 && D.Y >= 0 && D.Y <= 1);
		}
	}
	for (int32 K = 0, Drawn = 0; K < Places.Num() && (bPlaces || Drawn < PerFrame); ++K)
	{
		Next = (Next + 1) % Places.Num();
		if (Stale[Next])
		{
			Stale[Next] = false;
			OnLand() ? DrawTileOnLand(Ruts, Next) : DrawTile(Ruts, Next);
			++Drawn;
		}
	}
	if (bPlaces && !OnLand())
	{
		DrawSheet();
	}
}

void FTigerSoil::DrawTile(const TigerDrive::FRuts& Ruts, int32 K)
{
	UProceduralMeshComponent* Mesh = Tiles[K].Get();
	if (!Mesh)
	{
		return;
	}
	constexpr int32 Row = Cells + 1;
	const int32 I0 = Places[K].X * Cells, J0 = Places[K].Y * Cells, Ground = KindOfTile(Places[K].X, Places[K].Y);
	// one more point all round for the slopes
	double Depth[Row + 2][Row + 2];
	for (int32 I = 0; I < Row + 2; ++I)
	{
		for (int32 J = 0; J < Row + 2; ++J)
		{
			Depth[I][J] = Ruts.PointDepth(I0 + I - 1, J0 + J - 1);
		}
	}
	TArray<FVector> Points, Normals;
	TArray<FLinearColor> Colors;
	TArray<FVector2D> UV;
	Points.Reserve(Row * Row);
	Normals.Reserve(Row * Row);
	Colors.Reserve(Row * Row);
	UV.Reserve(Row * Row);
	for (int32 I = 0; I < Row; ++I)
	{
		for (int32 J = 0; J < Row; ++J)
		{
			const double D = Depth[I + 1][J + 1];
			Points.Add(FVector(I * Grid, -J * Grid, -D) * 100.0);
			Normals.Add(FVector((Depth[I + 2][J + 1] - Depth[I][J + 1]) / (2 * Grid), -(Depth[I + 1][J + 2] - Depth[I + 1][J]) / (2 * Grid), 1.0).GetSafeNormal());
			Colors.Add(Tint(Ground, D));
			UV.Add(FVector2D(I * Grid, J * Grid));
		}
	}
	if (Mesh->GetNumSections() == 0)
	{
		TArray<int32> Triangles;
		Triangles.Reserve(6 * Cells * Cells);
		for (int32 I = 0; I < Cells; ++I)
		{
			for (int32 J = 0; J < Cells; ++J)
			{
				const int32 A = I * Row + J, B = A + Row;
				Triangles.Append({A, B, B + 1, A, B + 1, A + 1});
			}
		}
		Mesh->CreateMeshSection_LinearColor(0, Points, Triangles, Normals, UV, Colors, TArray<FProcMeshTangent>(), false);
		Mesh->SetMaterial(0, Material.Get());
	}
	else
	{
		Mesh->UpdateMeshSection_LinearColor(0, Points, Normals, UV, Colors, TArray<FProcMeshTangent>());
	}
	Mesh->SetWorldLocation(FVector(I0 * Grid, -J0 * Grid, FloorZ) * 100.0);
}

// ------------------------------------------------------------- on land ----

bool FTigerSoil::LandAt(double X, double Y, double& Z) const
{
	if (!OnLand())
	{
		return false;
	}
	Z = LandHeight(X, Y);
	return true;
}

double FTigerSoil::LandHeight(double X, double Y) const
{
	const UWorld* World = Owner.IsValid() ? Owner->GetWorld() : nullptr;
	const AActor* Land = Floor.Get();
	if (!World || !Land)
	{
		return 0.0;
	}
	// a hair inside at the border, where the landscape ends
	const double Limit = LandHalf - 0.001;
	const double Px = FMath::Clamp(X, -Limit, Limit), Py = FMath::Clamp(Y, -Limit, Limit);
	FHitResult Hit;
	const FVector Top(Px * 100.0, -Py * 100.0, 200000.0), Bottom(Px * 100.0, -Py * 100.0, -100000.0);
	// only the landscape: a stone that stands there does not lift the soil
	FCollisionQueryParams Query(SCENE_QUERY_STAT(TigerSoil), true);
	for (int32 Tries = 0; Tries < 8 && World->LineTraceSingleByObjectType(Hit, Top, Bottom, FCollisionObjectQueryParams(ECC_WorldStatic), Query); ++Tries)
	{
		if (Hit.GetActor() == Land)
		{
			return Hit.ImpactPoint.Z / 100.0;
		}
		Query.AddIgnoredComponent(Hit.GetComponent());
	}
	return 0.0;
}

void FTigerSoil::ShowTile(FIntPoint Place, bool bThere) const
{
	const int32 Column = Place.X + LandHalf / Metres, Row = LandHalf / Metres - 1 - Place.Y;
	Put(TileMask.Get(), Column, Row, 1, {static_cast<uint8>(bThere ? 255 : 0)});
}

void FTigerSoil::DrawTileOnLand(const TigerDrive::FRuts& Ruts, int32 K)
{
	UProceduralMeshComponent* Mesh = Tiles[K].Get();
	if (!Mesh)
	{
		return;
	}
	const int32 I0 = Places[K].X * Cells, J0 = Places[K].Y * Cells;
	const int32 X0 = Places[K].X * Metres, Y0 = Places[K].Y * Metres;

	// the points of the landscape, one more all round for the slopes there
	double High[Metres + 3][Metres + 3];
	for (int32 I = 0; I < Metres + 3; ++I)
	{
		for (int32 J = 0; J < Metres + 3; ++J)
		{
			High[I][J] = LandHeight(X0 + I - 1, Y0 + J - 1);
		}
	}
	const double Base = High[1][1];
	auto Slope = [&High](int32 I, int32 J, bool bX)       // at a point of the landscape
	{
		return bX ? (High[I + 2][J + 1] - High[I][J + 1]) / 2 : (High[I + 1][J + 2] - High[I + 1][J]) / 2;
	};

	constexpr int32 Row = Cells + 1, Wide = Row + 2 + 2 * Around;
	TArray<double> Depth, Shape;
	Depth.SetNumUninitialized(Wide * Wide);
	for (int32 I = 0; I < Wide; ++I)
	{
		for (int32 J = 0; J < Wide; ++J)
		{
			Depth[I * Wide + J] = Ruts.PointDepth(I0 + I - 1 - Around, J0 + J - 1 - Around);
		}
	}
	// down where a track has been; beside it the soil that had to go somewhere: about a fifth of the depth
	Shape.SetNumUninitialized((Row + 2) * (Row + 2));
	for (int32 I = 0; I < Row + 2; ++I)
	{
		for (int32 J = 0; J < Row + 2; ++J)
		{
			const double Here = Depth[(I + Around) * Wide + J + Around];
			double Up = 0.0;
			for (int32 A = -Around; A <= Around; ++A)
			{
				for (int32 B = -Around; B <= Around; ++B)
				{
					const double Away = FMath::Sqrt(static_cast<double>(A * A + B * B));
					Up = FMath::Max(Up, Depth[(I + Around + A) * Wide + J + Around + B] * (1.0 - Away / (Around + 0.5)));
				}
			}
			Shape[I * (Row + 2) + J] = Here > 0.002 ? -Here : 0.22 * Up;
		}
	}

	TArray<FVector> Points, Normals;
	TArray<FLinearColor> Colors;
	TArray<FVector2D> UV;
	const int32 Count = Row * Row + 4 * Row;
	Points.Reserve(Count);
	Normals.Reserve(Count);
	Colors.Reserve(Count);
	UV.Reserve(Count);
	auto Add = [&](int32 I, int32 J, double Lower)
	{
		const int32 A = FMath::Min(I / PerMetre, Metres - 1), B = FMath::Min(J / PerMetre, Metres - 1);
		const double U = I * Grid - A, V = J * Grid - B;
		const double H00 = High[A + 1][B + 1], H10 = High[A + 2][B + 1], H01 = High[A + 1][B + 2], H11 = High[A + 2][B + 2];
		// the two triangles of the landscape: its rows run south, so they part along the line from north-west to south-east
		const double H = U + V <= 1.0 ? H00 + U * (H10 - H00) + V * (H01 - H00) : H11 + (1 - U) * (H01 - H11) + (1 - V) * (H10 - H11);
		auto Mix = [&](bool bX)
		{
			return (1 - U) * ((1 - V) * Slope(A, B, bX) + V * Slope(A, B + 1, bX)) + U * ((1 - V) * Slope(A + 1, B, bX) + V * Slope(A + 1, B + 1, bX));
		};
		const int32 At = (I + 1) * (Row + 2) + J + 1;
		const double Gx = Mix(true) + (Shape[At + Row + 2] - Shape[At - Row - 2]) / (2 * Grid);
		const double Gy = Mix(false) + (Shape[At + 1] - Shape[At - 1]) / (2 * Grid);
		Points.Add(FVector(I * Grid, -J * Grid, H - Base + Shape[At] - Lower) * 100.0);
		Normals.Add(FVector(-Gx, Gy, 1.0).GetSafeNormal());
		Colors.Add(Tint(KindOnLand((I0 + I) * Grid, (J0 + J) * Grid), FMath::Max(0.0, -Shape[At])));
		UV.Add(FVector2D(I * Grid, J * Grid));
	};
	for (int32 I = 0; I < Row; ++I)
	{
		for (int32 J = 0; J < Row; ++J)
		{
			Add(I, J, 0.0);
		}
	}
	// a skirt, for far away the landscape is coarser than the tile and would leave slits
	for (int32 N = 0; N < Row; ++N) { Add(N, 0, 0.15); }
	for (int32 N = 0; N < Row; ++N) { Add(N, Cells, 0.15); }
	for (int32 N = 0; N < Row; ++N) { Add(0, N, 0.15); }
	for (int32 N = 0; N < Row; ++N) { Add(Cells, N, 0.15); }

	if (Mesh->GetNumSections() == 0)
	{
		TArray<int32> Triangles;
		Triangles.Reserve(6 * Cells * Cells + 48 * Cells);
		for (int32 I = 0; I < Cells; ++I)
		{
			for (int32 J = 0; J < Cells; ++J)
			{
				const int32 A = I * Row + J, B = A + Row;
				Triangles.Append({A, B, B + 1, A, B + 1, A + 1});
			}
		}
		for (int32 Edge = 0; Edge < 4; ++Edge)
		{
			for (int32 N = 0; N < Cells; ++N)
			{
				const int32 Up = Edge == 0 ? N * Row : Edge == 1 ? N * Row + Cells : Edge == 2 ? N : Cells * Row + N;
				const int32 Step = Edge < 2 ? Row : 1, Low = Row * Row + Edge * Row + N;
				Triangles.Append({Up, Up + Step, Low + 1, Up, Low + 1, Low});          // seen from both sides
				Triangles.Append({Up, Low + 1, Up + Step, Up, Low, Low + 1});
			}
		}
		Mesh->CreateMeshSection_LinearColor(0, Points, Triangles, Normals, UV, Colors, TArray<FProcMeshTangent>(), false);
		Mesh->SetMaterial(0, Material.Get());
	}
	else
	{
		Mesh->UpdateMeshSection_LinearColor(0, Points, Normals, UV, Colors, TArray<FProcMeshTangent>());
	}
	Mesh->SetWorldLocation(FVector(I0 * Grid, -J0 * Grid, Base) * 100.0);
	ShowTile(Places[K], true);

	// the plants: flat where a track was within the half metre
	TArray<uint8> Flat;
	Flat.SetNumZeroed(PressedPerTile * PressedPerTile);
	constexpr int32 Each = Cells / PressedPerTile;
	for (int32 I = 0; I < Cells; ++I)
	{
		for (int32 J = 0; J < Cells; ++J)
		{
			if (Depth[(I + 1 + Around) * Wide + J + 1 + Around] > 0.002)
			{
				uint8& Value = Flat[(PressedPerTile - 1 - J / Each) * PressedPerTile + I / Each];
				Value = static_cast<uint8>(FMath::Min(255, Value + 2 * 255 / (Each * Each)));      // full from half the points on
			}
		}
	}
	const int32 Column = (Places[K].X + LandHalf / Metres) * PressedPerTile, Line = (LandHalf / Metres - 1 - Places[K].Y) * PressedPerTile;
	Put(Pressed.Get(), Column, Line, PressedPerTile, MoveTemp(Flat));
}

/** The flat rest: rows of tiles as long strips between the tiles that are drawn finely. */
void FTigerSoil::DrawSheet()
{
	TArray<FVector> Points, Normals;
	TArray<FLinearColor> Colors;
	TArray<FVector2D> UV;
	TArray<int32> Triangles;
	auto Quad = [&](double X0, double X1, double Y0, double Y1, int32 Ground)
	{
		const int32 A = Points.Num();
		for (const FVector2D P : {FVector2D(X0, Y0), FVector2D(X1, Y0), FVector2D(X1, Y1), FVector2D(X0, Y1)})
		{
			Points.Add(FVector(P.X, -P.Y, 0) * 100.0);
			Normals.Add(FVector::UpVector);
			Colors.Add(Tint(Ground, 0.0));
			UV.Add(P);
		}
		Triangles.Append({A, A + 1, A + 2, A, A + 2, A + 3});
	};
	TMultiMap<int32, int32> Fine;                     // row -> column
	int32 J0 = 0, J1 = 1;
	for (const FIntPoint& P : Places)
	{
		Fine.Add(P.Y, P.X);
		J0 = FMath::Min(J0, P.Y);
		J1 = FMath::Max(J1, P.Y + 1);
	}
	for (const FArea& A : Areas)
	{
		J0 = FMath::Min(J0, A.J0);
		J1 = FMath::Max(J1, A.J1);
	}
	Quad(-Far, Far, -Far, J0 * Size, 1);
	Quad(-Far, Far, J1 * Size, Far, 1);
	for (int32 J = J0; J < J1; ++J)
	{
		TArray<int32> Holes;
		Fine.MultiFind(J, Holes);
		TArray<int32> Ends;                           // where something begins or stops
		for (const int32 I : Holes)
		{
			Ends.Add(I);
			Ends.Add(I + 1);
		}
		for (const FArea& A : Areas)
		{
			if (J >= A.J0 && J < A.J1)
			{
				Ends.Add(A.I0);
				Ends.Add(A.I1);
			}
		}
		Ends.Sort();
		double From = -Far;
		int32 Before = MIN_int32 / 2;
		for (const int32 E : Ends)
		{
			if (E != Before)
			{
				if (!Holes.Contains(E - 1))
				{
					Quad(From, E * Size, J * Size, (J + 1) * Size, KindOfTile(E - 1, J));
				}
				From = E * Size;
				Before = E;
			}
		}
		Quad(From, Far, J * Size, (J + 1) * Size, 1);
	}
	Sheet->ClearAllMeshSections();
	Sheet->CreateMeshSection_LinearColor(0, Points, Triangles, Normals, UV, Colors, TArray<FProcMeshTangent>(), false);
	Sheet->SetMaterial(0, Material.Get());
	Sheet->SetWorldLocation(FVector(0, 0, FloorZ * 100.0));
}
