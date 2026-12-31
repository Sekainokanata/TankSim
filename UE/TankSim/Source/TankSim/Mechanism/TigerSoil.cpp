#include "TigerSoil.h"
#include "TigerPrint.h"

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

	/** What the material reads: red soft, green pressed, blue hard, alpha depth over 0.3 m. */
	FLinearColor Tint(int32 Kind, double Depth, double Heap = 0.0)
	{
		// loose soil is as bare as pressed soil, but not as dark
		return FLinearColor(Kind == 2 ? 1.f : 0.f, static_cast<float>(FMath::Max(FMath::Clamp(Depth / 0.12, 0.0, 1.0), FMath::Clamp(Heap / 0.05, 0.0, 0.5))), Kind == 0 ? 1.f : 0.f, static_cast<float>(FMath::Clamp(Depth / 0.3, 0.0, 1.0)));
	}

	// ---- on land
	constexpr int32 Metres = 4;                       // side of a tile
	constexpr int32 PerMetre = Cells / Metres;
	static_assert(Metres * PerMetre == Cells && PerMetre * Grid == 1.0);
	constexpr int32 PressedPerTile = 8;               // points of RT_Pressed along a tile: 0.5 m
	constexpr int32 PrintTiles = 32;                  // tiles in a row of RT_Prints
	static_assert(TigerDrive::FRuts::Most % PrintTiles == 0);

	/** Write a square of bytes into a render target with so many bytes for each point. */
	void Put(UTextureRenderTarget2D* Target, int32 X, int32 Y, int32 Side, TArray<uint8> Bytes, int32 PerPoint = 1)
	{
		FTextureRenderTargetResource* Resource = Target ? Target->GameThread_GetRenderTargetResource() : nullptr;
		if (!Resource || X < 0 || Y < 0 || X + Side > Target->SizeX || Y + Side > Target->SizeY)
		{
			return;
		}
		ENQUEUE_RENDER_COMMAND(TigerSoilPut)([Resource, X, Y, Side, PerPoint, Bytes = MoveTemp(Bytes)](FRHICommandListImmediate& RHICmdList)
		{
			FRHITexture* Texture = Resource->GetRenderTargetTexture();
			if (!Texture)
			{
				return;
			}
			RHICmdList.Transition(FRHITransitionInfo(Texture, ERHIAccess::Unknown, ERHIAccess::CopyDest));
			RHICmdList.UpdateTexture2D(Texture, 0, FUpdateTextureRegion2D(X, Y, 0, 0, Side, Side), Side * PerPoint, Bytes.GetData());
			RHICmdList.Transition(FRHITransitionInfo(Texture, ERHIAccess::CopyDest, ERHIAccess::SRVMask));
		});
	}
}

FTigerSoil::FTigerSoil(const UWorld& World)
{
	Prints = LoadObject<UTextureRenderTarget2D>(nullptr, TEXT("/Game/TankSim/Terrain/RT_Prints.RT_Prints"));
	if (Prints.IsValid() && (Prints->SizeX != PrintTiles * (Cells + 1) || Prints->SizeY != TigerDrive::FRuts::Most / PrintTiles * (Cells + 1) || Prints->RenderTargetFormat != RTF_RGBA8))
	{
		UE_LOG(LogTemp, Error, TEXT("TigerSoil: RT_Prints has another size or format, no prints"));
		Prints.Reset();
	}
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

/** Rays: whether the light that comes back from surfaces (Lumen with hardware ray tracing) sees it. */
UProceduralMeshComponent* FTigerSoil::NewMesh(bool bRays)
{
	UProceduralMeshComponent* Mesh = NewObject<UProceduralMeshComponent>(Owner.Get(), NAME_None, RF_Transient);
	Mesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	Mesh->SetCastShadow(false);
	Mesh->SetVisibleInRayTracing(bRays);
	Mesh->RegisterComponent();
	return Mesh;
}

void FTigerSoil::Begin(AActor& InOwner, UMaterialInterface* InMaterial)
{
	End();
	if (Prints.IsValid())
	{
		UKismetRenderingLibrary::ClearRenderTarget2D(&InOwner, Prints.Get(), FLinearColor::Transparent);
	}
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
	Sheet = NewMesh(true);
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
		const bool bNew = K == Places.Num() || Places[K] != At;
		if (K == Places.Num())
		{
			Places.Add(At);
			Stale.Add(true);
			// Not for the rays: the engine throws out the ray tracing form of a tile that is far away and out of use, and stops the game for
			// more than a second to report that when the tile is needed again. The land or the floor below stays there for them.
			Tiles.Add(NewMesh(false));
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
		// the soil beside a rut lies on the tiles round it as well, and the last row of a tile is the first one of the next
		auto Reaches = [&](int32 D, int32 Axis)
		{
			return D == 0 || bNew || (D == 1 ? Tile.To[Axis] >= Cells - 1 - TigerPrint::Reach : D == -1 && Tile.From[Axis] <= TigerPrint::Reach + 1);
		};
		for (int32 N = 0; N < Places.Num(); ++N)
		{
			const FIntPoint D = Places[N] - At;
			Stale[N] = Stale[N] || (FMath::Abs(D.X) <= 1 && FMath::Abs(D.Y) <= 1 && Reaches(D.X, 0) && Reaches(D.Y, 1));
		}
		Tile.Drawn();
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

/** Kinds of ground, depths and prints from the ruts, the soil beside them (TigerPrint.h), and the way back to the flat ground where no tile follows. */
void FTigerSoil::ShapeTile(const TigerDrive::FRuts& Ruts, int32 K, TArray<double>& Shape, TArray<float>& Heap) const
{
	constexpr int32 Row = Cells + 1, Out = Row + 2, Wide = Out + 2 * TigerPrint::Reach;
	const int32 I0 = Places[K].X * Cells, J0 = Places[K].Y * Cells;
	TArray<double> Depth;
	TArray<uint8> Code, Kinds;
	Depth.SetNumUninitialized(Wide * Wide);
	Code.SetNumUninitialized(Wide * Wide);
	Kinds.SetNumUninitialized(Wide * Wide);
	for (int32 I = 0; I < Wide; ++I)
	{
		for (int32 J = 0; J < Wide; ++J)
		{
			const int32 A = I0 + I - 1 - TigerPrint::Reach, B = J0 + J - 1 - TigerPrint::Reach, At = I * Wide + J;
			const uint8* Print = Ruts.PointPrint(A, B);
			Depth[At] = Ruts.PointDepth(A, B);
			Code[At] = Print ? Print[3] : 0;
			Kinds[At] = Depth[At] > 0.0 ? static_cast<uint8>(OnLand() ? KindOnLand(A * Grid, B * Grid) : KindOfTile(FMath::FloorToInt32(A * Grid / Size), FMath::FloorToInt32(B * Grid / Size))) : 0;
		}
	}
	Shape.SetNumUninitialized(Out * Out);
	TigerPrint::Shape(Depth.GetData(), Code.GetData(), Kinds.GetData(), Wide, Shape.GetData());

	// the loose soil that a track pushed there in a turn
	Heap.SetNumZeroed(Out * Out);
	for (int32 I = 0; I < Out; ++I)
	{
		for (int32 J = 0; J < Out; ++J)
		{
			const int32 At = I * Out + J;
			if (Shape[At] >= 0.0)
			{
				Heap[At] = static_cast<float>(Ruts.PointHeap(I0 + I - 1, J0 + J - 1));
				Shape[At] += Heap[At];
			}
		}
	}

	bool bThere[3][3];
	for (int32 A = 0; A < 3; ++A)
	{
		for (int32 B = 0; B < 3; ++B)
		{
			bThere[A][B] = Ruts.Has(Places[K].X + A - 1, Places[K].Y + B - 1);
		}
	}
	for (int32 I = 0; I < Out; ++I)
	{
		for (int32 J = 0; J < Out; ++J)
		{
			double& Here = Shape[I * Out + J];
			if (Here <= 0.0)
			{
				continue;
			}
			double Nearest = 1.0;                             // m, to a place without a tile
			for (int32 A = 0; A < 3; ++A)
			{
				for (int32 B = 0; B < 3; ++B)
				{
					if (!bThere[A][B])
					{
						const int32 X = A == 0 ? I - 1 : A == 1 ? 0 : Row - I, Y = B == 0 ? J - 1 : B == 1 ? 0 : Row - J;
						Nearest = FMath::Min(Nearest, Grid * FMath::Sqrt(static_cast<double>(FMath::Square(FMath::Max(X, 0)) + FMath::Square(FMath::Max(Y, 0)))));
					}
				}
			}
			Here *= FMath::Min(1.0, Nearest / 0.5);
		}
	}

	if (Prints.IsValid())
	{
		TArray<uint8> Bytes;
		Bytes.SetNumZeroed(4 * Row * Row);
		for (int32 I = 0; I < Row; ++I)
		{
			for (int32 J = 0; J < Row; ++J)
			{
				if (const uint8* Print = Ruts.PointPrint(I0 + I, J0 + J))
				{
					uint8* To = &Bytes[4 * (J * Row + I)];      // RTF_RGBA8 lies in memory as blue, green, red, alpha
					To[0] = Print[2];
					To[1] = Print[1];
					To[2] = Print[0];
					To[3] = Print[3];
				}
			}
		}
		Put(Prints.Get(), (K % PrintTiles) * Row, (K / PrintTiles) * Row, Row, MoveTemp(Bytes), 4);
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
	TArray<double> Shape;
	TArray<float> Heap;
	ShapeTile(Ruts, K, Shape, Heap);
	TArray<FVector> Points, Normals;
	TArray<FLinearColor> Colors;
	TArray<FVector2D> UV, Slot;
	Slot.Init(FVector2D(K % PrintTiles, K / PrintTiles), Row * Row);
	Points.Reserve(Row * Row);
	Normals.Reserve(Row * Row);
	Colors.Reserve(Row * Row);
	UV.Reserve(Row * Row);
	for (int32 I = 0; I < Row; ++I)
	{
		for (int32 J = 0; J < Row; ++J)
		{
			const int32 At = (I + 1) * (Row + 2) + J + 1;
			Points.Add(FVector(I * Grid, -J * Grid, Shape[At]) * 100.0);
			Normals.Add(FVector(-(Shape[At + Row + 2] - Shape[At - Row - 2]) / (2 * Grid), (Shape[At + 1] - Shape[At - 1]) / (2 * Grid), 1.0).GetSafeNormal());
			Colors.Add(Tint(Ground, FMath::Max(0.0, -Shape[At]), Heap[At]));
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
		Mesh->CreateMeshSection_LinearColor(0, Points, Triangles, Normals, UV, Slot, TArray<FVector2D>(), TArray<FVector2D>(), Colors, TArray<FProcMeshTangent>(), false);
		Mesh->SetMaterial(0, Material.Get());
	}
	else
	{
		Mesh->UpdateMeshSection_LinearColor(0, Points, Normals, UV, Slot, TArray<FVector2D>(), TArray<FVector2D>(), Colors, TArray<FProcMeshTangent>());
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

	constexpr int32 Row = Cells + 1;
	TArray<double> Shape;
	TArray<float> Heap;
	ShapeTile(Ruts, K, Shape, Heap);

	TArray<FVector> Points, Normals;
	TArray<FLinearColor> Colors;
	TArray<FVector2D> UV, Slot;
	const int32 Count = Row * Row + 4 * Row;
	Slot.Init(FVector2D(K % PrintTiles, K / PrintTiles), Count);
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
		Colors.Add(Tint(KindOnLand((I0 + I) * Grid, (J0 + J) * Grid), FMath::Max(0.0, -Shape[At]), Heap[At]));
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
		Mesh->CreateMeshSection_LinearColor(0, Points, Triangles, Normals, UV, Slot, TArray<FVector2D>(), TArray<FVector2D>(), Colors, TArray<FProcMeshTangent>(), false);
		Mesh->SetMaterial(0, Material.Get());
	}
	else
	{
		Mesh->UpdateMeshSection_LinearColor(0, Points, Normals, UV, Slot, TArray<FVector2D>(), TArray<FVector2D>(), Colors, TArray<FProcMeshTangent>());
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
			const int32 At = (I + 1) * (Row + 2) + J + 1;
			if (Shape[At] < 0.0 || Heap[At] > 0.03f)      // or under the soil that was pushed there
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
	TArray<FVector2D> Slot;
	Slot.Init(FVector2D(-2.0, -2.0), Points.Num());      // no place in RT_Prints
	Sheet->CreateMeshSection_LinearColor(0, Points, Triangles, Normals, UV, Slot, TArray<FVector2D>(), TArray<FVector2D>(), Colors, TArray<FProcMeshTangent>(), false);
	Sheet->SetMaterial(0, Material.Get());
	Sheet->SetWorldLocation(FVector(0, 0, FloorZ * 100.0));
}
