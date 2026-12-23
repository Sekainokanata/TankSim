#include "TigerSoil.h"

#include "Components/StaticMeshComponent.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/Actor.h"
#include "Materials/MaterialInterface.h"
#include "ProceduralMeshComponent.h"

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
		else if (It->ActorHasTag(TEXT("SoilFirm")))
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

int32 FTigerSoil::Kind(const AActor* Actor, double X, double Y) const
{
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
	if (!Sheet.IsValid())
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
			DrawTile(Ruts, Next);
			++Drawn;
		}
	}
	if (bPlaces)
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
