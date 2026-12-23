// Draws the ground that the tracks press down: fine tiles where TigerDrive::FRuts keeps a depth, flat
// strips everywhere else. While it runs, the floor of the level is only there for the traces.
//
// Kinds of ground come from the tags of the actors in the level: "SoilFirm" on the floor (a dry field);
// actors with "SoilSoft" (wet loam) and "SoilHard" (a road) are boxes that say where on the floor
// it is different, on whole tiles of 4 m. Everything without a tag is hard.

#pragma once

#include "CoreMinimal.h"
#include "TigerDrive.h"

class UMaterialInterface;
class UProceduralMeshComponent;
class UStaticMeshComponent;

class FTigerSoil
{
public:
	/** Looks for the tags in the level. */
	explicit FTigerSoil(const UWorld& World);

	/** 0 hard, 1 firm field, 2 soft; for a point (m, right-handed) on this actor. */
	int32 Kind(const AActor* Actor, double X, double Y) const;

	/** Take the place of the floor until End, which has to come before this goes. The parts drawn belong to Owner. */
	void Begin(AActor& Owner, UMaterialInterface* Material);
	void Update(TigerDrive::FRuts& Ruts);
	void End();

private:
	struct FArea { int32 I0, I1, J0, J1, Kind; };     // tiles, I1 and J1 not included
	static constexpr double Size = TigerDrive::FRuts::Cells * TigerDrive::FRuts::Grid;   // m

	int32 KindOfTile(int32 I, int32 J) const;
	void DrawTile(const TigerDrive::FRuts& Ruts, int32 K);
	void DrawSheet();
	UProceduralMeshComponent* NewMesh();

	TWeakObjectPtr<AActor> Floor;
	TArray<FArea> Areas;
	double FloorZ = 0;                                // m
	TWeakObjectPtr<AActor> Owner;
	TWeakObjectPtr<UMaterialInterface> Material;
	TWeakObjectPtr<UProceduralMeshComponent> Sheet;
	TWeakObjectPtr<UStaticMeshComponent> Below;       // the floor again, lower, so that light still comes back from it
	TArray<TWeakObjectPtr<UProceduralMeshComponent>> Tiles;
	TArray<FIntPoint> Places;                         // of the tiles as drawn
	TArray<bool> Stale;
	int32 Next = 0;
};
