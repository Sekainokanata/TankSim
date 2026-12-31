// Draws the ground that the tracks press down: fine tiles where TigerDrive::FRuts keeps a depth, flat
// strips everywhere else. While it runs, the floor of the level is only there for the traces.
//
// Kinds of ground come from the tags of the actors in the level: "SoilFirm" on the floor (a dry field);
// actors with "SoilSoft" (wet loam) and "SoilHard" (a road) are boxes that say where on the floor
// it is different, on whole tiles of 4 m. Everything without a tag is hard.
//
// "SoilLand" on a landscape (terrain/ue_land.py) takes the place of the floor: points every metre, on whole
// metres, and the kinds of ground of each square metre in Content/TankSim/Terrain/<label>_soil.r8. The fine
// tiles lie on its slopes. Two render targets beside that file tell the materials what the tracks have done:
// RT_Tiles (one point for each 4 m) where the landscape makes room for a fine tile, and RT_Pressed (0.5 m)
// where the plants lie flat.
//
// RT_Prints takes the prints of the links (TigerPrint.h): four bytes for each point of the tiles, 32 x 16 tiles of 41 x 41
// points. The second UV of a tile is its place there. The materials of the tiles read it (terrain/ue/print.hlsl).

#pragma once

#include "CoreMinimal.h"
#include "TigerDrive.h"

class UMaterialInterface;
class UProceduralMeshComponent;
class UStaticMeshComponent;
class UTextureRenderTarget2D;

class FTigerSoil
{
public:
	/** Looks for the tags in the level. */
	explicit FTigerSoil(const UWorld& World);

	/** 0 hard, 1 firm field, 2 soft; for a point (m, right-handed) on this actor. */
	int32 Kind(const AActor* Actor, double X, double Y) const;

	/** Height of the landscape (m, right-handed) without what stands on it. False where the level has none. */
	bool LandAt(double X, double Y, double& Z) const;

	/** Take the place of the floor, or of the land under the tiles, until End, which has to come before this goes. The parts drawn belong to Owner. */
	void Begin(AActor& Owner, UMaterialInterface* Material);
	void Update(TigerDrive::FRuts& Ruts);
	void End();

private:
	bool OnLand() const { return LandKinds.Num() > 0; }
	int32 KindOnLand(double X, double Y) const;
	double LandHeight(double X, double Y) const;      // m, by a trace
	void DrawTileOnLand(const TigerDrive::FRuts& Ruts, int32 K);
	void ShowTile(FIntPoint Place, bool bThere) const;
	/** The tile and what lies round it: height over the old ground (m) of its points and one more all round. Also sends its prints to RT_Prints. */
	void ShapeTile(const TigerDrive::FRuts& Ruts, int32 K, TArray<double>& Shape, TArray<float>& Heap) const;

	struct FArea { int32 I0, I1, J0, J1, Kind; };     // tiles, I1 and J1 not included
	static constexpr double Size = TigerDrive::FRuts::Cells * TigerDrive::FRuts::Grid;   // m

	int32 KindOfTile(int32 I, int32 J) const;
	void DrawTile(const TigerDrive::FRuts& Ruts, int32 K);
	void DrawSheet();
	UProceduralMeshComponent* NewMesh(bool bRays);

	TWeakObjectPtr<AActor> Floor;                     // or the landscape
	TArray<uint8> LandKinds;                          // rows from north to south; 0 hard, 1 firm, 2 soft
	int32 LandHalf = 0;                               // m
	TWeakObjectPtr<UTextureRenderTarget2D> TileMask, Pressed, Prints;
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
