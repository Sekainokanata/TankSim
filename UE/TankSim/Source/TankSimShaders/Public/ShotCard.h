// A cloud of the shots on the graphics card: keeps its buffers and runs the passes of UE/TankSim/Shaders/ShotCloud.ush in the
// order that Shot::FCloudPlan (TankSim/Shots/CloudPlan.h) gives. Everything here is called by the game thread.

#pragma once

#include "CoreMinimal.h"

class FTexture;
struct FShotCardState;
using FShotCardPtr = TSharedPtr<FShotCardState, ESPMode::ThreadSafe>;

namespace ShotCard
{
	/** Of one cloud. */
	struct FStart
	{
		FIntVector Grid = FIntVector::ZeroValue;
		int32 Finer = 1;                          // small cubes of smoke and dust along one of the grid; the picture has them as well
		int32 AllCubes = 0, Sums = 0;             // size of the buffers for the pressure and for the sums
		TArray<FVector4f> Air;
		TArray<FVector2f> Matter;
		TArray<float> Heights;
		TArray<int32> Kinds, Loose;
	};
	struct FPass
	{
		int32 Kernel = 0;
		FIntVector Count = FIntVector::ZeroValue;
		FVector4f C[32];
	};
	struct FSums
	{
		int32 Mark = 0;
		float Numbers[16] = {};
	};

	/** False: no shaders here, the processor has to do it. */
	TANKSIMSHADERS_API bool Works();
	TANKSIMSHADERS_API FShotCardPtr Begin(FStart&& Start);
	/** Before the picture of this frame. Picture: a volume of Finer times the grid each way, 16 bit floats. The sums come back with this mark; 0: the passes made none. */
	TANKSIMSHADERS_API void Run(const FShotCardPtr& Card, TArray<FPass>&& Passes, int32 Mark, const FTexture* Picture);
	/** Sums that have come back, the oldest first. Ask in each frame until there are none. */
	TANKSIMSHADERS_API TArray<FSums> Hear(const FShotCardPtr& Card);
	TANKSIMSHADERS_API void End(FShotCardPtr& Card);
}
