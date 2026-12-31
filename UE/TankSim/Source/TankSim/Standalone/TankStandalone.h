// What the game needs when it runs by itself, without the editor: keys to change the level and to leave, and
// a measurement of the frame rate that is the same each time.
//
// Packaged game: Esc leaves, F6 goes to the other level.
//
// -TankBench on the command line (packaged game, or UnrealEditor.exe TankSim.uproject <level> -game): the vehicle
// stands, then drives straight on at full throttle; the frame times go to Saved/Bench/<level>.json, or to the file
// of -TankBenchOut=<file>, and the game closes. Keys and mouse are not needed.

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "TankStandalone.generated.h"

UCLASS()
class UTankStandalone : public UTickableWorldSubsystem
{
	GENERATED_BODY()

public:
	virtual void OnWorldBeginPlay(UWorld& World) override;
	virtual void Tick(float DeltaTime) override;
	virtual TStatId GetStatId() const override;

protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;

private:
	struct FSample { double Start, Ms, Game, Render, Rhi, Gpu; };

	void Keys();
	void Bench();
	void Finish();

	bool bBench = false;
	int32 Now = INDEX_NONE;                   // part of the measurement
	double PartStart = 0, Before = 0;         // s
	TArray<TArray<FSample>> Frames;            // one list for each part
	TArray<double> FastestKmh;
};
