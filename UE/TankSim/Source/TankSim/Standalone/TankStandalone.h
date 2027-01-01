// What the game needs when it runs by itself, without the editor: keys to change the level and to leave, and
// a measurement of the frame rate that is the same each time.
//
// Packaged game: Esc leaves, F6 goes to the other level.
//
// -TankBench on the command line (packaged game, or UnrealEditor.exe TankSim.uproject <level> -game): the vehicle
// waits until all shaders are ready, stands, then drives straight on at full throttle; the frame times go to
// Saved/Bench/<level>.json, or to the file of -TankBenchOut=<file>, and the game closes. Keys and mouse are not needed.
// With -TankBenchPictures also a picture every 12 s, beside the file of -TankBenchOut.
// With -TankBenchParts also a file of the CSV profiler for the drive, <file>_drive.csv.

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
	void Prepared();
	void Bench();
	void Finish();

	double Began = 0, Changed = 0, Since = 0, Told = 0;     // s: the level, the number below, since it is not 0, the line in the log
	int32 Left = 0;                           // shaders that the driver still builds: only after the first start, and after a new driver
	bool bLeft = false;
	bool bBench = false;
	bool bPictures = false;
	bool bCapture = false;
	int32 Now = INDEX_NONE;                   // part of the measurement
	double PartStart = 0, Before = 0;         // s
	double Waited = 0;                        // s
	int32 LeftAtStart = 0;
	TArray<TArray<FSample>> Frames;            // one list for each part
	TArray<double> FastestKmh;
};
