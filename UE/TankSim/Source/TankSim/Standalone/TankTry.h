// What a frame costs in the game that runs by itself, and what each setting of the renderer saves (docs/standalone.md).
//
// -TankTry=<file> on the command line (packaged game, or UnrealEditor.exe TankSim.uproject <level> -game): the vehicle stands still, and the
// settings of the file are tried one after the other, each between two measurements without any. A line of the file:
//   <name> | <console variable> <value> ; <console variable> <value>
// Each measurement leaves a file of the CSV profiler, a picture and a line of JSON in the folder of -TankTryOut=<folder> (or Saved/Bench/try_<level>) as
// soon as it is done, so that what was measured stays when somebody needs the computer. Then the game closes. sim/standalone/parts.py reads the folder.

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "TankTry.generated.h"

UCLASS()
class UTankTry : public UTickableWorldSubsystem
{
	GENERATED_BODY()

public:
	virtual void OnWorldBeginPlay(UWorld& World) override;
	virtual void Tick(float DeltaTime) override;
	virtual TStatId GetStatId() const override;

protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;

private:
	struct FTry
	{
		FString Name;
		TArray<TPair<FString, FString>> Values;
	};
	enum class EStep { Off, Wait, Settle, Measure, Picture };

	void Begin();
	void Set(const FTry& Try);
	void Restore();
	void Write();

	TArray<FTry> Order;
	TArray<TPair<FString, FString>> Were;     // the values before, to put back
	TArray<FString> Unknown;                  // variables that this engine does not have
	FString Folder;
	EStep Step = EStep::Off;
	int32 Now = 0;
	double Began = 0, Since = 0, Before = 0;  // s
	TArray<double> Frames;                    // ms
	double Render = 0, Gpu = 0, Game = 0;     // ms, sums
};
