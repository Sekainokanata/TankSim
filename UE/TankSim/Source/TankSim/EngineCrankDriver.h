// Drives the HL 230 crank mechanism at a given engine speed.
//
// The crank motion itself is the Level Sequence made from the CAD
// kinematics (cad/ue/ue_engine_sequence.py: one four-stroke cycle, 0..720
// deg). This actor integrates the crank angle from Rpm every tick and sets
// the sequence to that angle, so the speed can change continuously while
// playing. It also reports each cylinder's firing TDC, which the engine
// sound model will use.
//
// Speed: the Rpm property, or the console variable TankSim.EngineRpm
// (>= 0 overrides Rpm, -1 = off), e.g. "TankSim.EngineRpm 2000" during play.

#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "EngineCrankDriver.generated.h"

class ALevelSequenceActor;

DECLARE_DYNAMIC_MULTICAST_DELEGATE_TwoParams(FOnCylinderFired, int32, Cylinder, float, CycleAngleDeg);

UCLASS()
class TANKSIM_API AEngineCrankDriver : public AActor
{
	GENERATED_BODY()

public:
	AEngineCrankDriver();

	/** Crankshaft speed (rpm). HL 230: idle 800-1,000, governed 2,500 (D 656/23), 3,000 never to be exceeded (D 656/27). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Engine", meta = (ClampMin = "0", ClampMax = "3500"))
	float Rpm = 800.f;

	/** The LevelSequenceActor playing Seq_CrankCycle. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Engine")
	TObjectPtr<ALevelSequenceActor> CrankSequenceActor;

	/** Crank speed the sequence represents at play rate 1 (ue_engine_sequence.py BASE_RPM). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Engine")
	float SequenceBaseRpm = 30.f;

	/** Crank angle within the four-stroke cycle, 0..720 deg (0 = crankpin 1 straight up). */
	UPROPERTY(VisibleInstanceOnly, BlueprintReadOnly, Category = "Engine")
	float CycleAngleDeg = 0.f;

	/** Firing TDC of cylinders 1..12 in the cycle (deg). Firing order 1-8-5-10-3-7-6-11-2-9-4-12, 60 deg apart, cylinder 1 at 30 deg (cad/out/engine/anim_engine.json firing_deg). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Engine")
	TArray<float> FiringAngleDeg;

	/** Called once for each cylinder whose firing TDC was passed this tick, in order. */
	UPROPERTY(BlueprintAssignable, Category = "Engine")
	FOnCylinderFired OnCylinderFired;

	/** Print speed, angle and firings per second on screen and in the log. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Engine")
	bool bShowDebug = true;

	/** Angle since the last firing TDC of this cylinder (1..12), 0..720 deg. */
	UFUNCTION(BlueprintCallable, Category = "Engine")
	float GetCylinderPhaseDeg(int32 Cylinder) const;

	/** Speed actually in use (the console variable wins when set). */
	UFUNCTION(BlueprintCallable, Category = "Engine")
	float GetEffectiveRpm() const;

	virtual void Tick(float DeltaSeconds) override;

protected:
	virtual void BeginPlay() override;

private:
	void ApplyToSequence();

	double Angle = 0.0;          // unwrapped crank angle since BeginPlay (deg)
	float StatTime = 0.f;
	int32 StatFirings = 0;
	int32 FiringsLastSecond = 0;
};
