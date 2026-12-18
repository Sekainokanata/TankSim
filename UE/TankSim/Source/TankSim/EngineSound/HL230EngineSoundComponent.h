// Procedural HL 230 exhaust sound driven by AEngineCrankDriver.
//
// The audio thread runs HL230Sound::FExhaustModel (the same model as
// sound/engine_sound.py): it integrates the crank angle itself, sample by sample,
// and every time a cylinder passes its firing TDC that cylinder's closed cycle is
// computed and its exhaust blowdown is sent through the pipes and muffler.
// The game thread keeps the audio crank locked to the crank driver:
//   - every OnCylinderFired notification: the notified cylinder's firing TDC and the
//     moment the driver passed it (phase reference); the notified cylinder and the
//     firings per second are compared with the audio model's (log and screen);
//   - every tick: the driver's speed (TankSim.EngineRpm / Rpm), load, and its crank
//     angle at the start of the frame.
// The audio side predicts the driver's angle on its own sample clock and removes the
// difference slowly (it jumps only when the difference exceeds 180 deg, e.g. at start).
// The sound therefore follows the picture with the audio output latency.
// Output: the pressure 1 m from the outlets (Pa) / UeFullScalePressure, mono;
// distance falloff and panning are left to UE (natural-sound falloff from 1 m).
//
// Intake (2026-12-18, tank_engine_v1 INTERFACE.md 7): the same generator can also run
// HL230Sound::FIntakeModel on the same rpm, load and crank angle (the phase lock moves
// both models together). Part chooses what a component plays: the exhaust (default, as
// before), the intake, or both summed at one point. The intake radiates from the deck
// grille (vehicle_frame engine_deck.intake_grille), not from the outlets, so the actor
// below plays it from a second component placed there.
//
// Console:
//   TankSim.EngineLoad <0..1>        engine load (-1 = use the Load property)
//   TankSim.EngineSoundCapture <s>   write the next <s> seconds of output to
//                                    Saved/EngineSound/ue_capture_<rpm>rpm.wav

#pragma once

#include "CoreMinimal.h"
#include "Components/SynthComponent.h"
#include "GameFramework/Actor.h"
#include "HL230EngineSoundComponent.generated.h"

class AEngineCrankDriver;
class FHL230SoundGenerator;

/** Which part of the engine sound a UHL230EngineSoundComponent plays. */
UENUM(BlueprintType)
enum class EHL230SoundPart : uint8
{
	/** Exhaust: the two muffler outlets summed (the engine sound v1 output). */
	Exhaust,
	/** Intake: the four carburettor intakes summed, 1 m from the deck grille. */
	Intake,
	/** Exhaust and intake summed at one point (one source for a distant tank). */
	ExhaustAndIntake
};

UCLASS(ClassGroup = (TankSim), meta = (BlueprintSpawnableComponent))
class TANKSIM_API UHL230EngineSoundComponent : public USynthComponent
{
	GENERATED_BODY()

public:
	UHL230EngineSoundComponent(const FObjectInitializer& ObjectInitializer);

	/** Crank driver that gives the speed and the firing notifications. Found in the level when empty. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Engine Sound")
	TObjectPtr<AEngineCrankDriver> CrankDriver;

	/** What this component plays. Read when the sound starts. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Engine Sound")
	EHL230SoundPart Part = EHL230SoundPart::Exhaust;

	/** Engine load: 0 = no load (idle, free running), 1 = full throttle. Console TankSim.EngineLoad overrides it. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Engine Sound", meta = (ClampMin = "0", ClampMax = "1"))
	float Load = 0.f;

	/** Fall off from 1 m like a point source (UE natural-sound falloff). Off = heard at the 1 m level everywhere. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Engine Sound")
	bool bPhysicalDistanceFalloff = true;

	/** Print speed, firings, phase lock and level on screen and in the log. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Engine Sound")
	bool bShowDebug = true;

	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;

protected:
	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;
	virtual bool Init(int32& SampleRate) override;
	virtual ISoundGeneratorPtr CreateSoundGenerator(const FSoundGeneratorInitParams& InParams) override;

private:
	UFUNCTION()
	void HandleCylinderFired(int32 Cylinder, float CycleAngleDeg);

	TSharedPtr<FHL230SoundGenerator, ESPMode::ThreadSafe> GetGenerator() const;
	void SendState(bool bFromFiring);
	void PollCapture();
	float GetEffectiveLoad() const;

	mutable FCriticalSection GeneratorLock;
	TSharedPtr<FHL230SoundGenerator, ESPMode::ThreadSafe> Generator;

	int32 LastNotifiedCylinder = 0;
	int32 NotifiedThisSecond = 0;
	int32 NotifiedPerSecond = 0;
	int64 AudioFiredAtLastStat = 0;
	int32 AudioFiredPerSecond = 0;
	float StatTime = 0.f;
	float CaptureSecondsRequested = 0.f;
};

/** Actor to place in a level: the engine sound component at the exhaust outlets (the actor's
 *  origin, midway between the two outlets, X forward as the hull) and the intake component at
 *  the deck grille. */
UCLASS()
class TANKSIM_API AHL230EngineSoundActor : public AActor
{
	GENERATED_BODY()

public:
	AHL230EngineSoundActor();

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Engine Sound")
	TObjectPtr<UHL230EngineSoundComponent> EngineSound;

	/** The intake, relative to the outlets: vehicle_frame engine_deck.intake_grille (-3.500, 0, 1.850) m
	 *  minus the outlets' midpoint engine_deck.exhaust_outlets (-4.8427, 0, 1.880) m, in UE cm. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Engine Sound")
	TObjectPtr<UHL230EngineSoundComponent> IntakeSound;
};
