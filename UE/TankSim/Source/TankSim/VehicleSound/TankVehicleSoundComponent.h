// The whole tank's sound in UE: drivetrain, tracks, auxiliaries, engine, outdoor propagation and the
// baked interior (ThirdParty/tanksnd and the HL230 models, joined by FTankVehicleSound).
//
// Threads: a worker thread makes blocks of 256 samples a few blocks ahead into a ring buffer (its
// three stages run side by side on the task threads); the audio thread only copies from the ring. The
// game thread hands over the controls, the listener and the settings every tick.
//
// The output is the pressure at the two ears, so the component is stereo and not spatialised, and UE's
// attenuation, Doppler and reverb are not used: distance, ground, air, hull shadow, head and the room
// inside the tank are in the model. Two full scales (outside / inside) set the loudness.
//
// Who drives: either the drivetrain of the sound itself (the actor below follows its speed and yaw rate
// when bMoveActor is on), or, with bFollowVehicle, the game: it calls FollowVehicle once per frame with
// the state of its own driving model (DriveSound.h), and the sound has those speeds, loads, gears and
// wheel movements. Without new calls it fades out.
//
// Console (also usable without a possessed tank):
//   TankSim.VehicleSound.Throttle <0..1>, .Clutch <0..1>, .Gear <-1..8>, .FanStage <1|2>,
//   .Inside <0|1>, .Traverse <-1..1>            override the properties (-100 = use the property)
//   TankSim.VehicleSound.Capture <s>            next <s> seconds in Pa (before Playback.h), 32-bit float WAV:
//                                               Saved/VehicleSound/capture.wav
//   TankSim.VehicleSound.Scene <file.txt>       plays a scene file (VehicleScene.h) from a fresh start and
//                                               writes the clip to Saved/VehicleSound/<file>.wav; the same
//                                               samples as sound/vehicle_check --threads 3

#pragma once

#include "CoreMinimal.h"
#include "Components/SynthComponent.h"
#include "GameFramework/Actor.h"
#include "TankVehicleSoundComponent.generated.h"

class FVehicleSoundWorker;
namespace DriveSound { struct FMoment; }

UENUM(BlueprintType)
enum class ETankSoundCrew : uint8 { Commander, Gunner, Loader, Driver, RadioOperator };

UENUM(BlueprintType)
enum class ETankSoundHatches : uint8 { Closed, CommanderOpen, AllOpen };

/** Steering: small radius = the B clutch, large radius = the C clutch (D 656/21). */
UENUM(BlueprintType)
enum class ETankSoundSteer : uint8 { None, RightSmallRadius, LeftSmallRadius, RightLargeRadius, LeftLargeRadius };

UENUM(BlueprintType)
enum class ETankSoundGround : uint8 { Concrete, Gravel, Soil, Mud, Grass, Snow };

UCLASS(ClassGroup = (TankSim), meta = (BlueprintSpawnableComponent))
class TANKSIM_API UTankVehicleSoundComponent : public USynthComponent
{
	GENERATED_BODY()

public:
	UTankVehicleSoundComponent(const FObjectInitializer& ObjectInitializer);

	/** The game moves the vehicle and calls FollowVehicle; everything under Driver is then unused. Read when the sound starts. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tank Sound|Running")
	bool bFollowVehicle = false;

	/** The state of this frame, from the game thread. Time has to run on; a hole of more than 0.3 s is a new start. */
	void FollowVehicle(const DriveSound::FMoment& Moment);

	// ---- driver
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tank Sound|Driver", meta = (ClampMin = "0", ClampMax = "1"))
	float Throttle = 0.f;
	/** 1 = pedal fully down (clutch open). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tank Sound|Driver", meta = (ClampMin = "0", ClampMax = "1"))
	float ClutchPedal = 0.f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tank Sound|Driver", meta = (ClampMin = "0", ClampMax = "1"))
	float BrakeLeft = 0.f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tank Sound|Driver", meta = (ClampMin = "0", ClampMax = "1"))
	float BrakeRight = 0.f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tank Sound|Driver")
	ETankSoundSteer Steer = ETankSoundSteer::None;
	/** Requested gear: -1 reverse, 0 neutral, 1..8. The OLVAR shifts by itself after a change. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tank Sound|Driver", meta = (ClampMin = "-1", ClampMax = "8"))
	int32 Gear = 0;

	// ---- auxiliaries
	/** Cooling fan stage (D 656/21 p.82): 1 = 1:1, 2 = 1:1.5. Changes the fans' sound and their load on the engine together. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tank Sound|Auxiliaries", meta = (ClampMin = "1", ClampMax = "2"))
	int32 FanStage = 1;
	/** Gunner's traverse pedal, -1..1. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tank Sound|Auxiliaries", meta = (ClampMin = "-1", ClampMax = "1"))
	float TraversePedal = 0.f;
	/** Turret angle relative to the hull, degrees, + = left (vehicle_frame.yaml). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tank Sound|Auxiliaries")
	float TurretAzimuthDeg = 0.f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tank Sound|Auxiliaries")
	bool bSmokeExtractor = false;

	// ---- listening
	/** Heard from the crew position (needs the baked interior bank) instead of from the camera. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tank Sound|Listening")
	bool bListenerInside = false;
	/** Crew position of the interior. Read when the sound starts. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tank Sound|Listening")
	ETankSoundCrew Crew = ETankSoundCrew::Driver;
	/** Can change while running when bLoadAllHatchStates is on. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tank Sound|Listening")
	ETankSoundHatches Hatches = ETankSoundHatches::Closed;
	/** Loads the three baked hatch states (about 110 MB of memory each) instead of the first one only. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tank Sound|Listening")
	bool bLoadAllHatchStates = true;
	/** The crew's headphones: damped, with the intercom's hiss. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tank Sound|Listening")
	bool bHeadset = false;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tank Sound|Listening")
	ETankSoundGround Ground = ETankSoundGround::Grass;
	/** Pressure at digital full scale outside and inside (Pa). Louder sounds, such as a shot, are turned down (Playback.h). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tank Sound|Listening", meta = (ClampMin = "0.1"))
	float OutsideFullScalePa = 20.f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tank Sound|Listening", meta = (ClampMin = "0.1"))
	float InsideFullScalePa = 100.f;
	/** Squeal of the tracks against the level of the data (squeal.gain_db in track_sound.yaml). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tank Sound|Listening", meta = (ClampMin = "-40", ClampMax = "20"))
	float SquealDb = 0.f;
	/** The squeal sounds all through a turn, as before 2026-12-31; off, it comes and goes as in the recordings. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tank Sound|Listening")
	bool bSteadySqueal = false;
	/** Turns quiet sounds (idling, the starter) up slowly, as an ear gets used to them; driving stays as it is. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tank Sound|Listening")
	bool bLiftQuiet = false;

	// ---- running
	/** The owner follows the drivetrain's speed and yaw rate (flat ground). Off: the tank stands on a test bench. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tank Sound|Running")
	bool bMoveActor = false;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tank Sound|Running")
	float StartRpm = 800.f;
	/** Blocks of 5.3 ms made ahead: more is safer, fewer answers the controls sooner. Read when the sound starts. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tank Sound|Running", meta = (ClampMin = "3", ClampMax = "40"))
	int32 BlocksAhead = 10;
	/** Folders of the baked data; empty = ThirdParty/tanksnd/data of the repository and its interior/. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tank Sound|Running")
	FString DataDirectory;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tank Sound|Running")
	FString InteriorDirectory;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tank Sound|Running")
	bool bShowDebug = true;

	// ---- state of the block that was made last
	UPROPERTY(VisibleInstanceOnly, BlueprintReadOnly, Transient, Category = "Tank Sound|State")
	float EngineRpm = 0.f;
	UPROPERTY(VisibleInstanceOnly, BlueprintReadOnly, Transient, Category = "Tank Sound|State")
	float EngineLoad = 0.f;
	UPROPERTY(VisibleInstanceOnly, BlueprintReadOnly, Transient, Category = "Tank Sound|State")
	float SpeedKmh = 0.f;
	UPROPERTY(VisibleInstanceOnly, BlueprintReadOnly, Transient, Category = "Tank Sound|State")
	int32 CurrentGear = 0;
	/** Unweighted level at the ears (dB re 20 uPa), and the highest pressure of the last second over the full scale. */
	UPROPERTY(VisibleInstanceOnly, BlueprintReadOnly, Transient, Category = "Tank Sound|State")
	float LevelDb = 0.f;
	UPROPERTY(VisibleInstanceOnly, BlueprintReadOnly, Transient, Category = "Tank Sound|State")
	float PeakOfFullScale = 0.f;
	/** Samples the audio thread did not get in time, since the start. */
	UPROPERTY(VisibleInstanceOnly, BlueprintReadOnly, Transient, Category = "Tank Sound|State")
	int64 MissingSamples = 0;
	/** Time to make a block over its length, mean of the last second. */
	UPROPERTY(VisibleInstanceOnly, BlueprintReadOnly, Transient, Category = "Tank Sound|State")
	float WorkShare = 0.f;
	UPROPERTY(VisibleInstanceOnly, BlueprintReadOnly, Transient, Category = "Tank Sound|State")
	bool bReady = false;
	UPROPERTY(VisibleInstanceOnly, BlueprintReadOnly, Transient, Category = "Tank Sound|State")
	bool bHasInterior = false;

	void PlayScene(const FString& File);
	void StartCapture(float Seconds, const FString& Name);

	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;

protected:
	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;
	virtual void OnUnregister() override;
	virtual bool Init(int32& SampleRate) override;
	virtual ISoundGeneratorPtr CreateSoundGenerator(const FSoundGeneratorInitParams& InParams) override;

private:
	TSharedPtr<FVehicleSoundWorker, ESPMode::ThreadSafe> Worker;
	bool bInsideNow = false;
	FVector StartLocation = FVector::ZeroVector;
	float StatTime = 0.f, PeakTime = 0.f;
	float RestartIn = -1.f;      // s until the sound starts again after a new registration, below 0: not waiting
};

/** A tank to place in a level: origin at the first road wheels' axle on the ground, on the centreline
 *  (vehicle_frame.yaml), X forward. */
UCLASS()
class TANKSIM_API ATankVehicleSoundActor : public AActor
{
	GENERATED_BODY()

public:
	ATankVehicleSoundActor();

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Tank Sound")
	TObjectPtr<USceneComponent> VehicleOrigin;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Tank Sound")
	TObjectPtr<UTankVehicleSoundComponent> VehicleSound;
};
