// The shots of the Tiger in the game: main gun and both machine guns fire real projectiles (Ballistics.h), that fly, hit
// what the traces find, bounce or stay, throw up soil and leave a crater in the ground of TigerSoil; the smoke of the gun
// and the dust are air that moves on a grid (Cloud.h), solved by the graphics card (CloudPlan.h, ShotCloud.ush).
//
// ATigerMechanism owns it, tells it each frame where the gun is, and asks nothing else of it. The values come from
// Content/TankSim/Shots/shots.txt (cad/build_shots.py), the materials from cad/ue/ue_shots.py.
//
// What is drawn: the clouds as volumes; the dust of the bullets and of hits far away as small round clouds (and the smoke of the
// machine gun, when the processor solves the air); clods as stones; tracers as streaks as long as their way in one frame, as bright as their light.

#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "TigerShots.generated.h"

class UInstancedStaticMeshComponent;
class ULightComponent;
class UMaterialInstanceDynamic;
class UStaticMeshComponent;
class UTextureRenderTargetVolume;
struct FTigerShotsState;
namespace TigerDrive { class FRuts; }
namespace Shot { struct FParams; }

/** Where the gun is. */
struct FTigerGunPose
{
	FTransform Vehicle;                           // vehicle frame of the CAD (UE axes, cm) to the world
	double Traverse = 0, Elevation = 0;           // rad, + = left, up
	FVector Trunnion = FVector::ZeroVector;       // m, right-handed
	double AxisX = 0;                             // m, of the turret
	double HullYaw = 0, HullPitch = 0;            // rad, + = left, up: the machine gun in the front plate, against the vehicle
};

/** The two MG 34, each with a belt of its own. */
enum class ETigerMachineGun : uint8 { Coaxial, Hull, Count };

/** Something that has been hit; for the sound and for tests. */
struct FTigerImpact
{
	int32 Shell = 0;                              // 0 Pzgr. 39, 1 Sprgr., 2 s.S., 3 tracer
	int32 Soil = 0;                               // 0 hard, 1 field, 2 soft
	FVector Place = FVector::ZeroVector;          // cm, world
	double Distance = 0, Flight = 0, Speed = 0;   // m from the muzzle, s, m/s
	bool bBounced = false, bBurst = false;        // a burst in the air after a bounce comes as an impact of its own, with Speed 0
	double Late = 0;                              // s from the hit to the end of this frame
	FVector Normal = FVector::UpVector;           // of the surface
	FVector Leaves = FVector::ZeroVector;         // m/s, world (UE axes), after the bounce
	double Depth = 0;                             // m, of the burst below the surface; above it < 0, -100 when more than 10 m
	double InGround = 0;                          // s from the hit until it bursts, lies still or leaves
	double Thrown = 0, ThrownJoule = 0;           // soil that flies: m3, J
};

DECLARE_MULTICAST_DELEGATE_OneParam(FTigerImpactEvent, const FTigerImpact&);

UCLASS()
class TANKSIM_API UTigerShots : public UActorComponent
{
	GENERATED_BODY()

public:
	UTigerShots();

	/** Kind: of the ground, for an actor and a place (m, right-handed), as FTigerSoil::Kind. Ruts: where craters go, or null. */
	void Begin(TFunction<int32(const AActor*, double, double)> Kind, TigerDrive::FRuts* Ruts);
	/** Takes everything away. */
	void Clear();
	/** The gun goes off with the round that lies in it. */
	void Fire();
	/** Everything goes on by this time (s). */
	void Move(double Seconds, const FTigerGunPose& Gun, bool bCoaxTrigger, bool bHullTrigger);
	/** The machine gun really fires, with the trigger as it was at the last Move. */
	bool Fires(ETigerMachineGun Which) const;
	/** Seconds until the new belt lies in the machine gun; 0 when none is being put in. */
	double BeltChange(ETigerMachineGun Which) const;
	/** The round of the last shot of the gun, as the sound calls it. */
	const char* FiredAmmo() const;
	/** Pzgr. 39 or Sprgr. for the next loading. */
	UFUNCTION(BlueprintCallable, Category = "Tiger")
	void NextShell();
	FString Status() const;
	/** The values of the projectiles and of the air; null before Begin. */
	const Shot::FParams* Values() const;

	/** Everything that hits; also before Clear. */
	FTigerImpactEvent OnImpact;

	/** For tests: number of shells in the air, impacts, clouds, clods; then of the last impact shell, distance (m), time (s), speed (m/s),
	 *  bounced, burst, and place (m, right-handed); time of the slowest state of a cloud (ms); then what it costs: ms of the game thread
	 *  for a frame (mean of the last ones), ms of one step of the air, ms and number of all pictures and steps until now, small round clouds,
	 *  1 when the graphics card solves the air (then the ms are those of the game thread that tells it what to do); rounds fired by the coaxial
	 *  machine gun and by the one in the hull. */
	UFUNCTION(BlueprintCallable, Category = "Tiger")
	TArray<double> GetShotState() const;

	/** For tests: without them the air is solved all the same. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger")
	bool bDrawClouds = true;
	/** The graphics card solves the air (CloudPlan.h), otherwise the processor (Cloud.h). For clouds that begin from now on. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger")
	bool bCloudsOnCard = true;
	/** For each cloud that the processor solves. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger", meta = (ClampMin = "1", ClampMax = "64"))
	int32 CloudCores = 64;
	/** They take the sun from the ground and from what stands on it (cad/ue/shot_shadow.hlsl). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger")
	bool bCloudShadows = true;
	/** For tests: without it a cloud stays as it was in its first moment and goes after 10 s. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger")
	bool bSolveClouds = true;

	virtual void EndPlay(const EEndPlayReason::Type Reason) override;

private:
	bool Load();
	TSharedPtr<FTigerShotsState> State;

	UPROPERTY(Transient)
	TArray<TObjectPtr<UStaticMeshComponent>> CloudBoxes;
	UPROPERTY(Transient)
	TArray<TObjectPtr<UTextureRenderTargetVolume>> CloudTextures;       // two for each box
	UPROPERTY(Transient)
	TArray<TObjectPtr<UMaterialInstanceDynamic>> CloudLooks;
	UPROPERTY(Transient)
	TObjectPtr<UMaterialInstanceDynamic> CloudShade;                    // light function of the sun
	UPROPERTY(Transient)
	TObjectPtr<ULightComponent> Shaded;
	UPROPERTY(Transient)
	TObjectPtr<UInstancedStaticMeshComponent> Balls;
	UPROPERTY(Transient)
	TObjectPtr<UInstancedStaticMeshComponent> Clods;
	UPROPERTY(Transient)
	TObjectPtr<UInstancedStaticMeshComponent> Tracers;
};
