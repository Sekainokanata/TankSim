// Moves every mechanism of the Tiger 131 together, by the tooth counts and linkages of the CAD, and
// drives the vehicle over the ground.
//
// The data come from cad/build_rig.py (Content/TankSim/Rig/tiger131_rig.json): "channels" say where
// each mechanism stands (crank angle, angle of every shaft of the drivetrain, arms of the road wheels,
// turret, gun, recoil), a table gives the speed of each channel for the speeds of crank and sprockets in
// every gear and steering position, and every moving part has a chain of joints driven by the channels.
// Nothing here has a ratio of its own.
//
// On the ground the speeds of crank and sprockets, the place of the vehicle and the arms come from
// TigerDrive.h, which feels the ground by line traces. On the stand (bDrive off, or in the editor) the
// crank turns at EngineRpm, all clutches closed, and the tracks run on the spot.
//
// The actor sets the transforms of the part actors under the root actor "Tiger131" relative to their
// parents, and on the ground that of the actor on top of them. cad/ue/ue_tiger131.py mechanism() places
// it and gives it the part actors.
//
// Keys while playing
//   V               camera: at the vehicle (mouse turns, wheel zooms) / free (W A S D E Q and the mouse)
//   at the vehicle: W throttle, S brake, A / D steer with the large radius, with Shift the small one
//   Page Up / Down  hand throttle (on the stand: engine speed)
//   1..8, N, R      gear (R again: next reverse gear), G  shift up and down by itself
//   U / O           steer left / right and keep it: large radius, again: small radius, other side: straight
//   J / L           turret by the oil motor (faster with the engine)      , / .  by the hand wheel
//   P               lever of the turret drive: turret / off / bilge pump
//   I / K           gun up / down     F  fire     Y  Pzgr. 39 / Sprgr. for the next loading     Space  machine gun
//   B               clutches of the cooling fans in / out     Shift+B  their stage 1 / 2, while the engine stands
//   T               time 1, 1/10, 1/100               H  show all, without shell, moving parts only
//   M               sound: outside at the camera / at the driver's seat / off
//   C               eyes of the crew: sight, gunner, commander at the slits, commander out of the hatch, loader, driver; Shift+C: back
//   in the sight:   mouse  hand wheels of turret and gun     wheel  range     Z  scale of the gun / of the machine gun
//                   left button  fire     right button  machine gun
//   Home            back to the start, the engine warm     Shift+Home  the same with a cold engine that stands

#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "Antenna.h"
#include "Controls.h"
#include "EngineHeat.h"
#include "HandCrank.h"
#include "TigerDrive.h"
#include "TigerMechanism.generated.h"

/** Steering of the L 600 C; the order of "steers" in the rig file. */
UENUM(BlueprintType)
enum class ETigerSteer : uint8 { Straight, LeftLarge, LeftSmall, RightLarge, RightSmall };

UENUM(BlueprintType)
enum class ETigerCover : uint8 { All, NoShell, MovingOnly };

class UCameraComponent;
class FTigerBatch;
class FTigerCrew;
class FTigerGround;
class FTigerSoil;
class UMaterialInterface;

/** Where the vehicle is heard from. */
UENUM(BlueprintType)
enum class ETigerHearing : uint8 { Outside, Driver, Off };

class UTankVehicleSoundComponent;
class UTigerShots;
struct FTigerGunPose;
struct FTigerImpacts;
struct FTigerSoundLand;
namespace DriveSound { struct FMoment; }

UCLASS()
class TANKSIM_API ATigerMechanism : public AActor
{
	GENERATED_BODY()

public:
	ATigerMechanism();
	ATigerMechanism(FVTableHelper& Helper);       // in the .cpp, where FTigerGround is complete
	virtual ~ATigerMechanism() override;

	/** Drive over the ground when play begins; off: run on the stand. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger")
	bool bDrive = true;

	/** On the ground, 0..1. The keys and the hand throttle add to these. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger", meta = (ClampMin = "0", ClampMax = "1"))
	float Throttle = 0.f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger", meta = (ClampMin = "0", ClampMax = "1"))
	float Brake = 0.f;

	/** The locking lever at the left wall: holds both brakes, also with the engine off. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger")
	bool bHandBrake = false;

	/** Emergency steering levers beside the driver's seat, 0..1: each brakes one track and takes the steering wheel out of
	 *  action while it is pulled. The keys add to these. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger", meta = (ClampMin = "0", ClampMax = "1"))
	float LeftBrakeLever = 0.f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger", meta = (ClampMin = "0", ClampMax = "1"))
	float RightBrakeLever = 0.f;

	/** Turns the handwheel of the driver's visor: 1 opens the shields, -1 closes them. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger", meta = (ClampMin = "-1", ClampMax = "1"))
	float VisorTurn = 0.f;

	/** Shift between the forward gears by engine speed and slope, and hold the vehicle with the brakes when it would roll back. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger")
	bool bAutoShift = true;

	/** On the stand: crankshaft speed (rpm); the console variable TankSim.EngineRpm wins when it is >= 0. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger", meta = (ClampMin = "0", ClampMax = "3000"))
	float EngineRpm = 800.f;

	/** -4..-1 reverse, 0 neutral, 1..8 forward. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger", meta = (ClampMin = "-4", ClampMax = "8"))
	int32 Gear = 0;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger")
	ETigerSteer Steer = ETigerSteer::Straight;

	/** Two-speed drive of the radiator fans (1 or 2). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger", meta = (ClampMin = "1", ClampMax = "2"))
	int32 FanStage = 1;

	/** Clutches of the radiator fans; out, they take no power, and the radiators cool little. Their sound goes on. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger")
	bool bFans = true;

	/** Lever of the cooling water: 1 all of it through the radiators, 0 none; below 0 the driver keeps 80 to 85 deg C with it. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger", meta = (ClampMin = "-1", ClampMax = "1"))
	float WaterRegulator = -1.f;

	/** Of the air, deg C: a cold engine is as warm as that. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger", meta = (ClampMin = "-40", ClampMax = "50"))
	float AirTemperature = 20.f;

	/** ResetPose and BeginDrive make the engine as cold as the air, on the ground it stands then; off: warm as after a drive, and it runs. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger")
	bool bColdStart = false;

	/** Foot plate of the gunner, + = left: 6 is all the way down. The oil gear then turns the turret by about 6 deg/s
	 *  with the engine at 2,000 rpm, by 2.5 at idling, and less against a slope. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger", meta = (ClampMin = "-6", ClampMax = "6"))
	float TraverseRate = 0.f;

	/** Lever behind the gearbox: 0 the turret is coupled to it, 1 off, 2 bilge pump (the turret's shafts turn along). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger", meta = (ClampMin = "0", ClampMax = "2"))
	int32 TurretLever = 0;

	/** The ground gives way where the level says so (tags SoilFirm, SoilSoft, SoilHard, see TigerSoil.h); off: all of it is hard. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger")
	bool bSoil = true;

	/** For the ground with its ruts; reads the vertex colour. */
	UPROPERTY(EditAnywhere, Category = "Tiger")
	TObjectPtr<UMaterialInterface> SoilMaterial;

	/** Turret by the hand wheels (deg/s, + = left); half a degree per turn of the wheel. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger", meta = (ClampMin = "-1", ClampMax = "1"))
	float HandTraverseRate = 0.f;

	/** Gun (deg/s, + = up). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger", meta = (ClampMin = "-2", ClampMax = "2"))
	float ElevationRate = 0.f;

	/** Machine gun in the front plate, against the vehicle (deg; yaw + = left, pitch + = up); held within its field. The arrow keys turn it, Enter fires. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger", meta = (ClampMin = "-15", ClampMax = "15"))
	float HullGunYaw = 0.f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger", meta = (ClampMin = "-7", ClampMax = "20"))
	float HullGunPitch = 0.f;

	/** 1 = real time; smaller values show the engine in slow motion. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger", meta = (ClampMin = "0", ClampMax = "1"))
	float TimeScale = 1.f;

	/** Time for a change of gear or steering (s), estimated. Rings out, shafts to the new speeds, claws lined up, rings in; no mesh slips. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger", meta = (ClampMin = "0.01", ClampMax = "5"))
	float ShiftSeconds = 0.8f;

	/** Recoil and run-out of the gun (s): the recoil calculation of the shot's sound (tank_weapon_sound gunmech.recoil_sim,
	 *  stroke 0.20 s, in battery at 1.31 s), so that both agree. No source gives them, only the length of the recoil. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger", meta = (ClampMin = "0.02", ClampMax = "1"))
	float RecoilSeconds = 0.2f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger", meta = (ClampMin = "0.1", ClampMax = "5"))
	float RunOutSeconds = 1.11f;

	/** From one shot to the next (s), estimated: a trained loader. The next round is heard going in after 4 s, the breech closes at 4.3 s. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger", meta = (ClampMin = "1", ClampMax = "60"))
	float ReloadSeconds = 5.f;

	/** While playing, at normal speed: engine, drivetrain, tracks and auxiliaries follow the motion. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger")
	ETigerHearing Hearing = ETigerHearing::Outside;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Tiger")
	TObjectPtr<UTankVehicleSoundComponent> Sound;

	/** What the guns fire, and the smoke and dust; only while playing. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Tiger")
	TObjectPtr<UTigerShots> Shots;

	/** Run in the editor viewport without playing. Switching it off puts every part back to the CAD position. */
	UPROPERTY(EditAnywhere, Transient, BlueprintReadWrite, Category = "Tiger")
	bool bPreviewInEditor = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger")
	bool bShowStatus = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger")
	bool bKeys = true;

	/** While playing: equal parts are drawn together (TigerBatch.h) instead of one by one, which takes much less time. The part actors
	 *  then keep only their places against their parents. For the running game: SetBatched. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Tiger")
	bool bBatch = true;

	/** The part actors by their names in the CAD. */
	UPROPERTY(VisibleInstanceOnly, Category = "Tiger")
	TMap<FName, TObjectPtr<AActor>> Parts;

	/** Names of all actors the rig file needs. */
	UFUNCTION(BlueprintCallable, Category = "Tiger")
	TArray<FName> GetPartNames();

	/** Read the rig file again and take these actors (same order as the names). False when one is missing. */
	UFUNCTION(BlueprintCallable, Category = "Tiger")
	bool Bind(const TArray<FName>& Names, const TArray<AActor*>& Actors);

	/** Channel names, in the order of SetChannels. */
	UFUNCTION(BlueprintCallable, Category = "Tiger")
	TArray<FName> GetChannelNames();

	/** Put every mechanism at these channel values (deg, mm) at once; for tests. */
	UFUNCTION(BlueprintCallable, Category = "Tiger")
	bool SetChannels(const TArray<double>& InValues);

	UFUNCTION(BlueprintCallable, Category = "Tiger")
	TArray<double> GetChannels() const { return Channels; }

	/** Run on by this time (s, real time) as Tick does. */
	UFUNCTION(BlueprintCallable, Category = "Tiger")
	void Advance(float Seconds);

	/** Put the vehicle on the ground where it stands and drive from now on; ResetPose ends it. */
	UFUNCTION(BlueprintCallable, Category = "Tiger")
	bool BeginDrive();

	/** On the ground: x, y, z (m), pitch, roll, yaw (rad), speed (m/s), engine (rpm), clutch, right-handed as TigerDrive.h;
	 *  then the deepest of the wheels in the ground (m), the force that making the ruts costs (N) and the tiles with ruts. */
	UFUNCTION(BlueprintCallable, Category = "Tiger")
	TArray<double> GetDriveState() const;

	/** Everything back to the CAD position and the start, all channels 0. */
	UFUNCTION(BlueprintCallable, CallInEditor, Category = "Tiger")
	void ResetPose();

	UFUNCTION(BlueprintCallable, CallInEditor, Category = "Tiger")
	void Fire();

	/** Trigger of the coaxial machine gun, as Space. */
	UFUNCTION(BlueprintCallable, Category = "Tiger")
	void SetCoaxTrigger(bool bPulled) { bCoaxTrigger = bPulled; }

	/** Trigger of the machine gun in the front plate, as Enter. */
	UFUNCTION(BlueprintCallable, Category = "Tiger")
	void SetHullGunTrigger(bool bPulled) { bHullTrigger = bPulled; }

	/** On the ground: stops the engine, or starts it with the electric starter (4 s, EngineStart.h). Neutral until it runs. The men at the hand crank let go. */
	UFUNCTION(BlueprintCallable, Category = "Tiger")
	void SwitchEngine();

	/** On the ground, while the engine stands: two men begin to turn the hand crank of the inertia starter; the next call pulls the lever. The
	 *  engine starts when they have turned it for half a minute, else it stands again (HandCrank.h). */
	UFUNCTION(BlueprintCallable, Category = "Tiger")
	void StartByHand();

	/** For tests: rpm of the hand crank; 1 while the men turn it; s since the lever or the button of the starter, or -1; 1 with the ignition on; rpm of the engine. */
	UFUNCTION(BlueprintCallable, Category = "Tiger")
	TArray<double> GetStartState() const;

	/** For tests: cooling water and oil (deg C), oil pressure (kg/cm2), friction of the cold oil (N m), regulator (0..1), lost water (L),
	 *  1 when too hot, 1 while it boils, turning of the fans (0..1); empty without a rig file that has the heat of the engine. */
	UFUNCTION(BlueprintCallable, Category = "Tiger")
	TArray<double> GetHeatState() const;

	/** For tests: runs the heat of the engine alone for so long (s), with the engine as it is now. */
	UFUNCTION(BlueprintCallable, Category = "Tiger")
	void SkipHeat(float Seconds) { StepHeat(FMath::Clamp(Seconds, 0.f, 36000.f)); }

	/** For tests: the ground on the way of the sound: its length, height at the vehicle, below the listener, and at the highest place (m); how many places; s for which the tracks stay wet. */
	UFUNCTION(BlueprintCallable, Category = "Tiger")
	TArray<double> GetSoundLand() const;

	UFUNCTION(BlueprintCallable, Category = "Tiger")
	void SetCover(ETigerCover Cover);

	/** While playing: 0 from outside, 1 sight, 2 gunner, 3 commander at the slits, 4 commander out of the hatch, 5 loader, 6 driver,
	 *  7 sight of the machine gun in the front plate, 8 radio operator (Crew/TigerCrew.h). */
	UFUNCTION(BlueprintCallable, Category = "Tiger")
	void SetCrewView(int32 View);

	/** Turns the head of the crew's view: deg to the right and up. */
	UFUNCTION(BlueprintCallable, Category = "Tiger")
	void SetCrewLook(double Right, double Up);

	/** The knob of the sight: scale of the machine gun or of the gun, range in m. */
	UFUNCTION(BlueprintCallable, Category = "Tiger")
	void SetSight(bool bMachineGun, double Range);

	/** View, scale, range (m), mil that the spikes are down, place of the eye (cm) and the direction from it over the middle spike. */
	UFUNCTION(BlueprintCallable, Category = "Tiger")
	TArray<double> GetCrewState() const;

	/** While playing: see bBatch. */
	UFUNCTION(BlueprintCallable, Category = "Tiger")
	void SetBatched(bool bTogether);

	/** Brings the places of the part actors in the world up to date. Gives how far the parts drawn together are from them (cm), their number
	 *  and the number of components that draw them; nothing when each part draws itself. */
	UFUNCTION(BlueprintCallable, Category = "Tiger")
	TArray<double> CheckBatch();

	/** Speed of the vehicle, on the stand that of the tracks (km/h). */
	UFUNCTION(BlueprintCallable, Category = "Tiger")
	float GetSpeedKmh() const;

	virtual void Tick(float DeltaSeconds) override;
	virtual bool ShouldTickIfViewportsOnly() const override { return bPreviewInEditor; }
	virtual void CalcCamera(float DeltaTime, FMinimalViewInfo& OutResult) override;
#if WITH_EDITOR
	virtual void PostEditChangeProperty(FPropertyChangedEvent& Event) override;
#endif

protected:
	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type Reason) override;

private:
	enum class EJoint : uint8 { Rotate, Slide, Scale };

	/** Function of an angle, linear between equal steps. Period 0: held at the ends. */
	struct FTable
	{
		double Start = 0, Step = 1, Period = 0, Zero = 0;   // Zero = value at 0
		TArray<double> Values;
		double Read(double X) const;
	};

	struct FTerm { int32 Channel; double Factor; };

	/** Two bodies joined by a claw ring: A - B with claws over gaps, and turns that change A - B by 1. */
	struct FClaws { int32 A = 0, B = 0; double At = 0; TArray<FTerm> Turn; };

	struct FJoint
	{
		EJoint Kind = EJoint::Rotate;
		FVector Origin = FVector::ZeroVector;   // cm, in the frame of the parent actor
		FVector Axis = FVector::UpVector;
		TArray<FTerm, TInlineAllocator<3>> Terms;
		int32 Table = INDEX_NONE;
	};

	struct FMover
	{
		FName Name;
		FQuat RestRotation;
		FVector RestLocation;
		FVector RestScale;
		TArray<FJoint, TInlineAllocator<3>> Joints;
		TArray<double, TInlineAllocator<3>> Inputs;   // what the part was last set to
		TWeakObjectPtr<USceneComponent> Component;
	};

	/** Links of one side; their places follow from the wheels and the travel. */
	struct FTrack
	{
		TArray<FTerm, TInlineAllocator<3>> Terms;     // in pitches
		TArray<FQuat> Rotation;                       // CAD position
		TArray<FVector> Location;
		TArray<FName> Names;
		TArray<TWeakObjectPtr<USceneComponent>> Links;
		int32 Arms[TigerDrive::Stations] = {};        // channels
		TigerDrive::FTrackShape Shape;
		TigerDrive::FProfile Under;
		double RestPins[TigerDrive::Links + 1][2] = {};
		double Inputs[TigerDrive::Stations + 1] = {}; // what the links were last set to
	};

	bool Load();
	void Resolve();
	void Pose(bool bAll);
	void PoseTrack(FTrack& Track, int32 Side, bool bAll);
	void Place(USceneComponent& Component, const FQuat& Rotation, const FVector& Location, const FVector& Scale);
	/** Where the actor on top of the parts is now. */
	FTransform VehiclePlace() const;
	void SetRow(int32 InGear, ETigerSteer InSteer, TArray<double>& OutMotion, FVector2D& OutSides, TArray<double>& OutRings) const;
	void StartShift(int32 InGear);
	void StepDrive(double Seconds);
	TigerDrive::FInput Pedals() const;
	void StepControls(double Dt);
	void StepHeat(double Dt);
	int32 FansOn() const { return bFans ? FMath::Clamp(FanStage, 1, 2) : 0; }
	FString HeatText() const;
	void DriveKeys(float Seconds);
	void MoveCamera(float Seconds);
	void SetView(bool bAtVehicle);
	double Sum(TArrayView<const FTerm> Terms) const;
	float EffectiveRpm() const;
	void Bindings();
	void ShowStatus() const;
	FString EngineText() const;                       // starting, off, and the speed of the hand crank
	void SendSound(float Seconds);
	void ReadLand(const FVector& Ear, DriveSound::FMoment& M);      // the ground on the way of the sound
	FTigerGunPose GunPose() const;
	void BeginShots();
	void StepTurret(double Dt, double WasShaft);
	const TigerDrive::FTurret& Turret() const { return bOnGround ? Drive.Turret : StandTurret; }
	/** The cone clutch between gearbox and turret drive closes. */
	bool TurretDriveIn() const;

	void KeySteer(bool bLeft);
	/** The next view of the crew, or the last one before. */
	void StepCrewView(int32 By);
	bool InSight() const;

	bool bLoaded = false;
	TArray<FName> ChannelNames;
	TArray<FTable> Tables;
	TArray<FMover> Movers;
	TArray<FTrack> Tracks;
	TArray<FName> Covers[2];                      // hidden by NoShell / MovingOnly
	TArray<int32> Gears;
	int32 SteerCount = 0;
	TArray<TArray<double>> MotionRows, SideRows, RingRows;   // Gears x Steer
	TArray<int32> MotionChannels;
	TArray<int32> RingChannels;
	TArray<TArray<FClaws>> Claws;                 // per gear
	double ClawPitch = 30.0;
	double FanStages[2] = {1.0, 1.5};
	double MmPerSprocketDeg = 0;
	double ElevationMin = 0, ElevationMax = 0, RecoilMax = 0, TraverseMax = 0;
	int32 ChCrank = 0, ChFan = 0, ChOil = 0, ChHand = 0, ChElevation = 0, ChRecoil = 0, ChShaft = 0, ChBilge = 0, ChSelector = 0, ChAntennaRoll = 0, ChAntennaTilt = 0;
	int32 ChHatch = INDEX_NONE;                   // of the commander; not in a rig file from before 2026-12-30
	double HatchMax = 0;                          // deg
	int32 ChControls[TigerDrive::FControls::Channels] = {};       // of the driver
	int32 ChHullGun[2] = {INDEX_NONE, INDEX_NONE};                // yaw, pitch
	FVector2D HullGunLimits[2];
	bool bHasControls = false;                    // not in a rig file from before 2026-12-30

	double ConeOpen[2] = {}, ClawsEnter = 0;          // of the lever: the cone is wide open from .. to; the claws of the pump begin
	double PumpPitch = 0, PumpRate = 0;               // of its claws, deg of the crank; pump over crank

	TArray<double> Channels;                      // deg or mm since the CAD position, never wrapped
	TArray<double> Motion, MotionFrom, MotionTo;  // per crank, left and right sprocket: now / before / after the change
	FVector2D Sides, SidesFrom, SidesTo;          // sprockets over crank with all clutches closed
	TArray<double> RingsFrom, RingsTo;
	TArray<double> LineUp;                        // still to turn for each joined pair, deg
	double Shift = 1.0;                           // 0..1 through the change
	int32 ShownGear = 0;
	ETigerSteer ShownSteer = ETigerSteer::Straight;
	double RecoilClock = -1.0;                        // since the shot, until the gun is loaded again
	bool bIgnition = true;                            // on the ground
	double StartClock = -1.0;                         // since the button of the starter, while the engine starts
	int32 StartLevel = -1;                            // of a start by hand, as in TigerDrive::FInput
	TigerDrive::FHandCrank HandCrank;
	bool bHandCranks = false;
	bool bCoaxTrigger = false, bHullTrigger = false;  // what comes of it: UTigerShots
	float HullYawRate = 0.f, HullPitchRate = 0.f;     // deg/s, by the arrow keys
	bool bSoundFire = false;                          // a shot the sound does not know of yet
	TUniquePtr<FTigerImpacts> SoundImpacts;           // the same for what the projectiles hit
	ETigerCover CoverNow = ETigerCover::All;
	bool bGearChange = false;                     // the running change is one of the gear, not only of the steering

	// on the ground
	TigerDrive::FParams Values;
	TigerDrive::FDrive Drive;
	TigerDrive::FTurret StandTurret;              // on the stand the turret drive runs without the vehicle
	TigerDrive::FAntenna Antenna;
	TigerDrive::FControls Controls;
	bool bControlsPlaced = false;
	TigerDrive::FEngineHeat Heat;
	bool bHasHeat = false;                        // not in a rig file from before 2026-12-31
	double FansTurn = 1.0;                        // 0..1 of their full speed, for the eye
	double BilgeSpeed = 0;                        // deg of the crank per s, behind the claws
	TUniquePtr<FTigerGround> Ground;
	TUniquePtr<FTigerSoil> Soil;
	bool bOnGround = false;
	UPROPERTY(Transient)
	TObjectPtr<AActor> Vehicle;                   // the actor on top of the parts
	FTransform VehicleStart, VehicleHome;
	UPROPERTY(Transient)
	TArray<TObjectPtr<USceneComponent>> BatchComponents;
	TUniquePtr<FTigerBatch> Batch;                // after the components it uses
	FVector Trunnion = FVector::ZeroVector;       // m, right-handed
	double TurretAxisX = 0;
	double SinceShift = 0;
	TUniquePtr<FTigerCrew> Crew;                  // only while playing
	ETigerHearing HearingBefore = ETigerHearing::Outside;       // the views of the crew
	double SoundClock = 0;
	TUniquePtr<FTigerSoundLand> SoundLand;        // what ReadLand has found last
	double WetTracks = 0;                         // s until the soil from the stream has dried off the pins
	bool bSoundJump = true;

	UPROPERTY(VisibleAnywhere, Category = "Tiger")
	TObjectPtr<UCameraComponent> Camera;
	bool bVehicleView = false, bKeySteer = false;
	float KeyThrottle = 0.f, KeyBrake = 0.f, HandThrottle = 0.f;
	float KeyLever[2] = {};                       // of the emergency steering
	double ViewYaw = 30.0, ViewPitch = -14.0, ViewDistance = 1100.0;
	FVector ViewCentre = FVector::ZeroVector;
};
