// Moves every mechanism of the Tiger 131 together, by the tooth counts and linkages of the CAD.
//
// The data come from cad/build_rig.py (Content/TankSim/Rig/tiger131_rig.json): "channels" say where
// each mechanism stands (crank angle, angle of every shaft of the drivetrain, turret, gun, recoil),
// a table gives the speed of each channel over the crank for every gear and steering position, and
// every moving part has a chain of joints driven by the channels. Nothing here has a ratio of its own.
//
// The actor only sets the transforms of the part actors under the root actor "Tiger131" (relative to
// their parents, so the vehicle itself may stand anywhere). cad/ue/ue_tiger131.py mechanism() places it
// and gives it the part actors.
//
// Keys while playing (the default pawn flies with W A S D E Q and the mouse):
//   Page Up / Down  engine speed      1..8, N, R  gear (R again: next reverse gear)
//   U / O           steer left / right: large radius, again: small radius, other side: straight
//   J / L           turret by the oil motor      , / .  by the hand wheel
//   I / K           gun up / down     F  fire (recoil)     B  fan stage
//   T               time 1, 1/10, 1/100               H  show all, without shell, moving parts only

#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "TigerMechanism.generated.h"

/** Steering of the L 600 C; the order of "steers" in the rig file. */
UENUM(BlueprintType)
enum class ETigerSteer : uint8 { Straight, LeftLarge, LeftSmall, RightLarge, RightSmall };

UENUM(BlueprintType)
enum class ETigerCover : uint8 { All, NoShell, MovingOnly };

UCLASS()
class TANKSIM_API ATigerMechanism : public AActor
{
	GENERATED_BODY()

public:
	ATigerMechanism();

	/** Crankshaft speed (rpm); the console variable TankSim.EngineRpm wins when it is >= 0. */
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

	/** Turret by the oil motor (deg/s, + = left; at most 6). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger", meta = (ClampMin = "-6", ClampMax = "6"))
	float TraverseRate = 0.f;

	/** Turret by the hand wheels (deg/s, + = left); half a degree per turn of the wheel. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger", meta = (ClampMin = "-1", ClampMax = "1"))
	float HandTraverseRate = 0.f;

	/** Gun (deg/s, + = up). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger", meta = (ClampMin = "-2", ClampMax = "2"))
	float ElevationRate = 0.f;

	/** 1 = real time; smaller values show the engine in slow motion. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger", meta = (ClampMin = "0", ClampMax = "1"))
	float TimeScale = 1.f;

	/** Time for a change of gear or steering (s), estimated. Rings out, shafts to the new speeds, claws lined up, rings in; no mesh slips. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger", meta = (ClampMin = "0.01", ClampMax = "5"))
	float ShiftSeconds = 0.8f;

	/** Recoil and run-out of the gun (s). Estimated, no source: only the length of the recoil is documented. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger", meta = (ClampMin = "0.02", ClampMax = "1"))
	float RecoilSeconds = 0.1f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger", meta = (ClampMin = "0.1", ClampMax = "5"))
	float RunOutSeconds = 0.9f;

	/** Run in the editor viewport without playing. Switching it off puts every part back to the CAD position. */
	UPROPERTY(EditAnywhere, Transient, BlueprintReadWrite, Category = "Tiger")
	bool bPreviewInEditor = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger")
	bool bShowStatus = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Tiger")
	bool bKeys = true;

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
	bool SetChannels(const TArray<double>& Values);

	UFUNCTION(BlueprintCallable, Category = "Tiger")
	TArray<double> GetChannels() const { return Channels; }

	/** Run on by this time (s, real time) as Tick does. */
	UFUNCTION(BlueprintCallable, Category = "Tiger")
	void Advance(float Seconds);

	/** Everything back to the CAD position, all channels 0. */
	UFUNCTION(BlueprintCallable, CallInEditor, Category = "Tiger")
	void ResetPose();

	UFUNCTION(BlueprintCallable, CallInEditor, Category = "Tiger")
	void Fire();

	UFUNCTION(BlueprintCallable, Category = "Tiger")
	void SetCover(ETigerCover Cover);

	/** Speed of the vehicle from the two sprockets (km/h). */
	UFUNCTION(BlueprintCallable, Category = "Tiger")
	float GetSpeedKmh() const;

	virtual void Tick(float DeltaSeconds) override;
	virtual bool ShouldTickIfViewportsOnly() const override { return bPreviewInEditor; }
#if WITH_EDITOR
	virtual void PostEditChangeProperty(FPropertyChangedEvent& Event) override;
#endif

protected:
	virtual void BeginPlay() override;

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

	/** One round of the track; link K stands at K pitches plus the travel. */
	struct FTrack
	{
		TArray<FTerm, TInlineAllocator<3>> Terms;     // in pitches
		int32 StepsPerPitch = 16;
		TArray<FQuat> Rotation;
		TArray<FVector> Location;
		TArray<FName> Names;
		TArray<TWeakObjectPtr<USceneComponent>> Links;
		double Input = TNumericLimits<double>::Max();
	};

	bool Load();
	void Resolve();
	void Pose(bool bAll);
	void SetRow(int32 InGear, ETigerSteer InSteer, TArray<double>& OutRates, TArray<double>& OutRings) const;
	double Sum(TArrayView<const FTerm> Terms) const;
	float EffectiveRpm() const;
	void Bindings();
	void ShowStatus() const;

	void KeySteer(bool bLeft);

	bool bLoaded = false;
	TArray<FName> ChannelNames;
	TArray<FTable> Tables;
	TArray<FMover> Movers;
	TArray<FTrack> Tracks;
	TArray<FName> Covers[2];                      // hidden by NoShell / MovingOnly
	TArray<int32> Gears;
	int32 SteerCount = 0;
	TArray<TArray<double>> SpeedRows, RingRows;   // Gears x Steer
	TArray<int32> RingChannels;
	TArray<TArray<FClaws>> Claws;                 // per gear
	double ClawPitch = 30.0;
	double FanStages[2] = {1.0, 1.5};
	double MmPerSprocketDeg = 0;
	double ElevationMin = 0, ElevationMax = 0, RecoilMax = 0, TraverseMax = 0;
	int32 ChCrank = 0, ChFan = 0, ChOil = 0, ChHand = 0, ChElevation = 0, ChRecoil = 0, ChLeft = 0, ChRight = 0;

	TArray<double> Channels;                      // deg or mm since the CAD position, never wrapped
	TArray<double> Rates, RatesFrom, RatesTo;     // per crank turn, now / before / after the change
	TArray<double> RingsFrom, RingsTo;
	TArray<double> LineUp;                        // still to turn for each joined pair, deg
	double Shift = 1.0;                           // 0..1 through the change
	int32 ShownGear = 0;
	ETigerSteer ShownSteer = ETigerSteer::Straight;
	double RecoilClock = -1.0;
	ETigerCover CoverNow = ETigerCover::All;
};
