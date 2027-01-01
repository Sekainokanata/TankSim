// The eyes of the crew: the gunner at the sight TZF 9b (SightPicture.h) and beside it, the commander at the slits of the cupola
// and with his head out of the hatch, the loader, the driver behind his visor and at the periscope in his hatch, the radio operator at the sight KZF 2 of his machine gun and beside it.
//
// ATigerMechanism owns it, asks it where the camera is while one of these views is on, and turns the turret and the gun as
// fast as the hands of the gunner do (Turn). The values come from Content/TankSim/Crew/crew.txt (cad/build_crew.py).
//
// In the sight the camera stands where the front lens is, parallel to the bore, and moves with the gun but not with its recoil. It sees
// just the field of the sight; the plates of the sight and the dark around it are drawn over the picture. Both sights have the size on the screen
// that goes with their magnification.

#pragma once

#include "CoreMinimal.h"
#include "../Shots/TigerShots.h"
#include "SightPicture.h"

class APlayerController;
class SWidget;
class UCameraComponent;
class UPointLightComponent;
class UWorld;
struct FMinimalViewInfo;

enum class ETigerCrewView : uint8 { None, Sight, Gunner, Commander, Hatch, Loader, Driver, HullSight, Radio, Periscope, Count };

/** What the picture of the sight is drawn from. */
struct FTigerSightState
{
	Sight::FSight Optic;
	Sight::FBallSight Ball;                       // of the machine gun in the front plate
	double Turn = 0;                              // deg, of the range plate
	bool bPicture = false, bBall = false;         // one of the sights is looked through, and which; otherwise only the text is there
	bool bWindow = false;                         // a periscope without lenses: a hole in the dark
	double Window[2] = {}, Blur = 0, Upright = 1;  // tangents: half of the hole to the side and up, half of its soft edge, half of the screen upright
	FString Text;
};

class FTigerCrew
{
public:
	/** The camera is changed only while one of the views is on. */
	FTigerCrew(AActor& InOwner, UCameraComponent& InCamera);
	~FTigerCrew();

	/** False when the values are not there; the reason goes into the log. */
	bool Load(const Shot::FParams& Shots);
	void Go(ETigerCrewView To);
	ETigerCrewView View() const { return Now; }
	/** The head is outside the armour. */
	bool Outside() const { return Now == ETigerCrewView::Hatch; }

	/** The time goes on for the gunner's hands (s of the game); gives how fast they turn the turret and the gun, deg/s, + = left, up. */
	FVector2D Turn(double Dt);
	/** The same for the machine gun in the front plate. */
	FVector2D TurnHullGun(double Dt);
	/** 0 shut .. 1 open: the hatch of the commander. */
	double HatchOpen() const { return Open; }

	/** Puts the camera where the eyes are. MouseX, MouseY: how far the mouse has gone. Below: for the corner of the picture in the sight. */
	void Move(double Seconds, const FTigerGunPose& Gun, APlayerController& Player, double MouseX, double MouseY, const FString& Below);
	void Clip(FMinimalViewInfo& Info) const;

	/** Deg to the left and up. */
	void LookTo(double Left, double Up);
	/** The knob of the range, in clicks of 50 m. */
	void Click(int32 Clicks);
	void SetRange(Sight::EScale Scale, double Range);
	/** From the scale of the gun to that of the machine gun and back. */
	void NextScale();

	/** For tests: view, scale, range (m), how far the spikes are down (mil), place of the eye (cm, world), and the direction from there over the
	 *  middle spike (in the sight). */
	TArray<double> State() const;

private:
	/** A place of the eyes; m, deg, right-handed. */
	struct FSeat
	{
		bool bTurret = false;
		FVector Pivot = FVector::ZeroVector;
		double Forward = 0, Stoop = 0;
		double Yaw[2] = {}, Pitch[2] = {}, Look[2] = {};
		double Lamp[2] = {}, White = 6500;        // lumens and K of each lamp; K of the light the eyes are used to
		int32 Lamps[2] = {0, 4};                  // of LampPlaces: from this one to before that one
		// The driver takes his head back from the visor to look at what is around him: so far from it (yaw, pitch) he stays, and then to there.
		bool bBack = false;
		double Slit[2] = {}, BackForward = 0;
		FVector Back = FVector::ZeroVector;
	};

	void Light(ETigerCrewView For);
	/** The camera in a sight whose line lies like that in the frame of the vehicle; Lens: radius of the front lens, m. */
	void Through(const Sight::FPicture& Sight, const FTigerGunPose& Gun, const FVector& Eye, const FQuat& Aim, double Lens);
	void ShowCorner(bool bOn);
	/** 0 at the slit or the visor .. 1 the head is back. */
	double Away(const FSeat& Seat) const;
	FVector2D Screen() const;

	TWeakObjectPtr<AActor> Owner;
	TWeakObjectPtr<UCameraComponent> Camera;
	TArray<TWeakObjectPtr<UPointLightComponent>> Lamps;
	TArray<FVector> LampPlaces;                   // m, vehicle frame with the turret forward: four in the turret, then those of the driver and of the radio operator
	TSharedPtr<FTigerSightState> Shown;
	TSharedPtr<SWidget> Widget;
	Sight::FWheels Hands, Shoulder;               // of the gunner, of the radio operator
	FSeat Seats[static_cast<int32>(ETigerCrewView::Count)];
	FVector Objective = FVector::ZeroVector;      // m, from the trunnion
	FVector Ball = FVector::ZeroVector, BallObjective = FVector::ZeroVector;       // m: vehicle frame; from there with the gun straight
	double ClipSight = 17, ClipNear = 2;          // cm
	double Pupil = 0.0075, BallPupil = 0.004, Glare = 0, Wide = 80, HatchSeconds = 1, SlitExposure = 0, BackExposure = 0;
	double BallExposure = 0.0;                    // EV100, the darkest that the eye behind the KZF 2 gets used to
	ETigerCrewView Now = ETigerCrewView::None;
	double Yaw = 0, Pitch = 0;                    // of the look, deg, + = left, up
	double Ranges[2] = {1000, 400};               // m, set on each scale
	Sight::EScale Scale = Sight::Gun;
	double Open = 0;
	float OutsideFov = 60.f;
};
