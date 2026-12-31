#include "DriveSound.h"

#include "../Mechanism/TigerDrive.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace DriveSound
{
	namespace
	{
		constexpr double Pi = 3.14159265358979323846;
		constexpr double Block = static_cast<double>(TANKSND_BLOCK) / TANKSND_SAMPLE_RATE;
		double Clamp(double X, double A, double B) { return X < A ? A : X > B ? B : X; }
		double Mix(double A, double B, double U) { return A + (B - A) * U; }
	}

	int SteerOf(int Steer)
	{
		static const int Of[5] = {TANKSND_STEER_NONE, TANKSND_STEER_LC, TANKSND_STEER_LB, TANKSND_STEER_RC, TANKSND_STEER_RB};
		return Steer < 0 || Steer > 4 ? TANKSND_STEER_NONE : Of[Steer];
	}

	void Read(const TigerDrive::FDrive& Drive, const TigerDrive::FInput& In, FMoment& Out)
	{
		const TigerDrive::FParams& P = Drive.Params();
		const TigerDrive::FVec O = Drive.Origin(), X = Drive.Rotation().Rotate({1, 0, 0});
		tanksnd_vehicle_motion& M = Out.Motion;
		M.pose[0] = O.X;
		M.pose[1] = O.Y;
		M.pose[2] = std::atan2(X.Y, X.X);
		M.accel[0] = Drive.Shaken().X;
		M.accel[1] = Drive.Shaken().Y;
		M.accel[2] = Drive.Shaken().Z;
		M.drive.crank = Drive.Crank;
		M.drive.gear = In.Gear;
		for (int Side = 0; Side < 2; ++Side)
		{
			M.drive.sprocket[Side] = Drive.Side[Side];
			for (int K = 0; K < TigerDrive::Stations; ++K)
			{
				const TigerDrive::FWheel& W = Drive.Wheels[Side][K];
				const bool bEnd = K == 0 || K == TigerDrive::Stations - 1;
				const double Rubber = bEnd && W.Rise > P.BumpTravel ? P.BumpStiffness * (W.Rise - P.BumpTravel) : 0;
				const double Hard = W.Rise > P.MaxTravel[K] ? P.MaxStiffness * (W.Rise - P.MaxTravel[K]) : 0;
				M.wheel_rise[Side][K] = W.Rise;
				M.wheel_rate[Side][K] = W.Rate;
				M.wheel_load[Side][K] = W.Load / Drive.RestLoadOf(K);
				M.stop_force[Side][K] = Rubber + Hard;
				M.slide[Side][K] = W.Slide;
			}
			M.end_force[Side][0] = Drive.EndLoad(Side, true);
			M.end_force[Side][1] = Drive.EndLoad(Side, false);
			for (int K = 0; K < 10; ++K)
			{
				M.hit[Side][K] = Drive.Hit(Side, K).Speed;
				Out.HitAge[Side][K] = Drive.Hit(Side, K).Age;
			}
		}
		Out.Input.driver.throttle = Drive.Fuel;
		Out.Input.driver.clutch_pedal = In.bShifting || In.Gear == 0 ? 1 : 1 - Drive.Clutch;       // the model lets go at once
		Out.Input.driver.brake_l = Drive.BrakeOn[0];
		Out.Input.driver.brake_r = Drive.BrakeOn[1];
		Out.Input.driver.steer = SteerOf(In.Steer);
		Out.FanStage = In.FanStage == 2 ? 2 : 1;             // tanksnd has no fans at rest: with the clutches out they are still heard
		Out.Engine = !In.bIgnition ? (In.bHandCranks ? TANKSND_ENGINE_HAND_CRANK : TANKSND_ENGINE_STOP) : In.StartTime < 0 ? TANKSND_ENGINE_RUN
			: In.StartLevel < 0 ? TANKSND_ENGINE_START : TANKSND_ENGINE_HAND_LEVER;
		Out.HandCrankRpm = In.HandCrankRpm;
	}

	double FLand::At(double Distance) const
	{
		const double Place = Length > 0 ? Clamp(Distance / Length, 0, 1) * (Num - 1) : 0;
		const int K = Place < Num - 2 ? static_cast<int>(Place) : Num - 2;
		return Mix(High[K], High[K + 1], Place - K);
	}

	bool FMoment::AddImpact(const tanksnd_hit& Impact, double Age)
	{
		if (NumImpacts == MaxImpacts)
		{
			return false;
		}
		ImpactAge[NumImpacts] = Age;
		Impacts[NumImpacts++] = Impact;
		return true;
	}

	void FTimeline::Add(const FMoment& Moment)
	{
		if (Num > 0 && Moment.Time <= At(Num - 1).Time)
		{
			return;
		}
		const bool bNew = Num == 0 || Moment.Time - At(Num - 1).Time > Gap;
		// at once like a shot, which left at the start of its frame; within the frame at their time
		for (int K = 0; K < Moment.NumImpacts && NumImpacts < FMoment::MaxImpacts; ++K)
		{
			tanksnd_hit& Impact = Impacts[NumImpacts++];
			Impact = Moment.Impacts[K];
			Impact.delay_s = bNew ? 0 : Clamp(Moment.Time - Moment.ImpactAge[K] - At(Num - 1).Time, 0, 0.1);
		}
		FMoment& M = Moments[Num % Size];
		M = Moment;
		M.Motion.drive.jump = M.Motion.drive.jump || bNew ? 1 : 0;
		++Num;
		SinceAdd = 0;
		if (Moment.bFires)
		{
			bShot = true;
			Shot = Moment.Shot;
		}
		bPulled[0] = bPulled[0] || Moment.Coax.bFires;
		bPulled[1] = bPulled[1] || Moment.Hull.bFires;
		if (Index >= 0 && Num - Index >= Size)
		{
			Index = -1;                       // nobody has read for a long time
		}
	}

	void FTimeline::Between(const FMoment& A, const FMoment& B, double U, FMoment& Out) const
	{
		Out = A;                              // gear, steering, fan stage: as they were
		const double T = B.Time - A.Time;
		const tanksnd_vehicle_motion &Ma = A.Motion, &Mb = B.Motion;
		tanksnd_vehicle_motion& M = Out.Motion;
		M.drive.jump = 0;
		M.drive.crank = Mix(Ma.drive.crank, Mb.drive.crank, U);
		M.pose[0] = Mix(Ma.pose[0], Mb.pose[0], U);
		M.pose[1] = Mix(Ma.pose[1], Mb.pose[1], U);
		M.pose[2] = Ma.pose[2] + U * std::remainder(Mb.pose[2] - Ma.pose[2], 2 * Pi);
		double Blow = -1;                     // when the track ran into something on the way, 0 to 1
		for (int K = 0; K < 4; ++K)
		{
			if (Mb.hit[K / 2][8 + K % 2] != 0) { Blow = 1 - B.HitAge[K / 2][8 + K % 2] / T; }
		}
		for (int K = 0; K < 3; ++K) { M.accel[K] = Blow < 0 ? Mix(Ma.accel[K], Mb.accel[K], U) : U < Blow ? Ma.accel[K] : Mb.accel[K]; }
		for (int S = 0; S < 2; ++S)
		{
			M.drive.sprocket[S] = Mix(Ma.drive.sprocket[S], Mb.drive.sprocket[S], U);
			for (int K = 0; K < 8; ++K)
			{
				// cubic with the rates at both ends
				const double Y0 = Ma.wheel_rise[S][K], Y1 = Mb.wheel_rise[S][K], R0 = Ma.wheel_rate[S][K] * T, R1 = Mb.wheel_rate[S][K] * T;
				const double C2 = 3 * (Y1 - Y0) - 2 * R0 - R1, C3 = 2 * (Y0 - Y1) + R0 + R1;
				M.wheel_rise[S][K] = Y0 + U * (R0 + U * (C2 + U * C3));
				M.wheel_rate[S][K] = (R0 + U * (2 * C2 + 3 * U * C3)) / T;
				M.wheel_load[S][K] = Mix(Ma.wheel_load[S][K], Mb.wheel_load[S][K], U);
				M.stop_force[S][K] = Mix(Ma.stop_force[S][K], Mb.stop_force[S][K], U);
				M.slide[S][K] = Mix(Ma.slide[S][K], Mb.slide[S][K], U);
			}
			for (int K = 0; K < 2; ++K)
			{
				// a blow does not wait for the next frame
				M.end_force[S][K] = Mb.hit[S][8 + K] == 0 ? Mix(Ma.end_force[S][K], Mb.end_force[S][K], U) : U < Blow ? Ma.end_force[S][K] : Mb.end_force[S][K];
			}
		}
		const tanksnd_vehicle_input &Ia = A.Input, &Ib = B.Input;
		Out.Input.driver.throttle = Mix(Ia.driver.throttle, Ib.driver.throttle, U);
		Out.Input.driver.clutch_pedal = Ib.driver.clutch_pedal;        // the speeds on the way to B come from B's clutch
		Out.Input.driver.brake_l = Mix(Ia.driver.brake_l, Ib.driver.brake_l, U);
		Out.Input.driver.brake_r = Mix(Ia.driver.brake_r, Ib.driver.brake_r, U);
		Out.Input.traverse_pedal = Mix(Ia.traverse_pedal, Ib.traverse_pedal, U);
		Out.Input.turret_azimuth = Mix(Ia.turret_azimuth, Ib.turret_azimuth, U);
		for (int K = 0; K < 3; ++K)
		{
			Out.Listener.pos[K] = Mix(A.Listener.pos[K], B.Listener.pos[K], U);
			Out.Listener.left[K] = Mix(A.Listener.left[K], B.Listener.left[K], U);
		}
		Out.Floor = Mix(A.Floor, B.Floor, U);
	}

	bool FTimeline::Next(FMoment& Out)
	{
		if (Num == 0)
		{
			return false;
		}
		SinceAdd += Block;
		const double Last = At(Num - 1).Time;
		const long long Was = Index;
		bool bJump = false;
		if (Index < 0)                        // start at the oldest moment that is not too old
		{
			Index = Num - 1;
			Now = Last;
			bJump = true;
		}
		else
		{
			// runs with the sound; the distance to the last moment is drawn gently to what it should be
			Now += Block * Clamp(1 + 2 * (Last - Behind - Now), 0.5, 1.5);
			Now = Now < Last ? Now : Last;
			while (Index + 1 < Num && At(Index + 1).Time <= Now)
			{
				++Index;
				bJump = bJump || At(Index).Motion.drive.jump != 0;
			}
			if (Index + 1 < Num && At(Index + 1).Motion.drive.jump && At(Index + 1).Time - At(Index).Time > Gap)
			{
				++Index;                      // nothing happened in the hole: do not play it
				Now = At(Index).Time;
				bJump = true;
			}
		}
		const FMoment& A = At(Index);
		const FLand* To = &A.Land;
		double U = 0;
		if (Index + 1 < Num && !At(Index + 1).Motion.drive.jump)
		{
			const FMoment& B = At(Index + 1);
			U = Clamp((Now - A.Time) / (B.Time - A.Time), 0, 1);
			Between(A, B, U, Out);
			To = &B.Land;
		}
		else
		{
			Out = A;
		}
		Out.Motion.drive.jump = bJump ? 1 : 0;
		Hits(bJump ? Index : Was, Out);
		Out.Time = Now;
		Out.bFires = bShot;                   // at once, not Behind: nothing has to be read between two moments
		Out.Shot = bShot ? Shot : At(Num - 1).Shot;
		bShot = false;
		Out.Coax = At(Num - 1).Coax;
		Out.Hull = At(Num - 1).Hull;
		Out.Coax.bFires = Out.Coax.bFires || bPulled[0];
		Out.Hull.bFires = Out.Hull.bFires || bPulled[1];
		std::copy_n(At(Num - 1).HullAim, 2, Out.HullAim);
		bPulled[0] = bPulled[1] = false;
		Out.NumImpacts = NumImpacts;
		std::copy_n(Impacts, NumImpacts, Out.Impacts);
		NumImpacts = 0;
		PlaceListener(Out, bJump, A.Land, *To, U);
		return true;
	}

	/** The blows whose time has come, each one once. */
	void FTimeline::Hits(long long From, FMoment& Out)
	{
		std::memset(Out.Motion.hit, 0, sizeof(Out.Motion.hit));
		for (long long I = From; I <= Index + 1 && I < Num; ++I)
		{
			FMoment& M = Moments[I % Size];
			for (int S = 0; S < 2; ++S)
			{
				for (int K = 0; K < 10; ++K)
				{
					double& Hit = M.Motion.hit[S][K];
					if (Hit > 0 && M.Time - M.HitAge[S][K] <= Now)
					{
						Out.Motion.hit[S][K] = Hit > Out.Motion.hit[S][K] ? Hit : Out.Motion.hit[S][K];
						Hit = -Hit;          // heard
					}
				}
			}
		}
	}

	void FTimeline::PlaceListener(FMoment& M, bool bCut, const FLand& From, const FLand& To, double U)
	{
		tanksnd_vehicle_listener& L = M.Listener;
		if (M.bListenerFollows)
		{
			// Turning such a camera is no motion, and neither is the wheel of the mouse: only the distance
			// from the middle of the vehicle counts for the ear, and that changes slowly
			const double C[3] = {M.Motion.pose[0] - 1.6 * std::cos(M.Motion.pose[2]), M.Motion.pose[1] - 1.6 * std::sin(M.Motion.pose[2]), 1.3};
			const double D[3] = {L.pos[0] - C[0], L.pos[1] - C[1], L.pos[2] - C[2]};
			const double R = std::sqrt(D[0] * D[0] + D[1] * D[1] + D[2] * D[2]);
			const double Step = 5.0 * Block;
			Distance = bCut || Distance < 0 ? R : Distance + Clamp(R - Distance, -Step, Step);
			const double S = R > 0.1 ? Distance / R : 1;
			for (int K = 0; K < 3; ++K)
			{
				L.pos[K] = C[K] + S * D[K];
			}
		}
		else
		{
			Distance = -1;
		}
		if (From.Num >= 2)
		{
			const double Far = std::hypot(L.pos[0] - M.Motion.pose[0], L.pos[1] - M.Motion.pose[1]);
			for (int K = 0; K < FLand::Most; ++K)
			{
				const double X = Far * K / (FLand::Most - 1), Z = From.At(X);
				M.Land.High[K] = static_cast<float>(To.Num >= 2 ? Mix(Z, To.At(X), U) : Z);
			}
			M.Land.Num = FLand::Most;
			M.Land.Length = Far;
			L.pos[2] += M.Floor - M.Land.High[FLand::Most - 1];
		}
		L.pos[2] = L.pos[2] > 0.1 ? L.pos[2] : 0.1;
		const double N = std::sqrt(L.left[0] * L.left[0] + L.left[1] * L.left[1] + L.left[2] * L.left[2]);
		for (double& X : L.left)
		{
			X = N > 1e-6 ? X / N : 0;
		}
		// the listener of some blocks ago
		if (bCut)
		{
			LateNum = 0;
		}
		for (int K = MaxLag; K > 0; --K)
		{
			Late[K] = Late[K - 1];
		}
		Late[0] = L;
		LateNum = LateNum <= MaxLag ? LateNum + 1 : LateNum;
		L = Late[LateNum > ListenerLag ? ListenerLag : LateNum - 1];
	}
}
