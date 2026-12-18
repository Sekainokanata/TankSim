// HL 230 intake sound model for engine v1 (engine independent C++).
//
// Same model as sound/intake_sound.py, step for step and with the same random numbers
// (checked sample by sample by v1entry/check.py):
//   intake valve as a compressible orifice, implicit with its runner, cylinder gas advanced
//   every sample -> 4 carburettors, each a digital waveguide: 3 runners -> manifold ->
//   throttle (quasi-steady compressible orifice, choking included, area set so that the mean
//   manifold pressure is the exhaust model's intake-valve-closing pressure for the current
//   rpm and load) -> carburettor horn -> duct -> air cleaner -> outlet -> open end
//   -> jet noise of the throttle gap (Lighthill) -> monopole radiation of the 4 outlets.
// Added 2026-12-18 in the Duet cloud (review v3 from the main project). The exhaust model and its random
// numbers are untouched: the intake has its own generator (intake seed).
//
// Not real-time safe to construct (allocates); ProcessSample allocates nothing.
// No std containers (UE Live Coding, as HL230ExhaustModel).

#pragma once

#include "HL230ExhaustModel.h"

namespace HL230Sound
{
	struct FIntakeParams
	{
		double ValveOpen, ValveDiameter, LiftMax, DischargeCoefficient, PortAreaLimit, ResidualTemperature,
			AirTemperature, Gamma, RunnerLength, RunnerDiameter, PlenumVolume, PlenumLength, CarbArea, CarbLength,
			ThrottleCd, DuctLengthFront, DuctLengthRear, DuctDiameter, CleanerVolume, CleanerDiameter,
			OutletLength, OutletDiameter, TrimTime, ThroatDiameter, ThroatsPerCarb, HissLighthillK, HissStrouhal,
			WallLossScale, FlowNoise;
		int HissUpdate;
		uint32_t Seed;
	};

	/** Intake parameters from engine_sound.yaml (written by sound/gen_ue_params.py). */
	FIntakeParams DefaultIntakeParams();

	/** One carburettor: runners x3 -> plenum -> throttle -> horn -> duct -> cleaner -> outlet. */
	class FIntakeUnit
	{
	public:
		void Init(const FParams& P, const FIntakeParams& I, double Fs, bool bFront);
		void FillDc(double PGauge);
		void SetDc(double PGauge);
		void Arrive();
		double Scatter();  // returns outlet volume velocity (m3/s, outward)

		static constexpr int NumSec = 8;
		enum { R1 = 0, R2 = 1, R3 = 2, PL = 3, H = 4, D = 5, CL = 6, O = 7 };

		struct FSection
		{
			double C = 0, Y = 0, Z = 0, D = 0, G = 0, B = 0, Lf = 0.0, Lb = 0.0, Df = 0;
			int Di = 0;
			FBuffer Fwd, Bwd;
			uint64_t Mask = 0;
			size_t Size = 0;
		};
		FSection Sections[NumSec];
		double ArrA[NumSec] = {};
		double ArrB[NumSec] = {};
		double DcH[NumSec] = {};
		double U[3] = {0, 0, 0};   // volume velocity from each valve into its runner
		double Ut = 0.0;           // volume velocity through the throttle into the manifold
		double PHiss = 0.0;        // throttle jet noise written into the horn (Pa, wave variable)
		double Hiss[6] = {0, 0, 0, 0, 0, 0};  // b0 b1 b2 a1 a2 (0 = no low-pass), noise scale
		double Hz[5] = {0, 0, 0, 0, 0};       // previous noise value, x1 x2 y1 y2
		bool bShortSection = false;

	private:
		void AddSection(int Index, double Length, double Area, double Temp, const FParams& P, const FIntakeParams& I);
		double Fs = 48000.0;
		double OpenB = 0.0, OpenState = 0.0, UOut = 0.0;
		uint64_t Count = 0;
	};

	/** 12 intake valves, 4 carburettors. Set Rpm and Load, call ProcessSample once per sample. */
	class FIntakeModel
	{
	public:
		FIntakeModel(const FParams& InParams, const FIntakeParams& InIntake);

		/** One sample. Returns the pressure 1 m from the intake grille (Pa), the 4 outlets summed.
		 *  ExtraAngleDeg as in FExhaustModel (keep both models on the same crank angle). */
		double ProcessSample(double ExtraAngleDeg = 0.0);

		double Rpm = 0.0;
		double Load = 0.0;
		double Theta = 0.0;          // crank angle 0..720, the same as FExhaustModel::Theta
		double DMDt[4] = {0, 0, 0, 0};
		double ThrottleArea = 0.0;   // last throttle area (m2), for checks
		double Trim = 0.0;
		double Fs = 48000.0;

		double ManifoldTarget() const;
		double ManifoldPressure(int Unit) const;

	private:
		double ThrottleAreaFor(double Pm) const;
		double ValveArea(double Phi) const;
		double ValveFlow(double Area, double Pc, double Tc, double A, double Z) const;
		double ThrottleFlow(double Area, double Am, double Zm, double Ah, double Zh) const;
		void HissCoefficients(FIntakeUnit& U, double Area);

		FParams P;
		FIntakeParams I;
		FCycle Cyc;
		FPsiTable PsiC, PsiA;
		FIntakeUnit Units[4];
		FXorShift32 Rng;
		double FireDeg[12];
		bool Live[12];
		double State[12][3];
		double UPrev[4] = {0, 0, 0, 0};
		double NoloadTab[65];
		double Ivo = 0, Ivc = 0, Evc = 0, RhoRef = 0, MPerPa = 0, TrimRate = 0, PTarget = 0, PmTau = 0,
			PmLp1 = 0, PmLp2 = 0, GapPerimeter = 0;
		int64_t Ns = 0;
		bool bStarted = false;
	};
}
