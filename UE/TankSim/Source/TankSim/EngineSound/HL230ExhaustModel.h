// HL 230 exhaust sound model, first version (engine independent C++).
//
// Same model as sound/engine_sound.py, step for step and with the same random
// numbers, so the two can be compared sample by sample (sound/cpp_check):
//   firing notification -> closed-cycle thermodynamics -> state at exhaust valve opening
//   -> per-sample blowdown through the valve (implicit with the pipe)
//   -> digital waveguide of runners, manifold, pipe and two-chamber muffler per bank
//   -> open-end reflection and monopole radiation (pressure in Pa).
// No recorded material is used. The parameters come from cad/params/*.yaml through
// HL230SoundParamsData.h (written by sound/gen_ue_params.py).
//
// Not real-time safe to construct (allocates); Process* allocate nothing.
// No std containers: UE's Live Coding cannot link the C++ library's exception helpers.

#pragma once

#include <cstddef>
#include <cstdint>

namespace HL230Sound
{
	struct FParams
	{
		// engine geometry (engine.yaml)
		double Bore, Stroke, CompressionRatio, RodLength;
		int FiringOrder[12];
		// valves
		double ExhaustOpen, ExhaustClose, IntakeClose, ExhaustLiftMax, ExhaustValveDiameter,
			DischargeCoefficient, PortAreaLimit;
		// cycle
		double Gamma, GasConstant, IntakeTemperature, FullLoadIntakePressure, AirFuelRatio, FuelLhv,
			HeatReleaseEfficiency, WiebeA, WiebeM, BurnDurationBase, BurnDurationPer1000Rpm, IgnitionDelay,
			AdvanceMax, AdvanceStartRpm, AdvanceFullRpm, FmepA, FmepB, FmepC, ExhaustBackPressure, NoloadIntakeFloor;
		// cycle-to-cycle variation and flow noise
		double HeatSigmaFullLoad, HeatSigmaNoLoad, PhaseSigma, FlowNoise;
		uint32_t Seed;
		// gas
		double AmbientPressure, AmbientTemperature, ExhaustGamma, ManifoldTemperature, PipeTemperature,
			MufflerTemperature, WallLossScale;
		// exhaust pipes (per bank)
		double RunnerLength, RunnerDiameter, ManifoldDiameter, ManifoldClosedEnd, CylinderPitch, ManifoldTail,
			PipeLength, PipeDiameter;
		// muffler
		double MufflerLength, MufflerDiameter, BafflePosition, BaffleHoleArea, BaffleThickness, BaffleLoss,
			OutletLength, OutletDiameter;
		// radiation and output
		double EndReflectionAtKa1, EndCorrection, OutletHeight, OutletOffset;
		double ListenerDistanceBehind, ListenerHeight;
		double SampleRate, FullScalePressure, UeReferenceDistance, UeFullScalePressure;
	};

	/** Parameters from the YAML files (HL230SoundParamsData.h). */
	FParams DefaultParams();

	/** Same generator as the Python side. */
	struct FXorShift32
	{
		uint32_t X = 1;
		double Uniform();
		double Gauss();
	};

	/** Owning array of doubles, zero-filled (no std containers, no exceptions). */
	class FBuffer
	{
	public:
		FBuffer() = default;
		FBuffer(const FBuffer&) = delete;
		FBuffer& operator=(const FBuffer&) = delete;
		~FBuffer() { delete[] Data; }
		void Assign(size_t N)
		{
			delete[] Data;
			Data = new double[N]();
			Size = N;
		}
		double& operator[](size_t I) { return Data[I]; }
		double operator[](size_t I) const { return Data[I]; }

	private:
		double* Data = nullptr;
		size_t Size = 0;
	};

	/** Compressible orifice flow function, tabulated. */
	class FPsiTable
	{
	public:
		static constexpr int N = 4096;
		void Init(double G);
		double operator()(double Pr) const;
		static double Exact(double Pr, double G);

	private:
		double Crit = 0.0, Choked = 0.0, Scale = 0.0;
		double Tab[N];
	};

	/** Cylinder geometry and the closed-cycle thermodynamics. */
	class FCycle
	{
	public:
		void Init(const FParams& P);
		double Volume(double PhiDeg) const;
		double DVolume(double PhiDeg) const;  // m3 per degree
		double Advance(double Rpm) const;
		double Fmep(double Rpm) const;
		double Wiebe(double Phi, double Start, double Dur) const;
		/** IVC -> EVO. Returns false never; outputs p, T, mass at EVO and closed-cycle IMEP. */
		void ClosedCycle(double Rpm, double PIvc, double HeatScale, double Phase,
			double& OutP, double& OutT, double& OutMass, double& OutImep) const;
		double Bmep(double Rpm, double PIvc) const;
		double NoloadIntake(double Rpm) const;
		double Power(double Rpm, double PIvc) const;

		double Crank = 0, Rod = 0, Area = 0, Vd = 0, Vc = 0, G = 0, R = 0, PFull = 0, Ivc = 0, Evo = 0;

	private:
		const FParams* Prm = nullptr;
	};

	/** One cylinder bank: runners -> manifold -> pipe -> muffler -> outlet. */
	class FBank
	{
	public:
		void Init(const FParams& P, double Fs);
		void Arrive();
		double Scatter();  // returns outlet volume velocity (m3/s, outward)
		double ValveWave(int K) const { return ArrA[RunnerIx[K]]; }

		double U[6] = {0, 0, 0, 0, 0, 0};
		double PValve[6] = {0, 0, 0, 0, 0, 0};
		double RunnerZ = 0.0;
		/** A section shorter than one sample was lengthened (parameters need fixing). */
		bool bShortSection = false;

	private:
		struct FSection
		{
			double C = 0, Y = 0, Z = 0, D = 0, G = 0, B = 0, Lf = 0.0, Lb = 0.0, Df = 0;
			int Di = 0;
			FBuffer Fwd, Bwd;
			uint64_t Mask = 0;
		};
		static constexpr int MaxSections = 20;
		static constexpr int MaxNodes = 20;
		enum EKind { Closed, Source, Junction, Open };
		struct FEnd { int Section; int End; };  // End 0 = a, 1 = b
		struct FNode { EKind Kind; int NumEnds; FEnd Ends[3]; };

		int AddSection(double Length, double Area, double Temp, double LossExtra);

		const FParams* Prm = nullptr;
		double Fs = 48000.0;
		FSection Sections[MaxSections];
		int NumSections = 0;
		FNode Nodes[MaxNodes];
		int NumNodes = 0;
		double ArrA[MaxSections] = {};
		double ArrB[MaxSections] = {};
		int RunnerIx[6] = {0, 0, 0, 0, 0, 0};
		double OpenB = 0.0, OpenState = 0.0, UOut = 0.0;
		uint64_t Count = 0;
	};

	/** 12 cylinders, 2 banks. */
	class FExhaustModel
	{
	public:
		explicit FExhaustModel(const FParams& InParams);

		/** One sample. Returns the pressure 1 m from one outlet, both banks summed (Pa).
		 *  ExtraAngleDeg is added to the crank step of this sample (phase locking in UE). */
		double ProcessSample(double ExtraAngleDeg = 0.0);

		double Rpm = 0.0;     // set before ProcessSample
		double Load = 0.0;    // 0 = no load (idle / free running) .. 1 = full load
		double Theta = 0.0;   // crank angle in the cycle, 0..720 (same as EngineCrankDriver)
		double DUDt[2] = {0.0, 0.0};
		double Rho0 = 1.2;
		double Fs = 48000.0;

		/** Firings since construction, and the last cylinder that fired (1..12). */
		int64_t FiredCount = 0;
		int LastFired = 0;
		/** Optional callback on every firing (sample index, cylinder 1..12), for checks. */
		void (*OnFired)(void* Context, int64_t Sample, int Cylinder) = nullptr;
		void* OnFiredContext = nullptr;
		/** Optional: whether the next cylinder burns. Without it every one does; one that does not only pumps air. */
		bool (*Burns)(void* Context) = nullptr;
		void* BurnsContext = nullptr;
		/** The throttle stands at its idling stop, the engine is starting or running out: the same air per second at
		 *  any speed, so that the intake pipe fills up below the idling speed. */
		bool bIdleStop = false;

		const FCycle& Cycle() const { return Cyc; }
		double IntakePressure() const;

	private:
		void Fire(int Cyl);
		double ValveArea(double Phi) const;
		double ValveFlow(double AreaEff, double Pc, double Tc, double A, double Z) const;

		FParams P;
		FCycle Cyc;
		FPsiTable Psi;
		FBank Banks[2];
		FXorShift32 Rng;
		double FireDeg[12];
		bool HasPending[12];
		double Pending[12][3];
		bool Live[12];
		double State[12][3];
		double UPrev[2] = {0.0, 0.0};
		double NoloadTab[65];
		double RhoMan = 0.0;
		int64_t SampleIndex = 0;
	};
}
