// See HL230ExhaustModel.h. Every step mirrors sound/engine_sound.py, in the same order
// and with the same floating-point expression order, so the outputs agree closely.

#include "HL230ExhaustModel.h"

#include <algorithm>
#include <cmath>

namespace HL230Sound
{
	namespace
	{
		constexpr double Pi = 3.141592653589793;
		constexpr double DegToRad = Pi / 180.0;
		constexpr double NoloadRpm0 = 300.0;
		constexpr double NoloadStep = 50.0;
		constexpr int NoloadN = 65;  // 300..3500 rpm
		constexpr int ValveIter = 24;

		/** Python's float % for a positive modulus. */
		double PyMod(double X, double M)
		{
			double Rm = std::fmod(X, M);
			if (Rm != 0.0 && ((Rm < 0.0) != (M < 0.0)))
			{
				Rm += M;
			}
			return Rm;
		}

		double OnePoleForRatio(double Ratio, double Omega)
		{
			if (Ratio >= 0.999999)
			{
				return 0.0;
			}
			const double R2 = Ratio * Ratio;
			const double K = 1.0 - R2 * std::cos(Omega);
			const double Q = 1.0 - R2;
			return (K - std::sqrt(std::max(K * K - Q * Q, 0.0))) / Q;
		}

		double CircleArea(double D) { return Pi / 4.0 * D * D; }
	}

	// ------------------------------------------------------------------ random

	double FXorShift32::Uniform()
	{
		uint32_t V = X;
		V ^= V << 13;
		V ^= V >> 17;
		V ^= V << 5;
		X = V;
		return V / 4294967296.0;
	}

	double FXorShift32::Gauss()
	{
		const double S = Uniform() + Uniform() + Uniform() + Uniform();
		return (S - 2.0) * std::sqrt(3.0);
	}

	// --------------------------------------------------------------------- psi

	double FPsiTable::Exact(double Pr, double G)
	{
		const double CritRatio = std::pow(2.0 / (G + 1.0), G / (G - 1.0));
		if (Pr <= CritRatio)
		{
			return std::sqrt(G) * std::pow(2.0 / (G + 1.0), (G + 1.0) / (2.0 * (G - 1.0)));
		}
		if (Pr >= 1.0)
		{
			return 0.0;
		}
		if (Pr > 0.999)
		{
			return Exact(0.999, G) * (1.0 - Pr) / 0.001;
		}
		return std::sqrt(2.0 * G / (G - 1.0) * (std::pow(Pr, 2.0 / G) - std::pow(Pr, (G + 1.0) / G)));
	}

	void FPsiTable::Init(double G)
	{
		Crit = std::pow(2.0 / (G + 1.0), G / (G - 1.0));
		Choked = Exact(0.0, G);
		Scale = (N - 1) / (1.0 - Crit);
		for (int I = 0; I < N; ++I)
		{
			Tab[I] = Exact(Crit + I / Scale, G);
		}
		Tab[N - 1] = 0.0;
	}

	double FPsiTable::operator()(double Pr) const
	{
		if (Pr <= Crit)
		{
			return Choked;
		}
		if (Pr >= 1.0)
		{
			return 0.0;
		}
		const double Xp = (Pr - Crit) * Scale;
		const int I = static_cast<int>(Xp);
		if (I >= N - 1)
		{
			return 0.0;
		}
		const double F = Xp - I;
		return Tab[I] * (1.0 - F) + Tab[I + 1] * F;
	}

	// ------------------------------------------------------------------- cycle

	void FCycle::Init(const FParams& InP)
	{
		Prm = &InP;
		const double BoreM = InP.Bore / 1000.0;
		const double StrokeM = InP.Stroke / 1000.0;
		Rod = InP.RodLength / 1000.0;
		Crank = StrokeM / 2.0;
		Area = Pi / 4.0 * std::pow(BoreM, 2);
		Vd = Area * StrokeM;
		Vc = Vd / (InP.CompressionRatio - 1.0);
		G = InP.Gamma;
		R = InP.GasConstant;
		PFull = InP.FullLoadIntakePressure;
		Ivc = InP.IntakeClose;
		Evo = InP.ExhaustOpen;
	}

	double FCycle::Volume(double PhiDeg) const
	{
		const double Th = PhiDeg * DegToRad;
		const double S = std::sin(Th);
		const double X = Crank * (1.0 - std::cos(Th)) + Rod - std::sqrt(std::pow(Rod, 2) - std::pow(Crank * S, 2));
		return Vc + Area * X;
	}

	double FCycle::DVolume(double PhiDeg) const
	{
		const double Th = PhiDeg * DegToRad;
		const double S = std::sin(Th);
		const double C = std::cos(Th);
		const double Lam = Crank / Rod;
		const double Dx = Crank * (S + Lam * S * C / std::sqrt(1.0 - std::pow(Lam * S, 2)));
		return Area * Dx * Pi / 180.0;
	}

	double FCycle::Advance(double Rpm) const
	{
		const double F = (Rpm - Prm->AdvanceStartRpm) / (Prm->AdvanceFullRpm - Prm->AdvanceStartRpm);
		return Prm->AdvanceMax * std::min(std::max(F, 0.0), 1.0);
	}

	double FCycle::Fmep(double Rpm) const
	{
		const double N = Rpm / 1000.0;
		return Prm->FmepA + Prm->FmepB * N + Prm->FmepC * N * N;
	}

	double FCycle::Wiebe(double Phi, double Start, double Dur) const
	{
		if (Phi <= Start)
		{
			return 0.0;
		}
		const double Y = (Phi - Start) / Dur;
		return 1.0 - std::exp(-Prm->WiebeA * std::pow(Y, Prm->WiebeM + 1.0));
	}

	void FCycle::ClosedCycle(double Rpm, double PIvc, double HeatScale, double Phase,
		double& OutP, double& OutT, double& OutMass, double& OutImep) const
	{
		double V = Volume(Ivc);
		const double MAir = PIvc * V / (R * Prm->IntakeTemperature);
		const double Mass = MAir * (1.0 + 1.0 / Prm->AirFuelRatio);
		const double QTot = Prm->HeatReleaseEfficiency * HeatScale * MAir / Prm->AirFuelRatio * Prm->FuelLhv;
		const double Start = -Advance(Rpm) + Prm->IgnitionDelay + Phase;
		const double Dur = Prm->BurnDurationBase + Prm->BurnDurationPer1000Rpm * Rpm / 1000.0;
		double Pr = PIvc;
		double Work = 0.0;
		const double H = 0.5;
		const int Steps = static_cast<int>(std::nearbyint((Evo - Ivc) / H));
		double Phi = Ivc;
		double Xb = Wiebe(Phi, Start, Dur);
		for (int I = 0; I < Steps; ++I)
		{
			const double V0 = Volume(Phi);
			const double V1 = Volume(Phi + H);
			const double Xb1 = Wiebe(Phi + H, Start, Dur);
			const double Dq = QTot * (Xb1 - Xb);
			const double Dv = V1 - V0;
			const double Vm = 0.5 * (V0 + V1);
			const double Dp = ((G - 1.0) * Dq - G * Pr * Dv) / Vm;
			Work += (Pr + 0.5 * Dp) * Dv;
			Pr += Dp;
			Phi += H;
			Xb = Xb1;
		}
		V = Volume(Evo);
		OutP = Pr;
		OutT = Pr * V / (Mass * R);
		OutMass = Mass;
		OutImep = Work / Vd;
	}

	double FCycle::Bmep(double Rpm, double PIvc) const
	{
		double Pe, Te, Me, Imep;
		ClosedCycle(Rpm, PIvc, 1.0, 0.0, Pe, Te, Me, Imep);
		return Imep - (Prm->ExhaustBackPressure - PIvc) - Fmep(Rpm);
	}

	double FCycle::NoloadIntake(double Rpm) const
	{
		double Lo = Prm->NoloadIntakeFloor;
		double Hi = PFull;
		for (int I = 0; I < 30; ++I)
		{
			const double Mid = 0.5 * (Lo + Hi);
			if (Bmep(Rpm, Mid) > 0.0)
			{
				Hi = Mid;
			}
			else
			{
				Lo = Mid;
			}
		}
		return 0.5 * (Lo + Hi);
	}

	double FCycle::Power(double Rpm, double PIvc) const
	{
		return Bmep(Rpm, PIvc) * Vd * 12.0 * Rpm / 120.0;
	}

	// -------------------------------------------------------------------- bank

	int FBank::AddSection(double Length, double SecArea, double Temp, double LossExtra)
	{
		FSection& S = Sections[NumSections];
		const double Gx = Prm->ExhaustGamma;
		const double Rg = Prm->GasConstant;
		S.C = std::sqrt(Gx * Rg * Temp);
		const double Rho = Prm->AmbientPressure / (Rg * Temp);
		S.Y = SecArea / (Rho * S.C);
		S.Z = 1.0 / S.Y;
		S.D = Length / S.C * Fs;
		if (S.D < 1.0)
		{
			S.D = 1.0;  // the Python model refuses such a section; here it is lengthened to one sample
			bShortSection = true;
		}
		const double Radius = std::sqrt(SecArea / Pi);
		const double Scale = Prm->WallLossScale;
		auto Alpha = [Scale, Radius](double F) { return Scale * 3.0e-5 * std::sqrt(F) / Radius; };
		const double FLo = 50.0, FHi = 4000.0;
		S.G = std::exp(-Alpha(FLo) * Length) * LossExtra;
		const double Ratio = std::exp(-(Alpha(FHi) - Alpha(FLo)) * Length);
		S.B = OnePoleForRatio(Ratio, 2.0 * Pi * FHi / Fs);
		size_t Size = 1;
		while (static_cast<double>(Size) < S.D + 4.0)
		{
			Size *= 2;
		}
		S.Fwd.Assign(Size);
		S.Bwd.Assign(Size);
		S.Mask = Size - 1;
		S.Di = static_cast<int>(S.D);
		S.Df = S.D - S.Di;
		S.Lf = 0.0;
		S.Lb = 0.0;
		return NumSections++;
	}

	void FBank::Init(const FParams& InP, double InFs)
	{
		Prm = &InP;
		Fs = InFs;
		NumSections = 0;
		NumNodes = 0;
		const double TM = InP.ManifoldTemperature, TP = InP.PipeTemperature, TF = InP.MufflerTemperature;
		const double AMan = CircleArea(InP.ManifoldDiameter);
		const double ARun = CircleArea(InP.RunnerDiameter);
		const double APipe = CircleArea(InP.PipeDiameter);
		const double AMuf = CircleArea(InP.MufflerDiameter);
		const double AHole = InP.BaffleHoleArea;
		const double AOut = CircleArea(InP.OutletDiameter);
		const double L = InP.MufflerLength;
		const double TB = InP.BaffleThickness;
		const double Pos = InP.BafflePosition;
		const double RHole = std::sqrt(AHole / Pi);
		const double ROut = std::sqrt(AOut / Pi);

		int M[7], Rn[6];
		M[0] = AddSection(InP.ManifoldClosedEnd, AMan, TM, 1.0);
		for (int K = 1; K < 6; ++K)
		{
			M[K] = AddSection(InP.CylinderPitch, AMan, TM, 1.0);
		}
		M[6] = AddSection(InP.ManifoldTail, AMan, TM, 1.0);
		for (int K = 0; K < 6; ++K)
		{
			Rn[K] = AddSection(InP.RunnerLength, ARun, TM, 1.0);
			RunnerIx[K] = Rn[K];
		}
		const int SP = AddSection(InP.PipeLength, APipe, TP, 1.0);
		const int SC1 = AddSection(L * Pos - TB / 2.0, AMuf, TF, 1.0);
		const int SB = AddSection(TB + 2.0 * 0.85 * RHole, AHole, TF, InP.BaffleLoss);
		const int SC2 = AddSection(L * (1.0 - Pos) - TB / 2.0, AMuf, TF, 1.0);
		const int SO = AddSection(InP.OutletLength + InP.EndCorrection * ROut, AOut, TF, 1.0);

		Nodes[NumNodes++] = FNode({Closed, 1, {{M[0], 0}}});
		for (int K = 1; K <= 6; ++K)
		{
			Nodes[NumNodes++] = FNode({Junction, 3, {{M[K - 1], 1}, {M[K], 0}, {Rn[K - 1], 1}}});
		}
		Nodes[NumNodes++] = FNode({Junction, 2, {{M[6], 1}, {SP, 0}}});
		Nodes[NumNodes++] = FNode({Junction, 2, {{SP, 1}, {SC1, 0}}});
		Nodes[NumNodes++] = FNode({Junction, 2, {{SC1, 1}, {SB, 0}}});
		Nodes[NumNodes++] = FNode({Junction, 2, {{SB, 1}, {SC2, 0}}});
		Nodes[NumNodes++] = FNode({Junction, 2, {{SC2, 1}, {SO, 0}}});
		Nodes[NumNodes++] = FNode({Open, 1, {{SO, 1}}});
		for (int K = 0; K < 6; ++K)
		{
			Nodes[NumNodes++] = FNode({Source, 1, {{Rn[K], 0}}});
		}
		RunnerZ = Sections[Rn[0]].Z;
		const double C0 = std::sqrt(1.4 * 287.0 * InP.AmbientTemperature);
		const double F1 = C0 / (2.0 * Pi * ROut);
		OpenB = OnePoleForRatio(InP.EndReflectionAtKa1, 2.0 * Pi * F1 / Fs);
	}

	void FBank::Arrive()
	{
		const uint64_t N = Count;
		for (int I = 0; I < NumSections; ++I)
		{
			FSection& S = Sections[I];
			const uint64_t I0 = (N - static_cast<uint64_t>(S.Di)) & S.Mask;
			const uint64_t I1 = (N - static_cast<uint64_t>(S.Di) - 1) & S.Mask;
			double X = S.Fwd[I0] * (1.0 - S.Df) + S.Fwd[I1] * S.Df;
			S.Lf = S.G * (1.0 - S.B) * X + S.B * S.Lf;
			ArrB[I] = S.Lf;
			X = S.Bwd[I0] * (1.0 - S.Df) + S.Bwd[I1] * S.Df;
			S.Lb = S.G * (1.0 - S.B) * X + S.B * S.Lb;
			ArrA[I] = S.Lb;
		}
	}

	double FBank::Scatter()
	{
		const uint64_t N = Count;
		int Vk = 0;
		for (int Ni = 0; Ni < NumNodes; ++Ni)
		{
			const FNode& Node = Nodes[Ni];
			if (Node.Kind == Junction)
			{
				double Num = 0.0, Den = 0.0;
				for (int E = 0; E < Node.NumEnds; ++E)
				{
					const FEnd& En = Node.Ends[E];
					const double A = En.End ? ArrB[En.Section] : ArrA[En.Section];
					Num += Sections[En.Section].Y * A;
					Den += Sections[En.Section].Y;
				}
				const double Pj = 2.0 * Num / Den;
				for (int E = 0; E < Node.NumEnds; ++E)
				{
					const FEnd& En = Node.Ends[E];
					FSection& S = Sections[En.Section];
					if (En.End)
					{
						S.Bwd[N & S.Mask] = Pj - ArrB[En.Section];
					}
					else
					{
						S.Fwd[N & S.Mask] = Pj - ArrA[En.Section];
					}
				}
			}
			else if (Node.Kind == Closed)
			{
				FSection& S = Sections[Node.Ends[0].Section];
				S.Fwd[N & S.Mask] = ArrA[Node.Ends[0].Section];
			}
			else if (Node.Kind == Source)
			{
				FSection& S = Sections[Node.Ends[0].Section];
				const double A = ArrA[Node.Ends[0].Section];
				const double Out = A + S.Z * U[Vk];
				S.Fwd[N & S.Mask] = Out;
				PValve[Vk] = A + Out;
				++Vk;
			}
			else
			{
				FSection& S = Sections[Node.Ends[0].Section];
				const double A = ArrB[Node.Ends[0].Section];
				OpenState = -(1.0 - OpenB) * A + OpenB * OpenState;
				S.Bwd[N & S.Mask] = OpenState;
				UOut = (A - OpenState) / S.Z;
			}
		}
		Count = N + 1;
		return UOut;
	}

	// ------------------------------------------------------------------- model

	FExhaustModel::FExhaustModel(const FParams& InParams)
		: P(InParams)
	{
		Fs = P.SampleRate;
		Cyc.Init(P);
		for (int K = 0; K < 12; ++K)
		{
			FireDeg[P.FiringOrder[K] - 1] = 30.0 + 60.0 * K;
		}
		Banks[0].Init(P, Fs);
		Banks[1].Init(P, Fs);
		Rng.X = P.Seed ? P.Seed : 1u;
		RhoMan = P.AmbientPressure / (P.GasConstant * P.ManifoldTemperature);
		Rho0 = P.AmbientPressure / (287.0 * P.AmbientTemperature);
		Psi.Init(Cyc.G);
		for (int I = 0; I < NoloadN; ++I)
		{
			NoloadTab[I] = Cyc.NoloadIntake(NoloadRpm0 + I * NoloadStep);
		}
		for (int C = 0; C < 12; ++C)
		{
			HasPending[C] = false;
			Live[C] = false;
		}
	}

	double FExhaustModel::IntakePressure() const
	{
		double X = (Rpm - NoloadRpm0) / NoloadStep;
		X = std::min(std::max(X, 0.0), NoloadN - 1.0);
		const int I = std::min(static_cast<int>(X), NoloadN - 2);
		const double F = X - I;
		double P0 = NoloadTab[I] * (1.0 - F) + NoloadTab[I + 1] * F;
		if (bIdleStop)
		{
			constexpr double IdleRpm = 800.0;
			const int K = static_cast<int>((IdleRpm - NoloadRpm0) / NoloadStep);
			P0 = std::min(NoloadTab[K] * IdleRpm / std::max(Rpm, 1.0), Cyc.PFull);
		}
		return P0 + Load * (Cyc.PFull - P0);
	}

	void FExhaustModel::Fire(int Cyl)
	{
		const double Sig = P.HeatSigmaNoLoad + Load * (P.HeatSigmaFullLoad - P.HeatSigmaNoLoad);
		const double Heat = !Burns || Burns(BurnsContext) ? 1.0 + Sig * Rng.Gauss() : 0.0;
		const double Phase = P.PhaseSigma * Rng.Gauss();
		double Pe, Te, Me, Imep;
		Cyc.ClosedCycle(Rpm, IntakePressure(), Heat, Phase, Pe, Te, Me, Imep);
		Pending[Cyl - 1][0] = Pe;
		Pending[Cyl - 1][1] = Te;
		Pending[Cyl - 1][2] = Me;
		HasPending[Cyl - 1] = true;
	}

	double FExhaustModel::ValveArea(double Phi) const
	{
		const double S = std::sin(Pi * (Phi - P.ExhaustOpen) / (P.ExhaustClose - P.ExhaustOpen));
		return std::min(Pi * (P.ExhaustValveDiameter / 1000.0) * (P.ExhaustLiftMax / 1000.0) * S * S, P.PortAreaLimit);
	}

	double FExhaustModel::ValveFlow(double AreaEff, double Pc, double Tc, double A, double Z) const
	{
		if (AreaEff <= 0.0)
		{
			return 0.0;
		}
		const double R = Cyc.R;
		const double P0 = std::max(P.AmbientPressure + 2.0 * A, 1000.0);
		double Lo, Hi;
		if (Pc < P0) { Lo = Pc; Hi = P0; }
		else { Lo = P0; Hi = Pc; }
		const double KOut = AreaEff * Pc / std::sqrt(R * Tc);
		const double KIn = AreaEff / std::sqrt(R * P.ManifoldTemperature);
		for (int I = 0; I < ValveIter; ++I)
		{
			const double Pv = 0.5 * (Lo + Hi);
			const double Md = (Pc >= Pv) ? KOut * Psi(Pv / Pc) : -KIn * Pv * Psi(Pc / Pv);
			if (Md / RhoMan - (Pv - P0) / Z > 0.0)
			{
				Lo = Pv;
			}
			else
			{
				Hi = Pv;
			}
		}
		const double Pv = 0.5 * (Lo + Hi);
		return (Pc >= Pv) ? KOut * Psi(Pv / Pc) : -KIn * Pv * Psi(Pc / Pv);
	}

	double FExhaustModel::ProcessSample(double ExtraAngleDeg)
	{
		const double DTheta = Rpm * 6.0 / Fs + ExtraAngleDeg;
		const double Th0 = Theta;
		const double Th1 = Th0 + DTheta;
		const double Dt = 1.0 / Fs;
		const double G = Cyc.G;
		const double R = Cyc.R;
		double Phis[12];
		// 1. events
		for (int C = 0; C < 12; ++C)
		{
			const double Phi0 = PyMod(Th0 - FireDeg[C], 720.0);
			const double Phi1 = PyMod(Th1 - FireDeg[C], 720.0);
			Phis[C] = Phi1;
			if (DTheta > 0.0 && Phi1 < Phi0)
			{
				Fire(C + 1);
				++FiredCount;
				LastFired = C + 1;
				if (OnFired)
				{
					OnFired(OnFiredContext, SampleIndex, C + 1);
				}
			}
			if (!Live[C] && Phi0 < P.ExhaustOpen && P.ExhaustOpen <= Phi1 && HasPending[C])
			{
				Live[C] = true;
				State[C][0] = Pending[C][0];
				State[C][1] = Pending[C][1];
				State[C][2] = Pending[C][2];
				HasPending[C] = false;
			}
			if (Live[C] && (Phi1 >= P.ExhaustClose || Phi1 < Phi0))
			{
				Live[C] = false;
			}
		}
		// 2. arriving waves
		Banks[0].Arrive();
		Banks[1].Arrive();
		// 3. valves
		for (int C = 0; C < 12; ++C)
		{
			FBank& Bank = Banks[C < 6 ? 0 : 1];
			const int K = C % 6;
			if (!Live[C])
			{
				Bank.U[K] = 0.0;
				continue;
			}
			double Pc = State[C][0];
			double Tc = State[C][1];
			double M = State[C][2];
			const double Phi1 = Phis[C];
			const double V = Cyc.Volume(Phi1);
			const double Dvdt = Cyc.DVolume(Phi1) * DTheta * Fs;
			const double AreaEff = P.DischargeCoefficient * ValveArea(Phi1);
			const double Mdot = ValveFlow(AreaEff, Pc, Tc, Bank.ValveWave(K), Bank.RunnerZ);
			const double TIn = Mdot >= 0.0 ? Tc : P.ManifoldTemperature;
			const double Dp = -G * Pc * Dvdt / V - G * R * TIn * Mdot / V;
			Pc = std::max(Pc + Dp * Dt, 1000.0);
			M = std::max(M - Mdot * Dt, 1e-7);
			Tc = Pc * V / (M * R);
			State[C][0] = Pc;
			State[C][1] = Tc;
			State[C][2] = M;
			const double Noise = (2.0 * Rng.Uniform() - 1.0) * std::sqrt(3.0);
			Bank.U[K] = Mdot / RhoMan * (1.0 + P.FlowNoise * Noise);
		}
		Theta = PyMod(Th1, 720.0);
		// 4. scattering and radiation
		for (int B = 0; B < 2; ++B)
		{
			const double U = Banks[B].Scatter();
			DUDt[B] = (U - UPrev[B]) * Fs;
			UPrev[B] = U;
		}
		++SampleIndex;
		return Rho0 / (4.0 * Pi) * (DUDt[0] + DUDt[1]);
	}
}
