// See HL230IntakeModel.h. Every step mirrors sound/intake_sound.py, in the same order and
// with the same floating-point expression order, so the outputs agree closely.

#include "HL230IntakeModel.h"

#include <algorithm>
#include <cmath>

namespace HL230Sound
{
	namespace
	{
		constexpr double Pi = 3.141592653589793;
		constexpr double NoloadRpm0 = 300.0;
		constexpr double NoloadStep = 50.0;
		constexpr int NoloadN = 65;
		constexpr int ValveIter = 24;
		constexpr int ThrottleIter = 24;
		// carburettor -> cylinders (1-based); cylinders 1 and 7 are at the flywheel (front)
		constexpr int UnitCyls[4][3] = {{1, 2, 3}, {4, 5, 6}, {7, 8, 9}, {10, 11, 12}};
		constexpr bool UnitFront[4] = {true, false, true, false};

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

	// -------------------------------------------------------------------- unit

	void FIntakeUnit::AddSection(int Index, double Length, double Area, double Temp, const FParams& P,
		const FIntakeParams& Ip)
	{
		FSection& S = Sections[Index];
		const double Gx = Ip.Gamma;
		const double Rg = P.GasConstant;
		S.C = std::sqrt(Gx * Rg * Temp);
		const double Rho = P.AmbientPressure / (Rg * Temp);
		S.Y = Area / (Rho * S.C);
		S.Z = 1.0 / S.Y;
		S.D = Length / S.C * Fs;
		if (S.D < 1.0)
		{
			S.D = 1.0;
			bShortSection = true;
		}
		const double Radius = std::sqrt(Area / Pi);
		const double Scale = Ip.WallLossScale;
		auto Alpha = [Scale, Radius](double F) { return Scale * 3.0e-5 * std::sqrt(F) / Radius; };
		const double FLo = 50.0, FHi = 4000.0;
		S.G = std::exp(-Alpha(FLo) * Length) * 1.0;
		const double Ratio = std::exp(-(Alpha(FHi) - Alpha(FLo)) * Length);
		S.B = OnePoleForRatio(Ratio, 2.0 * Pi * FHi / Fs);
		size_t Size = 1;
		while (static_cast<double>(Size) < S.D + 4.0)
		{
			Size *= 2;
		}
		S.Fwd.Assign(Size);
		S.Bwd.Assign(Size);
		S.Size = Size;
		S.Mask = Size - 1;
		S.Di = static_cast<int>(S.D);
		S.Df = S.D - S.Di;
		S.Lf = 0.0;
		S.Lb = 0.0;
	}

	void FIntakeUnit::Init(const FParams& P, const FIntakeParams& Ip, double InFs, bool bFront)
	{
		Fs = InFs;
		const double T = Ip.AirTemperature;
		const double ARun = CircleArea(Ip.RunnerDiameter);
		const double APl = Ip.PlenumVolume / Ip.PlenumLength;
		const double ACarb = Ip.CarbArea;
		const double ADuct = CircleArea(Ip.DuctDiameter);
		const double ACl = CircleArea(Ip.CleanerDiameter);
		const double AOut = CircleArea(Ip.OutletDiameter);
		const double ROut = std::sqrt(AOut / Pi);
		const double Duct = bFront ? Ip.DuctLengthFront : Ip.DuctLengthRear;
		for (int K = 0; K < 3; ++K)
		{
			AddSection(R1 + K, Ip.RunnerLength, ARun, T, P, Ip);
		}
		AddSection(PL, Ip.PlenumLength, APl, T, P, Ip);
		AddSection(H, Ip.CarbLength, ACarb, T, P, Ip);
		AddSection(D, Duct, ADuct, T, P, Ip);
		AddSection(CL, Ip.CleanerVolume / ACl, ACl, T, P, Ip);
		AddSection(O, Ip.OutletLength + P.EndCorrection * ROut, AOut, T, P, Ip);
		const double C0 = std::sqrt(1.4 * 287.0 * P.AmbientTemperature);
		const double F1 = C0 / (2.0 * Pi * ROut);
		OpenB = OnePoleForRatio(P.EndReflectionAtKa1, 2.0 * Pi * F1 / Fs);
	}

	void FIntakeUnit::SetDc(double PGauge)
	{
		const double Hh = 0.5 * PGauge;
		DcH[R1] = Hh;
		DcH[R2] = Hh;
		DcH[R3] = Hh;
		DcH[PL] = Hh;
	}

	void FIntakeUnit::FillDc(double PGauge)
	{
		SetDc(PGauge);
		const int Ix[4] = {R1, R2, R3, PL};
		for (int J = 0; J < 4; ++J)
		{
			FSection& S = Sections[Ix[J]];
			const double Hh = 0.5 * PGauge;
			for (size_t K = 0; K < S.Size; ++K)
			{
				S.Fwd[K] = Hh;
				S.Bwd[K] = Hh;
			}
			S.Lf = Hh;
			S.Lb = Hh;
		}
	}

	void FIntakeUnit::Arrive()
	{
		const uint64_t N = Count;
		for (int Ii = 0; Ii < NumSec; ++Ii)
		{
			FSection& S = Sections[Ii];
			// wall loss acts on the wave minus its mean part, so the mean manifold pressure is held
			const double Hd = (1.0 - S.G) * DcH[Ii];
			const uint64_t I0 = (N - static_cast<uint64_t>(S.Di)) & S.Mask;
			const uint64_t I1 = (N - static_cast<uint64_t>(S.Di) - 1) & S.Mask;
			double X = S.Fwd[I0] * (1.0 - S.Df) + S.Fwd[I1] * S.Df;
			S.Lf = (1.0 - S.B) * (S.G * X + Hd) + S.B * S.Lf;
			ArrB[Ii] = S.Lf;
			X = S.Bwd[I0] * (1.0 - S.Df) + S.Bwd[I1] * S.Df;
			S.Lb = (1.0 - S.B) * (S.G * X + Hd) + S.B * S.Lb;
			ArrA[Ii] = S.Lb;
		}
	}

	double FIntakeUnit::Scatter()
	{
		const uint64_t N = Count;
		// 1. junction runners x3 (end b) + plenum (end a)
		{
			const int Sec[4] = {R1, R2, R3, PL};
			const int End[4] = {1, 1, 1, 0};
			double Num = 0.0, Den = 0.0;
			for (int E = 0; E < 4; ++E)
			{
				const double A = End[E] ? ArrB[Sec[E]] : ArrA[Sec[E]];
				Num += Sections[Sec[E]].Y * A;
				Den += Sections[Sec[E]].Y;
			}
			const double Pj = 2.0 * Num / Den;
			for (int E = 0; E < 4; ++E)
			{
				FSection& S = Sections[Sec[E]];
				if (End[E])
				{
					S.Bwd[N & S.Mask] = Pj - ArrB[Sec[E]];
				}
				else
				{
					S.Fwd[N & S.Mask] = Pj - ArrA[Sec[E]];
				}
			}
		}
		// 2. throttle between plenum (end b) and horn (end a)
		{
			FSection& Spl = Sections[PL];
			FSection& Sh = Sections[H];
			Spl.Bwd[N & Spl.Mask] = ArrB[PL] + Spl.Z * Ut;
			Sh.Fwd[N & Sh.Mask] = ArrA[H] - Sh.Z * Ut + PHiss;
		}
		// 3. two-pipe junctions H-D, D-CL, CL-O
		const int Pairs[3][2] = {{H, D}, {D, CL}, {CL, O}};
		for (int Pi2 = 0; Pi2 < 3; ++Pi2)
		{
			const int Sb = Pairs[Pi2][0], Sa = Pairs[Pi2][1];
			double Num = 0.0, Den = 0.0;
			Num += Sections[Sb].Y * ArrB[Sb];
			Den += Sections[Sb].Y;
			Num += Sections[Sa].Y * ArrA[Sa];
			Den += Sections[Sa].Y;
			const double Pj = 2.0 * Num / Den;
			Sections[Sb].Bwd[N & Sections[Sb].Mask] = Pj - ArrB[Sb];
			Sections[Sa].Fwd[N & Sections[Sa].Mask] = Pj - ArrA[Sa];
		}
		// 4. open end
		{
			FSection& S = Sections[O];
			const double A = ArrB[O];
			OpenState = -(1.0 - OpenB) * A + OpenB * OpenState;
			S.Bwd[N & S.Mask] = OpenState;
			UOut = (A - OpenState) / S.Z;
		}
		// 5. valve sources at the runner ends a
		for (int K = 0; K < 3; ++K)
		{
			FSection& S = Sections[R1 + K];
			S.Fwd[N & S.Mask] = ArrA[R1 + K] + S.Z * U[K];
		}
		Count = N + 1;
		return UOut;
	}

	// ------------------------------------------------------------------- model

	FIntakeModel::FIntakeModel(const FParams& InParams, const FIntakeParams& InIntake)
		: P(InParams), I(InIntake)
	{
		Fs = P.SampleRate;
		Cyc.Init(P);
		for (int K = 0; K < 12; ++K)
		{
			FireDeg[P.FiringOrder[K] - 1] = 30.0 + 60.0 * K;
		}
		for (int U = 0; U < 4; ++U)
		{
			Units[U].Init(P, I, Fs, UnitFront[U]);
		}
		Rng.X = I.Seed ? I.Seed : 1u;
		Ivo = I.ValveOpen;
		Ivc = 720.0 + P.IntakeClose;
		Evc = P.ExhaustClose;
		RhoRef = P.AmbientPressure / (P.GasConstant * I.AirTemperature);
		PsiC.Init(Cyc.G);
		PsiA.Init(I.Gamma);
		for (int K = 0; K < NoloadN; ++K)
		{
			NoloadTab[K] = Cyc.NoloadIntake(NoloadRpm0 + K * NoloadStep);
		}
		MPerPa = Cyc.Volume(P.IntakeClose) / (P.GasConstant * P.IntakeTemperature);
		TrimRate = 1.0 / I.TrimTime;
		PmTau = 0.25 * I.TrimTime;
		GapPerimeter = I.ThroatsPerCarb * Pi * I.ThroatDiameter;
		for (int C = 0; C < 12; ++C)
		{
			Live[C] = false;
		}
	}

	double FIntakeModel::ManifoldTarget() const
	{
		double X = (Rpm - NoloadRpm0) / NoloadStep;
		X = std::min(std::max(X, 0.0), NoloadN - 1.0);
		const int K = std::min(static_cast<int>(X), NoloadN - 2);
		const double F = X - K;
		const double P0 = NoloadTab[K] * (1.0 - F) + NoloadTab[K + 1] * F;
		return P0 + Load * (Cyc.PFull - P0);
	}

	double FIntakeModel::ManifoldPressure(int Ui) const
	{
		const FIntakeUnit& U = Units[Ui];
		return P.AmbientPressure + 2.0 * U.ArrB[FIntakeUnit::PL] + U.Sections[FIntakeUnit::PL].Z * U.Ut;
	}

	double FIntakeModel::ThrottleAreaFor(double Pm) const
	{
		const double Mdot = 3.0 * MPerPa * Pm * Rpm / 120.0;
		const double K = I.ThrottleCd * P.AmbientPressure / std::sqrt(P.GasConstant * I.AirTemperature) * PsiA(Pm / P.AmbientPressure);
		if (K <= 0.0)
		{
			return I.CarbArea;
		}
		return std::min(Mdot / K, I.CarbArea);
	}

	double FIntakeModel::ValveArea(double Phi) const
	{
		const double S = std::sin(Pi * (Phi - Ivo) / (Ivc - Ivo));
		return std::min(Pi * I.ValveDiameter * I.LiftMax * S * S, I.PortAreaLimit);
	}

	double FIntakeModel::ValveFlow(double Area, double Pc, double Tc, double A, double Z) const
	{
		if (Area <= 0.0)
		{
			return 0.0;
		}
		const double R = P.GasConstant;
		const double P0 = std::max(P.AmbientPressure + 2.0 * A, 1000.0);
		double Lo, Hi;
		if (Pc < P0) { Lo = Pc; Hi = P0; }
		else { Lo = P0; Hi = Pc; }
		const double Rho = RhoRef;
		const double KOut = Area * Pc / std::sqrt(R * Tc);
		const double KIn = Area / std::sqrt(R * I.AirTemperature);
		for (int It = 0; It < ValveIter; ++It)
		{
			const double Pv = 0.5 * (Lo + Hi);
			const double Md = (Pc >= Pv) ? KOut * PsiC(Pv / Pc) : -KIn * Pv * PsiC(Pc / Pv);
			if (Md / Rho - (Pv - P0) / Z > 0.0)
			{
				Lo = Pv;
			}
			else
			{
				Hi = Pv;
			}
		}
		const double Pv = 0.5 * (Lo + Hi);
		return (Pc >= Pv) ? KOut * PsiC(Pv / Pc) : -KIn * Pv * PsiC(Pc / Pv);
	}

	double FIntakeModel::ThrottleFlow(double Area, double Am, double Zm, double Ah, double Zh) const
	{
		if (Area <= 0.0)
		{
			return 0.0;
		}
		const double U0 = 2.0 * (Ah - Am) / (Zm + Zh);
		double Lo, Hi;
		if (U0 > 0.0) { Lo = 0.0; Hi = U0; }
		else { Lo = U0; Hi = 0.0; }
		const double K = Area * I.ThrottleCd / std::sqrt(P.GasConstant * I.AirTemperature) / RhoRef;
		const double Pa = P.AmbientPressure;
		for (int It = 0; It < ThrottleIter; ++It)
		{
			const double U = 0.5 * (Lo + Hi);
			const double Pm = std::max(Pa + 2.0 * Am + Zm * U, 1000.0);
			const double Ph = std::max(Pa + 2.0 * Ah - Zh * U, 1000.0);
			const double F = (Ph >= Pm) ? K * Ph * PsiA(Pm / Ph) : -K * Pm * PsiA(Ph / Pm);
			if (U - F < 0.0)
			{
				Lo = U;
			}
			else
			{
				Hi = U;
			}
		}
		const double U = 0.5 * (Lo + Hi);
		const double Pm = std::max(Pa + 2.0 * Am + Zm * U, 1000.0);
		const double Ph = std::max(Pa + 2.0 * Ah - Zh * U, 1000.0);
		return (Ph >= Pm) ? K * Ph * PsiA(Pm / Ph) : -K * Pm * PsiA(Ph / Pm);
	}

	void FIntakeModel::HissCoefficients(FIntakeUnit& U, double Area)
	{
		double* H = U.Hiss;
		H[0] = H[1] = H[2] = H[3] = H[4] = H[5] = 0.0;
		if (I.HissLighthillK <= 0.0 || Area <= 0.0)
		{
			return;
		}
		const double Zpl = U.Sections[FIntakeUnit::PL].Z, Zh = U.Sections[FIntakeUnit::H].Z;
		const double Pm = P.AmbientPressure + 2.0 * U.ArrB[FIntakeUnit::PL] + Zpl * U.Ut;
		const double Ph = P.AmbientPressure + 2.0 * U.ArrA[FIntakeUnit::H] - Zh * U.Ut;
		const double Pu = U.Ut >= 0.0 ? Ph : Pm;
		const double Pd = U.Ut >= 0.0 ? Pm : Ph;
		const double Gm = I.Gamma;
		const double Pe = std::max(Pd, Pu * std::pow(2.0 / (Gm + 1.0), Gm / (Gm - 1.0)));
		if (Pu <= Pe)
		{
			return;
		}
		const double Mach = std::sqrt(2.0 / (Gm - 1.0) * (std::pow(Pu / Pe, (Gm - 1.0) / Gm) - 1.0));
		const double Tj = I.AirTemperature / (1.0 + 0.5 * (Gm - 1.0) * Mach * Mach);
		const double Uj = Mach * std::sqrt(Gm * P.GasConstant * Tj);
		const double Mdot = RhoRef * std::abs(U.Ut);
		const double W = I.HissLighthillK * std::pow(Mach, 5) * Mdot * Uj * Uj;
		if (W <= 0.0)
		{
			return;
		}
		const double Dh = 2.0 * Area / GapPerimeter;
		const double Fp = I.HissStrouhal * Uj / Dh;
		const double C = W / (std::pow(Fp, 3) * Pi / (2.0 * std::sqrt(2.0)));
		H[5] = std::sqrt(C * std::pow(Fs, 3) / (8.0 * Pi * Pi)) * std::sqrt(Zh);
		if (Fp < 0.45 * Fs)
		{
			const double K = std::tan(Pi * Fp / Fs);
			const double Nrm = 1.0 / (1.0 + std::sqrt(2.0) * K + K * K);
			H[0] = K * K * Nrm;
			H[1] = 2.0 * H[0];
			H[2] = H[0];
			H[3] = 2.0 * (K * K - 1.0) * Nrm;
			H[4] = (1.0 - std::sqrt(2.0) * K + K * K) * Nrm;
		}
	}

	double FIntakeModel::ProcessSample(double ExtraAngleDeg)
	{
		const double Pamb = P.AmbientPressure;
		if (!bStarted)
		{
			const double Gg = ManifoldTarget() - Pamb;
			for (int U = 0; U < 4; ++U)
			{
				Units[U].FillDc(Gg);
			}
			PmLp1 = PmLp2 = Pamb + Gg;
			bStarted = true;
		}
		const double DTheta = Rpm * 6.0 / Fs + ExtraAngleDeg;
		const double Th0 = Theta;
		const double Th1 = Th0 + DTheta;
		const double Dt = 1.0 / Fs;
		const double G = Cyc.G;
		const double R = P.GasConstant;
		double Phis[12];
		// 1. intake valve opening / closing
		for (int C = 0; C < 12; ++C)
		{
			const double Phi0 = PyMod(Th0 - FireDeg[C], 720.0);
			const double Phi1 = PyMod(Th1 - FireDeg[C], 720.0);
			Phis[C] = Phi1;
			if (!Live[C] && Phi0 < Ivo && Ivo <= Phi1)
			{
				const double V = Cyc.Volume(Phi1);
				Live[C] = true;
				State[C][0] = P.ExhaustBackPressure;
				State[C][1] = I.ResidualTemperature;
				State[C][2] = P.ExhaustBackPressure * V / (R * I.ResidualTemperature);
			}
			if (Live[C] && (Phi1 >= Ivc || Phi1 < Phi0))
			{
				Live[C] = false;
			}
		}
		// 2. arriving waves
		for (int U = 0; U < 4; ++U)
		{
			Units[U].Arrive();
		}
		// 3. throttles, then every open valve
		PTarget = ManifoldTarget();
		for (int U = 0; U < 4; ++U)
		{
			Units[U].SetDc(PTarget - Pamb);
		}
		double Pm = 0.0;
		for (int U = 0; U < 4; ++U)
		{
			Pm += Pamb + 2.0 * Units[U].ArrB[FIntakeUnit::PL] + Units[U].Sections[FIntakeUnit::PL].Z * Units[U].Ut;
		}
		const double ALp = Dt / PmTau;
		PmLp1 += (0.25 * Pm - PmLp1) * ALp;
		PmLp2 += (PmLp1 - PmLp2) * ALp;
		const double Err = (PTarget - PmLp2) / PTarget;
		Trim = std::min(std::max(Trim + Err * TrimRate * Dt, -2.0), 2.0);
		const double AreaT = std::min(ThrottleAreaFor(PTarget) * std::exp(Trim), I.CarbArea);
		ThrottleArea = AreaT;
		for (int U = 0; U < 4; ++U)
		{
			FIntakeUnit& Un = Units[U];
			Un.Ut = ThrottleFlow(AreaT, Un.ArrB[FIntakeUnit::PL], Un.Sections[FIntakeUnit::PL].Z,
				Un.ArrA[FIntakeUnit::H], Un.Sections[FIntakeUnit::H].Z);
		}
		for (int Ui = 0; Ui < 4; ++Ui)
		{
			FIntakeUnit& Un = Units[Ui];
			for (int K = 0; K < 3; ++K)
			{
				const int C = UnitCyls[Ui][K] - 1;
				if (!Live[C])
				{
					Un.U[K] = 0.0;
					continue;
				}
				double Pc = State[C][0];
				double Tc = State[C][1];
				double M = State[C][2];
				const double Phi1 = Phis[C];
				const double Area = I.DischargeCoefficient * ValveArea(Phi1);
				const double Mdot = ValveFlow(Area, Pc, Tc, Un.ArrA[FIntakeUnit::R1 + K], Un.Sections[FIntakeUnit::R1].Z);
				if (!(Phi1 < Evc))
				{
					const double V = Cyc.Volume(Phi1);
					const double Dvdt = Cyc.DVolume(Phi1) * DTheta * Fs;
					const double TIn = Mdot >= 0.0 ? Tc : I.AirTemperature;
					const double Dp = -G * Pc * Dvdt / V - G * R * TIn * Mdot / V;
					Pc = std::max(Pc + Dp * Dt, 1000.0);
					M = std::max(M - Mdot * Dt, 1e-7);
					Tc = Pc * V / (M * R);
					State[C][0] = Pc;
					State[C][1] = Tc;
					State[C][2] = M;
				}
				const double Noise = (2.0 * Rng.Uniform() - 1.0) * std::sqrt(3.0);
				Un.U[K] = Mdot / RhoRef * (1.0 + I.FlowNoise * Noise);
			}
		}
		// 4. jet noise of each throttle gap
		const bool bUpd = (Ns % I.HissUpdate) == 0;
		for (int Ui = 0; Ui < 4; ++Ui)
		{
			FIntakeUnit& Un = Units[Ui];
			if (bUpd)
			{
				HissCoefficients(Un, AreaT);
			}
			const double Rr = (2.0 * Rng.Uniform() - 1.0) * std::sqrt(3.0);
			double* H = Un.Hiss;
			double* Z = Un.Hz;
			const double X = H[5] * (Rr - Z[0]);
			Z[0] = Rr;
			double Y;
			if (H[0] != 0.0)
			{
				Y = H[0] * X + H[1] * Z[1] + H[2] * Z[2] - H[3] * Z[3] - H[4] * Z[4];
				Z[2] = Z[1];
				Z[1] = X;
				Z[4] = Z[3];
				Z[3] = Y;
			}
			else
			{
				Y = X;
				Z[1] = Z[2] = Z[3] = Z[4] = 0.0;
			}
			Un.PHiss = Y;
		}
		++Ns;
		Theta = PyMod(Th1, 720.0);
		// 5. scattering, radiation at the four outlets
		double Sum = 0.0;
		for (int Ui = 0; Ui < 4; ++Ui)
		{
			const double Uo = Units[Ui].Scatter();
			DMDt[Ui] = (Uo - UPrev[Ui]) * Fs * RhoRef;
			UPrev[Ui] = Uo;
			Sum += DMDt[Ui];
		}
		return Sum / (4.0 * Pi);
	}
}
