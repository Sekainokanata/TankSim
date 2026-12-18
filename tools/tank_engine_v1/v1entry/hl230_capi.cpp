// C entry for the HL 230 exhaust model (v1), for Python (ctypes) and other tools.
// Wraps HL230Sound::FExhaustModel (UE/TankSim/Source/TankSim/EngineSound), unchanged.
// Added 2026-12-17 in the Duet cloud (tank_engine_v1/v1entry); built by v1entry/engine.py.
//
// hl230_render: rpm[i], load[i] per sample (preroll samples included, the caller
// prepends them). Writes the pressure 1 m from each bank's outlet (Pa, i.e. Pa*m):
//   out_bank0[i] = Rho0 / (4 pi) * dU/dt of bank 0 (cylinders 1-6), out_bank1 the same for 7-12,
// and every firing notification (sample index from the start of the arrays, cylinder 1..12).
// Returns the number of firings (may exceed fire_cap; only fire_cap are stored).
//
// hl230_intake_render (2026-12-18): the intake model (HL230IntakeModel), same rpm / load
// arrays. Writes the pressure 1 m from the intake grille (Pa, i.e. Pa*m, 4 outlets summed),
// and, if not null, the throttle area (m2) and the manifold pressure of carburettor 0 (Pa).

#include "HL230ExhaustModel.h"
#include "HL230IntakeModel.h"

#include <cstdint>

namespace
{
	struct FFireLog
	{
		int64_t* Sample;
		int32_t* Cyl;
		int64_t Cap;
		int64_t N;
	};

	void OnFire(void* Ctx, int64_t Sample, int Cyl)
	{
		FFireLog* L = static_cast<FFireLog*>(Ctx);
		if (L->N < L->Cap)
		{
			L->Sample[L->N] = Sample;
			L->Cyl[L->N] = Cyl;
		}
		++L->N;
	}
}

extern "C"
{
	double hl230_sample_rate() { return HL230Sound::DefaultParams().SampleRate; }

	int64_t hl230_render(const double* rpm, const double* load, int64_t n, uint32_t seed, int use_seed,
		double* out_bank0, double* out_bank1, int64_t* fire_sample, int32_t* fire_cyl, int64_t fire_cap)
	{
		HL230Sound::FParams P = HL230Sound::DefaultParams();
		if (use_seed)
		{
			P.Seed = seed;
		}
		HL230Sound::FExhaustModel* Model = new HL230Sound::FExhaustModel(P);
		FFireLog Log{fire_sample, fire_cyl, fire_cap, 0};
		Model->OnFired = &OnFire;
		Model->OnFiredContext = &Log;
		const double K = Model->Rho0 / (4.0 * 3.141592653589793);
		for (int64_t I = 0; I < n; ++I)
		{
			Model->Rpm = rpm[I];
			Model->Load = load[I];
			Model->ProcessSample();
			out_bank0[I] = K * Model->DUDt[0];
			out_bank1[I] = K * Model->DUDt[1];
		}
		delete Model;
		return Log.N;
	}

	void hl230_intake_render(const double* rpm, const double* load, int64_t n, uint32_t seed, int use_seed,
		double* out_intake, double* out_throttle_area, double* out_manifold0)
	{
		HL230Sound::FIntakeParams I = HL230Sound::DefaultIntakeParams();
		if (use_seed)
		{
			I.Seed = seed;
		}
		HL230Sound::FIntakeModel* Model = new HL230Sound::FIntakeModel(HL230Sound::DefaultParams(), I);
		for (int64_t K = 0; K < n; ++K)
		{
			Model->Rpm = rpm[K];
			Model->Load = load[K];
			out_intake[K] = Model->ProcessSample();
			if (out_throttle_area)
			{
				out_throttle_area[K] = Model->ThrottleArea;
			}
			if (out_manifold0)
			{
				out_manifold0[K] = Model->ManifoldPressure(0);
			}
		}
		delete Model;
	}
}
