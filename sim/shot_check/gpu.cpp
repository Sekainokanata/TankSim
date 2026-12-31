#include "gpu.h"

#include "hlsl.h"

#include <functional>
#include <stdexcept>
#include <thread>

/** Reading or writing outside would be silent on the card. */
template <class T> struct TBuffer
{
	std::vector<T> V;
	T& operator[](int N)
	{
		if (N < 0 || N >= static_cast<int>(V.size())) { throw std::out_of_range("ShotCloud.ush: outside a buffer"); }
		return V[static_cast<size_t>(N)];
	}
};
struct FPicture
{
	std::vector<float4> V;
	float4& operator[](int3 X) { return V[static_cast<size_t>(X.x + 144 * (X.y + 144 * X.z))]; }
};

static float4 CloudC[Shot::FCloudPass::Slots];
static TBuffer<float> CloudHeights, CloudPress, CloudRight, CloudStir;
static TBuffer<int> CloudKinds, CloudFloor, CloudLoose;
static TBuffer<float2> CloudMatter, CloudMatterNew, CloudForthMatter, CloudOpen, CloudFine, CloudFineForth;
static TBuffer<float4> CloudAir, CloudAirNew, CloudForthAir, CloudSums, CloudLook;
static FPicture CloudPicture;

#include "../../UE/TankSim/Shaders/ShotCloud.ush"

void FFakeCard::Begin(const Shot::FCloudStart& Start)
{
	constexpr size_t Size = Shot::FCloud::Size, All = Shot::FCloudPlan::AllCubes;
	static_assert(Size == ScSize && All == ScAll);
	const float Bad = std::nanf("");                         // what nobody has written must not be read
	CloudAir.V.resize(Size);
	CloudMatter.V.resize(Size);
	for (size_t K = 0; K < Size; ++K)
	{
		CloudAir.V[K] = float4(Start.Air[4 * K], Start.Air[4 * K + 1], Start.Air[4 * K + 2], Start.Air[4 * K + 3]);
		CloudMatter.V[K] = float2(Start.Matter[2 * K], Start.Matter[2 * K + 1]);
	}
	CloudHeights.V = Start.Heights;
	CloudKinds.V = Start.Kinds;
	CloudLoose.V = Start.Loose;
	CloudFloor.V.assign(static_cast<size_t>(ScNx * ScNy), -1000000);
	CloudPress.V.assign(2 * All, Bad);
	CloudRight.V.assign(All, Bad);
	CloudOpen.V.assign(All, float2(Bad, Bad));
	CloudAirNew.V.assign(Size, float4(Bad, Bad, Bad, Bad));
	CloudForthAir.V = CloudAirNew.V;
	CloudMatterNew.V.assign(Size, float2(Bad, Bad));
	CloudForthMatter.V = CloudMatterNew.V;
	CloudSums.V.assign(static_cast<size_t>(Shot::FCloudPlan::Sums), float4(Bad, Bad, Bad, Bad));
	CloudLook.V.assign(2 * Size, float4(Bad, Bad, Bad, Bad));
	CloudStir.V.assign(Size, Bad);
	CloudFine.V.assign(2 * ScFine, float2(Bad, Bad));
	CloudFineForth.V.assign(ScFine, float2(Bad, Bad));
	CloudPicture.V.assign(ScFine, float4(Bad, Bad, Bad, Bad));
}

void FFakeCard::Run(const std::vector<Shot::FCloudPass>& Passes)
{
	// in the order of Shot::ECloudKernel
	static void (*const Kernels[])(int3) = {ScPassFloor, ScPassSolid, ScPassOpen, ScPassShare, ScPassCurl, ScPassTurn, ScPassPush, ScPassDiverge, ScPassSmooth,
		ScPassZero, ScPassRestrict, ScPassProlong, ScPassProject, ScPassForth, ScPassCarry, ScPassRegrid, ScPassColumns, ScPassRows, ScPassTotal, ScPassScale,
		ScPassLook, ScPassSoft, ScPassSun, ScPassPicture, ScPassGive, ScPassFineBegin, ScPassStir, ScPassFineGive, ScPassFinePush,
		ScPassFineForth, ScPassFineCarry, ScPassFineDown, ScPassFineRegrid, ScPassFineSun};
	static_assert(sizeof(Kernels) / sizeof(Kernels[0]) == Shot::CloudKernels);
	for (const Shot::FCloudPass& Q : Passes)
	{
		for (int K = 0; K < Shot::FCloudPass::Slots; ++K) { CloudC[K] = float4(Q.C[4 * K], Q.C[4 * K + 1], Q.C[4 * K + 2], Q.C[4 * K + 3]); }
		// backwards and forwards at once: a pass must not depend on the order
		std::vector<std::thread> Crew;
		const int Parts = Q.Count[0] * Q.Count[1] * Q.Count[2] > 4000 ? 4 : 1;
		auto Work = [&](int Part)
		{
			for (int K = 0; K < Q.Count[2]; ++K)
			{
				for (int J = Q.Count[1] - 1 - (Part * 7) % 4; J >= 0; --J)
				{
					if ((Q.Count[1] - 1 - J) % Parts != (Part * 7) % 4 % Parts) { continue; }
					for (int I = Q.Count[0] - 1; I >= 0; --I) { Kernels[Q.Kernel](int3{I, J, K}); }
				}
			}
		};
		for (int Part = 1; Part < Parts; ++Part) { Crew.emplace_back(Work, Part); }
		Work(0);
		for (std::thread& T : Crew) { T.join(); }
	}
}

float FFakeCard::Along(const Shot::FVec& Place, const Shot::FVec& Corner, double Side) const
{
	const int I = static_cast<int>((Place.X - Corner.X) / Side);
	float Most = 0;
	for (int K = 0; K < ScNz && I >= 0 && I < ScNx; ++K)
	{
		for (int J = 0; J < ScNy; ++J) { Most = std::max(Most, CloudAir.V[static_cast<size_t>(ScAt(I, J, K))].x); }
	}
	return Most;
}

const float* FFakeCard::Sums() const { return &CloudSums.V[0].x; }

std::vector<Shot::FCloud::FLook> FFakeCard::Picture() const
{
	std::vector<Shot::FCloud::FLook> Out;
	for (const float4& Q : CloudPicture.V) { Out.push_back({Q.x, Q.y, Q.z, Q.w}); }
	return Out;
}

std::vector<Shot::FCloud::FLook> FFakeCard::Rough() const
{
	std::vector<Shot::FCloud::FLook> Out;
	const size_t First = CloudC[10].x > 0 ? ScSize : 0;
	for (size_t N = First; N < First + ScSize; ++N)
	{
		const float4& Q = CloudLook.V[N];
		Out.push_back({Q.x, Q.y, Q.z, Q.w});
	}
	return Out;
}
