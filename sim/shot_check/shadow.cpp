// cad/ue/shot_shadow.hlsl, the light function of the sun, with one cloud: for the pictures and the check.

#include "gpu.h"

#include "hlsl.h"

namespace
{
	struct bool3 { bool x, y, z; };
	float3 operator/(float3 A, float3 B) { return {A.x / B.x, A.y / B.y, A.z / B.z}; }
	float3 operator*(float3 A, float3 B) { return {A.x * B.x, A.y * B.y, A.z * B.z}; }
	float3 operator*(float A, float3 B) { return B * A; }
	float3 abs(float3 A) { return {std::fabs(A.x), std::fabs(A.y), std::fabs(A.z)}; }
	bool3 operator<(float3 A, double B) { return {A.x < B, A.y < B, A.z < B}; }
	float3 select(bool3 If, float3 A, float3 B) { return {If.x ? A.x : B.x, If.y ? A.y : B.y, If.z ? A.z : B.z}; }
	float3 min(float3 A, float3 B) { return {::min(A.x, B.x), ::min(A.y, B.y), ::min(A.z, B.z)}; }
	float3 max(float3 A, float3 B) { return {::max(A.x, B.x), ::max(A.y, B.y), ::max(A.z, B.z)}; }
	float min(float A, float B) { return ::min(A, B); }
	float max(float A, float B) { return ::max(A, B); }
	float saturate(float A) { return clamp(A, 0.f, 1.f); }
	float3 saturate(float3 A) { return {saturate(A.x), saturate(A.y), saturate(A.z)}; }
	struct SamplerState {};
	struct { SamplerState SharedBilinearClampedSampler; } View;
	using Texture3D = const std::vector<Shot::FCloud::FLook>*;

	float4 Texture3DSampleLevel(Texture3D From, SamplerState, float3 At, int)
	{
		const int Fine = From->size() > static_cast<size_t>(Shot::FCloud::Size) ? 2 : 1, Count[3] = {72 * Fine, 72 * Fine, 40 * Fine};
		const float X[3] = {At.x * static_cast<float>(Count[0]) - 0.5f, At.y * static_cast<float>(Count[1]) - 0.5f, At.z * static_cast<float>(Count[2]) - 0.5f};
		float Sum = 0;
		for (int K = 0; K < 8; ++K)
		{
			float Part = 1;
			int N[3];
			for (int A = 0; A < 3; ++A)
			{
				const float Low = std::floor(X[A]), More = X[A] - Low;
				const int Up = K >> A & 1;
				Part *= Up ? More : 1 - More;
				N[A] = std::clamp(static_cast<int>(Low) + Up, 0, Count[A] - 1);
			}
			Sum += Part * (*From)[static_cast<size_t>(N[0] + Count[0] * (N[1] + Count[1] * N[2]))].Sun;
		}
		return {0, 0, Sum, 0};
	}

	float Shadow(float3 World, float3 SunWay, Texture3D VolA0, float3 CornerA0, float SideA0, float3 BoxLow0, float3 BoxHigh0, float Shade0)
	{
		const Texture3D VolB0 = VolA0;
		const float3 CornerB0 = CornerA0;
		const float SideB0 = SideA0, Blend0 = 0.5f;
		// the others are not there
#define NONE(N) const Texture3D VolA##N = nullptr, VolB##N = nullptr; const float3 CornerA##N, CornerB##N, BoxLow##N, BoxHigh##N; const float SideA##N = 1, SideB##N = 1, Blend##N = 0, Shade##N = 0;
		NONE(1) NONE(2) NONE(3) NONE(4) NONE(5) NONE(6) NONE(7)
#undef NONE
#include "../../cad/ue/shot_shadow.hlsl"
	}
}

double SunThrough(const std::vector<Shot::FCloud::FLook>& Look, const Shot::FVec& Corner, double Side, const Shot::FVec& Low, const Shot::FVec& High, const Shot::FVec& Place, const Shot::FVec& Sun)
{
	auto Three = [](const Shot::FVec& V) { return float3(static_cast<float>(V.X), static_cast<float>(V.Y), static_cast<float>(V.Z)); };
	return Shadow(Three({100 * Place.X, -100 * Place.Y, 100 * Place.Z}), Three(Sun), &Look, Three(Corner), static_cast<float>(Side), Three(Corner + Low * Side), Three(Corner + High * Side), 1);
}
