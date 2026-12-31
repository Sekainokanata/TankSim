// The shadow of the clouds of Shots/Cloud.h: a light function of the sun (UTigerShots). From a place towards the sun, where the ray comes
// into the box that holds anything, the cloud knows which part of the sun still arrives there (VolA, VolB: z, see shot_cloud.hlsl).
//
// World: cm. SunWay: towards the sun (x, -y, z of Unreal). For each cloud, by its number: what shot_cloud.hlsl has, and Shade: 0 none, 1 all of it.
struct FShotShadow
{
	float Arrives(Texture3D A, Texture3D B, SamplerState S, float3 CornerA, float SideA, float3 CornerB, float SideB, float Blend, float3 Low, float3 High, float Shade, float3 X, float3 Sun)
	{
		if (Shade <= 0) { return 1; }
		float3 P0 = (Low - X) / Sun, P1 = (High - X) / Sun;
		float3 In = min(P0, P1), Out = max(P0, P1);
		float From = max(max(In.x, In.y), max(In.z, 0.f)), To = min(min(Out.x, Out.y), Out.z);
		if (To <= From) { return 1; }
		float3 E = X + Sun * From, Count = float3(72, 72, 40);
		float V = lerp(Texture3DSampleLevel(A, S, saturate((E - CornerA) / (SideA * Count)), 0).z,
			Texture3DSampleLevel(B, S, saturate((E - CornerB) / (SideB * Count)), 0).z, Blend);
		return 1 - Shade * (1 - saturate(V));
	}
};
FShotShadow Clouds;
float3 X = World * float3(0.01, -0.01, 0.01), Way = select(abs(SunWay) < 1e-5, float3(1e-5, 1e-5, 1e-5), SunWay);
float Light = 1;
#define SHOT_SHADE(N) Light *= Clouds.Arrives(VolA##N, VolB##N, View.SharedBilinearClampedSampler, CornerA##N, SideA##N, CornerB##N, SideB##N, Blend##N, BoxLow##N, BoxHigh##N, Shade##N, X, Way);
SHOT_SHADE(0)
SHOT_SHADE(1)
SHOT_SHADE(2)
SHOT_SHADE(3)
SHOT_SHADE(4)
SHOT_SHADE(5)
SHOT_SHADE(6)
SHOT_SHADE(7)
#undef SHOT_SHADE
return Light;
