// A cloud of Shots/Cloud.h: the eye's ray goes step by step through two states of the grid and what lies between them.
//
// White: of the smoke, see shot_light.hlsl. VolA, VolB: light taken out by smoke and by dust (1/m), part of the sun that arrives, temperature over the air (K).
// CornerA.. SideB: where the grids lie (m; x, -y, z of Unreal) and the width of their cubes. Blend: share of B.
// BoxLow, BoxHigh: the part of them that holds anything (m). Dense: how much denser than in the picture (the first hundredths of a second). Eye, World: cm. Depth: of the scene, Pixel: of this face.
// Gives the light to the eye, oAlpha: how much of what lies behind is covered. Only the far faces of the box draw.
oAlpha = 0;
if (Facing > 0 || Fade <= 0) { return 0; }
const float3 Count = float3(72, 72, 40);          // cubes of the air; the picture has twice as many each way
float3 O = Eye * float3(0.01, -0.01, 0.01), W = World * float3(0.01, -0.01, 0.01);
float3 D = normalize(W - O);
float Far = length(W - O) * Depth / max(Pixel, 1.0);
float3 Flat = select(abs(D) < 1e-5, (float3)1e-5, D);
float3 P0 = (BoxLow - O) / Flat, P1 = (BoxHigh - O) / Flat;
float3 In = min(P0, P1), Out = max(P0, P1);
float From = max(max(In.x, In.y), max(In.z, 0.0)), To = min(min(Out.x, Out.y), min(Out.z, Far));
if (To <= From) { return 0; }
float Side = Blend > 0.5 ? SideB : SideA;
// cube by cube of the picture where there is something, twice as far where there is nothing
float Fine = max(0.5 * Side, (To - From) / 120), T = From;
float Shift = InterleavedGradientNoise(Parameters.SvPosition.xy, ResolvedView.StateFrameIndexMod8);
float Cos = dot(D * float3(1, -1, 1), SunWay);
float3 Sum = 0;
float Rest = 1;
for (int K = 0; K < 130 && T < To; ++K)
{
	float3 X = O + D * min(T + Shift * Fine, To);
	float4 V = 0;
	// one of the two states, by the noise: they are at most a tenth of a second apart, and the frames before smooth it
	bool bB = frac(Shift + 0.618034 * K) < Blend;
	if (!bB)
	{
		float3 U = (X - CornerA) / (SideA * Count);
		if (all(U == saturate(U))) { V = Texture3DSampleLevel(VolA, VolASampler, U, 0); }
	}
	else
	{
		float3 U = (X - CornerB) / (SideB * Count);
		if (all(U == saturate(U))) { V = Texture3DSampleLevel(VolB, VolBSampler, U, 0); }
	}
	float Takes = (V.x + V.y) * Dense * Fade;
	if (Takes < 1e-5)
	{
		T += 2 * Fine;
		continue;
	}
	// behind what covers it already, three times as far
	float Step = min(Fine * (3 - 2 * Rest), To - T);
	T += Step;
	float Covered = 1 - exp(-Takes * Step);
	float3 Light = ShotLight.Source(V.x, V.y, White, V.z, Cos, Sun, SunWay.z, Sky) + 0.2 * V.x / (V.x + V.y) * ShotLight.Glow(V.w * Dense);
	Sum += Rest * Covered * Light;
	Rest *= 1 - Covered;
	if (Rest < 0.005) { break; }
}
oAlpha = 1 - Rest;
return Sum;
