// Light in smoke and dust, for shot_cloud.hlsl and shot_ball.hlsl; stands in front of them in the same Custom node.
struct FShotLight
{
	// Light that a cubic piece of the cloud sends to the eye, for each part of light it takes out of the way (scene units).
	// Smoke scatters nearly all, dust of the ground less, and less of the blue. Sun, Arrives: light of the sun and the part of it
	// that comes through to here; light that was scattered several times goes farther and has lost its direction (Wrenninge).
	float3 Source(float Smoke, float Dust, float Arrives, float Cos, float3 Sun, float High, float3 Sky)
	{
		float3 Own = (Smoke * float3(0.97, 0.97, 0.975) + Dust * float3(0.955, 0.90, 0.80)) / max(Smoke + Dust, 1e-6);
		float3 Sum = 0, Part = Own;
		float Deep = -log(max(Arrives, 1e-6)), G = 0.55;
		for (int K = 0; K < 5; ++K)
		{
			float Phase = (1 - G * G) / pow(max(1 + G * G - 2 * G * Cos, 1e-3), 1.5) / 12.566;
			Sum += Part * Phase * exp(-Deep);
			Part *= 0.8 * Own;
			Deep *= 0.4;
			G *= 0.4;
		}
		// from above the sky, from below the ground in the sun; less of it inside
		float3 Ground = float3(0.30, 0.25, 0.17) * (Sun * saturate(High) / 3.1416 + Sky);
		float3 Lost = Own / (1 + 3 * (1 - Own));
		return Sum * Sun + 0.5 * (Sky + Ground) * Lost * (0.35 + 0.65 * pow(max(Arrives, 1e-6), 0.25));
	}

	// Particles in hot gas glow: black body, 6e5 cd/m2 at 2042 K (melting platinum), 1 scene unit = 12,500 cd/m2.
	float3 Glow(float Hot)
	{
		float T = min(288.0 + Hot, 2200.0);
		if (T < 900) { return 0; }
		float3 Second = 0.014388 / float3(611e-9, 549e-9, 464e-9);
		return 48.0 * float3(2.46, 0.66, 0.015) * exp(-Second * (1 / T - 1 / 2042.0));
	}
};
FShotLight ShotLight;
