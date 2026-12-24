// A small round cloud (FPuff), thickest in the middle: exp(-r^2 / 2 Sigma^2). The light it takes out along the ray has a formula.
// Middle: m, Unreal's axes. Sigma: m. SmokeIn, DustIn: light taken out in the middle (1/m). The rest as shot_cloud.hlsl.
oAlpha = 0;
if (Facing > 0 || Sigma <= 0) { return 0; }
float3 O = Eye * 0.01, W = World * 0.01, D = normalize(W - O), To = Middle - O;
float Far = length(W - O) * Depth / max(Pixel, 1.0);
float Along = dot(To, D), Past = max(dot(To, To) - Along * Along, 0.0);
float Takes = (SmokeIn + DustIn) * Sigma * 2.5066;                       // through the middle
float Here = Takes * exp(-Past / (2 * Sigma * Sigma));
float Part = 0.5 * (tanh(1.2 * (Far - Along) / (1.4142 * Sigma)) + tanh(1.2 * Along / (1.4142 * Sigma)));       // tanh for erf
Here *= saturate(Part);
oAlpha = 1 - exp(-Here);
float Cos = dot(D, SunWay);
float3 Off = (D * Along - To) / Sigma;                                    // where the ray passes the middle
float Arrives = exp(-Takes * exp(-Past / (2 * Sigma * Sigma)) * saturate(0.5 - 0.35 * dot(Off, SunWay)));
return oAlpha * ShotLight.Source(SmokeIn, DustIn, White, Arrives, Cos, Sun, SunWay.z, Sky);
