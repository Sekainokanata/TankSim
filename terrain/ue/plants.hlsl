// Colour of crop, grass, flowers and bushes. Kind: 0 crop, 1 grass, 2 flowers, 3 bush. V: vertex colour of make_plants.py.
// Pos: m, x east, y south. Out: oColour, oThrough (light that comes through the leaf), oRough.

float ripe = Texture2DSample(Fields, FieldsSampler, Pos.xy / (2.0 * Half) + 0.5).g;
float own = V.g, up = V.b, ear = V.r;
float3 colour;
if (Kind < 0.5)
{
	// ripe from below upwards, each stalk at its own time
	float r = saturate(ripe * 1.5 + 0.35 * (own - 0.5) - 0.25 * up * (1.0 - ripe));
	colour = lerp(float3(0.070, 0.128, 0.030), float3(0.40, 0.315, 0.145), r);
	colour = lerp(colour, lerp(float3(0.155, 0.185, 0.070), float3(0.46, 0.365, 0.185), r), ear);
	colour *= lerp(0.45, 1.05, smoothstep(0.0, 0.7, up));        // dark down between the stalks
}
else if (Kind < 1.5)
{
	float dry = smoothstep(0.45, 0.65, own);
	colour = lerp(float3(0.092, 0.122, 0.036), float3(0.40, 0.33, 0.175), dry) * lerp(0.6, 1.05, saturate(up * 2.0));
}
else if (Kind < 2.5)
{
	// corn poppy, crown daisy, chamomile, viper's bugloss
	float3 petals = own < 0.40 ? float3(0.62, 0.035, 0.012) : own < 0.75 ? float3(0.72, 0.50, 0.03) : own < 0.92 ? float3(0.68, 0.68, 0.60) : float3(0.16, 0.10, 0.38);
	colour = lerp(float3(0.075, 0.115, 0.033), petals, ear);
}
else
{
	colour = lerp(float3(0.060, 0.080, 0.032), float3(0.115, 0.130, 0.055), own);
	colour = own > 0.9 ? float3(0.12, 0.095, 0.070) : colour;
	colour *= lerp(0.55, 1.05, up);
}
colour *= 0.88 + 0.24 * frac(own * 17.0);
oColour = colour;
oThrough = colour * float3(1.0, 1.15, 0.6) * (Kind > 2.5 ? 0.4 : 0.8);
oRough = Kind < 0.5 ? 0.62 : 0.72;
