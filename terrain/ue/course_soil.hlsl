// The ground of the test course as TigerSoil.cpp draws it. Pos: m. Up: normal of the surface. Wet, Trod, Road: 0..1, soft soil, pressed, hard road.
// Print: slope of the print of the links and the light left in it (print.hlsl). Out: oColour, oNormal (world).

float2 Half = step(0.5, frac(Pos.xy / 10.0));
oColour = lerp(Dark, Light, abs(Half.x - Half.y));       // squares of 5 m, so that one sees the vehicle move
// share of the colour that is left: soft soil is dark and moist, pressed soil darker, the road grey
oColour *= lerp(float3(1.0, 1.0, 1.0), float3(0.50, 0.42, 0.34), Wet) * lerp(float3(1.0, 1.0, 1.0), float3(1.25, 1.35, 1.5), Road) * lerp(float3(1.0, 1.0, 1.0), float3(0.62, 0.60, 0.57), Trod) * Print.z;
oNormal = normalize(float3(Up.xy / max(Up.z, 0.2) - Print.xy, 1.0));
