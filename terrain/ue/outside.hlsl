// The land outside the square: the colours that the satellite measured, with small variation where its points of 10 m are too coarse.
// Near: m to the camera; from afar the variation would show as a grid.
float2 P = Pos.xy;
float a = Texture2DSample(RoughC, RoughCSampler, P / 31.0).g / 0.168;
float b = Texture2DSample(RoughC, RoughCSampler, float2(P.y, -P.x) / 7.0).g / 0.168;
return Texture2DSample(Colours, ColoursSampler, UV).rgb * lerp(1.0, lerp(1.0, a, 1.0 - smoothstep(800.0, 3500.0, Near)) * lerp(1.0, b, 1.0 - smoothstep(200.0, 900.0, Near)), 0.6);
