// The land outside the square: the colours that the satellite measured, with small variation where its points of 10 m are too coarse.
float2 P = Pos.xy;
float a = Texture2DSample(RoughC, RoughCSampler, P / 31.0).g / 0.168;
float b = Texture2DSample(RoughC, RoughCSampler, float2(P.y, -P.x) / 7.0).g / 0.168;
return Texture2DSample(Colours, ColoursSampler, UV).rgb * lerp(1.0, a * b, 0.6);
