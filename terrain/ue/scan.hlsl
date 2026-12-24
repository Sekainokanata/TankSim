// Scanned stones with their own picture: a tone of its own for each, and the soil on its foot. V: vertex colour. Pos: m.
float own = frac(sin(dot(floor(Pos.xy * 0.7), float2(12.9898, 78.233))) * 43758.5453);
return min(C.rgb * lerp(0.75, 1.1, own), 0.62);
