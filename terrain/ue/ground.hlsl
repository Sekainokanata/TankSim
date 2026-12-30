// The ground of Point 174, for the landscape and for the fine tiles in the ruts (TigerSoil.cpp).
// Pos: m, x east, y south, z up. Half: m. Near: m to the camera. Up: normal of the surface. Trod: 0..1, soil pressed by a track.
// Wet: 0..1. Print: slope of the print of the links and the light left in it (print.hlsl), 0 0 1 without one. Sides: m, the size of the pictures of crop, rough, bare, track. Out: oColour, oRough, oNormal (world), oGrow: crop, grass, flowers and bushes, stones (0..1).

float2 P = Pos.xy;
float2 square = P / (2.0 * Half) + 0.5;
float4 g = Texture2DSample(Ground, GroundSampler, square);
float3 f = Texture2DSample(Fields, FieldsSampler, square).rgb;
float4 w = float4(g.rgb, saturate(1.0 - g.r - g.g - g.b));

// broad patches, from the pictures themselves at a very large size
float broad = pow(Texture2DSample(RoughC, RoughCSampler, P / 137.0).g / 0.168, 2.0);
float middle = pow(Texture2DSample(CropC, CropCSampler, float2(P.y, -P.x) / 23.0).g / 0.103, 2.0);
float patches = clamp(lerp(1.0, broad * middle, 0.6), 0.5, 1.6);

// fray the borders between the kinds
float fray = Texture2DSample(BareC, BareCSampler, P / 6.1).g - 0.30;
w = max(w + fray * 0.7 * float4(-1, -0.3, 1, 0.3) * saturate(4.0 * w * (1.0 - w)), 0.0);
w = w * w;
w /= dot(w, 1.0) + 1e-5;

float2 at0 = P / Sides.r, at1 = P / Sides.g, atBare = P / Sides.b, at3 = P / Sides.a;
// the same picture again, turned and larger, so that the eye finds no repeat
float2 far2 = float2(0.8 * P.x - 0.6 * P.y, 0.6 * P.x + 0.8 * P.y);
float3 c0 = Texture2DSample(CropC, CropCSampler, at0).rgb * (0.35 + 0.65 * Texture2DSample(CropC, CropCSampler, far2 / 11.0).g / 0.105);
// the rough ground has the smallest picture: a second one, turned, takes turns with it
float2 at2 = float2(0.6 * P.x + 0.8 * P.y, 0.6 * P.y - 0.8 * P.x) / (1.27 * Sides.g) + 0.37;
float turns = smoothstep(0.42, 0.58, saturate(0.5 + 1.2 * (Texture2DSample(BareC, BareCSampler, P.yx / 9.7).g - 0.30)));
float3 c1 = lerp(Texture2DSample(RoughC, RoughCSampler, at1).rgb, Texture2DSample(RoughC, RoughCSampler, at2).rgb, turns) * (0.35 + 0.65 * Texture2DSample(RoughC, RoughCSampler, far2 / 11.0).g / 0.168);
// from afar the strong light and dark of the photographs would show as a grid: there only their mean colours (make_ground.py) and the large pictures
float plain = smoothstep(60.0, 300.0, Near);
float3 c2 = lerp(Texture2DSample(BareC, BareCSampler, atBare).rgb, float3(0.344, 0.302, 0.225), plain) * (0.35 + 0.65 * Texture2DSample(BareC, BareCSampler, far2 / 17.0).g / 0.302);
float3 c3 = lerp(Texture2DSample(TrackC, TrackCSampler, at3).rgb, float3(0.358, 0.304, 0.216), plain) * (0.35 + 0.65 * Texture2DSample(TrackC, TrackCSampler, far2 / 11.0).g / 0.304);
float3 s0 = Texture2DSample(CropS, CropSSampler, at0).rgb;
float3 s1 = Texture2DSample(RoughS, RoughSSampler, at1).rgb, turned = Texture2DSample(RoughS, RoughSSampler, at2).rgb;
turned.rg = float2(0.6 * (turned.r - 0.5) - 0.8 * (turned.g - 0.5), 0.8 * (turned.r - 0.5) + 0.6 * (turned.g - 0.5)) + 0.5;
s1 = lerp(s1, turned, turns);
float3 s2 = Texture2DSample(BareS, BareSSampler, atBare).rgb, s3 = Texture2DSample(TrackS, TrackSSampler, at3).rgb;

float3 colour = c0 * w.r + c1 * w.g + c2 * w.b + c3 * w.a;
float3 shape = s0 * w.r + s1 * w.g + s2 * w.b + s3 * w.a;

// pressed: smoother, darker, with broken stalks in it; wet: darker still and with a shine
float stalks = saturate(w.r + 0.6 * w.g);
colour = lerp(colour, colour * 0.72 + stalks * float3(0.030, 0.028, 0.010), Trod);
colour *= lerp(1.0, 0.5, Wet);
float rough = lerp(lerp(0.95, 0.88, Trod), 0.55, Wet);

// from afar one sees the plants and not the soil between them; the same colours as in plants.hlsl
float3 crop = lerp(float3(0.082, 0.128, 0.034), float3(0.36, 0.285, 0.13), saturate(f.g * 1.1)) * (0.75 + 0.25 * patches);
float3 grass = lerp(float3(0.105, 0.120, 0.042), float3(0.30, 0.245, 0.125), saturate(0.25 + 0.6 * patches - 0.3 * f.b));
float cover = smoothstep(35.0, 190.0, Near) * (1.0 - Trod);
colour = lerp(colour, crop * lerp(0.75, 1.0, cover), w.r * smoothstep(20.0, 48.0, Near) * (1.0 - Trod) * 0.94);      // the gaps between the broad tufts too
colour = lerp(colour, grass, w.g * cover * 0.62);
colour *= lerp(1.0, patches, 0.35);

colour *= Print.z;

float2 bump = (shape.rg * 2.0 - 1.0) * lerp(1.0, 0.45, Trod);
bump *= (1.0 - 0.8 * cover * (w.r + 0.5 * w.g)) * (1.0 - 0.85 * plain * (w.b + w.a));
float3 N = normalize(Up);
oNormal = normalize(float3(N.xy / max(N.z, 0.2) + bump / sqrt(max(1.0 - dot(bump, bump), 0.05)) - Print.xy, 1.0));
oRough = rough;
oColour = colour;

float level = saturate((N.z - 0.75) * 8.0);
oGrow = float4(smoothstep(0.45, 0.6, w.r), smoothstep(0.35, 0.6, w.g) * (0.55 + 0.45 * saturate(patches)), saturate(w.g * 1.2 - 0.2) * saturate(broad * 2.0 - 1.2),
               saturate(w.b + 0.22 * w.g) * level);
