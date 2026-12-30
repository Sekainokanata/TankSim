// The low clouds of terrain/make_sky.py: returns the extinction in 1/m at a place in the layer.
// Pos: m, x east, y south. High: 0..1 from the bottom of the layer to its top. Side: m, the size of the picture. Deep: optical depth of the thickest cloud.
// Tall: m, height of the layer. Drift: m/s, x east, y south. Clouds: red how thick, green finer lumps.

float2 P = Pos.xy - Drift.xy * Clock;
float thick = Texture2DSampleLevel(Clouds, CloudsSampler, P / Side, 0).r;
// the lumps lean with the height, so that they are not walls
float2 at = float2(0.8 * P.x - 0.6 * P.y, 0.6 * P.x + 0.8 * P.y) + High * Tall * float2(0.55, 0.25);
float lump = 0.65 * Texture2DSampleLevel(Clouds, CloudsSampler, at / (0.31 * Side), 0).g + 0.35 * Texture2DSampleLevel(Clouds, CloudsSampler, at.yx / (0.083 * Side), 0).g;

float low = 0.05 + 0.20 * (1.0 - thick) + 0.14 * lump;             // the base hangs lowest under the thick parts
float top = min(low + 0.12 + 0.62 * thick, 1.0);
float h = (High - low) / (top - low);
// the water grows from the base upwards; the mean over the height is 1, so Deep holds whatever the shape
float water = h > 0.0 && h < 1.0 ? smoothstep(0.0, 0.12, h) * (0.45 + h) * smoothstep(1.0, 0.85, h) / 0.815 : 0.0;
return Deep * thick * (0.65 + 0.7 * lump) / ((top - low) * Tall) * water;
