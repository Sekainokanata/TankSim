// Moves the points of the plants (cm): the height of the crop in its field, the wind, and flat where a track went.
// Local: m in the frame of the plant. Pos: m, x east, y south. Wind: m/s. Eye: m, the camera.
// Beyond: m; the broad sheets for far away lie under the ground nearer than this (0: a plant for near by).

float2 square = Pos.xy / (2.0 * Half) + 0.5;
float high = Kind < 0.5 ? Texture2DSampleLevel(Fields, FieldsSampler, square, 0).r : 1.0;
float trod = Texture2DSampleLevel(Pressed, PressedSampler, square, 0).r;
trod = smoothstep(0.15, 0.7, trod);
float z = max(Local.z, 0.0);

// gusts that run over the field from the north-west, and the quiver of each stalk
float gust = 0.5 + 0.5 * sin(dot(Pos.xy, float2(0.21, 0.16)) - Clock * 1.4) * sin(dot(Pos.xy, float2(-0.05, 0.08)) + Clock * 0.33);
float quiver = sin(Clock * 5.3 + 9.0 * V.g + Pos.x * 1.7);
float bend = z * z * high * Wind * (0.018 * gust + 0.004 * quiver) * (Kind > 2.5 ? 0.25 : 1.0);
float3 move = float3(0.8 * bend, 0.6 * bend, z * (high - 1.0) - 0.4 * bend * bend);

float a = 6.2832 * V.g;
float3 lie = float3(cos(a) * 0.7 * z, sin(a) * 0.7 * z, -0.94 * z);
float gone = Beyond > 0.5 ? 1.0 - smoothstep(0.75 * Beyond, Beyond, distance(Pos.xy, Eye.xy)) : 0.0;
return 100.0 * lerp(lerp(move, lie, trod), float3(0.0, 0.0, -z - 0.2), gone);
