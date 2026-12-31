// Moves the points of the plants (cm): the height of the crop in its field, the wind, and flat where a track went.
// Local: m in the frame of the plant. Pos: m, x east, y south. Wind: m/s to the east, to the south, its mean, the strongest gust. Eye: m, the camera.
// Beyond: m; the broad sheets for far away lie under the ground nearer than this (0: a plant for near by).

float2 square = Pos.xy / (2.0 * Half) + 0.5;
float high = Kind < 0.5 ? Texture2DSampleLevel(Fields, FieldsSampler, square, 0).r : 1.0;
float trod = Texture2DSampleLevel(Pressed, PressedSampler, square, 0).r;
trod = smoothstep(0.15, 0.7, trod);
float z = max(Local.z, 0.0);

// gusts that run over the field with the wind, faster than its mean, and the quiver of each stalk; a stalk gives way with the square of the wind
float2 along = Wind.xy / max(length(Wind.xy), 0.1);
float ahead = dot(Pos.xy, along) - 1.8 * Wind.z * Clock, aside = dot(Pos.xy, float2(-along.y, along.x));
float wave = 0.5 + 0.5 * sin(0.264 * ahead + 1.3 * sin(0.071 * aside + 0.043 * ahead)) * sin(0.094 * aside + 0.33 * Clock);
float speed = lerp(0.65 * Wind.z, Wind.w, wave * wave * wave);      // its mean is Wind.z where the gusts are twice that
float quiver = sin(Clock * 5.3 + 9.0 * V.g + Pos.x * 1.7);
float bend = z * z * high * speed * (0.0015 * speed + 0.004 * quiver) * (Kind > 2.5 ? 0.25 : 1.0);
float3 move = float3(along * bend, z * (high - 1.0) - 0.4 * bend * bend);

float a = 6.2832 * V.g;
// most of them are pressed into the soil, the rest lies on the floor of the rut (0.05 to 0.07 m deep in the field); all of them over the rut kept the light of the sky from it
float under = frac(7.31 * V.g + 0.13) < 0.7 ? 0.4 : 0.05;
float3 lie = float3(cos(a) * 0.7 * z, sin(a) * 0.7 * z, -0.94 * z - under);
float gone = Beyond > 0.5 ? 1.0 - smoothstep(0.75 * Beyond, Beyond, distance(Pos.xy, Eye.xy)) : 0.0;
return 100.0 * lerp(lerp(move, lie, trod), float3(0.0, 0.0, -z - 0.2), gone);
