// Presses the stones into the soil where a track went (cm); the soil itself sinks there by up to 0.16 m.
// Local: m in the frame of the stone. Pos: m, x east, y south.
float trod = Texture2DSampleLevel(Pressed, PressedSampler, Pos.xy / (2.0 * Half) + 0.5, 0).r;
return float3(0.0, 0.0, -100.0 * smoothstep(0.15, 0.6, trod) * (0.17 + 0.9 * max(Local.z, 0.0)));
