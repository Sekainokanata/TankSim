// Pale limestone, weathered grey on top, with the soil on its foot. Pos: m. Up: normal.
float3 q = pow(abs(normalize(Up)), 4.0);
q /= dot(q, 1.0);
float3 p = Pos / 0.9;
float3 fine = Texture2DSample(TrackC, TrackCSampler, p.yz).rgb * q.x + Texture2DSample(TrackC, TrackCSampler, p.xz).rgb * q.y + Texture2DSample(TrackC, TrackCSampler, p.xy).rgb * q.z;
p = Pos / 7.0;
float broad = (Texture2DSample(BareC, BareCSampler, p.yz).g * q.x + Texture2DSample(BareC, BareCSampler, p.xz).g * q.y + Texture2DSample(BareC, BareCSampler, p.xy).g * q.z) / 0.302;
float3 colour = float3(0.47, 0.435, 0.355) * (fine / float3(0.358, 0.304, 0.216));
float lichen = smoothstep(1.0, 1.25, broad) * saturate(Up.z);
colour = lerp(colour, float3(0.27, 0.265, 0.225), 0.55 * lichen);
return min(colour * lerp(0.8, 1.05, saturate(broad - 0.4)), 0.62);
