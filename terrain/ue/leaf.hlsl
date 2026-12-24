// Colour of the photographed grass and bushes. C: the picture. V: vertex colour (G a number of its own for each plant, B height).
// Out: oColour, oThrough (light that comes through the leaf), oRough.
float3 colour = C.rgb;
float grey = dot(colour, float3(0.3, 0.59, 0.11));
// late April: some of the plants are already dry
colour = lerp(colour, grey * float3(1.55, 1.25, 0.70), Dry * smoothstep(0.35, 0.8, V.g));
colour *= (0.85 + 0.3 * frac(V.g * 17.0)) * lerp(0.6, 1.1, saturate(V.b * 2.0));
oColour = colour;
oThrough = colour * float3(1.0, 1.15, 0.6) * 0.7;
oRough = 0.75;
