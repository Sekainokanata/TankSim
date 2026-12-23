// Surface of every part of Tiger 131: paint, markings, chips, soot, rust and dust.
//
// The body of one function, written so that it is HLSL and OSL at the same time: Unreal gets it as a Custom
// node (cad/ue/ue_tiger131_looks.py), Blender as a script node for the pictures made without Unreal
// (blender/preview_tiger131.py). Only float and VEC, no swizzles, no functions. VEC, MAKE and LERP are macros.
//
// In:  camo0 dust0 wear0 grime0   atlas masks (tiger131_masks.png)
//      markR markW markB          distances to the edge of the markings (tiger131_marks.png)
//      nBlotch nChip nScratch nGrain   noise.png, tile 0.6 m;  bBlotch bChip bScratch bGrain   the same, tile 2.9 m
//      vCast vFine                slopes of surface.png in part axes
//      vN                         normal in part axes
//      colour_a ... atlas         parameters of the look (params/looks.yaml)
// Out: oColour oMetal oRough oNormal (part axes) oCavity

float mCamo  = camo0 * atlas;
float mDust  = lerp1(dust, dust0 * dust, atlas);
float mWear  = lerp1(wear, wear0 * wear, atlas);
float mGrime = lerp1(grime, grime0 * grime, atlas);

// ground colour: sprayed border between the two paints, blotches of fading
float c = mCamo + (nGrain - 0.5) * 1.6 * mCamo * (1.0 - mCamo);
c = clamp(c, 0.0, 1.0);
if (atlas < 0.5) { c = smoothstep(0.35, 0.95, bChip); }
VEC col = LERP(colour_a, colour_b, c);
col = col * (1.0 + 0.22 * (bBlotch - 0.5) + 0.12 * (nBlotch - 0.5));
float met = metal;
float rgh = rough + rough_var * (0.7 * (nBlotch - 0.5) + 0.7 * (bChip - 0.5)) - 0.10 * nScratch * metal;

// markings: thin paint, a little worn
float worn = 1.0 - 0.85 * smoothstep(0.86, 0.93, nChip) * atlas;
float aB = clamp((markB - 0.5) * 24.0 + 0.5, 0.0, 1.0) * worn * atlas;
float aW = clamp((markW - 0.5) * 24.0 + 0.5, 0.0, 1.0) * worn * atlas;
float aR = clamp((markR - 0.5) * 24.0 + 0.5, 0.0, 1.0) * worn * atlas;
col = LERP(col, mark_black, aB);
col = LERP(col, mark_white, aW);
col = LERP(col, mark_red, aR);

// chips: ragged patches that grow with the wear, first down to the primer, inside down to the metal
float amount = clamp(mWear, 0.0, 1.0);
float rag = 0.8 * nChip + 0.2 * nGrain;
float chip = smoothstep(-0.03, 0.03, amount - rag);
float core = smoothstep(-0.03, 0.03, amount * 0.72 - rag);
float cut = nScratch * smoothstep(0.02, 0.35, amount) * 0.6;
chip = max(chip, cut);
col = LERP(col, chip_a, chip);
col = LERP(col, chip_b, core);
met = lerp1(met, chip_metal, core);
rgh = lerp1(rgh, 0.42, core);

// rust in blotches
float ru = clamp(rust * (0.35 + 1.1 * nChip) * (1.0 - core), 0.0, 1.0);
col = LERP(col, rust_colour, ru);
met = met * (1.0 - ru);
rgh = lerp1(rgh, 0.9, ru);

// soot, oil and dirt
float g = clamp(mGrime * (0.65 + 0.7 * bBlotch) + 0.10 * (nBlotch - 0.5) * mGrime, 0.0, 1.0);
col = col * (1.0 - 0.88 * g);
met = met * (1.0 - 0.25 * g);
rgh = lerp1(rgh, 0.62, 0.5 * g);

// dust: thick where it lies, thin veil on the sides, patchy at the edge; damp earth in the tracks
float d = mDust * (0.70 + 0.45 * bBlotch + 0.25 * (nBlotch - 0.5));
d = clamp(d + (nGrain - 0.5) * 0.35 * d * (1.0 - d) * 2.0, 0.0, 0.94);
VEC earth = LERP(dust_colour, mud_colour, mud * smoothstep(0.30, 0.75, bChip));
earth = earth * (0.90 + 0.20 * nGrain);
col = LERP(col, earth, d);
met = met * (1.0 - d);
rgh = lerp1(rgh, 0.96, d);

oColour = col;
oMetal = clamp(met, 0.0, 1.0);
oRough = clamp(rgh, 0.08, 1.0);
oNormal = normalize(vN + vCast * (cast * 0.9 * (1.0 - 0.4 * d)) + vFine * (fine * 0.8 * (0.5 + 0.5 * d)));
oCavity = 1.0 - 0.55 * grime0 * atlas;
