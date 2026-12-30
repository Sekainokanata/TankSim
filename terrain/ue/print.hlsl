// The print of the links in a rut, on the fine tiles of TigerSoil.cpp (see TigerPrint.h, sim/track_print/export.py).
// Comes after print_table.hlsl. Pos: m, x east, y south. Local: m from the corner of the tile, east and north. Slot: of the tile in Prints.
// Sight: towards the camera. Up: normal of the surface. Near: m. Deep: m, of the rut. Soft: 0 field .. 1 soft.
// Prints: four bytes for each point of a tile. Sheet: heights. Out: slope of the print (z over x and y) and the light left in its hollows.

struct FPrint
{
	float Column, Row, U, V;

	float One(Texture2D Sheet, SamplerState SheetSampler, float InColumn, float InRow, float InU, float InV)
	{
		float2 At = float2(InColumn * (PRINT_ALONG + 2.0 * PRINT_EDGE) + PRINT_EDGE + frac(InU) * PRINT_ALONG, InRow * PRINT_ACROSS + clamp(InV * PRINT_ACROSS, 0.5, PRINT_ACROSS - 0.5));
		return (Texture2DSampleLevel(Sheet, SheetSampler, At / PRINT_SHEET, 0).r - PRINT_MIDDLE) * PRINT_SCALE;
	}

	// between two depths and two slips; m over the surface of the tile
	float Read(Texture2D Sheet, SamplerState SheetSampler, float First, float D, float S, float InU, float InV)
	{
		float D0 = min(floor(D), 1.0), S0 = min(floor(S), 1.0);
		float A = lerp(One(Sheet, SheetSampler, First + D0, S0, InU, InV), One(Sheet, SheetSampler, First + D0 + 1.0, S0, InU, InV), D - D0);
		float B = lerp(One(Sheet, SheetSampler, First + D0, S0 + 1.0, InU, InV), One(Sheet, SheetSampler, First + D0 + 1.0, S0 + 1.0, InU, InV), D - D0);
		return lerp(A, B, S - S0);
	}

	// 0..2: place of a value between three
	float Between(float3 Steps, float X)
	{
		return X < Steps.y ? saturate((X - Steps.x) / (Steps.y - Steps.x)) : 1.0 + saturate((X - Steps.y) / (Steps.z - Steps.y));
	}
};

FPrint Tool;
float3 Result = float3(0.0, 0.0, 1.0);
float Strength = 1.0 - smoothstep(25.0, 70.0, Near);

float2 P = float2(Pos.x, -Pos.y);
float2 Corner = round((P - Local) / 0.1);
float2 C = clamp(P / 0.1 - Corner, 0.0, 40.0);
float2 Base = min(floor(C), 39.0);
float4 Found = float4(0.0, 0.0, 0.0, 0.0);
float2 Mark = C;
float Best = 9.0;
for (int K = 0; K < 4; ++K)
{
	float2 Here = Base + float2(K & 1, K >> 1);
	int2 Pixel = int2(Slot * 41.0 + Here + 0.5);
	float4 Bytes = round(Prints.Load(int3(Pixel, 0)) * 255.0);
	float2 Off = C - Here;
	float Away = dot(Off, Off);
	if (fmod(Bytes.w, 128.0) > 1.5 && Away < Best)
	{
		Best = Away;
		Found = Bytes;
		Mark = Here;
	}
}
if (Best < 8.0 && Strength > 0.0)
{
	float Turn = Found.x * 6.2831853 / 256.0;
	bool bRight = Found.w > 127.5;
	float2 Ahead = float2(cos(Turn), sin(Turn));
	float2 Out = bRight ? float2(Ahead.y, -Ahead.x) : float2(-Ahead.y, Ahead.x);
	float2 From = (C - Mark) * 0.1;
	float Across = (Found.z / 255.0 * 2.0 - 1.0) * 0.3625 + dot(From, Out);
	Strength *= 1.0 - smoothstep(0.38, 0.45, abs(Across));      // the soil beside the track is in the tile itself
	float Slip = (fmod(Found.w, 128.0) - 2.0) / 125.0 * 0.9 - 0.25;
	float Period = 0.13 * (1.0 - Slip);
	float U = (Found.y + 0.5) / 256.0 + dot(From, Ahead) / Period;
	float V = 0.5 - Across / PRINT_WIDE;
	float First = (bRight ? 6.0 : 0.0) + (Soft > 0.5 ? 3.0 : 0.0);
	float D = Tool.Between(Soft > 0.5 ? PRINT_SOFT : PRINT_FIELD, Deep), S = Tool.Between(PRINT_SLIPS, abs(Slip));

	// where the line of sight meets the print
	float3 Eye = float3(Sight.x, -Sight.y, Sight.z), N = normalize(float3(Up.x, -Up.y, Up.z));
	float High = max(dot(Eye, N), 0.25);
	float2 Lean = float2(dot(Eye.xy, Ahead) / Period, -dot(Eye.xy, Out) / PRINT_WIDE) / High;
	float Z = 0.0;
	if (Near < 20.0)
	{
		const float Top = 0.06, Step = 0.012;
		float Before = 1.0;
		Z = Top;
		for (int M = 0; M < 11; ++M)
		{
			float Over = Z - Tool.One(Sheet, SheetSampler, First + round(D), round(S), U + Lean.x * Z, V + Lean.y * Z);
			if (Over <= 0.0)
			{
				Z += Step * saturate(-Over / max(Before - Over, 1e-4));
				break;
			}
			Before = Over;
			Z -= Step;
		}
		Z = max(Z, -Top);
		Z *= 1.0 - smoothstep(12.0, 20.0, Near);
	}
	U += Lean.x * Z;
	V += Lean.y * Z;
	float Fine = max(0.0021, 0.0008 * Near);
	float H = Tool.Read(Sheet, SheetSampler, First, D, S, U, V);
	float Along = (Tool.Read(Sheet, SheetSampler, First, D, S, U + Fine / Period, V) - H) / Fine;
	float Side = (Tool.Read(Sheet, SheetSampler, First, D, S, U, V - Fine / PRINT_WIDE) - H) / Fine;
	float2 G = clamp(float2(Along, Side), -2.5, 2.5) * Strength;
	Result = float3(G.x * Ahead.x + G.y * Out.x, -(G.x * Ahead.y + G.y * Out.y), lerp(1.0, lerp(0.55, 1.0, saturate(H / 0.06 + 1.0)), Strength));
}
