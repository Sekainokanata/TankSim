#include "ShotCard.h"

#include "DataDrivenShaderPlatformInfo.h"
#include "GlobalShader.h"
#include "Misc/App.h"
#include "Misc/ScopeLock.h"
#include "RHIGPUReadback.h"
#include "RenderGraphBuilder.h"
#include "RenderGraphUtils.h"
#include "RenderResource.h"
#include "RenderingThread.h"
#include "ShaderParameterStruct.h"

namespace
{
	constexpr int32 Kernels = 33;                 // ShotCloud.usf
	constexpr int32 Group = 4;                    // cubes each way that go together, ShotCloud.usf
	constexpr int32 MostOnTheWay = 8;
}

class FShotCloudCS : public FGlobalShader
{
public:
	DECLARE_GLOBAL_SHADER(FShotCloudCS);
	SHADER_USE_PARAMETER_STRUCT(FShotCloudCS, FGlobalShader);

	class FKernel : SHADER_PERMUTATION_INT("SHOT_KERNEL", Kernels);
	using FPermutationDomain = TShaderPermutationDomain<FKernel>;

	BEGIN_SHADER_PARAMETER_STRUCT(FParameters, )
		SHADER_PARAMETER_ARRAY(FVector4f, CloudC, [32])
		SHADER_PARAMETER_RDG_BUFFER_SRV(StructuredBuffer<float>, CloudHeights)
		SHADER_PARAMETER_RDG_BUFFER_SRV(StructuredBuffer<int>, CloudKinds)
		SHADER_PARAMETER_RDG_BUFFER_UAV(RWStructuredBuffer<int>, CloudFloor)
		SHADER_PARAMETER_RDG_BUFFER_UAV(RWStructuredBuffer<int>, CloudLoose)
		SHADER_PARAMETER_RDG_BUFFER_UAV(RWStructuredBuffer<float>, CloudPress)
		SHADER_PARAMETER_RDG_BUFFER_UAV(RWStructuredBuffer<float>, CloudRight)
		SHADER_PARAMETER_RDG_BUFFER_UAV(RWStructuredBuffer<float2>, CloudOpen)
		SHADER_PARAMETER_RDG_BUFFER_UAV(RWStructuredBuffer<float2>, CloudMatter)
		SHADER_PARAMETER_RDG_BUFFER_UAV(RWStructuredBuffer<float2>, CloudMatterNew)
		SHADER_PARAMETER_RDG_BUFFER_UAV(RWStructuredBuffer<float2>, CloudForthMatter)
		SHADER_PARAMETER_RDG_BUFFER_UAV(RWStructuredBuffer<float4>, CloudAir)
		SHADER_PARAMETER_RDG_BUFFER_UAV(RWStructuredBuffer<float4>, CloudAirNew)
		SHADER_PARAMETER_RDG_BUFFER_UAV(RWStructuredBuffer<float4>, CloudForthAir)
		SHADER_PARAMETER_RDG_BUFFER_UAV(RWStructuredBuffer<float4>, CloudSums)
		SHADER_PARAMETER_RDG_BUFFER_UAV(RWStructuredBuffer<float4>, CloudLook)
		SHADER_PARAMETER_RDG_BUFFER_UAV(RWStructuredBuffer<float2>, CloudFine)
		SHADER_PARAMETER_RDG_BUFFER_UAV(RWStructuredBuffer<float2>, CloudFineForth)
		SHADER_PARAMETER_RDG_BUFFER_UAV(RWStructuredBuffer<float>, CloudStir)
		SHADER_PARAMETER_RDG_TEXTURE_UAV(RWTexture3D<float4>, CloudPicture)
	END_SHADER_PARAMETER_STRUCT()

	static bool ShouldCompilePermutation(const FGlobalShaderPermutationParameters& Parameters)
	{
		return IsFeatureLevelSupported(Parameters.Platform, ERHIFeatureLevel::SM5);
	}
};

IMPLEMENT_GLOBAL_SHADER(FShotCloudCS, "/TankSim/ShotCloud.usf", "MainCS", SF_Compute);

/** Of the rendering thread, but for Arrived. */
struct FShotCardState
{
	enum { Heights, Kinds, Floor, Loose, Press, Right, Open, Matter, MatterNew, ForthMatter, Air, AirNew, ForthAir, Sums, Look, Fine, FineForth, Stir, Buffers };

	ShotCard::FStart Start;
	TRefCountPtr<FRDGPooledBuffer> Kept[Buffers];
	bool bThere = false;

	struct FMail
	{
		TUniquePtr<FRHIGPUBufferReadback> Reader;
		int32 Mark = 0;
	};
	TArray<FMail> OnTheWay;                       // the oldest first
	TArray<TUniquePtr<FRHIGPUBufferReadback>> Idle;

	FCriticalSection Door;
	TArray<ShotCard::FSums> Arrived;

	void Collect()
	{
		while (OnTheWay.Num() > 0 && OnTheWay[0].Reader->IsReady())
		{
			ShotCard::FSums Out;
			Out.Mark = OnTheWay[0].Mark;
			if (const void* From = OnTheWay[0].Reader->Lock(sizeof(Out.Numbers)))
			{
				FMemory::Memcpy(Out.Numbers, From, sizeof(Out.Numbers));
				OnTheWay[0].Reader->Unlock();
				FScopeLock Lock(&Door);
				Arrived.Add(Out);
			}
			Idle.Add(MoveTemp(OnTheWay[0].Reader));
			OnTheWay.RemoveAt(0);
		}
	}

	void Run(FRHICommandListImmediate& RHICmdList, const TArray<ShotCard::FPass>& Passes, int32 Mark, const FTexture* Picture)
	{
		FRDGBuilder GraphBuilder(RHICmdList, RDG_EVENT_NAME("TigerCloud"));
		FRDGBufferRef Q[Buffers] = {};
		if (!bThere)
		{
			auto Make = [&GraphBuilder](const TCHAR* Name, int32 Bytes, int32 Count)
			{
				return GraphBuilder.CreateBuffer(FRDGBufferDesc::CreateStructuredDesc(Bytes, FMath::Max(Count, 1)), Name);
			};
			// the data goes into the graph as a copy, before the first pass
			auto Fill = [&GraphBuilder, &Make](const TCHAR* Name, const auto& Data)
			{
				FRDGBufferRef Out = Make(Name, Data.GetTypeSize(), Data.Num());
				GraphBuilder.QueueBufferUpload(Out, Data.GetData(), Data.Num() * Data.GetTypeSize());
				return Out;
			};
			const int32 Size = Start.Grid.X * Start.Grid.Y * Start.Grid.Z;
			Q[Heights] = Fill(TEXT("CloudHeights"), Start.Heights);
			Q[Kinds] = Fill(TEXT("CloudKinds"), Start.Kinds);
			Q[Floor] = Make(TEXT("CloudFloor"), sizeof(int32), Start.Grid.X * Start.Grid.Y);
			Q[Loose] = Fill(TEXT("CloudLoose"), Start.Loose);
			Q[Press] = Make(TEXT("CloudPress"), sizeof(float), 2 * Start.AllCubes);
			Q[Right] = Make(TEXT("CloudRight"), sizeof(float), Start.AllCubes);
			Q[Open] = Make(TEXT("CloudOpen"), sizeof(FVector2f), Start.AllCubes);
			Q[Matter] = Fill(TEXT("CloudMatter"), Start.Matter);
			Q[MatterNew] = Make(TEXT("CloudMatterNew"), sizeof(FVector2f), Size);
			Q[ForthMatter] = Make(TEXT("CloudForthMatter"), sizeof(FVector2f), Size);
			Q[Air] = Fill(TEXT("CloudAir"), Start.Air);
			Q[AirNew] = Make(TEXT("CloudAirNew"), sizeof(FVector4f), Size);
			Q[ForthAir] = Make(TEXT("CloudForthAir"), sizeof(FVector4f), Size);
			Q[Sums] = Make(TEXT("CloudSums"), sizeof(FVector4f), Start.Sums);
			Q[Look] = Make(TEXT("CloudLook"), sizeof(FVector4f), 2 * Size);
			const int32 Small = Size * Start.Finer * Start.Finer * Start.Finer;
			Q[Fine] = Make(TEXT("CloudFine"), sizeof(FVector2f), 2 * Small);
			Q[FineForth] = Make(TEXT("CloudFineForth"), sizeof(FVector2f), Small);
			Q[Stir] = Make(TEXT("CloudStir"), sizeof(float), Size);
			for (int32 K = 0; K < Buffers; ++K)
			{
				Kept[K] = GraphBuilder.ConvertToExternalBuffer(Q[K]);
			}
			bThere = true;
		}
		else
		{
			for (int32 K = 0; K < Buffers; ++K)
			{
				Q[K] = GraphBuilder.RegisterExternalBuffer(Kept[K]);
			}
		}

		FShotCloudCS::FParameters All;
		All.CloudHeights = GraphBuilder.CreateSRV(Q[Heights]);
		All.CloudKinds = GraphBuilder.CreateSRV(Q[Kinds]);
		All.CloudFloor = GraphBuilder.CreateUAV(Q[Floor]);
		All.CloudLoose = GraphBuilder.CreateUAV(Q[Loose]);
		All.CloudPress = GraphBuilder.CreateUAV(Q[Press]);
		All.CloudRight = GraphBuilder.CreateUAV(Q[Right]);
		All.CloudOpen = GraphBuilder.CreateUAV(Q[Open]);
		All.CloudMatter = GraphBuilder.CreateUAV(Q[Matter]);
		All.CloudMatterNew = GraphBuilder.CreateUAV(Q[MatterNew]);
		All.CloudForthMatter = GraphBuilder.CreateUAV(Q[ForthMatter]);
		All.CloudAir = GraphBuilder.CreateUAV(Q[Air]);
		All.CloudAirNew = GraphBuilder.CreateUAV(Q[AirNew]);
		All.CloudForthAir = GraphBuilder.CreateUAV(Q[ForthAir]);
		All.CloudSums = GraphBuilder.CreateUAV(Q[Sums]);
		All.CloudLook = GraphBuilder.CreateUAV(Q[Look]);
		All.CloudFine = GraphBuilder.CreateUAV(Q[Fine]);
		All.CloudFineForth = GraphBuilder.CreateUAV(Q[FineForth]);
		All.CloudStir = GraphBuilder.CreateUAV(Q[Stir]);
		const FIntVector Drawing = Start.Grid * Start.Finer;
		FRDGTextureRef Drawn = GraphBuilder.CreateTexture(FRDGTextureDesc::Create3D(Drawing, PF_FloatRGBA, FClearValueBinding::Black,
			TexCreate_ShaderResource | TexCreate_UAV), TEXT("CloudPicture"));
		All.CloudPicture = GraphBuilder.CreateUAV(Drawn);

		FGlobalShaderMap* Shaders = GetGlobalShaderMap(GMaxRHIFeatureLevel);
		for (const ShotCard::FPass& Pass : Passes)
		{
			FShotCloudCS::FPermutationDomain Which;
			Which.Set<FShotCloudCS::FKernel>(Pass.Kernel);
			const TShaderMapRef<FShotCloudCS> Shader(Shaders, Which);
			FShotCloudCS::FParameters* Values = GraphBuilder.AllocParameters<FShotCloudCS::FParameters>();
			*Values = All;
			for (int32 K = 0; K < 32; ++K)
			{
				Values->CloudC[K] = Pass.C[K];
			}
			FComputeShaderUtils::AddPass(GraphBuilder, RDG_EVENT_NAME("Cloud %d", Pass.Kernel), ERDGPassFlags::Compute | ERDGPassFlags::NeverCull, Shader, Values,
				FComputeShaderUtils::GetGroupCount(Pass.Count, FIntVector(Group)));
		}
		if (FRHITexture* To = Picture ? Picture->TextureRHI.GetReference() : nullptr)
		{
			FRHICopyTextureInfo Info;
			Info.Size = Drawing;
			AddCopyTexturePass(GraphBuilder, Drawn, RegisterExternalTexture(GraphBuilder, To, TEXT("CloudShown")), Info);
		}
		Collect();
		if (Mark > 0 && OnTheWay.Num() < MostOnTheWay)
		{
			FMail Mail;
			Mail.Mark = Mark;
			Mail.Reader = Idle.Num() > 0 ? Idle.Pop() : MakeUnique<FRHIGPUBufferReadback>(TEXT("CloudSums"));
			AddEnqueueCopyPass(GraphBuilder, Mail.Reader.Get(), Q[Sums], sizeof(ShotCard::FSums::Numbers));
			OnTheWay.Add(MoveTemp(Mail));
		}
		GraphBuilder.Execute();
		if (Start.Air.Num() > 0)
		{
			Start.Air.Empty();
			Start.Matter.Empty();
			Start.Heights.Empty();
			Start.Kinds.Empty();
			Start.Loose.Empty();
		}
	}
};

bool ShotCard::Works()
{
	return FApp::CanEverRender() && GMaxRHIFeatureLevel >= ERHIFeatureLevel::SM5;
}

FShotCardPtr ShotCard::Begin(FStart&& Start)
{
	FShotCardPtr Card = MakeShared<FShotCardState, ESPMode::ThreadSafe>();
	Card->Start = MoveTemp(Start);
	return Card;
}

void ShotCard::Run(const FShotCardPtr& Card, TArray<FPass>&& Passes, int32 Mark, const FTexture* Picture)
{
	if (!Card)
	{
		return;
	}
	ENQUEUE_RENDER_COMMAND(TigerCloudRun)([Card, Passes = MoveTemp(Passes), Mark, Picture](FRHICommandListImmediate& RHICmdList)
	{
		Card->Run(RHICmdList, Passes, Mark, Picture);
	});
}

TArray<ShotCard::FSums> ShotCard::Hear(const FShotCardPtr& Card)
{
	TArray<FSums> Out;
	if (Card)
	{
		{
			FScopeLock Lock(&Card->Door);
			Swap(Out, Card->Arrived);
		}
		ENQUEUE_RENDER_COMMAND(TigerCloudHear)([Card](FRHICommandListImmediate&) { Card->Collect(); });
	}
	return Out;
}

void ShotCard::End(FShotCardPtr& Card)
{
	if (Card)
	{
		// the last one who holds it must be the rendering thread
		ENQUEUE_RENDER_COMMAND(TigerCloudEnd)([Held = MoveTemp(Card)](FRHICommandListImmediate&) mutable { Held.Reset(); });
		Card.Reset();
	}
}
