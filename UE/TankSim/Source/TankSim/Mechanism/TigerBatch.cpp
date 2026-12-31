#include "TigerBatch.h"

#include "Components/InstancedStaticMeshComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "GameFramework/Actor.h"
#include "Materials/MaterialInterface.h"

namespace
{
	/** Parts with the same of these can go into one component. */
	struct FTigerBatchKey
	{
		const UStaticMesh* Mesh = nullptr;
		TArray<const UMaterialInterface*, TInlineAllocator<4>> Looks;
		int32 Covers = 0;
		bool bMoves = false, bShadow = true;

		bool operator==(const FTigerBatchKey& O) const
		{
			return Mesh == O.Mesh && Looks == O.Looks && Covers == O.Covers && bMoves == O.bMoves && bShadow == O.bShadow;
		}
		friend uint32 GetTypeHash(const FTigerBatchKey& K) { return HashCombine(PointerHash(K.Mesh), static_cast<uint32>(2 * K.Covers + (K.bMoves ? 1 : 0))); }
	};
}

FTigerBatch::FTigerBatch(AActor& InOwner, USceneComponent& InTop, const TSet<const USceneComponent*>& Moving, TFunctionRef<int32(const AActor*)> Covers,
	TArray<TObjectPtr<USceneComponent>>& InKeep) : Keep(InKeep)
{
	TMap<FTigerBatchKey, int32> Index;
	Walk(InTop, INDEX_NONE, FTransform::Identity, Moving, [&](UStaticMeshComponent& Source, int32 Body, const FTransform& Fixed)
	{
		FTigerBatchKey Key;
		Key.Mesh = Source.GetStaticMesh();
		for (int32 K = 0; K < Source.GetNumMaterials(); ++K)
		{
			Key.Looks.Add(Source.GetMaterial(K));
		}
		Key.Covers = Covers(Source.GetOwner());
		Key.bMoves = Body != INDEX_NONE;
		Key.bShadow = Source.CastShadow;
		const int32* Have = Index.Find(Key);
		const int32 At = Have ? *Have : Index.Add(MoveTemp(Key), Groups.AddDefaulted());
		FGroup& G = Groups[At];
		G.Covers = Covers(Source.GetOwner());
		G.bMoves = Body != INDEX_NONE;
		G.Parts.Add({Body, Fixed, &Source});
		Sources.Add(&Source);
	});

	Last = InTop.GetComponentTransform();
	USceneComponent* Root = NewObject<USceneComponent>(&InOwner, NAME_None, RF_Transient);
	Root->SetMobility(EComponentMobility::Movable);
	Root->SetWorldTransform(Last);
	Root->RegisterComponent();
	Frame = Root;
	Keep.Add(Root);
	for (FBody& B : Bodies)
	{
		B.Now = B.Relative * B.Fixed * (B.Parent == INDEX_NONE ? FTransform::Identity : Bodies[B.Parent].Now);
	}
	for (FGroup& G : Groups)
	{
		UStaticMeshComponent& From = *G.Parts[0].Source;
		for (const FPart& Part : G.Parts)
		{
			G.Now.Add(PlaceOf(Part));
		}
		UStaticMeshComponent* To;
		if (G.Parts.Num() == 1)
		{
			To = NewObject<UStaticMeshComponent>(&InOwner, NAME_None, RF_Transient);
			To->SetRelativeTransform(G.Now[0]);
		}
		else
		{
			UInstancedStaticMeshComponent* Many = NewObject<UInstancedStaticMeshComponent>(&InOwner, NAME_None, RF_Transient);
			G.Many = Many;
			To = Many;
		}
		To->SetMobility(EComponentMobility::Movable);
		To->SetStaticMesh(From.GetStaticMesh());
		for (int32 K = 0; K < From.GetNumMaterials(); ++K)
		{
			if (To->GetMaterial(K) != From.GetMaterial(K))
			{
				To->SetMaterial(K, From.GetMaterial(K));
			}
		}
		To->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		To->SetCanEverAffectNavigation(false);
		To->SetCastShadow(From.CastShadow);
		To->SetupAttachment(Root);
		if (G.Many.IsValid())
		{
			G.Many->AddInstances(G.Now, false, false, false);
			G.Many->SetHasPerInstancePrevTransforms(G.bMoves);
		}
		To->RegisterComponent();
		G.Component = To;
		G.Before = G.Now;
		Keep.Add(To);
	}
	for (const TWeakObjectPtr<UStaticMeshComponent>& Source : Sources)
	{
		Source->SetVisibility(false, false);
	}
}

FTigerBatch::~FTigerBatch()
{
	for (const FGroup& G : Groups)
	{
		if (UPrimitiveComponent* Component = G.Component.Get())
		{
			Component->DestroyComponent();
		}
	}
	if (USceneComponent* Root = Frame.Get())
	{
		Root->DestroyComponent();
	}
	Keep.Reset();
	for (const TWeakObjectPtr<UStaticMeshComponent>& Source : Sources)
	{
		if (Source.IsValid())
		{
			Source->SetVisibility(true, false);
		}
	}
}

void FTigerBatch::Walk(USceneComponent& From, int32 Body, const FTransform& Fixed, const TSet<const USceneComponent*>& Moving,
	TFunctionRef<void(UStaticMeshComponent&, int32, const FTransform&)> Found)
{
	for (const TObjectPtr<USceneComponent>& Each : From.GetAttachChildren())
	{
		USceneComponent* Child = Each.Get();
		if (!Child)
		{
			continue;
		}
		int32 Mine = Body;
		FTransform Place = Child->GetRelativeTransform() * Fixed;
		if (Moving.Contains(Child))
		{
			Mine = Bodies.AddDefaulted();
			Bodies[Mine].Parent = Body;
			Bodies[Mine].Fixed = Fixed;
			Bodies[Mine].Relative = Child->GetRelativeTransform();
			BodyOf.Add(Child, Mine);
			Place = FTransform::Identity;
		}
		UStaticMeshComponent* Mesh = Cast<UStaticMeshComponent>(Child);
		if (Mesh && Mesh->GetStaticMesh() && Mesh->IsRegistered() && Mesh->GetVisibleFlag() && !Mesh->bHiddenInGame && !(Mesh->GetOwner() && Mesh->GetOwner()->IsHidden()))
		{
			Found(*Mesh, Mine, Place);
		}
		Walk(*Child, Mine, Place, Moving, Found);
	}
}

void FTigerBatch::Move(const USceneComponent& Component, const FTransform& Relative)
{
	if (const int32* Body = BodyOf.Find(&Component))
	{
		Bodies[*Body].Relative = Relative;
		Bodies[*Body].bMoved = true;
	}
}

void FTigerBatch::Draw(const FTransform& Vehicle)
{
	USceneComponent* Root = Frame.Get();
	if (!Root)
	{
		return;
	}
	for (FBody& B : Bodies)
	{
		B.bMoved |= B.Parent != INDEX_NONE && Bodies[B.Parent].bMoved;
		if (B.bMoved)
		{
			B.Now = B.Relative * B.Fixed * (B.Parent == INDEX_NONE ? FTransform::Identity : Bodies[B.Parent].Now);
		}
	}
	// when the vehicle moves, all components get their places from it at the end, once
	const bool bVehicle = !Vehicle.Equals(Last, 0.0);
	for (FGroup& G : Groups)
	{
		UPrimitiveComponent* Component = G.bMoves ? G.Component.Get() : nullptr;
		if (!Component)
		{
			continue;
		}
		bool bMoving = false;
		for (const FPart& Part : G.Parts)
		{
			bMoving |= Bodies[Part.Body].bMoved;
		}
		if (UInstancedStaticMeshComponent* Many = G.Many.Get())
		{
			// once more when they have stopped, or they keep their speed for the renderer
			if (bMoving || G.bWasMoving)
			{
				Swap(G.Before, G.Now);
				for (int32 K = 0; K < G.Parts.Num(); ++K)
				{
					G.Now[K] = PlaceOf(G.Parts[K]);
				}
				Many->BatchUpdateInstancesTransforms(0, G.Now, G.Before, false, false, false);
			}
		}
		else if (bMoving)
		{
			G.Now[0] = PlaceOf(G.Parts[0]);
			if (bVehicle)
			{
				Component->SetRelativeLocation_Direct(G.Now[0].GetLocation());
				Component->SetRelativeRotation_Direct(G.Now[0].Rotator());
				Component->SetRelativeScale3D_Direct(G.Now[0].GetScale3D());
			}
			else
			{
				Component->SetRelativeTransform(G.Now[0]);
			}
		}
		G.bWasMoving = bMoving;
	}
	for (FBody& B : Bodies)
	{
		B.bMoved = false;
	}
	if (bVehicle)
	{
		Last = Vehicle;
		Root->SetRelativeLocation_Direct(Vehicle.GetLocation());
		Root->SetRelativeRotation_Direct(Vehicle.Rotator());
		Root->SetRelativeScale3D_Direct(Vehicle.GetScale3D());
		Root->UpdateComponentToWorld();
	}
}

void FTigerBatch::Cover(int32 Hidden)
{
	for (const FGroup& G : Groups)
	{
		if (UPrimitiveComponent* Component = G.Component.Get())
		{
			Component->SetVisibility((G.Covers & Hidden) == 0, false);
		}
	}
}

double FTigerBatch::Error() const
{
	double Worst = 0.0;
	for (const FGroup& G : Groups)
	{
		for (int32 K = 0; K < G.Parts.Num(); ++K)
		{
			const UPrimitiveComponent* Component = G.Component.Get();
			const UStaticMeshComponent* Source = G.Parts[K].Source.Get();
			if (!Component || !Source)
			{
				return TNumericLimits<double>::Max();
			}
			FTransform Drawn = Component->GetComponentTransform();
			if (const UInstancedStaticMeshComponent* Many = G.Many.Get())
			{
				Many->GetInstanceTransform(K, Drawn, true);
			}
			for (const FVector& Point : {FVector::ZeroVector, FVector(100, 0, 0), FVector(0, 100, 0), FVector(0, 0, 100)})
			{
				Worst = FMath::Max(Worst, FVector::Dist(Drawn.TransformPosition(Point), Source->GetComponentTransform().TransformPosition(Point)));
			}
		}
	}
	return Worst;
}
