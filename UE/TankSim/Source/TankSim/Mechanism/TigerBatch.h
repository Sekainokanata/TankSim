// Draws the part actors of the Tiger with few components while playing: parts of the same mesh in one instanced mesh, single
// ones by a component of their own, all on one frame that moves with the vehicle. The nearly 2,000 part actors stay as they
// are (the editor and the checks work with them), but they are not drawn and their places in the world are not kept up to
// date; that costs the game thread and the rendering thread most of their time.

#pragma once

#include "CoreMinimal.h"

class AActor;
class UInstancedStaticMeshComponent;
class UPrimitiveComponent;
class USceneComponent;
class UStaticMeshComponent;

class FTigerBatch
{
public:
	/** Top: what all parts hang on. Moving: components that will move against their parents. Covers: bits of a part for Cover().
	 *  Keep: where the owner holds the new components, so that they are not collected. */
	FTigerBatch(AActor& InOwner, USceneComponent& InTop, const TSet<const USceneComponent*>& Moving, TFunctionRef<int32(const AActor*)> Covers,
		TArray<TObjectPtr<USceneComponent>>& InKeep);
	/** The parts draw themselves again. */
	~FTigerBatch();
	FTigerBatch(const FTigerBatch&) = delete;
	FTigerBatch& operator=(const FTigerBatch&) = delete;

	/** New place of a moving component against its parent. */
	void Move(const USceneComponent& Component, const FTransform& Relative);
	/** Once in each frame, after all have moved. Vehicle: place of Top in the world. */
	void Draw(const FTransform& Vehicle);
	/** Parts that have one of these bits are not drawn. */
	void Cover(int32 Hidden);

	int32 Num() const { return Sources.Num(); }
	int32 NumComponents() const { return Groups.Num(); }
	/** Largest distance (cm) of a drawn part from its actor, for points 1 m from its origin; the actors have to be up to date. */
	double Error() const;

private:
	/** Parts that keep their places to each other: they follow one component that moves, or (INDEX_NONE) the vehicle. */
	struct FBody
	{
		int32 Parent = INDEX_NONE;                 // comes before this one
		FTransform Fixed;                          // of the component's parent against the parent body
		FTransform Relative;                       // of the component against its parent
		FTransform Now;                            // against the vehicle
		bool bMoved = true;
	};
	struct FPart
	{
		int32 Body = INDEX_NONE;
		FTransform Fixed;                          // against the body
		TWeakObjectPtr<UStaticMeshComponent> Source;
	};
	/** What one component draws. */
	struct FGroup
	{
		TWeakObjectPtr<UPrimitiveComponent> Component;
		TWeakObjectPtr<UInstancedStaticMeshComponent> Many;   // null: a single part
		TArray<FPart> Parts;
		TArray<FTransform> Now, Before;            // of the instances; the renderer wants both for the speed of a part
		int32 Covers = 0;
		bool bMoves = false, bWasMoving = false;
	};

	void Walk(USceneComponent& From, int32 Body, const FTransform& Fixed, const TSet<const USceneComponent*>& Moving, TFunctionRef<void(UStaticMeshComponent&, int32, const FTransform&)> Found);
	FTransform PlaceOf(const FPart& Part) const { return Part.Body == INDEX_NONE ? Part.Fixed : Part.Fixed * Bodies[Part.Body].Now; }

	TArray<TObjectPtr<USceneComponent>>& Keep;
	TWeakObjectPtr<USceneComponent> Frame;
	TArray<FBody> Bodies;
	TMap<const USceneComponent*, int32> BodyOf;
	TArray<FGroup> Groups;
	TArray<TWeakObjectPtr<UStaticMeshComponent>> Sources;
	FTransform Last;
};
