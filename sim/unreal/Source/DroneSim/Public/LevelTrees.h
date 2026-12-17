#pragma once

// The trees and plants of an Unreal level, as the quad meets them (FUnrealSurfaces hands on to
// this). They are sorted as play begins, by their meshes' paths (SortMeshes: a pack's own levels
// can't be set up where their pieces are placed), and each is set to ignore the Drone channel:
//   - A tree's wood is solid: its trunk, its branches, a fallen log. It's the tree's triangles as
//     you see them up close (its mesh's first level of detail), but for its leaves: the sections
//     drawn with a material that is masked, see-through or two-sided, as leaves on cards are, or
//     named as leaves (FMeshKinds::LeafMaterials). They're tested triangle by triangle, as the
//     level's collision is. A twig in the leaves, wood thinner than kTwigCm, counts as leaves.
//   - The tree's leaves, and the whole of a bush, a fern or a flower, are foliage: the quad pushes
//     through them, slowed and shaken (sim/core/include/sim/foliage.hpp), as thick as Foliage()
//     finds them.
//   - Grass and dead leaves are flown through, as if they weren't there.
// Runs on the game thread, where the steps run. Nothing here allocates once play has begun.

#include "CoreMinimal.h"
#include "UObject/WeakObjectPtr.h"

THIRD_PARTY_INCLUDES_START
#include "sim/surfaces.hpp"
THIRD_PARTY_INCLUDES_END

class UStaticMesh;

class DRONESIM_API FLevelTrees {
public:
    // How thick the foliage is at Centre: the thickest of the trees' leaves and the plants placed
    // there (each the share of the cells round the point that have leaves in them, kLeafCellCm), 0
    // in the open, up to 1 in the thick of a crown.
    [[nodiscard]] float Foliage(fc::Vec3 Centre) const;

    // The overlaps of a ball of RadiusCm at CentreCm (Unreal's world frame, centimetres) with the
    // trees' wood, one for each triangle it touches, added to Out.
    void WoodOverlaps(const FVector& CentreCm, double RadiusCm, TArray<sim::Contact>& Out) const;

    // Wood in a tree's leaves thinner than this, where the tree is placed, is a twig: part of the
    // leaves, as the quad pushes through them, not solid. A tree's crown is full of twigs, and
    // its leaves would be no softer than a hedge of sticks if each of them stopped the quad.
    static constexpr double kTwigCm = 4.0;

    // The cells a mesh's leaves are counted in, in the mesh's own centimetres. Their foliage is
    // the share of the 27 cells round a point (3 x 3 x 3) that have leaves in them: none away
    // from the leaves, all of them deep in a pine's crown.
    static constexpr float kLeafCellCm = 25.0F;

    // Which meshes in a level are which, by a piece of their asset's path, and which materials
    // are leaves (SortMeshes).
    struct FMeshKinds {
        // Flown through as if not there: grass, dead leaves.
        TArray<FString> FlyThrough;
        // Trees: their wood solid, their leaves foliage.
        TArray<FString> Trees;
        // Bushes, ferns, flowers: foliage, every triangle of them.
        TArray<FString> Plants;
        // A tree's material that is leaves however it's drawn, by a piece of its name or its
        // slot's: "Leaves", "Fronds".
        TArray<FString> LeafMaterials;
    };

    // What SortMeshes found and made of it.
    struct FSorted {
        int32 FlownThrough = 0; // meshes set to be flown through
        int32 Trees = 0;        // placed trees, and plants (an instanced mesh's each counted)
        int32 Plants = 0;
        int32 WoodTriangles = 0; // the trees' wood, to hit
        int32 Twigs = 0;         // triangles of wood left to the leaves, as twigs
        int32 LeafMeshes = 0;    // meshes with leaves, and the places they're placed
        int32 LeafPlacements = 0;
        double Seconds = 0.0; // how long it took
        SIZE_T Bytes = 0;     // what the wood and the leaves take
    };

    // Sorts the visible static meshes in InWorld by their asset's path, as Kinds says, sets each
    // to ignore the Drone channel, and takes the wood the quad hits and the foliage it pushes
    // through from them, in place of any it had. A mesh's leaves are foliage wherever it's
    // placed, but its wood is solid only where it was hit before: a tree the level has the quad
    // fly through (its collision off, or set to ignore the channel where it's placed) still is.
    FSorted SortMeshes(UWorld& InWorld, const FMeshKinds& Kinds);

    // What the last SortMeshes found.
    const FSorted& Sorted() const {
        return Sorting;
    }

    // Whether Mesh's leaves are foliage here: it's a tree with leaves, or a plant.
    bool HasFoliageOf(const UStaticMesh& Mesh) const;

private:
    // A mesh's leaves, in its own frame: how thick they are in each cell of a box round them.
    struct FLeafGrid {
        FVector3f MinCm = FVector3f::ZeroVector; // the box's lowest corner
        FIntVector Cells = FIntVector::ZeroValue;
        TArray<uint8> Thickness; // 0 .. 255 for 0 .. 1, a cell each, X fastest, then Y
        // At a point in the box (the mesh's own centimetres), between the cells' middles.
        float At(const FVector3f& LocalCm) const;
    };
    // A placed mesh with leaves: its grid, where it is, and the world box round it.
    struct FLeafPlacement {
        int32 Grid = INDEX_NONE;
        FTransform Where;
        FBox Box;
    };
    // The triangles in a cell of a grid, as a run of a list of them.
    struct FCellRun {
        int32 Start = 0;
        int32 Num = 0;
    };

    // A mesh's leaves (three corners to a triangle, in its own frame) counted into kLeafCellCm
    // cells round them: each as thick as the share of the 27 round it that leaves pass through.
    static FLeafGrid MakeLeafGrid(TConstArrayView<FVector3f> Leaves);
    // Sorts triangles (three corners each) into cubic cells CellCm a side: for each cell any of
    // their boxes overlaps, by its key, the run of Items that lists them.
    static void IndexTriangles(TConstArrayView<FVector3f> Corners, double CellCm,
                               TMap<uint64, FCellRun>& Cells, TArray<int32>& Items);
    // How thick wood is under each of its triangles (three corners each, Normals outwards) that
    // Measure picks: how far a ray straight in from the triangle's middle goes before it meets
    // the far side, up to MaxCm. MaxCm for the others.
    static TArray<float> MeasureThickness(TConstArrayView<FVector3f> Wood,
                                          TConstArrayView<FVector3f> Normals,
                                          TConstArrayView<bool> Measure, float MaxCm);

    void Clear();
    void IndexWood();
    void IndexLeaves();
    SIZE_T AllocatedBytes() const;

    // The trees' wood, three corners to a triangle, in Unreal's world frame (centimetres), and
    // the triangles in each 25 cm cell that holds any (by the cell's key, WoodCellKey).
    TArray<FVector3f> Wood;
    TMap<uint64, FCellRun> WoodCells;
    TArray<int32> WoodInCells;

    // The meshes' leaves, where they're placed, and the placements in each cell of a grid of
    // 4 m columns over them.
    TArray<FLeafGrid> LeafGrids;
    TArray<FLeafPlacement> LeafPlacements;
    TArray<TWeakObjectPtr<const UStaticMesh>> LeafMeshes;
    FVector2D LeafColumnsMinCm = FVector2D::ZeroVector;
    FIntPoint LeafColumns = FIntPoint::ZeroValue;
    TArray<FCellRun> LeafColumnRuns;
    TArray<int32> LeafInColumns;

    FSorted Sorting;
};
