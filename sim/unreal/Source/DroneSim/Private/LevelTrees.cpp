#include "LevelTrees.h"

#include "Components/InstancedStaticMeshComponent.h"
#include "Components/StaticMeshComponent.h"
#include "DroneSim.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "HAL/PlatformTime.h"
#include "Materials/MaterialInterface.h"
#include "StaticMeshResources.h"
#include "UnrealSurfaces.h" // ECC_Drone, ToUnrealCm, ContactFrom
#if WITH_EDITOR
#include "StaticMeshCompiler.h"
#endif

namespace {

// The cells the trees' wood is sorted into, and the columns the leaves are, in centimetres: a
// cell about as big as the quad's ball, so a test of the ball meets few triangles.
constexpr double kWoodCellCm = 25.0;
constexpr double kLeafColumnCm = 400.0;
// A ray measuring how thick a branch is starts in from the triangle it measures by this much
// (centimetres), so it doesn't find the triangles round it.
constexpr float kRayStartCm = 0.05F;
// Placed this small or smaller, a tree's branches are all measured as if this big: the rays that
// measure them stop a little past kTwigCm / kLeastScale.
constexpr double kLeastScale = 0.05;

bool HoldsAny(const FString& Text, const TArray<FString>& Pieces) {
    for (const FString& Piece : Pieces) {
        if (!Piece.IsEmpty() && Text.Contains(Piece)) {
            return true;
        }
    }
    return false;
}

// The cubic cell of side CellCm that holds Point, and that cell as a key: its three indices, 21
// bits each, so a grid reaches 260 km each way from the origin in 25 cm cells.
FIntVector CellOf(const FVector& Point, double CellCm) {
    return {FMath::FloorToInt32(Point.X / CellCm), FMath::FloorToInt32(Point.Y / CellCm),
            FMath::FloorToInt32(Point.Z / CellCm)};
}

uint64 CellKey(int32 X, int32 Y, int32 Z) {
    constexpr int32 kBias = 1 << 20;
    constexpr uint64 kMask = (uint64{1} << 21) - 1;
    return ((static_cast<uint64>(X + kBias) & kMask) << 42) |
           ((static_cast<uint64>(Y + kBias) & kMask) << 21) |
           (static_cast<uint64>(Z + kBias) & kMask);
}

// How far along the ray from Start, along the unit vector Way, it meets triangle A B C, from
// either side; less than 0 if it doesn't (Moller and Trumbore's test).
float AlongRayTo(const FVector3f& Start, const FVector3f& Way, const FVector3f& A,
                 const FVector3f& B, const FVector3f& C) {
    const FVector3f AB = B - A;
    const FVector3f AC = C - A;
    const FVector3f P = FVector3f::CrossProduct(Way, AC);
    const float Det = FVector3f::DotProduct(AB, P);
    if (FMath::Abs(Det) < 1e-9F) {
        return -1.0F; // the ray runs along the triangle's plane
    }
    const float Inverse = 1.0F / Det;
    const FVector3f FromA = Start - A;
    const float U = FVector3f::DotProduct(FromA, P) * Inverse;
    if (U < 0.0F || U > 1.0F) {
        return -1.0F;
    }
    const FVector3f Q = FVector3f::CrossProduct(FromA, AB);
    const float V = FVector3f::DotProduct(Way, Q) * Inverse;
    if (V < 0.0F || U + V > 1.0F) {
        return -1.0F;
    }
    return FVector3f::DotProduct(AC, Q) * Inverse;
}

// What a placed mesh is, by its asset's path.
enum class EKind : uint8 { Other, FlownThrough, Tree, Plant };

// A mesh as the trees or plants placed in the level draw it: its wood and leaves, in its own frame
// (centimetres).
struct FMeshParts {
    const UStaticMesh* Mesh = nullptr;
    TArray<const UMaterialInterface*> Materials; // a slot each
    bool bAllLeaves = false;                     // a plant's: no wood, all leaves
    // The least scale it's placed at with its wood solid, along any of its axes: none if it isn't.
    double LeastScale = TNumericLimits<double>::Max();
    TArray<FVector3f> Wood;        // three corners to a triangle
    TArray<FVector3f> WoodNormals; // a triangle each, outwards
    TArray<bool> WoodInLeaves;     // a triangle each: whether it's among the leaves
    TArray<float> WoodThickCm;     // a triangle each, for those among the leaves: how thick
    int32 LeafGrid = INDEX_NONE;
};

// A tree or plant placed in the level: its mesh's parts, where it is (each instance of an
// instanced mesh), and whether its wood is solid there.
struct FPlacedMesh {
    int32 Parts = INDEX_NONE;
    bool bSolid = false;
    TArray<FTransform> Where;
};

// Whether a mesh's material slot is leaves: drawn masked, see-through or two-sided, as leaves on
// cards are, or named as leaves.
bool IsLeaves(const UStaticMesh& Mesh, int32 Slot, const UMaterialInterface* Material,
              const TArray<FString>& LeafMaterials) {
    if (Material != nullptr &&
        (Material->GetBlendMode() != BLEND_Opaque || Material->IsTwoSided() ||
         HoldsAny(Material->GetName(), LeafMaterials))) {
        return true;
    }
    const TArray<FStaticMaterial>& Slots = Mesh.GetStaticMaterials();
    return Slots.IsValidIndex(Slot) &&
           HoldsAny(Slots[Slot].MaterialSlotName.ToString(), LeafMaterials);
}

// Reads a mesh's triangles as you see them up close (its first level of detail) into its wood and,
// three corners to a triangle, Leaves. False if they can't be read: they're only on the graphics
// card, as in a packaged game unless the mesh allows reading them (UStaticMesh::bAllowCPUAccess).
bool ReadParts(FMeshParts& Parts, const TArray<FString>& LeafMaterials, TArray<FVector3f>& Leaves) {
    UStaticMesh* Mesh = const_cast<UStaticMesh*>(Parts.Mesh);
#if WITH_EDITOR
    if (Mesh->IsCompiling()) {
        FStaticMeshCompilingManager::Get().FinishCompilation({Mesh});
    }
#endif
    const FStaticMeshRenderData* RenderData = Mesh->GetRenderData();
    if (RenderData == nullptr || RenderData->LODResources.IsEmpty()) {
        return false;
    }
    const FStaticMeshLODResources& Lod = RenderData->LODResources[0];
    const FPositionVertexBuffer& Positions = Lod.VertexBuffers.PositionVertexBuffer;
    const FStaticMeshVertexBuffer& Vertices = Lod.VertexBuffers.StaticMeshVertexBuffer;
    const FIndexArrayView Indices = Lod.IndexBuffer.GetArrayView();
    if (Positions.GetNumVertices() == 0 || Positions.GetVertexData() == nullptr ||
        Vertices.GetTangentData() == nullptr || Indices.Num() == 0) {
        return false;
    }
    for (const FStaticMeshSection& Section : Lod.Sections) {
        const UMaterialInterface* Material = Parts.Materials.IsValidIndex(Section.MaterialIndex)
                                                 ? Parts.Materials[Section.MaterialIndex]
                                                 : nullptr;
        const bool bLeaves =
            Parts.bAllLeaves || IsLeaves(*Mesh, Section.MaterialIndex, Material, LeafMaterials);
        for (uint32 Triangle = 0; Triangle < Section.NumTriangles; ++Triangle) {
            FVector3f Normal = FVector3f::ZeroVector;
            for (uint32 Corner = 0; Corner < 3; ++Corner) {
                const uint32 Vertex = Indices[Section.FirstIndex + (3 * Triangle) + Corner];
                const FVector3f& Position = Positions.VertexPosition(Vertex);
                if (bLeaves) {
                    Leaves.Add(Position);
                    continue;
                }
                Parts.Wood.Add(Position);
                const FVector4f Out = Vertices.VertexTangentZ(Vertex);
                Normal += FVector3f(Out.X, Out.Y, Out.Z);
            }
            if (!bLeaves) {
                Parts.WoodNormals.Add(Normal.GetSafeNormal());
            }
        }
    }
    return true;
}

} // namespace

float FLevelTrees::FLeafGrid::At(const FVector3f& LocalCm) const {
    // In cells, from the middle of the lowest corner's cell.
    const FVector3f InCells = ((LocalCm - MinCm) / kLeafCellCm) - FVector3f(0.5F);
    const int32 X0 = FMath::FloorToInt32(InCells.X);
    const int32 Y0 = FMath::FloorToInt32(InCells.Y);
    const int32 Z0 = FMath::FloorToInt32(InCells.Z);
    const FVector3f Past(InCells.X - X0, InCells.Y - Y0, InCells.Z - Z0);
    float Sum = 0.0F;
    for (int32 DZ = 0; DZ < 2; ++DZ) {
        const int32 Z = Z0 + DZ;
        if (Z < 0 || Z >= Cells.Z) {
            continue;
        }
        const float WZ = DZ != 0 ? Past.Z : 1.0F - Past.Z;
        for (int32 DY = 0; DY < 2; ++DY) {
            const int32 Y = Y0 + DY;
            if (Y < 0 || Y >= Cells.Y) {
                continue;
            }
            const float WY = DY != 0 ? Past.Y : 1.0F - Past.Y;
            for (int32 DX = 0; DX < 2; ++DX) {
                const int32 X = X0 + DX;
                if (X < 0 || X >= Cells.X) {
                    continue;
                }
                const float WX = DX != 0 ? Past.X : 1.0F - Past.X;
                Sum += WZ * WY * WX * Thickness[X + (Cells.X * (Y + (Cells.Y * Z)))];
            }
        }
    }
    return Sum / 255.0F;
}

FLevelTrees::FLeafGrid FLevelTrees::MakeLeafGrid(TConstArrayView<FVector3f> Leaves) {
    FLeafGrid Grid;
    if (Leaves.IsEmpty()) {
        return Grid;
    }
    FBox3f Box(ForceInit);
    for (const FVector3f& Corner : Leaves) {
        Box += Corner;
    }
    // A cell to spare each way, for the cells round those at the leaves' edge: below the cell of
    // the lowest corner, and above the cell of the highest.
    Grid.MinCm = Box.Min - FVector3f(kLeafCellCm);
    const FVector3f Highest = (Box.Max - Grid.MinCm) / kLeafCellCm;
    Grid.Cells = FIntVector(FMath::FloorToInt32(Highest.X) + 2, FMath::FloorToInt32(Highest.Y) + 2,
                            FMath::FloorToInt32(Highest.Z) + 2);
    const auto Index = [&Grid](int32 X, int32 Y, int32 Z) {
        return X + (Grid.Cells.X * (Y + (Grid.Cells.Y * Z)));
    };
    // The cells a leaf passes through: points on each triangle no further apart than half a cell.
    TArray<uint8> HasLeaves;
    HasLeaves.SetNumZeroed(Grid.Cells.X * Grid.Cells.Y * Grid.Cells.Z);
    for (int32 First = 0; First + 2 < Leaves.Num(); First += 3) {
        const FVector3f& A = Leaves[First];
        const FVector3f AB = Leaves[First + 1] - A;
        const FVector3f AC = Leaves[First + 2] - A;
        const float Longest = FMath::Max3(AB.Size(), AC.Size(), (AC - AB).Size());
        const int32 Steps = FMath::Max(1, FMath::CeilToInt32(Longest / (0.5F * kLeafCellCm)));
        for (int32 I = 0; I <= Steps; ++I) {
            for (int32 J = 0; I + J <= Steps; ++J) {
                const FVector3f Point = A + (AB * (static_cast<float>(I) / Steps)) +
                                        (AC * (static_cast<float>(J) / Steps));
                const FVector3f InCells = (Point - Grid.MinCm) / kLeafCellCm;
                HasLeaves[Index(
                    FMath::Clamp(FMath::FloorToInt32(InCells.X), 0, Grid.Cells.X - 1),
                    FMath::Clamp(FMath::FloorToInt32(InCells.Y), 0, Grid.Cells.Y - 1),
                    FMath::Clamp(FMath::FloorToInt32(InCells.Z), 0, Grid.Cells.Z - 1))] = 1;
            }
        }
    }
    // Each cell as thick as the share of the 27 round it, itself among them, that have leaves.
    Grid.Thickness.SetNumZeroed(HasLeaves.Num());
    for (int32 Z = 0; Z < Grid.Cells.Z; ++Z) {
        for (int32 Y = 0; Y < Grid.Cells.Y; ++Y) {
            for (int32 X = 0; X < Grid.Cells.X; ++X) {
                int32 Round = 0;
                for (int32 NZ = FMath::Max(Z - 1, 0); NZ <= FMath::Min(Z + 1, Grid.Cells.Z - 1);
                     ++NZ) {
                    for (int32 NY = FMath::Max(Y - 1, 0); NY <= FMath::Min(Y + 1, Grid.Cells.Y - 1);
                         ++NY) {
                        for (int32 NX = FMath::Max(X - 1, 0);
                             NX <= FMath::Min(X + 1, Grid.Cells.X - 1); ++NX) {
                            Round += HasLeaves[Index(NX, NY, NZ)];
                        }
                    }
                }
                Grid.Thickness[Index(X, Y, Z)] =
                    static_cast<uint8>(FMath::RoundToInt32(255.0F * Round / 27.0F));
            }
        }
    }
    return Grid;
}

void FLevelTrees::IndexTriangles(TConstArrayView<FVector3f> Corners, double CellCm,
                                 TMap<uint64, FCellRun>& Cells, TArray<int32>& Items) {
    Cells.Reset();
    Items.Reset();
    // Each triangle in each cell its box overlaps, as (the cell's key, the triangle), sorted by
    // cell: then the triangles in a cell are one run of them.
    TArray<TPair<uint64, int32>> InCells;
    for (int32 Triangle = 0; 3 * Triangle + 2 < Corners.Num(); ++Triangle) {
        FBox3f Box(ForceInit);
        Box += Corners[3 * Triangle];
        Box += Corners[(3 * Triangle) + 1];
        Box += Corners[(3 * Triangle) + 2];
        const FIntVector Low = CellOf(FVector(Box.Min), CellCm);
        const FIntVector High = CellOf(FVector(Box.Max), CellCm);
        for (int32 Z = Low.Z; Z <= High.Z; ++Z) {
            for (int32 Y = Low.Y; Y <= High.Y; ++Y) {
                for (int32 X = Low.X; X <= High.X; ++X) {
                    InCells.Emplace(CellKey(X, Y, Z), Triangle);
                }
            }
        }
    }
    InCells.Sort([](const TPair<uint64, int32>& A, const TPair<uint64, int32>& B) {
        return A.Key < B.Key || (A.Key == B.Key && A.Value < B.Value);
    });
    Items.SetNumUninitialized(InCells.Num());
    for (int32 I = 0; I < InCells.Num(); ++I) {
        Items[I] = InCells[I].Value;
        ++Cells.FindOrAdd(InCells[I].Key, FCellRun{.Start = I, .Num = 0}).Num;
    }
    Cells.Shrink();
}

TArray<float> FLevelTrees::MeasureThickness(TConstArrayView<FVector3f> Wood,
                                            TConstArrayView<FVector3f> Normals,
                                            TConstArrayView<bool> Measure, float MaxCm) {
    TArray<float> Thickness;
    Thickness.Init(MaxCm, Normals.Num());
    if (!Measure.Contains(true)) {
        return Thickness;
    }
    // Cells as big as the longest ray, so a ray meets only the triangles in the cells round it.
    TMap<uint64, FCellRun> Cells;
    TArray<int32> Items;
    const double CellCm = FMath::Max(static_cast<double>(MaxCm), 1.0);
    IndexTriangles(Wood, CellCm, Cells, Items);
    for (int32 Triangle = 0; Triangle < Normals.Num(); ++Triangle) {
        if (!Measure[Triangle] || Normals[Triangle].IsZero()) {
            continue;
        }
        const FVector3f In = -Normals[Triangle];
        const FVector3f Middle =
            (Wood[3 * Triangle] + Wood[(3 * Triangle) + 1] + Wood[(3 * Triangle) + 2]) / 3.0F;
        const FVector3f Start = Middle + (In * kRayStartCm);
        const FVector3f End = Middle + (In * MaxCm);
        const FIntVector Low = CellOf(FVector(FVector3f::Min(Start, End)), CellCm);
        const FIntVector High = CellOf(FVector(FVector3f::Max(Start, End)), CellCm);
        float Nearest = MaxCm;
        for (int32 Z = Low.Z; Z <= High.Z; ++Z) {
            for (int32 Y = Low.Y; Y <= High.Y; ++Y) {
                for (int32 X = Low.X; X <= High.X; ++X) {
                    const FCellRun* Run = Cells.Find(CellKey(X, Y, Z));
                    if (Run == nullptr) {
                        continue;
                    }
                    for (int32 I = Run->Start; I < Run->Start + Run->Num; ++I) {
                        const int32 Other = Items[I];
                        if (Other == Triangle) {
                            continue;
                        }
                        const float Along =
                            AlongRayTo(Start, In, Wood[3 * Other], Wood[(3 * Other) + 1],
                                       Wood[(3 * Other) + 2]);
                        if (Along >= 0.0F && Along + kRayStartCm < Nearest) {
                            Nearest = Along + kRayStartCm;
                        }
                    }
                }
            }
        }
        Thickness[Triangle] = Nearest;
    }
    return Thickness;
}

void FLevelTrees::Clear() {
    Wood.Reset();
    WoodCells.Reset();
    WoodInCells.Reset();
    LeafGrids.Reset();
    LeafPlacements.Reset();
    LeafMeshes.Reset();
    LeafColumns = FIntPoint::ZeroValue;
    LeafColumnRuns.Reset();
    LeafInColumns.Reset();
    Sorting = FSorted();
}

FLevelTrees::FSorted FLevelTrees::SortMeshes(UWorld& InWorld, const FMeshKinds& Kinds) {
    const double StartS = FPlatformTime::Seconds();
    Clear();
    FSorted Found;
    if (Kinds.FlyThrough.IsEmpty() && Kinds.Trees.IsEmpty() && Kinds.Plants.IsEmpty()) {
        Sorting = Found;
        return Found;
    }

    // Each tree and plant placed, and the meshes they are, each drawn as they draw it.
    TArray<FMeshParts> Meshes;
    TArray<FPlacedMesh> Placed;
    for (TActorIterator<AActor> It(&InWorld); It; ++It) {
        TInlineComponentArray<UStaticMeshComponent*> Components(*It);
        for (UStaticMeshComponent* Component : Components) {
            const UStaticMesh* Mesh = Component->GetStaticMesh();
            if (Mesh == nullptr) {
                continue;
            }
            const FString Path = Mesh->GetPathName();
            const EKind Kind = HoldsAny(Path, Kinds.FlyThrough) ? EKind::FlownThrough
                               : HoldsAny(Path, Kinds.Trees)    ? EKind::Tree
                               : HoldsAny(Path, Kinds.Plants)   ? EKind::Plant
                                                                : EKind::Other;
            if (Kind == EKind::Other) {
                continue;
            }
            const bool bWasHit = Component->IsQueryCollisionEnabled() &&
                                 Component->GetCollisionResponseToChannel(ECC_Drone) != ECR_Ignore;
            Component->SetCollisionResponseToChannel(ECC_Drone, ECR_Ignore);
            if (Kind == EKind::FlownThrough) {
                ++Found.FlownThrough;
                continue;
            }
            if (!Component->IsVisible() || Component->bHiddenInGame || It->IsHidden()) {
                continue;
            }
            FPlacedMesh Placing;
            Placing.bSolid = Kind == EKind::Tree && bWasHit;
            // Each instance of an instanced mesh (a foliage painter's plants), or the one placed.
            if (const auto* Instanced = Cast<UInstancedStaticMeshComponent>(Component)) {
                for (int32 Index = 0; Index < Instanced->GetInstanceCount(); ++Index) {
                    FTransform Where;
                    if (Instanced->GetInstanceTransform(Index, Where, /*bWorldSpace=*/true)) {
                        Placing.Where.Add(Where);
                    }
                }
            } else {
                Placing.Where.Add(Component->GetComponentTransform());
            }
            (Kind == EKind::Tree ? Found.Trees : Found.Plants) += Placing.Where.Num();
            TArray<const UMaterialInterface*> Materials;
            for (int32 Slot = 0; Slot < Mesh->GetStaticMaterials().Num(); ++Slot) {
                Materials.Add(Component->GetMaterial(Slot));
            }
            const bool bAllLeaves = Kind == EKind::Plant;
            Placing.Parts = Meshes.IndexOfByPredicate([&](const FMeshParts& Parts) {
                return Parts.Mesh == Mesh && Parts.bAllLeaves == bAllLeaves &&
                       Parts.Materials == Materials;
            });
            if (Placing.Parts == INDEX_NONE) {
                Placing.Parts = Meshes.Add(
                    {.Mesh = Mesh, .Materials = MoveTemp(Materials), .bAllLeaves = bAllLeaves});
            }
            if (Placing.bSolid) {
                double& Least = Meshes[Placing.Parts].LeastScale;
                for (const FTransform& Where : Placing.Where) {
                    Least = FMath::Min(Least, Where.GetScale3D().GetAbs().GetMin());
                }
            }
            Placed.Add(MoveTemp(Placing));
        }
    }

    // Each mesh's wood and leaves, in its own frame: its leaves counted into cells, and how thick
    // each piece of its wood among them is, measured as far as it could be thin enough to be a
    // twig where the mesh is placed smallest.
    for (FMeshParts& Parts : Meshes) {
        TArray<FVector3f> Leaves;
        if (!ReadParts(Parts, Kinds.LeafMaterials, Leaves)) {
            UE_LOG(LogDroneSim, Warning,
                   TEXT("Can't read %s's triangles: its wood won't stop the quad, nor its leaves "
                        "slow it."),
                   *Parts.Mesh->GetPathName());
            continue;
        }
        if (!Leaves.IsEmpty()) {
            Parts.LeafGrid = LeafGrids.Add(MakeLeafGrid(Leaves));
            LeafMeshes.AddUnique(Parts.Mesh);
        }
        if (Parts.LeastScale == TNumericLimits<double>::Max()) {
            Parts.Wood.Empty(); // never solid
            Parts.WoodNormals.Empty();
            continue;
        }
        Parts.WoodInLeaves.Init(false, Parts.WoodNormals.Num());
        if (Parts.LeafGrid != INDEX_NONE) {
            const FLeafGrid& Grid = LeafGrids[Parts.LeafGrid];
            for (int32 Triangle = 0; Triangle < Parts.WoodNormals.Num(); ++Triangle) {
                const FVector3f Middle =
                    (Parts.Wood[3 * Triangle] + Parts.Wood[(3 * Triangle) + 1] +
                     Parts.Wood[(3 * Triangle) + 2]) /
                    3.0F;
                Parts.WoodInLeaves[Triangle] = Grid.At(Middle) > 0.0F;
            }
        }
        // A tenth more, so wood measured as thick as that is never taken for a twig by a rounding.
        const double MaxCm = 1.1 * kTwigCm / FMath::Max(Parts.LeastScale, kLeastScale);
        Parts.WoodThickCm = MeasureThickness(Parts.Wood, Parts.WoodNormals, Parts.WoodInLeaves,
                                             static_cast<float>(MaxCm));
    }

    // Placed: the leaves of each where it is, and the wood of each tree that was solid, but for
    // its twigs: wood among its leaves thinner than kTwigCm, scaled as the tree is placed.
    for (const FPlacedMesh& Placing : Placed) {
        const FMeshParts& Parts = Meshes[Placing.Parts];
        for (const FTransform& Where : Placing.Where) {
            if (Parts.LeafGrid != INDEX_NONE) {
                const FLeafGrid& Grid = LeafGrids[Parts.LeafGrid];
                const FVector Low(Grid.MinCm);
                const FVector High = Low + (kLeafCellCm * FVector(Grid.Cells));
                LeafPlacements.Add({.Grid = Parts.LeafGrid,
                                    .Where = Where,
                                    .Box = FBox(Low, High).TransformBy(Where)});
            }
            if (!Placing.bSolid || Parts.WoodThickCm.Num() != Parts.WoodNormals.Num()) {
                continue;
            }
            const FVector Scale = Where.GetScale3D().GetAbs();
            for (int32 Triangle = 0; Triangle < Parts.WoodNormals.Num(); ++Triangle) {
                if (Parts.WoodInLeaves[Triangle]) {
                    // A ray straight across the branch, scaled as the tree is.
                    const FVector3f& In = Parts.WoodNormals[Triangle];
                    const double Across =
                        Parts.WoodThickCm[Triangle] *
                        FVector(Scale.X * In.X, Scale.Y * In.Y, Scale.Z * In.Z).Size();
                    if (Across < kTwigCm) {
                        ++Found.Twigs;
                        continue;
                    }
                }
                for (int32 Corner = 0; Corner < 3; ++Corner) {
                    Wood.Add(FVector3f(
                        Where.TransformPosition(FVector(Parts.Wood[(3 * Triangle) + Corner]))));
                }
            }
        }
    }
    IndexWood();
    IndexLeaves();

    Found.WoodTriangles = Wood.Num() / 3;
    Found.LeafMeshes = LeafMeshes.Num();
    Found.LeafPlacements = LeafPlacements.Num();
    Found.Seconds = FPlatformTime::Seconds() - StartS;
    Found.Bytes = AllocatedBytes();
    Sorting = Found;
    return Found;
}

void FLevelTrees::IndexWood() {
    Wood.Shrink();
    IndexTriangles(Wood, kWoodCellCm, WoodCells, WoodInCells);
}

void FLevelTrees::IndexLeaves() {
    LeafColumnRuns.Reset();
    LeafInColumns.Reset();
    LeafColumns = FIntPoint::ZeroValue;
    if (LeafPlacements.IsEmpty()) {
        return;
    }
    FBox All(ForceInit);
    for (const FLeafPlacement& Placement : LeafPlacements) {
        All += Placement.Box;
    }
    LeafColumnsMinCm = FVector2D(All.Min.X, All.Min.Y);
    LeafColumns =
        FIntPoint(FMath::Max(1, FMath::CeilToInt32((All.Max.X - All.Min.X) / kLeafColumnCm)),
                  FMath::Max(1, FMath::CeilToInt32((All.Max.Y - All.Min.Y) / kLeafColumnCm)));
    const auto Columns = [this](const FBox& Box, FIntPoint& Low, FIntPoint& High) {
        const auto Column = [this](double Cm, double MinCm, int32 Count) {
            return FMath::Clamp(FMath::FloorToInt32((Cm - MinCm) / kLeafColumnCm), 0, Count - 1);
        };
        Low = FIntPoint(Column(Box.Min.X, LeafColumnsMinCm.X, LeafColumns.X),
                        Column(Box.Min.Y, LeafColumnsMinCm.Y, LeafColumns.Y));
        High = FIntPoint(Column(Box.Max.X, LeafColumnsMinCm.X, LeafColumns.X),
                         Column(Box.Max.Y, LeafColumnsMinCm.Y, LeafColumns.Y));
    };
    // How many placements each column has, then where its run starts, then the placements.
    LeafColumnRuns.SetNumZeroed(LeafColumns.X * LeafColumns.Y);
    for (const FLeafPlacement& Placement : LeafPlacements) {
        FIntPoint Low;
        FIntPoint High;
        Columns(Placement.Box, Low, High);
        for (int32 Y = Low.Y; Y <= High.Y; ++Y) {
            for (int32 X = Low.X; X <= High.X; ++X) {
                ++LeafColumnRuns[X + (LeafColumns.X * Y)].Num;
            }
        }
    }
    int32 Start = 0;
    for (FCellRun& Run : LeafColumnRuns) {
        Run.Start = Start;
        Start += Run.Num;
        Run.Num = 0;
    }
    LeafInColumns.SetNumUninitialized(Start);
    for (int32 Index = 0; Index < LeafPlacements.Num(); ++Index) {
        FIntPoint Low;
        FIntPoint High;
        Columns(LeafPlacements[Index].Box, Low, High);
        for (int32 Y = Low.Y; Y <= High.Y; ++Y) {
            for (int32 X = Low.X; X <= High.X; ++X) {
                FCellRun& Run = LeafColumnRuns[X + (LeafColumns.X * Y)];
                LeafInColumns[Run.Start + Run.Num++] = Index;
            }
        }
    }
}

SIZE_T FLevelTrees::AllocatedBytes() const {
    SIZE_T Bytes = Wood.GetAllocatedSize() + WoodCells.GetAllocatedSize() +
                   WoodInCells.GetAllocatedSize() + LeafGrids.GetAllocatedSize() +
                   LeafPlacements.GetAllocatedSize() + LeafMeshes.GetAllocatedSize() +
                   LeafColumnRuns.GetAllocatedSize() + LeafInColumns.GetAllocatedSize();
    for (const FLeafGrid& Grid : LeafGrids) {
        Bytes += Grid.Thickness.GetAllocatedSize();
    }
    return Bytes;
}

bool FLevelTrees::HasFoliageOf(const UStaticMesh& Mesh) const {
    return LeafMeshes.ContainsByPredicate(
        [&Mesh](const TWeakObjectPtr<const UStaticMesh>& Leafy) { return Leafy.Get() == &Mesh; });
}

void FLevelTrees::WoodOverlaps(const FVector& CentreCm, double RadiusCm,
                               TArray<sim::Contact>& Out) const {
    if (WoodCells.IsEmpty()) {
        return;
    }
    const FIntVector Low = CellOf(CentreCm - FVector(RadiusCm), kWoodCellCm);
    const FIntVector High = CellOf(CentreCm + FVector(RadiusCm), kWoodCellCm);
    const double ReachSquared = RadiusCm * RadiusCm;
    for (int32 Z = Low.Z; Z <= High.Z; ++Z) {
        for (int32 Y = Low.Y; Y <= High.Y; ++Y) {
            for (int32 X = Low.X; X <= High.X; ++X) {
                const FCellRun* Run = WoodCells.Find(CellKey(X, Y, Z));
                if (Run == nullptr) {
                    continue;
                }
                for (int32 I = Run->Start; I < Run->Start + Run->Num; ++I) {
                    const int32 First = 3 * WoodInCells[I];
                    const FVector Away =
                        CentreCm - FMath::ClosestPointOnTriangleToPoint(
                                       CentreCm, FVector(Wood[First]), FVector(Wood[First + 1]),
                                       FVector(Wood[First + 2]));
                    const double ApartSquared = Away.SizeSquared();
                    // Right on the surface there's no way out to give, but the quad is pushed
                    // out long before its centre gets there. A triangle in more than one of the
                    // cells gives the same overlap again, which changes nothing.
                    if (ApartSquared >= ReachSquared || ApartSquared < UE_SMALL_NUMBER) {
                        continue;
                    }
                    const double Apart = FMath::Sqrt(ApartSquared);
                    Out.Add(ContactFrom(Away / Apart, RadiusCm - Apart));
                }
            }
        }
    }
}

float FLevelTrees::Foliage(fc::Vec3 Centre) const {
    if (LeafPlacements.IsEmpty()) {
        return 0.0F;
    }
    const FVector Position = ToUnrealCm(Centre);
    const int32 X = FMath::FloorToInt32((Position.X - LeafColumnsMinCm.X) / kLeafColumnCm);
    const int32 Y = FMath::FloorToInt32((Position.Y - LeafColumnsMinCm.Y) / kLeafColumnCm);
    if (X < 0 || Y < 0 || X >= LeafColumns.X || Y >= LeafColumns.Y) {
        return 0.0F;
    }
    float Thickest = 0.0F;
    const FCellRun& Run = LeafColumnRuns[X + (LeafColumns.X * Y)];
    for (int32 I = Run.Start; I < Run.Start + Run.Num; ++I) {
        const FLeafPlacement& Placement = LeafPlacements[LeafInColumns[I]];
        if (!Placement.Box.IsInsideOrOn(Position)) {
            continue;
        }
        const FVector Local = Placement.Where.InverseTransformPosition(Position);
        Thickest = FMath::Max(Thickest, LeafGrids[Placement.Grid].At(FVector3f(Local)));
    }
    return FMath::Min(Thickest, 1.0F);
}
