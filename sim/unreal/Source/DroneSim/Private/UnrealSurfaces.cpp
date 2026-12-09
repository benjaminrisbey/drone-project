#include "UnrealSurfaces.h"

#include "CollisionQueryParams.h"
#include "Components/PrimitiveComponent.h"
#include "Engine/OverlapResult.h"
#include "Engine/World.h"
#include "PhysicsEngine/BodyInstance.h"

THIRD_PARTY_INCLUDES_START
#include "sim/unreal_frames.hpp"
THIRD_PARTY_INCLUDES_END

#include <span>

namespace {

std::span<const sim::Contact> AsSpan(const TArray<sim::Contact>& Contacts) {
    return {Contacts.GetData(), static_cast<std::size_t>(Contacts.Num())};
}

} // namespace

FVector ToUnrealCm(fc::Vec3 PositionM) {
    const sim::UnrealVector V = sim::to_unreal(PositionM);
    return FVector(V.x, V.y, V.z);
}

sim::Contact ContactFrom(const FVector& Way, double DepthCm) {
    const fc::Vec3 Normal = sim::direction_from_unreal({.x = static_cast<float>(Way.X),
                                                        .y = static_cast<float>(Way.Y),
                                                        .z = static_cast<float>(Way.Z)});
    return {.normal = Normal, .depth_m = static_cast<float>(DepthCm / sim::kCmPerM)};
}

FUnrealSurfaces::FUnrealSurfaces(const UWorld& InWorld) : World(&InWorld) {}

FUnrealSurfaces::~FUnrealSurfaces() = default;

void FUnrealSurfaces::Overlaps(fc::Vec3 Centre, float RadiusM, TArray<sim::Contact>& Out) const {
    Out.Reset();
    const UWorld* Level = World.Get();
    if (Level == nullptr) {
        return;
    }
    const FVector Position = ToUnrealCm(Centre);
    const FCollisionShape Ball = FCollisionShape::MakeSphere(sim::kCmPerM * RadiusM);
    // Complex: each thing's triangles where it has them, so the ball fits through a window frame
    // whose simple collision is one box over the whole window.
    const FCollisionQueryParams Params(SCENE_QUERY_STAT(DroneSurfaces), /*bInTraceComplex=*/true);
    Hits.Reset();
    Level->OverlapMultiByChannel(Hits, Position, FQuat::Identity, ECC_Drone, Ball, Params);
    for (const FOverlapResult& Hit : Hits) {
        const UPrimitiveComponent* Component = Hit.GetComponent();
        if (Component == nullptr) {
            continue;
        }
        // One body per instance in an instanced mesh (a packed level's pieces): ItemIndex says
        // which.
        const FBodyInstance* Body =
            Component->GetBodyInstance(NAME_None, /*bGetWelded=*/true, Hit.ItemIndex);
        FMTDResult Mtd;
        if (Body == nullptr ||
            !Body->OverlapTest(Position, FQuat::Identity, Ball, &Mtd, /*bTraceComplex=*/true) ||
            Mtd.Distance <= 0.0F) {
            continue;
        }
        // The MTD is the way to move the ball out: from the surface towards the ball's centre.
        Out.Add(ContactFrom(Mtd.Direction, Mtd.Distance));
    }
    // The trees' wood, the trees themselves ignoring the Drone channel.
    LevelTrees.WoodOverlaps(Position, Ball.GetSphereRadius(), Out);
}

std::optional<sim::Contact> FUnrealSurfaces::deepest_contact(fc::Vec3 Centre, float RadiusM) const {
    Overlaps(Centre, RadiusM, Contacts);
    return sim::deepest_wall(AsSpan(Contacts));
}

std::optional<sim::Floor> FUnrealSurfaces::floor_under(fc::Vec3 Centre, float RadiusM) const {
    const fc::Vec3 Lifted{.x = Centre.x, .y = Centre.y, .z = Centre.z - FloorTestLiftM};
    Overlaps(Lifted, RadiusM, Contacts);
    std::optional<sim::Floor> Floor = sim::highest_floor(Lifted, RadiusM, AsSpan(Contacts));
    if (Floor) {
        Floor->z_m -= FloorGapM;
    }
    return Floor;
}

float FUnrealSurfaces::foliage(fc::Vec3 Centre, float /*RadiusM*/) const {
    // The ball's size is in the leaves' 3 x 3 x 3 cells already (FLevelTrees::kLeafCellCm).
    return LevelTrees.Foliage(Centre);
}
