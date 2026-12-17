#pragma once

// The quad on screen: the model in Content/Quad, put where the simulation's last snapshot says it
// is, its props turning at the simulated rotor speeds, and the camera the player looks through. It
// ticks after physics, so it shows the steps the subsystem ran before physics in the same frame.
// Every position and attitude goes through sim::to_unreal()
// (sim/unreal/bridge/include/sim/unreal_frames.hpp): nothing here converts frames by hand.

#include "CoreMinimal.h"
#include "GameFramework/Pawn.h"

#include "DroneQuad.generated.h"

class UCameraComponent;
class UStaticMesh;
class UStaticMeshComponent;

// What the player looks through. C goes through them in this order.
UENUM(BlueprintType)
enum class EDroneView : uint8 {
    Chase, // behind and above, turning with the quad's heading
    Fpv,   // the quad's own camera, tilted up (UDroneSimSettings::FpvCameraTiltDeg)
};

UCLASS()
class DRONESIM_API ADroneQuad : public APawn {
    GENERATED_BODY()

public:
    ADroneQuad();

    void BeginPlay() override;
    void Tick(float DeltaSeconds) override;

    // The next view: chase, FPV, and round again. Callable from Python too, for scripts that take
    // pictures.
    UFUNCTION(BlueprintCallable, Category = "Quad")
    void NextView();
    UFUNCTION(BlueprintPure, Category = "Quad")
    EDroneView GetView() const {
        return View;
    }
    UCameraComponent* GetCamera() const {
        return Camera;
    }
    // How far motor Motor's prop (0 .. 3, Betaflight's order) has turned, clockwise seen from
    // above, in degrees from 0 to 360.
    float GetPropAngleDeg(int32 Motor) const;

    // The models: the quad without its props, and the props in Betaflight's motor order, each
    // turning about its own hub.
    UPROPERTY(EditAnywhere, Category = "Quad")
    TSoftObjectPtr<UStaticMesh> BodyModel;
    UPROPERTY(EditAnywhere, Category = "Quad")
    TArray<TSoftObjectPtr<UStaticMesh>> PropModels;

private:
    // Puts the quad and its props where the subsystem's last snapshot has them.
    void ShowSnapshot();
    // Points the camera for the view.
    void AimCamera();

    // The quad's centre, where the physics has it: the root of everything else.
    UPROPERTY(VisibleAnywhere, Category = "Quad")
    TObjectPtr<USceneComponent> Centre;
    UPROPERTY(VisibleAnywhere, Category = "Quad")
    TObjectPtr<UStaticMeshComponent> Body;
    UPROPERTY(VisibleAnywhere, Category = "Quad")
    TArray<TObjectPtr<UStaticMeshComponent>> Props;
    // One camera, moved for each view, so the view is wherever it was last put.
    UPROPERTY(VisibleAnywhere, Category = "Quad")
    TObjectPtr<UCameraComponent> Camera;

    EDroneView View = EDroneView::Chase;
    TArray<float> PropAnglesDeg;
    uint64 ShownTimeUs = 0; // the simulated time of the snapshot last shown
};
