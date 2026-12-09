#include "DroneSimHud.h"

#include "DroneSimSubsystem.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"
#include "Engine/Font.h"
#include "Engine/World.h"

THIRD_PARTY_INCLUDES_START
#include <fc/arming.hpp>
#include <fc/types.hpp>
THIRD_PARTY_INCLUDES_END

namespace {

constexpr float kMargin = 12.0F;
const FLinearColor kText(0.92F, 0.92F, 0.92F);
const FLinearColor kDim(0.6F, 0.6F, 0.65F);
const FLinearColor kAlert(1.0F, 0.25F, 0.2F);
const FLinearColor kSafe(0.3F, 0.9F, 0.4F);

constexpr const TCHAR* kKeys = TEXT("C camera   R reset");
constexpr const TCHAR* kNoRadio = TEXT("no radio: plug the Boxer in over USB, or pair it over "
                                       "Bluetooth (ExpressLRS BLE Joystick)");

} // namespace

TArray<FString> ADroneSimHud::StatusLines() const {
    TArray<FString> Lines;
    const UDroneSimSubsystem* Sim = GetWorld()->GetSubsystem<UDroneSimSubsystem>();
    if (Sim == nullptr) {
        return Lines;
    }
    const sim::SimSnapshot& S = Sim->GetSnapshot();
    const bool bRadio = Sim->GetRadio().bConnected;
    if (!bRadio) {
        Lines.Add(kNoRadio);
    }
    Lines.Add(FDroneSimulation::ArmStateText(S.controller.arm_state));
    if (S.controller.arm_state == fc::ArmState::Disarmed) {
        // With no radio, the line above already says why it won't arm.
        const bool bSaid = !bRadio && S.controller.arm_block == fc::ArmBlock::NoLink;
        const FString Block = FDroneSimulation::ArmBlockText(S.controller.arm_block);
        if (!bSaid && !Block.IsEmpty()) {
            Lines.Add(Block);
        }
    } else if (S.controller.arm_state == fc::ArmState::Failsafe) {
        const float LeftS = FMath::Max(
            Sim->GetSimulation().Config().arming.failsafe_hold_s - S.controller.failsafe_s, 0.0F);
        Lines.Add(FString::Printf(TEXT("radio link lost: levelling, motors off in %.1f s"), LeftS));
    }
    Lines.Add(S.controller.mode == fc::Mode::Acro ? TEXT("acro mode") : TEXT("angle mode"));
    return Lines;
}

void ADroneSimHud::DrawHUD() {
    Super::DrawHUD();
    const UDroneSimSubsystem* Sim = GetWorld()->GetSubsystem<UDroneSimSubsystem>();
    if (Canvas == nullptr || GEngine == nullptr || Sim == nullptr) {
        return;
    }
    UFont* Font = GEngine->GetMediumFont();
    float Width = 0.0F;
    float LineHeight = 0.0F;
    GetTextSize(TEXT("Xg"), Width, LineHeight, Font);

    const sim::SimSnapshot& S = Sim->GetSnapshot();
    float Y = kMargin;
    for (const FString& Line : StatusLines()) {
        FLinearColor Colour = kText;
        if (Line == FDroneSimulation::ArmStateText(S.controller.arm_state)) {
            Colour = S.controller.arm_state == fc::ArmState::Disarmed ? kSafe : kAlert;
        } else if (Line == kNoRadio || Line.StartsWith(TEXT("radio link"))) {
            Colour = kAlert;
        }
        DrawText(Line, Colour, kMargin, Y, Font);
        Y += LineHeight;
    }

    DrawText(kKeys, kDim, kMargin, Canvas->ClipY - kMargin - LineHeight, Font);

    if (Sim->GetLeftMapNoteSeconds() > 0.0F) {
        const FString Note = TEXT("Left the map: back on the pad");
        UFont* Big = GEngine->GetLargeFont();
        float NoteWidth = 0.0F;
        float NoteHeight = 0.0F;
        GetTextSize(Note, NoteWidth, NoteHeight, Big);
        DrawText(Note, kAlert, (Canvas->ClipX - NoteWidth) / 2.0F, Canvas->ClipY / 3.0F, Big);
    }
}
