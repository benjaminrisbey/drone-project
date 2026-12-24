// Unreal's build of flight_core and sim_core flies exactly as CMake's does.
//
// This flies the acro step responses from sim/tests/acro_step.hpp with the code Unreal compiled
// (Generated/), and compares each number with Catch2's from CMake's build of the same code, which
// sim/tests/test_acro_loop.cpp saves in this project's Saved/Catch2/acro_step.txt every time ctest
// runs. Each number has a small tolerance, as two compilers may round the last bit differently. A
// bigger difference means Unreal's build is wrong, not the physics.

#include "CoreMinimal.h"
#include "HAL/FileManager.h"
#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"

THIRD_PARTY_INCLUDES_START
#include "acro_step.hpp"
THIRD_PARTY_INCLUDES_END

#include <vector>

#if WITH_DEV_AUTOMATION_TESTS

namespace {

// Where test_acro_loop.cpp saves Catch2's numbers (DRONE_UNREAL_SAVED_DIR in
// sim/tests/CMakeLists.txt).
FString Catch2File() {
    return FPaths::ConvertRelativePathToFull(FPaths::ProjectSavedDir() / TEXT("Catch2") /
                                             TEXT("acro_step.txt"));
}

// Catch2's numbers by name, from lines of a name and a value; # starts a comment.
TMap<FString, double> ReadCatch2Numbers(const TArray<FString>& Lines) {
    TMap<FString, double> Numbers;
    for (const FString& Line : Lines) {
        FString Name;
        FString Value;
        if (!Line.StartsWith(TEXT("#")) && Line.Split(TEXT(" "), &Name, &Value)) {
            Numbers.Add(Name, FCString::Atod(*Value));
        }
    }
    return Numbers;
}

// The newest of the files this test's code comes from: our libraries and the closed-loop cases.
// Changed after Catch2 saved its numbers, it may have made them out of date.
FString NewestCodeFile(FDateTime& OutTime) {
    // The repository's top folder, two up from the project's (sim/unreal/).
    const FString Repository =
        FPaths::ConvertRelativePathToFull(FPaths::ProjectDir() / TEXT("../.."));
    TArray<FString> Files;
    for (const TCHAR* Folder : {TEXT("flight_core"), TEXT("sim/core"), TEXT("sim/tests")}) {
        IFileManager::Get().FindFilesRecursive(Files, *(Repository / Folder), TEXT("*"), true,
                                               false, false);
    }
    FString Newest;
    OutTime = FDateTime::MinValue();
    for (const FString& File : Files) {
        const FDateTime Time = IFileManager::Get().GetTimeStamp(*File);
        if (Time > OutTime) {
            OutTime = Time;
            Newest = File;
        }
    }
    return Newest;
}

} // namespace

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAcroStepMatchesCatch2Test, "DroneSim.Core.AcroStepMatchesCatch2",
                                 EAutomationTestFlags_ApplicationContextMask |
                                     EAutomationTestFlags::ProductFilter)

bool FAcroStepMatchesCatch2Test::RunTest(const FString& Parameters) {
    const FString File = Catch2File();
    TArray<FString> Lines;
    if (!FFileHelper::LoadFileToStringArray(Lines, *File)) {
        AddError(FString::Printf(TEXT("Catch2 hasn't saved its numbers in %s yet: build with "
                                      "CMake and run ctest first (sim/unreal/README.md)."),
                                 *File));
        return false;
    }
    const TMap<FString, double> Catch2 = ReadCatch2Numbers(Lines);
    const FDateTime Catch2Time = IFileManager::Get().GetTimeStamp(*File);

    FDateTime CodeTime;
    const FString CodeFile = NewestCodeFile(CodeTime);
    if (CodeTime > Catch2Time) {
        AddWarning(
            FString::Printf(TEXT("%s changed after Catch2 saved its numbers, so they may be "
                                 "out of date: if this test fails, run ctest and try again."),
                            *CodeFile));
    }

    const std::vector<flight_test::Number> Unreal = flight_test::acro_step_numbers();
    int32 Identical = 0;
    double WorstShare = 0.0; // the biggest difference, as a share of its tolerance
    FString Worst;
    for (const flight_test::Number& Number : Unreal) {
        const FString Name = UTF8_TO_TCHAR(Number.name.c_str());
        const double* Theirs = Catch2.Find(Name);
        if (Theirs == nullptr) {
            AddError(FString::Printf(TEXT("Catch2 saved no %s."), *Name));
            continue;
        }
        const double Difference = FMath::Abs(Number.value - *Theirs);
        // Written this way round so that a number that isn't one fails too: nothing is "more
        // than" it, so the other way round let it pass.
        if (!(Difference <= Number.tolerance)) {
            AddError(FString::Printf(TEXT("%s: %.9g from Unreal's build, %.9g from Catch2's, more "
                                          "than %g apart."),
                                     *Name, Number.value, *Theirs, Number.tolerance));
        }
        if (Difference == 0.0) {
            ++Identical;
        } else if (Difference / Number.tolerance > WorstShare) {
            WorstShare = Difference / Number.tolerance;
            Worst = FString::Printf(TEXT("%s, %g apart (%.2g of its tolerance)"), *Name, Difference,
                                    WorstShare);
        }
    }
    if (Catch2.Num() != static_cast<int32>(Unreal.size())) {
        AddError(FString::Printf(TEXT("Catch2 saved %d numbers, but Unreal's build has %d."),
                                 Catch2.Num(), static_cast<int32>(Unreal.size())));
    }

    AddInfo(FString::Printf(TEXT("Compared %d numbers with Catch2's from %s (saved %s UTC): %d "
                                 "identical. Biggest difference: %s."),
                            static_cast<int32>(Unreal.size()), *File, *Catch2Time.ToString(),
                            Identical, Worst.IsEmpty() ? TEXT("none") : *Worst));
    return !HasAnyErrors();
}

#endif // WITH_DEV_AUTOMATION_TESTS
