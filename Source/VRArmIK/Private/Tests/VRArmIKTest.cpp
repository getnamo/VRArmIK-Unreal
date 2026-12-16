// Copyright 2019-current Getnamo. All Rights Reserved.

// Run: UnrealEditor-Cmd <project> -ExecCmds="Automation RunTests VRArmIK; Quit" -unattended -nullrhi

#include "VRArmIKNative.h"
#include "VRArmIKComponent.h"
#include "Interfaces/IPluginManager.h"
#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace VRArmIKTest
{
	constexpr EAutomationTestFlags Flags = EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter;

	/** Reads numbers off a CSV row in order */
	struct FRow
	{
		TArray<FString> Cells;
		int32 Next = 0;
		double Number() { return FCString::Atod(*Cells[Next++]); }
		FTransform Pose()
		{
			const double X = Number(), Y = Number(), Z = Number(), QX = Number(), QY = Number(), QZ = Number(), QW = Number();
			return FTransform(FQuat(QX, QY, QZ, QW).GetNormalized(), FVector(X, Y, Z));
		}
	};

	/** A controller whose X axis leans PointingTilt degrees from the fingers toward the thumb, as a Valve Index grip pose does */
	FTransform Controller(const FVector& Location, const FVector& Fingers, const FVector& Thumb, double PointingTilt)
	{
		const double Tilt = FMath::DegreesToRadians(PointingTilt);
		const FVector X = Fingers * FMath::Cos(Tilt) + Thumb * FMath::Sin(Tilt);
		const FVector Z = Thumb * FMath::Cos(Tilt) - Fingers * FMath::Sin(Tilt);
		return FTransform(FRotationMatrix::MakeFromXZ(X, Z).ToQuat(), Location);
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FVRArmIKMatchesTestbed, "VRArmIK.MatchesTestbed", VRArmIKTest::Flags)

bool FVRArmIKMatchesTestbed::RunTest(const FString& Parameters)
{
	using namespace VRArmIKTest;
	const FString Path = FPaths::Combine(IPluginManager::Get().FindPlugin(TEXT("VRArmIK"))->GetBaseDir(), TEXT("Resources/Tests/arm_poses.csv"));
	TArray<FString> Lines;
	if (!TestTrue(TEXT("read ") + Path, FFileHelper::LoadFileToStringArray(Lines, *Path)))
	{
		return false;
	}

	TUniquePtr<FVRArmIKNative> Solver;
	int32 Sequence = -1, Frames = 0;
	double WorstPosition = 0.0, WorstRotation = 0.0, WorstAngle = 0.0;
	for (int32 Index = 1; Index < Lines.Num(); ++Index)
	{
		FRow Row;
		Lines[Index].ParseIntoArray(Row.Cells, TEXT(","), false);
		if (Row.Cells.Num() < 67)
		{
			continue;
		}
		const int32 RowSequence = (int32)Row.Number();
		const int32 Preset = (int32)Row.Number();
		const float DeltaTime = (float)Row.Number();
		FArmIKBodyCalibration Person;
		Person.Height = (float)Row.Number();
		Person.ArmSpan = (float)Row.Number();
		Person.ShoulderWidth = (float)Row.Number();
		Person.UpperArmShare = (float)Row.Number();
		Person.LeftHandRotation = Person.RightHandRotation = FRotator::ZeroRotator;	// recorded in the T-pose frame
		if (RowSequence != Sequence)
		{
			Sequence = RowSequence;
			Solver = MakeUnique<FVRArmIKNative>();
			Solver->Settings = Preset == 1 ? FVRArmIKSettings::Paper() : Preset == 2 ? FVRArmIKSettings::Released() : FVRArmIKSettings();
			TestTrue(TEXT("the calibration is accepted"), Solver->CalibrateFromSaved(Person));
		}
		const FTransform Head = Row.Pose(), Left = Row.Pose(), Right = Row.Pose();
		Solver->UpdateInput(FTransform::Identity, Left, Right, Head, DeltaTime);
		FArmIKBodyData Body;
		Solver->PollArmIKTransforms(Body);

		const auto Compare = [&](const FTransform& Actual)
		{
			const FTransform Expected = Row.Pose();
			WorstPosition = FMath::Max(WorstPosition, FVector::Dist(Actual.GetLocation(), Expected.GetLocation()));
			WorstRotation = FMath::Max(WorstRotation, FMath::RadiansToDegrees(Actual.GetRotation().AngularDistance(Expected.GetRotation())));
		};
		const auto CompareAngle = [&](double Actual) { WorstAngle = FMath::Max(WorstAngle, FMath::Abs(FRotator::NormalizeAxis(Actual - Row.Number()))); };
		Compare(Body.Neck);
		for (const FArmIKArmData* Arm : { &Body.Left, &Body.Right })
		{
			Compare(Arm->Shoulder);
			Compare(Arm->Elbow);
			CompareAngle(Arm->Swivel);
			CompareAngle(Arm->ForearmTwist);
		}
		++Frames;
	}
	AddInfo(FString::Printf(TEXT("%d frames, worst joint %.5f cm, worst rotation %.5f deg, worst angle %.5f deg"), Frames, WorstPosition, WorstRotation, WorstAngle));
	TestTrue(TEXT("frames replayed"), Frames > 1000);
	TestTrue(TEXT("joints where the testbed puts them"), WorstPosition < 0.05);
	TestTrue(TEXT("joint rotations as in the testbed"), WorstRotation < 0.1);
	TestTrue(TEXT("swivel and twist as in the testbed"), WorstAngle < 0.1);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FVRArmIKCalibrates, "VRArmIK.CalibratesFromTPose", VRArmIKTest::Flags)

bool FVRArmIKCalibrates::RunTest(const FString& Parameters)
{
	// A player facing +Y with controllers tilted like a Valve Index's: a T-pose has to measure their size and how the
	// controllers sit in their hands, and poses after it have to bend the way arms do.
	using namespace VRArmIKTest;
	const FVector Forward(0, 1, 0), Right(-1, 0, 0), Up(0, 0, 1);
	const auto At = [&](double F, double R, double U) { return Forward * F + Right * R + FVector(0, 0, U); };
	const FTransform Head(FRotationMatrix::MakeFromXZ(Forward, Up).ToQuat(), At(8, 0, 172));
	const double Tilt = 42.0;
	const float Dt = 1.f / 90.f;

	FVRArmIKNative Solver;
	Solver.Settings.YawSmoothing = Solver.Settings.WristSmoothing = 0.f;
	Solver.UpdateInput(FTransform::Identity, Controller(At(0, -80, 142), -Right, Forward, Tilt), Controller(At(0, 80, 142), Right, Forward, Tilt), Head, Dt);
	Solver.CalibrateAtTPose();

	FArmIKBodyData Body;
	Solver.PollArmIKTransforms(Body);
	TestEqual(TEXT("arm span"), Body.Calibrated.ArmSpan, 160.f, 0.01f);
	TestEqual(TEXT("height"), Body.Calibrated.Height, 172.f, 0.01f);

	const auto Solve = [&](const FTransform& Left, const FTransform& RightHand) { Solver.UpdateInput(FTransform::Identity, Left, RightHand, Head, Dt); Solver.PollArmIKTransforms(Body); };
	const double Upper = Body.Calibrated.UpperArmLength(), Lower = Body.Calibrated.LowerArmLength();
	const auto CheckArms = [&](const TCHAR* Pose)
	{
		for (const FArmIKArmData* Arm : { &Body.Left, &Body.Right })
		{
			const TCHAR* Side = Arm == &Body.Left ? TEXT("left") : TEXT("right");
			TestEqual(FString::Printf(TEXT("%s: %s upper arm keeps its length"), Pose, Side), FVector::Dist(Arm->Shoulder.GetLocation(), Arm->Elbow.GetLocation()), Upper, 0.05);
			TestEqual(FString::Printf(TEXT("%s: %s forearm keeps its length"), Pose, Side), FVector::Dist(Arm->Elbow.GetLocation(), Arm->Hand.GetLocation()), Lower, 0.05);
		}
	};

	Solve(Controller(At(0, -80, 142), -Right, Forward, Tilt), Controller(At(0, 80, 142), Right, Forward, Tilt));
	TestTrue(TEXT("T-pose: the chest faces forward"), (Body.Neck.GetRotation().GetForwardVector() | Forward) > 0.999);
	CheckArms(TEXT("T-pose"));

	// Handshake grips in front of the body: thumbs up, elbows down and no further in than the hands
	Solve(Controller(At(40, -20, 120), Forward, Up, Tilt), Controller(At(40, 20, 120), Forward, Up, Tilt));
	CheckArms(TEXT("hands in front"));
	TestTrue(TEXT("hands in front: chest faces forward"), (Body.Neck.GetRotation().GetForwardVector() | Forward) > 0.999);
	const FVector RightElbow = Body.Right.Elbow.GetLocation(), LeftElbow = Body.Left.Elbow.GetLocation();
	AddInfo(FString::Printf(TEXT("hands in front: right elbow %.1f forward %.1f right %.1f up, swivel %.0f, twist %.0f"), RightElbow | Forward, RightElbow | Right, RightElbow.Z, Body.Right.Swivel, Body.Right.ForearmTwist));
	TestTrue(TEXT("hands in front: elbows below the shoulders"), RightElbow.Z < Body.Right.Shoulder.GetLocation().Z - 10.0 && LeftElbow.Z < Body.Left.Shoulder.GetLocation().Z - 10.0);
	TestTrue(TEXT("hands in front: elbows on their own sides"), (RightElbow | Right) > 12.0 && (LeftElbow | Right) < -12.0);
	TestTrue(TEXT("hands in front: both arms mirror"), FMath::Abs((RightElbow | Right) + (LeftElbow | Right)) < 0.1 && FMath::Abs(RightElbow.Z - LeftElbow.Z) < 0.1);
	TestTrue(TEXT("hands in front: thumbs up reads as a handshake"), FMath::Abs(Body.Right.ForearmTwist) < 35.f);
	const float Handshake = Body.Right.Swivel;

	// Palms down lifts the elbows, palms up tucks them in (equation 5)
	Solve(Controller(At(40, -20, 120), Forward, Right, Tilt), Controller(At(40, 20, 120), Forward, -Right, Tilt));
	TestTrue(TEXT("palms down lifts the elbow"), Body.Right.Swivel < Handshake - 10.f);
	TestTrue(TEXT("palms down reads as pronated"), Body.Right.ForearmTwist > 60.f && Body.Left.ForearmTwist > 60.f);
	Solve(Controller(At(40, -20, 120), Forward, -Right, Tilt), Controller(At(40, 20, 120), Forward, Right, Tilt));
	const double Tucked = FRotator::NormalizeAxis(Body.Right.Swivel - Handshake);
	TestTrue(FString::Printf(TEXT("palms up tucks the elbow (%.0f degrees)"), Tucked), Tucked > 5.0 && Tucked < 50.0);

	// Beyond reach the shoulder follows, so the forearm still ends at the hand
	Solve(Controller(At(120, -20, 140), Forward, Up, Tilt), Controller(At(120, 20, 140), Forward, Up, Tilt));
	CheckArms(TEXT("out of reach"));

	// Something that isn't a T-pose of a person doesn't replace the calibration
	Solve(FTransform(FVector(1, 1, 70)), FTransform(FVector(2, 1, 70)));
	Solver.CalibrateAtTPose();
	Solver.PollArmIKTransforms(Body);
	TestEqual(TEXT("an impossible calibration is ignored"), Body.Calibrated.ArmSpan, 160.f, 0.01f);
	return true;
}

#endif
