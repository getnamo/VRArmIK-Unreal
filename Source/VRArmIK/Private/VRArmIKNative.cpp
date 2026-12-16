// Copyright 2019-current Getnamo. All Rights Reserved.

// Section and equation numbers are those of Parger et al., VRST 2018. The interactive testbed this was worked out in
// (SpacerVR, Resources/VRArmIK/testbed/js/vrarmik.js) does the same steps in the same order, and Private/Tests replays
// poses recorded from it, so change both together.

#include "VRArmIKNative.h"
#include "Misc/App.h"

namespace
{
	double Clamp01(double X) { return FMath::Clamp(X, 0.0, 1.0); }
	FVector Flat(const FVector& V) { return FVector(V.X, V.Y, 0.0); }
	FVector Norm(const FVector& V, const FVector& Fallback = FVector::ZeroVector) { return V.GetSafeNormal(1e-12, Fallback); }

	/** V without its part along the unit vector N */
	FVector Reject(const FVector& V, const FVector& N) { return V - N * (V | N); }

	FQuat Turn(const FVector& Axis, double Degrees) { return FQuat(Axis, FMath::DegreesToRadians(Degrees)); }

	/** Share of the way to a new value after DeltaTime, for a smoothing time */
	double SmoothingAlpha(double DeltaTime, double Time) { return Time > 0.0 ? 1.0 - FMath::Exp(-DeltaTime / Time) : 1.0; }
}

void FVRArmIKNative::UpdateInput(const FTransform& InOrigin, const FTransform& InHandLeft, const FTransform& InHandRight, const FTransform& InHead, float DeltaTime)
{
	const double Dt = DeltaTime < 0.f ? FApp::GetDeltaTime() : DeltaTime;
	Body.Origin = InOrigin;
	Body.Head = InHead;
	Body.Left.Hand = InHandLeft;
	Body.Right.Hand = InHandRight;

	const FHand Left{ InHandLeft.GetLocation(), InHandLeft.GetRotation() * Body.Calibrated.LeftHandRotation.Quaternion() };
	const FHand Right{ InHandRight.GetLocation(), InHandRight.GetRotation() * Body.Calibrated.RightHandRotation.Quaternion() };

	const FNeck Neck = SolveNeck(InHead, Left, Right, Dt);
	Body.Neck = FTransform(Neck.Rotation, Neck.Position);
	SolveArm(Body.Left, Neck, Left, -1.0, LeftState, Dt);
	SolveArm(Body.Right, Neck, Right, 1.0, RightState, Dt);

	if (OnIKUpdated)
	{
		OnIKUpdated(Body);
	}
}

// 3.1: the neck hangs off the headset, the chest faces the hands
FVRArmIKNative::FNeck FVRArmIKNative::SolveNeck(const FTransform& Head, const FHand& Left, const FHand& Right, double DeltaTime)
{
	const FVector HeadPosition = Head.GetLocation();
	const FQuat HeadRotation = Head.GetRotation();
	const FVector Look = HeadRotation.GetForwardVector();
	const FVector LookFlat = FMath::Abs(Look.Z) < 0.9 ? Look : HeadRotation.GetUpVector() * -FMath::Sign(Look.Z);
	const FVector HeadForward = Norm(Flat(LookFlat), FVector::ForwardVector);
	const double HeadYaw = FMath::RadiansToDegrees(FMath::Atan2(HeadForward.Y, HeadForward.X));

	// yaw: the sum of the normalized directions from the head to the hands
	const auto Toward = [&](const FHand& Hand)
	{
		const FVector Direction = Flat(Hand.Position - HeadPosition);
		return Direction / FMath::Max(Direction.Size(), FMath::Max(1e-3, (double)Settings.NearHandDistance));
	};
	const FVector Sum = Toward(Left) + Toward(Right);
	double FromHead = Sum.Size() > 1e-3 ? FRotator::NormalizeAxis(FMath::RadiansToDegrees(FMath::Atan2(Sum.Y, Sum.X)) - HeadYaw) : 0.0;

	// It points out of the back when both hands are behind it. Near the side that is ambiguous: keep the last facing.
	bool bFlip = FMath::Abs(FromHead) > 90.0;
	if (ChestYaw.IsSet() && FMath::Abs(FMath::Abs(FromHead) - 90.0) < Settings.YawFlipMargin)
	{
		bFlip = FMath::Abs(FRotator::NormalizeAxis(HeadYaw + FromHead - ChestYaw.GetValue())) > 90.0;
	}
	if (bFlip)
	{
		FromHead = FRotator::NormalizeAxis(FromHead + 180.0);
	}
	// Arms spread wide (a T-pose) leave no direction in the sum, so the head's takes over
	FromHead *= Clamp01(Sum.Size() / FMath::Max(1e-3f, Settings.MinHandDirection));

	double Yaw = HeadYaw + FMath::Clamp(FromHead, -(double)Settings.MaxHeadYaw, (double)Settings.MaxHeadYaw);
	if (ChestYaw.IsSet())
	{
		Yaw = ChestYaw.GetValue() + FRotator::NormalizeAxis(Yaw - ChestYaw.GetValue()) * SmoothingAlpha(DeltaTime, Settings.YawSmoothing);
	}
	Yaw = FRotator::NormalizeAxis(Yaw);
	ChestYaw = Yaw;

	// pitch, equation 2: crouching leans the chest forward, more so when looking down
	const double LookDown = -FMath::RadiansToDegrees(FMath::Asin(FMath::Clamp(Look.Z, -1.0, 1.0)));
	const double Height = FMath::Max(1.f, Body.Calibrated.Height);
	const double Crouch = (Height - HeadPosition.Z) / Height;
	const double Pitch = FMath::Clamp(Crouch * (Settings.NeckPitchScale + Settings.NeckPitchHeadWeight * LookDown), 0.0, (double)Settings.MaxNeckPitch);

	return { HeadPosition + HeadRotation * Settings.HeadToNeck, Turn(FVector::UpVector, Yaw) * Turn(FVector::RightVector, Pitch) };
}

// 3.2: once the hand is far enough the shoulder turns forward and up after it, equation 3
FVector FVRArmIKNative::SolveShoulder(const FNeck& Neck, const FVector& Hand, double Side) const
{
	const double ArmLength = Body.Calibrated.ArmLength();
	const FVector Neutral(0.0, Side * Body.Calibrated.ShoulderWidth * 0.5, 0.0);
	const FVector ToHand = Neck.Rotation.UnrotateVector(Hand - (Neck.Position + Neck.Rotation * Neutral)) / ArmLength;
	const double Yaw = FMath::Clamp(Settings.ShoulderScale * (ToHand.X - Settings.ShoulderThreshold), 0.0, (double)Settings.MaxShoulderAngle);
	const double Roll = FMath::Clamp(Settings.ShoulderScale * (ToHand.Z - Settings.ShoulderThreshold), 0.0, (double)Settings.MaxShoulderAngle);

	const FQuat Rotation = Turn(FVector::UpVector, -Side * Yaw) * Turn(FVector::ForwardVector, Side * Roll);
	FVector Position = Neck.Position + Neck.Rotation * (Rotation * Neutral);
	const FVector Reach = Hand - Position;
	const double Stretch = Reach.Size() - ArmLength;
	if (Settings.bReachWithShoulder && Stretch > 0.0)
	{
		Position += Norm(Reach) * Stretch;
	}
	return Position;
}

// Equation 4. The hand is in the shoulder's frame in arm lengths, as [forward, inward, up]
double FVRArmIKNative::SwivelFromHand(const FVector& Hand) const
{
	if (Settings.SwivelModel == EVRArmIKSwivelModel::ReleasedCode)
	{
		const double Swivel = 135.0 - 60.0 * Hand.Z - 50.0 * FMath::Max(Hand.Y + 0.1, 0.0)
			+ (Hand.Z > 0.0 ? 260.0 : 100.0) * Hand.Z * FMath::Max(0.6 - Hand.X, 0.0);
		return Swivel < 23.0 ? 13.0 + 10.0 * (1.0 - FMath::Loge(1.0 + 23.0 - Swivel) * 3.0) : Swivel;
	}
	double Swivel = Settings.SwivelOffset;
	for (int32 Axis = 0; Axis < 3; ++Axis)
	{
		Swivel += FMath::Max(0.0, Hand[Axis] * Settings.SwivelWeights[Axis] + Settings.SwivelBiases[Axis]);
	}
	return FMath::Clamp(Swivel, (double)Settings.MinSwivel, (double)Settings.MaxSwivel);
}

// The circle the elbow can be on (figure 5)
FVRArmIKNative::FSwivelFrame FVRArmIKNative::MakeSwivelFrame(const FVector& Shoulder, const FVector& Hand, double Side, const FVector& Up, const FVector& Forward)
{
	FSwivelFrame Frame;
	Frame.Axis = Norm(Hand - Shoulder, -Up);
	Frame.Top = Norm(Reject(Up, Frame.Axis), Norm(Reject(Forward, Frame.Axis)));
	Frame.Out = (Frame.Top ^ Frame.Axis) * Side;
	return Frame;
}

FVector FVRArmIKNative::SwivelDirection(const FSwivelFrame& Frame, double Swivel)
{
	const double Radians = FMath::DegreesToRadians(Swivel);
	return Frame.Top * FMath::Cos(Radians) + Frame.Out * FMath::Sin(Radians);
}

double FVRArmIKNative::SwivelAngle(const FSwivelFrame& Frame, const FVector& Direction)
{
	return FMath::RadiansToDegrees(FMath::Atan2(Direction | Frame.Out, Direction | Frame.Top));
}

// The cosine rule gives how far along the arm and how far out the elbow is
FVector FVRArmIKNative::PlaceElbow(const FVector& Shoulder, const FVector& Hand, const FVector& Direction) const
{
	const double Upper = Body.Calibrated.UpperArmLength();
	const double Lower = Body.Calibrated.LowerArmLength();
	const FVector ToHand = Hand - Shoulder;
	const double Length = FMath::Clamp(ToHand.Size(), FMath::Abs(Upper - Lower) + 1e-3, Upper + Lower);
	const double Along = (Length * Length + Upper * Upper - Lower * Lower) / (2.0 * Length);
	return Shoulder + Norm(ToHand, FVector::DownVector) * Along + Direction * FMath::Sqrt(FMath::Max(0.0, Upper * Upper - Along * Along));
}

// T-pose relative rotation of a bone that points along Along and bends around Hinge
FQuat FVRArmIKNative::BoneRotation(const FVector& Along, const FVector& Hinge, double Side)
{
	const FVector Y = Along * Side;
	return FMatrix(Y ^ Hinge, Y, Hinge, FVector::ZeroVector).ToQuat();
}

// 3.3: the elbow's swivel angle in three steps, then the joints
void FVRArmIKNative::SolveArm(FArmIKArmData& Arm, const FNeck& Neck, const FHand& Hand, double Side, FArmState& State, double DeltaTime) const
{
	const FVector Shoulder = SolveShoulder(Neck, Hand.Position, Side);
	const double ArmLength = Body.Calibrated.ArmLength();
	const FSwivelFrame Frame = MakeSwivelFrame(Shoulder, Hand.Position, Side, Neck.Rotation.GetUpVector(), Neck.Rotation.GetForwardVector());
	const FVector Local = Neck.Rotation.UnrotateVector(Hand.Position - Shoulder);

	// step 1: from where the hand is
	double Swivel = SwivelFromHand(FVector(Local.X, -Side * Local.Y, Local.Z) / ArmLength);

	// step 2: near the shoulder's vertical axis a small hand movement would spin the arm, and behind the shoulder the
	// model doesn't hold, so blend to a fixed direction there
	if (Settings.bFixedElbowNearAxis)
	{
		const double Weight = FMath::Max(Clamp01(1.0 - FVector2D(Local.X, Local.Y).Size() / FMath::Max(1e-3f, Settings.AxisBlendDistance)),
			Clamp01(1.0 - Local.X / FMath::Max(1e-3f, Settings.BehindBlendDistance)));
		const FVector Fixed = Neck.Rotation * FVector(Settings.FixedElbow.X, Side * Settings.FixedElbow.Y, Settings.FixedElbow.Z);
		Swivel = SwivelAngle(Frame, FMath::Lerp(SwivelDirection(Frame, Swivel), Fixed, Weight));
	}

	const auto ForearmRotation = [&](const FVector& Elbow, const FVector& Direction)
	{
		return BoneRotation(Norm(Hand.Position - Elbow, Frame.Axis), (Frame.Axis ^ Direction) * Side, Side);
	};

	// step 3: turn the elbow to relieve the wrist, equation 5
	if (Settings.bWristCorrection)
	{
		const FVector Direction = SwivelDirection(Frame, Swivel);
		const FQuat InForearm = ForearmRotation(PlaceElbow(Shoulder, Hand.Position, Direction), Direction).Inverse() * Hand.Rotation;
		const double Pronation = FRotator::NormalizeAxis(2.0 * FMath::RadiansToDegrees(FMath::Atan2(InForearm.Y, InForearm.W)));
		const FVector Fingers = InForearm * FVector::RightVector;
		const double Bend = Side * FMath::RadiansToDegrees(FMath::Atan2(Fingers.Z, FVector2D(Fingers.X, Fingers.Y).Size()));

		double Correction = 0.0;
		Correction -= Settings.PronationScale * FMath::Square(FMath::Max(0.0, Pronation - Settings.PronationThreshold));
		Correction += Settings.SupinationScale * FMath::Square(FMath::Max(0.0, -Pronation - Settings.SupinationThreshold));
		Correction *= Clamp01((180.0 - FMath::Abs(Pronation)) / 30.0);	// no jump where the twist wraps around
		const double Over = FMath::Max(0.0, FMath::Abs(Bend) - Settings.WristBendThreshold);
		Correction -= FMath::Sign(Bend) * Settings.WristBendScale * Over * Over * Clamp01((180.0 - FMath::Abs(Bend)) / 30.0);
		Correction = FMath::Clamp(Correction, -(double)Settings.MaxWristCorrection, (double)Settings.MaxWristCorrection);

		if (State.WristCorrection.IsSet())
		{
			Correction = FMath::Lerp(State.WristCorrection.GetValue(), Correction, SmoothingAlpha(DeltaTime, Settings.WristSmoothing));
		}
		State.WristCorrection = Correction;
		Swivel += Correction;
		Arm.ForearmTwist = Pronation;
	}

	const FVector Direction = SwivelDirection(Frame, Swivel);
	const FVector Elbow = PlaceElbow(Shoulder, Hand.Position, Direction);
	const FVector Hinge = (Frame.Axis ^ Direction) * Side;
	Arm.Shoulder = FTransform(BoneRotation(Norm(Elbow - Shoulder, Frame.Axis), Hinge, Side), Shoulder);
	Arm.Elbow = FTransform(ForearmRotation(Elbow, Direction), Elbow);
	Arm.Swivel = FRotator::NormalizeAxis(Swivel);
}

void FVRArmIKNative::PollArmIKTransforms(FArmIKBodyData& OutTransforms) const
{
	OutTransforms = Body;
}

void FVRArmIKNative::CalibrateAtTPose()
{
	const FArmIKBodyCalibration Previous = Body.Calibrated;
	Body.Calibrate();
	if (!Body.Calibrated.IsPlausible())
	{
		Body.Calibrated = Previous;
	}
	ResetSmoothing();
}

bool FVRArmIKNative::CalibrateFromSaved(const FArmIKBodyCalibration& SavedData)
{
	if (!SavedData.IsPlausible())
	{
		return false;
	}
	Body.Calibrated = SavedData;
	ResetSmoothing();
	return true;
}

void FVRArmIKNative::ResetSmoothing()
{
	ChestYaw.Reset();
	LeftState = FArmState();
	RightState = FArmState();
}
