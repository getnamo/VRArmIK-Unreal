// Copyright 2019-current Getnamo. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "VRArmIKData.h"

/**
 * The solver: from the headset and both hands to the neck, shoulders and elbows, after "Human Upper-Body Inverse
 * Kinematics for Increased Embodiment in Consumer-Grade Virtual Reality" (Parger et al., VRST 2018).
 *
 * Plain C++ without engine objects, so it runs anywhere; UVRArmIKComponent wraps it. It works in the space its inputs are
 * in: Z up, cm, floor at zero. Only the chest's yaw and the wrist correction are smoothed between frames.
 */
class VRARMIK_API FVRArmIKNative
{
public:
	FVRArmIKSettings Settings;

	/**
	 * Solves one frame. InHandLeft, InHandRight and InHead are relative to the tracking origin, and so are the results.
	 * DeltaTime below zero uses the application's.
	 */
	void UpdateInput(const FTransform& InOrigin, const FTransform& InHandLeft, const FTransform& InHandRight, const FTransform& InHead, float DeltaTime = -1.f);

	/** Called with the results at the end of every UpdateInput */
	TFunction<void(const FArmIKBodyData&)> OnIKUpdated;

	void PollArmIKTransforms(FArmIKBodyData& OutTransforms) const;

	/** Measures the player from the last input, which has to be a T-pose with palms down */
	void CalibrateAtTPose();

	/** Uses a saved calibration. Returns false, and keeps the current one, if it can't be a person's */
	bool CalibrateFromSaved(const FArmIKBodyCalibration& SavedData);

	/** Forgets the smoothing, for example after a teleport */
	void ResetSmoothing();

private:
	struct FNeck { FVector Position; FQuat Rotation; };
	struct FHand { FVector Position; FQuat Rotation; };
	struct FSwivelFrame { FVector Axis, Top, Out; };
	struct FArmState { TOptional<double> WristCorrection; };

	FNeck SolveNeck(const FTransform& Head, const FHand& Left, const FHand& Right, double DeltaTime);
	FVector SolveShoulder(const FNeck& Neck, const FVector& Hand, double Side) const;
	void SolveArm(FArmIKArmData& Arm, const FNeck& Neck, const FHand& Hand, double Side, FArmState& State, double DeltaTime) const;

	double SwivelFromHand(const FVector& HandInArmLengths) const;
	FVector PlaceElbow(const FVector& Shoulder, const FVector& Hand, const FVector& Direction) const;

	static FSwivelFrame MakeSwivelFrame(const FVector& Shoulder, const FVector& Hand, double Side, const FVector& Up, const FVector& Forward);
	static FVector SwivelDirection(const FSwivelFrame& Frame, double Swivel);
	static double SwivelAngle(const FSwivelFrame& Frame, const FVector& Direction);
	static FQuat BoneRotation(const FVector& Along, const FVector& Hinge, double Side);

	FArmIKBodyData Body;
	TOptional<double> ChestYaw;
	FArmState LeftState;
	FArmState RightState;
};
