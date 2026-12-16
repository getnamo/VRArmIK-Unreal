// Copyright 2019-current Getnamo. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "VRArmIKData.generated.h"

/** Which function turns the hand's position into the elbow's swivel angle. */
UENUM(BlueprintType)
enum class EVRArmIKSwivelModel : uint8
{
	/** Equation 4 of the paper */
	Equation4,
	/** The function in the authors' Unity code (github.com/dabeschte/VRArmIK), which differs from the paper */
	ReleasedCode,
};

/**
 * Constants of "Human Upper-Body Inverse Kinematics for Increased Embodiment in Consumer-Grade Virtual Reality"
 * (Parger et al., VRST 2018), in cm, degrees and seconds. Vectors are [forward, inward, up] or [forward, outward, up],
 * so one set serves both arms.
 *
 * Equation 4 as printed sits at its 175 degree clamp for nearly every pose in front of the body. The elbow defaults here
 * are refitted the way the paper describes, by error minimization on arm poses; Paper() has the printed ones.
 */
USTRUCT(BlueprintType)
struct VRARMIK_API FVRArmIKSettings
{
	GENERATED_USTRUCT_BODY()

	/** From the headset to the middle of the shoulders, in the headset's frame */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Neck")
	FVector HeadToNeck = FVector(-13.f, 0.f, -20.f);

	/** Lean of the chest when crouching, and how much looking down adds to it (equation 2) */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Neck")
	float NeckPitchScale = 135.3f;

	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Neck")
	float NeckPitchHeadWeight = 0.333f;

	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Neck")
	float MaxNeckPitch = 90.f;

	/** How far the head can turn from the chest */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Neck")
	float MaxHeadYaw = 90.f;

	/** Not in the paper: within this many degrees of sideways, the chest keeps the way it faced instead of flipping over */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Neck")
	float YawFlipMargin = 45.f;

	/** Not in the paper: below this, the hands say too little about where the chest faces and the head takes over (a T-pose) */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Neck")
	float MinHandDirection = 0.3f;

	/** Not in the paper: hands closer to the head's vertical axis than this count less toward the chest's direction */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Neck")
	float NearHandDistance = 5.f;

	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Neck")
	float YawSmoothing = 0.05f;

	/** Shoulders turn forward and up by this many degrees per arm length, past the threshold (equation 3) */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Shoulders")
	float ShoulderScale = 30.f;

	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Shoulders")
	float ShoulderThreshold = 0.5f;

	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Shoulders")
	float MaxShoulderAngle = 33.f;

	/** A hand further away than the arm is long pulls the shoulder along, so the arm always reaches it */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Shoulders")
	bool bReachWithShoulder = true;

	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Elbow")
	EVRArmIKSwivelModel SwivelModel = EVRArmIKSwivelModel::Equation4;

	/** Equation 4: swivel = offset + sum of max(0, hand * weight + bias). 0 points the elbow up, 90 outward, 180 down */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Elbow")
	float SwivelOffset = 63.f;

	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Elbow")
	FVector SwivelWeights = FVector(-50.f, 0.f, -22.f);

	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Elbow")
	FVector SwivelBiases = FVector(34.f, 0.f, 74.f);

	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Elbow")
	float MinSwivel = 13.f;

	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Elbow")
	float MaxSwivel = 175.f;

	/** Blend to a fixed elbow direction when the hand is near the shoulder's vertical axis or behind it */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Elbow")
	bool bFixedElbowNearAxis = true;

	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Elbow")
	FVector FixedElbow = FVector(-0.64f, 0.68f, -0.35f);

	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Elbow")
	float AxisBlendDistance = 32.f;

	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Elbow")
	float BehindBlendDistance = 42.f;

	/** Turn the elbow to relieve a wrist that is twisted or bent too far (equation 5) */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Wrist")
	bool bWristCorrection = true;

	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Wrist")
	float WristBendThreshold = 45.f;

	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Wrist")
	float WristBendScale = 1.f / 135.f;

	/** Palm turned down from the handshake position: where the elbow starts lifting, and how strongly */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Wrist")
	float PronationThreshold = -36.f;

	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Wrist")
	float PronationScale = 1.f / 280.f;

	/** Palm turned up from the handshake position: where the elbow starts tucking in, and how strongly */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Wrist")
	float SupinationThreshold = 10.f;

	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Wrist")
	float SupinationScale = 1.f / 300.f;

	/** Not in the paper: the most the wrist can turn the elbow */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Wrist")
	float MaxWristCorrection = 60.f;

	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Wrist")
	float WristSmoothing = 0.08f;

	/** The elbow constants as the paper prints them */
	static FVRArmIKSettings Paper();

	/** The authors' released elbow function with the paper's corrections */
	static FVRArmIKSettings Released();
};

USTRUCT(BlueprintType)
struct VRARMIK_API FArmIKArmData
{
	GENERATED_USTRUCT_BODY()

	/** Input: the tracked hand or controller, relative to the tracking origin */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "FArmIKTransforms")
	FTransform Hand;

	/**
	 * Results, relative to the tracking origin. Rotations are relative to a T-pose with palms down, where every joint has
	 * the body's rotation (X forward, Z up): to drive a bone, use Rotation * (that bone's rotation in the T-pose).
	 */
	UPROPERTY(BlueprintReadOnly, Category = "FArmIKTransforms")
	FTransform Elbow;

	UPROPERTY(BlueprintReadOnly, Category = "FArmIKTransforms")
	FTransform Shoulder;

	/** Where the elbow is on its circle around the line from shoulder to hand: 0 up, 90 outward, 180 down */
	UPROPERTY(BlueprintReadOnly, Category = "FArmIKTransforms")
	float Swivel = 0.f;

	/** Twist of the hand in the forearm: 0 is a handshake, positive turns the palm down. Share it over the twist bones */
	UPROPERTY(BlueprintReadOnly, Category = "FArmIKTransforms")
	float ForearmTwist = 0.f;
};

/** The player's size, and how the tracked hands sit in the T-pose frame (Y along the arm to the right, X thumb side, Z back of the hand) */
USTRUCT(BlueprintType)
struct VRARMIK_API FArmIKBodyCalibration
{
	GENERATED_USTRUCT_BODY()

	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "FArmIKBodyData")
	float ShoulderWidth = 31.f;

	/** Hand to hand in the T-pose */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "FArmIKBodyData")
	float ArmSpan = 139.f;

	/** Headset above the floor, standing */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "FArmIKBodyData")
	float Height = 170.f;

	/** The upper arm's share of the arm. The paper uses half */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "FArmIKBodyData")
	float UpperArmShare = 0.5f;

	/** From the tracked hand's rotation to the T-pose frame. Defaults fit a motion controller that points along X with Z to the thumb; calibrating measures it */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "FArmIKBodyData")
	FRotator LeftHandRotation;

	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "FArmIKBodyData")
	FRotator RightHandRotation;

	FArmIKBodyCalibration();

	/** Shoulder to hand when stretched (equation 1) */
	double ArmLength() const { return FMath::Max(10.0, 0.5 * ((double)ArmSpan - ShoulderWidth)); }
	double UpperArmLength() const { return ArmLength() * UpperArmShare; }
	double LowerArmLength() const { return ArmLength() * (1.0 - UpperArmShare); }

	/** A saved file can be empty or from a calibration with the controllers lying on a table */
	bool IsPlausible() const;
};

USTRUCT(BlueprintType)
struct VRARMIK_API FArmIKBodyData
{
	GENERATED_USTRUCT_BODY()

	/** The tracking origin in the world. Everything below is relative to it */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "FArmIKBodyData")
	FTransform Origin;

	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "FArmIKBodyData")
	FTransform Head;

	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "FArmIKBodyData")
	FArmIKArmData Left;

	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "FArmIKBodyData")
	FArmIKArmData Right;

	UPROPERTY(BlueprintReadOnly, Category = "FArmIKBodyData")
	FArmIKBodyCalibration Calibrated;

	/** Result: the middle of the shoulders, facing where the chest does */
	UPROPERTY(BlueprintReadOnly, Category = "FArmIKBodyData")
	FTransform Neck;

	/** Measures the player from the current head and hands. Only call it in a T-pose: standing straight, arms out, palms down */
	void Calibrate();
};
