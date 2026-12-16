// Copyright 2019-current Getnamo. All Rights Reserved.

#include "VRArmIKData.h"

//FVRArmIKSettings
FVRArmIKSettings FVRArmIKSettings::Paper()
{
	FVRArmIKSettings Settings;
	Settings.SwivelOffset = 15.f;
	Settings.SwivelWeights = FVector(260.f, -50.f, -60.f);
	Settings.SwivelBiases = FVector(65.f, 30.f, 120.f);
	Settings.FixedElbow = FVector(-0.886f, 0.133f, -0.443f);
	Settings.AxisBlendDistance = 50.f;
	Settings.BehindBlendDistance = 10.f;
	Settings.PronationThreshold = 0.f;
	Settings.PronationScale = 1.f / 600.f;
	Settings.SupinationThreshold = 90.f;
	Settings.SupinationScale = 1.f / 300.f;
	return Settings;
}

FVRArmIKSettings FVRArmIKSettings::Released()
{
	FVRArmIKSettings Settings = Paper();
	Settings.SwivelModel = EVRArmIKSwivelModel::ReleasedCode;
	return Settings;
}

//FArmIKBodyCalibration
FArmIKBodyCalibration::FArmIKBodyCalibration()
{
	// Held with the arm out to the side and the palm down, a controller points along the arm with its Z to the front
	RightHandRotation = FRotationMatrix::MakeFromXY(FVector::UpVector, FVector::ForwardVector).Rotator();
	LeftHandRotation = FRotationMatrix::MakeFromXY(FVector::UpVector, FVector::BackwardVector).Rotator();
}

bool FArmIKBodyCalibration::IsPlausible() const
{
	return ArmSpan > 80.f && ArmSpan < 260.f && Height > 70.f && Height < 230.f
		&& ShoulderWidth > 10.f && ShoulderWidth < 80.f && UpperArmShare > 0.2f && UpperArmShare < 0.8f;
}

//FArmIKBodyData
void FArmIKBodyData::Calibrate()
{
	const FVector Across = Right.Hand.GetLocation() - Left.Hand.GetLocation();
	Calibrated.ArmSpan = Across.Size();
	Calibrated.Height = Head.GetLocation().Z;

	const FVector BodyRight = FVector(Across.X, Across.Y, 0.0).GetSafeNormal();
	if (!BodyRight.IsNearlyZero())
	{
		const FQuat Body = FRotationMatrix::MakeFromYZ(BodyRight, FVector::UpVector).ToQuat();
		Calibrated.LeftHandRotation = (Left.Hand.GetRotation().Inverse() * Body).Rotator();
		Calibrated.RightHandRotation = (Right.Hand.GetRotation().Inverse() * Body).Rotator();
	}
}
