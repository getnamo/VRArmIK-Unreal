// Copyright 2019-current Getnamo. All Rights Reserved.

#include "VRArmIKComponent.h"
#include "SIOJConvert.h"
#include "Misc/Paths.h"

UVRArmIKComponent::UVRArmIKComponent(const FObjectInitializer &init) : UActorComponent(init)
{
	PrimaryComponentTick.bCanEverTick = false;	// driven by UpdateInput
	VRArmIK = MakeShareable(new FVRArmIKNative());
	DefaultsJsonFile = TEXT("VRArmIKCalibration.json");
}

void UVRArmIKComponent::BeginPlay()
{
	Super::BeginPlay();
	VRArmIK->OnIKUpdated = [this](const FArmIKBodyData& Data)
	{
		OnIKUpdated.Broadcast(Data);
	};

	FArmIKBodyCalibration Saved;
	if (FPaths::FileExists(CalibrationPath()) && USIOJConvert::JsonFileToUStruct(CalibrationPath(), FArmIKBodyCalibration::StaticStruct(), &Saved))
	{
		VRArmIK->CalibrateFromSaved(Saved);
	}
}

void UVRArmIKComponent::UpdateInput(const FTransform& InOrigin, const FTransform& InHandLeft, const FTransform& InHandRight, const FTransform& InHead)
{
	VRArmIK->Settings = Settings;
	VRArmIK->UpdateInput(InOrigin, InHandLeft, InHandRight, InHead);
}

void UVRArmIKComponent::CalibrateAtTPose()
{
	VRArmIK->CalibrateAtTPose();

	FArmIKBodyData Calibrated;
	VRArmIK->PollArmIKTransforms(Calibrated);
	USIOJConvert::ToJsonFile(CalibrationPath(), FArmIKBodyCalibration::StaticStruct(), &Calibrated.Calibrated);
}

void UVRArmIKComponent::PollLatestData(FArmIKBodyData& OutBodyData)
{
	VRArmIK->PollArmIKTransforms(OutBodyData);
}

bool UVRArmIKComponent::SetCalibration(const FArmIKBodyCalibration& Calibration)
{
	return VRArmIK->CalibrateFromSaved(Calibration);
}

FString UVRArmIKComponent::CalibrationPath() const
{
	return FPaths::ProjectSavedDir() + DefaultsJsonFile;
}
