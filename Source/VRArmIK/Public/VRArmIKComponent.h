// Copyright 2019-current Getnamo. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "VRArmIKData.h"
#include "VRArmIKNative.h"
#include "Components/ActorComponent.h"
#include "VRArmIKComponent.generated.h"

DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FVRArmIKBodySignature, const FArmIKBodyData&, BodyData);

/**
 * Estimates shoulders and elbows from a headset and two hands. Call UpdateInput every frame with their transforms relative
 * to the tracking origin; OnIKUpdated has the joints, relative to it as well.
 */
UCLASS( ClassGroup=(Custom), meta=(BlueprintSpawnableComponent) )
class VRARMIK_API UVRArmIKComponent : public UActorComponent
{
	GENERATED_UCLASS_BODY()

public:

	UPROPERTY(BlueprintAssignable, Category="VRArmIK Component Events")
	FVRArmIKBodySignature OnIKUpdated;

	/** The solver's constants. Changes apply from the next update */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "VRArmIK")
	FVRArmIKSettings Settings;

	/** Calibration file in the project's Saved folder, loaded on begin play and written by CalibrateAtTPose */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "VRArmIK Component Events")
	FString DefaultsJsonFile;

	/** Hands and head are relative to the tracking origin, for example a motion controller's and the camera's relative transform */
	UFUNCTION(BlueprintCallable, Category="VRArmIK Functions")
	void UpdateInput(const FTransform& InOrigin, const FTransform& InHandLeft, const FTransform& InHandRight, const FTransform& InHead);

	/** Measures the player from the last input and saves it. They have to stand straight, arms out to the sides, palms down */
	UFUNCTION(BlueprintCallable, Category = "VRArmIK Functions")
	void CalibrateAtTPose();

	UFUNCTION(BlueprintCallable, Category = "VRArmIK Functions")
	void PollLatestData(FArmIKBodyData& OutBodyData);

	/** Uses a player's size directly instead of a T-pose. False if it can't be a person's */
	UFUNCTION(BlueprintCallable, Category = "VRArmIK Functions")
	bool SetCalibration(const FArmIKBodyCalibration& Calibration);

	/** The paper's constants as printed, to compare with the refitted defaults */
	UFUNCTION(BlueprintPure, Category = "VRArmIK Functions")
	static FVRArmIKSettings PaperSettings() { return FVRArmIKSettings::Paper(); }

	/** The elbow function of the authors' released Unity code */
	UFUNCTION(BlueprintPure, Category = "VRArmIK Functions")
	static FVRArmIKSettings ReleasedSettings() { return FVRArmIKSettings::Released(); }

protected:
	virtual void BeginPlay() override;

	FString CalibrationPath() const;

	TSharedPtr<FVRArmIKNative> VRArmIK;
};
