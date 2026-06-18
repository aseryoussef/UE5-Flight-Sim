// Fill out your copyright notice in the Description page of Project Settings.

#pragma once


#include "CoreMinimal.h"
#include "GameFramework/Pawn.h"
#include "Components/BoxComponent.h"
#include "F16Code.generated.h"


UCLASS()
class MYPROJECT2_API AF16Code : public APawn
{
	GENERATED_BODY()

public:
	// Sets default values for this pawn's properties
	AF16Code();

protected:
	// Called when the game starts or when spawned
	virtual void BeginPlay() override;

	UPROPERTY(VisibleAnywhere, Category = "Components")
	UBoxComponent* PhysicsBody;

	UPROPERTY()
	FVector LastVelocity;

	UPROPERTY(EditAnywhere, Category = "Flight")
	float MaxThrust = 120000.0f;

	UPROPERTY(EditAnywhere, Category = "Flight")
	float Throttle = 0.0f;

	UPROPERTY(EditAnywhere, Category = "Flight")
	float DragCoefficient = 0.02f;

	UPROPERTY(EditAnywhere, Category = "Flight")
	float LiftCoefficient = 0.0025f;

	UPROPERTY(EditAnywhere, Category = "Flight")
	float MaxAoA = 15.0f;

	UPROPERTY(EditAnywhere, Category = "Flight")
	float PitchTorqueCoefficient = 300000.0f;

	float PitchInput;

	UPROPERTY(EditAnywhere, Category = "Flight")
	float RollTorqueCoefficient = 20000.0f;

	float RollInput = 0.0f;

	UPROPERTY(EditAnywhere, Category = "Flight")
	float YawTorqueCoefficient = 10000.0f;

	float YawInput = 0.0f;

	UPROPERTY(EditAnywhere, Category = "Flight|Damping")
	
	float PitchDampingBase = 2000.0f;

	UPROPERTY(EditAnywhere, Category = "Flight|Damping")

	float RollDampingBase = 1200.0f;

	UPROPERTY(EditAnywhere, Category = "Flight|Damping")

	float YawDampingBase  = 800.0f;
	UPROPERTY(EditAnywhere, Category = "Flight|Damping")

	float PitchDampingAero = 5.0f;

	UPROPERTY(EditAnywhere, Category = "Flight|Damping")

	float RollDampingAero = 3.0f;

	UPROPERTY(EditAnywhere, Category = "Flight|Damping")
	float YawDampingAero = 2.0f;

	UPROPERTY(EditAnywhere, Category = "Testing")
	float TempCoefficient = 0.001f;


	void ThrottleAxis(float Value);
	void PitchAxis(float Value);
	void RollAxis(float Value);
	void YawAxis(float Value);

public:	
	// Called every frame
	virtual void Tick(float DeltaTime) override;

	// Called to bind functionality to input
	virtual void SetupPlayerInputComponent(class UInputComponent* PlayerInputComponent) override;

};
