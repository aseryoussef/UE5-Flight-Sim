// Fill out your copyright notice in the Description page of Project Settings.



#include "F16Code.h"
#include "Components/BoxComponent.h"
#include "Components/InputComponent.h"

struct CoeffPoint
{
	float AoADeg;
	float Value;
};

static const CoeffPoint LiftTable[] =
{
	{ -15.0f, -0.80f },
	{ -10.0f, -0.60f },
	{  -5.0f, -0.30f },
	{   0.0f,  0.20f },   // F-16 has positive Cl at 0° (cambered wing)
	{   5.0f,  0.70f },
	{   8.0f,  1.00f },
	{  10.0f,  1.15f },
	{  12.0f,  1.30f },
	{  14.0f,  1.45f },
	{  16.0f,  1.35f },   // Stall - drops but not to 0.09!
	{  18.0f,  1.10f },   // Post-stall
	{  20.0f,  0.25f },
	{  25.0f,  0.001f }
};

static const CoeffPoint DragTable[] =
{
	{ -20.0f, 0.18f },   // deep negative stall
	{ -15.0f, 0.10f },
	{ -10.0f, 0.05f },
	{  -5.0f, 0.028f },
	{   0.0f, 0.020f },  // clean cruise
	{   5.0f, 0.025f },
	{   8.0f, 0.032f },
	{  10.0f, 0.045f },
	{  12.0f, 0.060f },
	{  14.0f, 0.085f }, // pre-stall
	{  15.0f, 0.110f },
	{  16.0f, 0.160f }, // stall onset
	{  18.0f, 0.240f },
	{  20.0f, 0.500f }  // deep stall / airbrake-like
};

static const CoeffPoint SideslipTable[] =
{
	{ -20.0f, +0.060f },
	{ -15.0f, +0.045f },
	{ -10.0f, +0.030f },
	{  -5.0f, +0.015f },
	{   0.0f,  0.000f },
	{   5.0f, -0.015f },
	{  10.0f, -0.030f },
	{  15.0f, -0.045f },
	{  20.0f, -0.060f }
};

static const CoeffPoint PitchMomentTable[] =
{
	{ -20.0f,  0.25f },  // strong nose-up when inverted stall
	{ -10.0f,  0.10f },
	{   0.0f,  0.00f },  // trimmed
	{   5.0f, -0.05f },
	{  10.0f, -0.15f },
	{  14.0f, -0.35f }, // stall onset
	{  18.0f, -0.70f }, // deep stall
	{  20.0f, -1.00f }  // brutal nose-down
};

static const CoeffPoint RollMomentTable[] =
{
	{ -20.0f,  0.080f },
	{ -15.0f,  0.060f },
	{ -10.0f,  0.040f },
	{  -5.0f,  0.020f },
	{   0.0f,  0.000f },  // no slip
	{   5.0f, -0.020f },
	{  10.0f, -0.040f },
	{  15.0f, -0.060f },
	{  20.0f, -0.080f }
};

static const CoeffPoint YawMomentTable[] =
{
	{ -20.0f, -0.120f },
	{ -15.0f, -0.090f },
	{ -10.0f, -0.060f },
	{  -5.0f, -0.030f },
	{   0.0f,  0.000f },  // trimmed
	{   5.0f,  0.030f },
	{  10.0f,  0.060f },
	{  15.0f,  0.090f },
	{  20.0f,  0.120f }
};

static const CoeffPoint ElevatorTable[] =
{
	{ -20.0f,  1.10f },  // full nose-up
	{ -15.0f,  0.70f },
	{  -5.0f,  0.20f },
	{   0.0f,  0.00f },
	{   5.0f, -0.25f },
	{  15.0f, -0.75f },
	{  20.0f, -1.20f }  // full nose-down
};

static const CoeffPoint AileronTable[] =
{
	{ -20.0f, -0.90f },  // roll left
	{ -10.0f, -0.50f },
	{  -5.0f, -0.20f },
	{   0.0f,  0.00f },
	{   5.0f,  0.22f },
	{  10.0f,  0.55f },
	{  20.0f,  0.95f }   // roll right
};

static const CoeffPoint RudderTable[] =
{
	{ -20.0f, -0.45f },
	{ -10.0f, -0.20f },
	{   0.0f,  0.00f },
	{  10.0f,  0.22f },
	{  20.0f,  0.50f },
};

static const CoeffPoint PitchDampingTable[] =
{
	{ -4.0f,  0.70f },
	{ -3.0f,  0.45f },
	{ -2.0f,  0.20f },
	{  0.0f,  0.00f },
	{  2.0f, -0.20f },
	{  3.0f, -0.45f },
	{  4.0f, -0.70f }
};

static const CoeffPoint RollDampingTable[] =
{
	{ -6.0f,  0.90f },
	{ -4.0f,  0.65f },
	{ -2.0f,  0.30f },
	{  0.0f,  0.00f },
	{  2.0f, -0.30f },
	{  4.0f, -0.65f },
	{  6.0f, -0.90f }
};

static const CoeffPoint YawDampingTable[] =
{
	{ -3.0f,  0.50f },
	{ -2.0f,  0.30f },
	{ -1.0f,  0.12f },
	{  0.0f,  0.00f },
	{  1.0f, -0.12f },
	{  2.0f, -0.30f },
	{  3.0f, -0.50f }
};



float GetCoeff(const CoeffPoint* Table, int32 Size, float AoADeg)
{
	if (AoADeg <= Table[0].AoADeg)
		return Table[0].Value;

	if (AoADeg >= Table[Size - 1].AoADeg)
		return Table[Size - 1].Value;

	for (int32 i = 0; i < Size - 1; i++)
	{
		const CoeffPoint& P0 = Table[i];
		const CoeffPoint& P1 = Table[i + 1];

		if (AoADeg >= P0.AoADeg && AoADeg <= P1.AoADeg)
		{
			float Alpha = (AoADeg - P0.AoADeg) / (P1.AoADeg - P0.AoADeg);
			return FMath::Lerp(P0.Value, P1.Value, Alpha);
		}
	}

	return 0.0f;
}

// Sets default values
AF16Code::AF16Code()
{
 	// Set this pawn to call Tick() every frame.  You can turn this off to improve performance if you don't need it.
	PrimaryActorTick.bCanEverTick = true;

}

// Called when the game starts or when spawned
void AF16Code::BeginPlay()
{
	Super::BeginPlay();

	UE_LOG(LogTemp, Warning, TEXT("F16Code BeginPlay running"));

	PhysicsBody = FindComponentByClass<UBoxComponent>();
	LastVelocity = PhysicsBody->GetPhysicsLinearVelocity();


	if (!PhysicsBody) {
		UE_LOG(LogTemp, Error, TEXT("No box component found"));
	}
	
}

// Called every frame
void AF16Code::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);

	if (!PhysicsBody) return;

	FVector CurrentLoc = GetActorLocation();


	//Global Variables
	const FVector Forward = PhysicsBody->GetForwardVector();
	const FVector Force = Forward * (Throttle * MaxThrust);

	const float MaxPositiveG = 9.0f;
	const float MaxNegativeG = -3.0f;
	


	PhysicsBody->AddForce(Force); //Thrust force


	FVector Velocity = PhysicsBody->GetPhysicsLinearVelocity();

	FVector Acceleration = (Velocity - LastVelocity) / DeltaTime;
	FVector Gravity(0, 0, -980.0f);
	Acceleration = Acceleration - Gravity;

	LastVelocity = Velocity;


	FVector LocalVelocity = PhysicsBody->GetComponentTransform()
		.InverseTransformVectorNoScale(Velocity);

	const float Speed = Velocity.Size();
	const float SpeedConverted = Speed / 27.0f;
	float DynamicPressure = 0.5f * 0.000001225 * Speed * Speed;

	if (GEngine)
	{
		GEngine->AddOnScreenDebugMessage(
			1,                    // key (same key updates the message)
			0.0f,                 // 0 = refresh every frame
			FColor::Green,
			FString::Printf(TEXT("Speed: %.1f"), SpeedConverted)
		);
	}


	//if (Speed > 100000.0f) {
	//	PhysicsBody->SetPhysicsLinearVelocity(FVector::ZeroVector);
	//	PhysicsBody->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
	//	UE_LOG(LogTemp, Error, TEXT("Physics explosion detected! Speed: %f"), Speed);
	//	return;
	//}

	const FVector AngularVelocity = PhysicsBody->GetPhysicsAngularVelocityInRadians();

	const FVector Up = PhysicsBody->GetUpVector();
	const FVector Right = PhysicsBody->GetRightVector();

	float G = FVector::DotProduct(Acceleration, Up) / 980.0f;
	UE_LOG(LogTemp, Warning, TEXT("Gs: %f"), G);


	float AoA = 0.0f;
	float Cl = 0.0f;
	//Lift Code
	if (Speed > 30.0f) {
		//Get relative wind direction
		FVector RelativeWind = Velocity.GetSafeNormal();
		FVector R = Right.GetSafeNormal();
		FVector RelativeWindLift =
			RelativeWind - FVector::DotProduct(RelativeWind,R) * R; //Remove sideways components
		RelativeWindLift = RelativeWindLift.GetSafeNormal();




		FVector Airflow = -RelativeWindLift.GetSafeNormal();

		FVector LiftDirection = FVector::CrossProduct(Airflow, R);

		FVector Start = GetActorLocation();

		//float AoA = FMath::Acos(FVector::DotProduct(RelativeWindLift, Forward));
		AoA = FMath::Atan2(LocalVelocity.Z, LocalVelocity.X);



		DrawDebugLine(GetWorld(), Start, Start + Forward * 2000, FColor::Blue);
		DrawDebugLine(GetWorld(), Start, Start + RelativeWindLift * 2000, FColor::Green);
		DrawDebugLine(GetWorld(), Start, Start + Up * 2000, FColor::Red);
		
		AoA = FMath::RadiansToDegrees(AoA);

		AoA = FMath::Clamp(AoA, -20.0f, 20.0f);

		Cl = GetCoeff(LiftTable, UE_ARRAY_COUNT(LiftTable), AoA);



		FVector LiftForce = Cl * DynamicPressure * LiftDirection * 300000;
		PhysicsBody->AddForce(LiftForce);
	}

	//Sideslip Code
	float Cy = 0;
	float Sideslip = 0;
	if (Speed > 30.0f) {
		Sideslip = FMath::Asin(LocalVelocity.Y / Speed);

		Sideslip = FMath::RadiansToDegrees(Sideslip);
		Sideslip = FMath::Clamp(Sideslip, -20.0f, 20.0f);

		Cy = GetCoeff(SideslipTable, UE_ARRAY_COUNT(SideslipTable), Sideslip);

		FVector SideslipForce = Cy * DynamicPressure * Right * 300000;

		PhysicsBody->AddForce(SideslipForce);
	}

	//Drag Code
	if (!Velocity.IsNearlyZero())
	{
		FVector VelocityDirection = Velocity.GetSafeNormal();

		float Cd = GetCoeff(DragTable, UE_ARRAY_COUNT(DragTable), AoA);

		FVector DragForce = -VelocityDirection * Cd * DynamicPressure * 300000;
		FVector InducedDrag = -VelocityDirection * (Cl * Cl) * DynamicPressure * 300000;

		UE_LOG(LogTemp, Warning, TEXT("Cd: %f"), Cd);

		PhysicsBody->AddForce(DragForce + InducedDrag);
	}

	//Pitch Code
	if (Speed > 30.0f) {
		FVector PitchAxis = Right;
		


		float GLimiterScale = 1.0f;

		float test = G / 10000;

		if (PitchInput < 0.0f && G > 11.0f)
		{
			GLimiterScale = MaxPositiveG * test;
			UE_LOG(LogTemp, Warning, TEXT("Positive G Limit Triggered: %f"), GLimiterScale);
		}
		else if (PitchInput > 0.0f && G < -3.0f)
		{
			GLimiterScale = MaxNegativeG * test;
			UE_LOG(LogTemp, Warning, TEXT("Negative G Limit Triggered: %f"), GLimiterScale);
		}

		GLimiterScale = FMath::Clamp(GLimiterScale, -1.0f, 1.0f);

		float LimitedPitchInput = PitchInput * GLimiterScale;

		float ElevatorDegree = -LimitedPitchInput * 5.0f;

		float Cm = GetCoeff(PitchMomentTable, UE_ARRAY_COUNT(PitchMomentTable), AoA);

		float Cm_Ctrl = GetCoeff(ElevatorTable, UE_ARRAY_COUNT(ElevatorTable), ElevatorDegree);



		float PitchMoment = Cm * DynamicPressure * 300000;
		float PitchTorque = Cm_Ctrl * DynamicPressure * 300000 * 4;


		
		PhysicsBody->AddTorqueInRadians((PitchMoment + PitchTorque) * PitchAxis);
	}

	//Roll Code
	if (Speed > 20.0f) {
		FVector RollAxis = Forward;

		float C_l = GetCoeff(RollMomentTable, UE_ARRAY_COUNT(RollMomentTable), Sideslip);

		float RollDegree = RollInput * 5.0f;

		float C_l_Ctrl = GetCoeff(AileronTable, UE_ARRAY_COUNT(AileronTable), RollDegree);

		float RollMoment = C_l * DynamicPressure * 300000;
		float RollTorque = C_l_Ctrl * DynamicPressure * 300000 * 4;

		PhysicsBody->AddTorqueInRadians((RollMoment + RollTorque) * RollAxis);
	}

	//Yaw Code
	if (Speed > 20.0f) {
		FVector YawAxis = Up;

		float Cn = GetCoeff(YawMomentTable, UE_ARRAY_COUNT(YawMomentTable), Sideslip);

		float YawDegree = YawInput * 5.0f;
		float Cn_Ctrl = GetCoeff(RudderTable, UE_ARRAY_COUNT(RudderTable), YawDegree);

		float YawMoment = Cn * DynamicPressure * 300000;
		float YawTorque = Cn_Ctrl * DynamicPressure * 300000 * 4;

		PhysicsBody->AddTorqueInRadians((YawMoment + YawTorque) * YawAxis);
	}

	//Damping:

	if (!PhysicsBody || !PhysicsBody->IsSimulatingPhysics())
	{
		return;
	}



	// Physics-authoritative angular velocity
	FVector AngVelW = PhysicsBody->GetPhysicsAngularVelocityInRadians();

	// Convert to local (body) space
	FVector AngVelL = PhysicsBody->GetComponentTransform().InverseTransformVectorNoScale(AngVelW);

	float Cm_q = GetCoeff(PitchDampingTable, UE_ARRAY_COUNT(PitchDampingTable), AngVelL.Y);
	float PitchDamping = DynamicPressure * Cm_q * 300000;

	float Cl_p = GetCoeff(RollDampingTable, UE_ARRAY_COUNT(RollDampingTable), AngVelL.X);
	float RollDamping = DynamicPressure * Cl_p * 300000;

	float Cn_r = GetCoeff(YawDampingTable, UE_ARRAY_COUNT(YawDampingTable), AngVelL.Z);
	float YawDamping = DynamicPressure * Cn_r * 300000;

	// Local damping torque
	FVector LocalDampingTorque;
	LocalDampingTorque.X = RollDamping;
	LocalDampingTorque.Y = PitchDamping;
	LocalDampingTorque.Z = YawDamping;


	// Back to world space
	FVector WorldDampingTorque = PhysicsBody->GetComponentTransform().TransformVectorNoScale(LocalDampingTorque);

	PhysicsBody->AddTorqueInRadians(WorldDampingTorque);


}


// Called to bind functionality to input
void AF16Code::SetupPlayerInputComponent(UInputComponent* PlayerInputComponent)
{
	Super::SetupPlayerInputComponent(PlayerInputComponent);
	UE_LOG(LogTemp, Warning, TEXT("SetupPlayerInputComponent called"));
	PlayerInputComponent->BindAxis("Throttle", this, &AF16Code::ThrottleAxis); //Throttle Set up
	PlayerInputComponent->BindAxis("Pitch", this, &AF16Code::PitchAxis); //Pitch Set up
	PlayerInputComponent->BindAxis("Roll", this, &AF16Code::RollAxis);
	PlayerInputComponent->BindAxis("Yaw", this, &AF16Code::YawAxis);

}

//CONTROLS
void AF16Code::ThrottleAxis(float Value) {

	const float DeltaTime = GetWorld()->GetDeltaSeconds();
	Throttle = FMath::Clamp(Throttle + Value * DeltaTime, 0.0f, 1.0f);

}

void AF16Code::PitchAxis(float Value) {

	PitchInput = FMath::Clamp(Value, -1.0f, 1.0f);

}

void AF16Code::RollAxis(float Value) {
	RollInput = FMath::Clamp(Value, -1.0f, 1.0f);
}

void AF16Code::YawAxis(float Value) {
	YawInput = FMath::Clamp(Value, -1.0f, 1.0f);
}






