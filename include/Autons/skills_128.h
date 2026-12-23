#pragma once
#include "Subsystems/drivetrain.h"
#include "Commands/Localization/WallLocalization.h"
#include "Subsystems/Lift.h"
#include "Subsystems/Claw.h"
#include "Autons/routines.h"

void skills_128(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw);
void match_autos(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw);
