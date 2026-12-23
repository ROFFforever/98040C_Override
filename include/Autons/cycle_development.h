#pragma once
#include "Subsystems/drivetrain.h"
#include "Commands/Localization/WallLocalization.h"
#include "Subsystems/Lift.h"
#include "Subsystems/Claw.h"
#include "Autons/routines.h"

void cycle_development(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw);
