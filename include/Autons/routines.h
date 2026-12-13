#pragma once

#include "CommandScheduler/Sequence.h"
#include "Subsystems/drivetrain.h"
#include "Subsystems/Lift.h"
#include "Subsystems/Claw.h"

Sequence* flip_toggle(drivetrain* chassis, Lift* lift, Claw* claw);
void go_to_first_goal(drivetrain* chassis, Lift* lift, Claw* claw);
void go_to_first_cone(drivetrain* chassis, Lift* lift, Claw* claw);
void go_to_first_goal_after_first_cone(drivetrain* chassis, Lift* lift, Claw* claw);
void go_to_second_cone(drivetrain* chassis, Lift* lift, Claw* claw);
void go_to_first_goal_after_second_cone(drivetrain* chassis, Lift* lift, Claw* claw);
