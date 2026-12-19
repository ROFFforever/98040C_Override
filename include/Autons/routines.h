#pragma once

#include "CommandScheduler/Sequence.h"
#include "Subsystems/drivetrain.h"
#include "Subsystems/Lift.h"
#include "Subsystems/Claw.h"
#include "Commands/Localization/WallLocalization.h"

constexpr double PIN4_UP = -2188;
constexpr double PIN4_RELEASE = -1847;
constexpr double PIN5_UP = -3096.6;
constexpr double PIN5_RELEASE = -2609;

Sequence* flip_toggle(drivetrain* chassis, Lift* lift, Claw* claw);
void go_to_first_goal(drivetrain* chassis, Lift* lift, Claw* claw);
void go_to_first_cone(drivetrain* chassis, Lift* lift, Claw* claw);
void go_to_first_goal_after_first_cone(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw);
void go_to_second_cone(drivetrain* chassis, Lift* lift, Claw* claw);
void go_to_first_goal_after_second_cone(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw);
void go_to_third_cone(drivetrain* chassis, Lift* lift, Claw* claw);
void go_to_third_cone_mirrored(drivetrain* chassis, Lift* lift, Claw* claw);
void flip_toggle_second_side(drivetrain* chassis, Lift* lift, Claw* claw);
void go_to_first_goal_after_third_cone(drivetrain* chassis, Lift* lift, Claw* claw);
void go_to_matchloader(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw, int turn_speed = 127);
void go_to_first_goal_after_matchloader(drivetrain* chassis, Lift* lift, Claw* claw, double up_height = PIN4_UP, double release_height = PIN4_RELEASE);
void go_to_second_goal_and_score(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw, double up_height = PIN4_UP, double release_height = PIN4_RELEASE, int claw_open_mv = 2000, int pre_score_wait_ms = 0);
void go_to_second_goal_and_score_but_alligned(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw, double up_height = PIN4_UP, double release_height = PIN4_RELEASE, int pre_score_wait_ms = 0, int lift_wait_ms = 350);
void seed_y_from_wall(drivetrain* chassis, WallLocalization* wallLoc, double max_err = 3.5);
void seed_x_from_wall(drivetrain* chassis, WallLocalization* wallLoc, double max_err = 1.75);
void claw_full_open(Claw* claw);
void claw_close(Claw* claw);
void grab_cone(Lift* lift, Claw* claw);
Pose brake_point(drivetrain* chassis, double x, double y, double slow_dist);
