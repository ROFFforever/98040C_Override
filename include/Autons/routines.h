#pragma once

#include "CommandScheduler/Sequence.h"
#include "Subsystems/drivetrain.h"
#include "Subsystems/Lift.h"
#include "Subsystems/Claw.h"
#include "Commands/Localization/WallLocalization.h"

constexpr double PIN1_UP = -550;
constexpr double PIN1_RELEASE = -100;
constexpr double PIN2_UP = -930;
constexpr double PIN2_RELEASE = -540;
constexpr double PIN4_UP = -2388;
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
void go_to_matchloader(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw, int turn_speed = 127, bool first_pin=false);
void go_to_first_goal_after_matchloader(drivetrain* chassis, Lift* lift, Claw* claw, double up_height = PIN4_UP, double release_height = PIN4_RELEASE);
void go_to_second_goal_and_score(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw, double up_height = PIN4_UP, double release_height = PIN4_RELEASE, int claw_open_mv = 2000, int pre_score_wait_ms = 0);
void go_to_second_goal_and_score_but_alligned(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw, double up_height = PIN4_UP, double release_height = PIN4_RELEASE, int pre_score_wait_ms = 0, int lift_wait_ms = 350);
bool seed_y_from_wall(drivetrain* chassis, WallLocalization* wallLoc, double max_err = 3.5);
bool seed_x_from_wall(drivetrain* chassis, WallLocalization* wallLoc, double max_err = 1.75, double bias_rate = 1.0, double max_angle = 10);
void claw_full_open(Claw* claw);
void claw_close(Claw* claw);
void pure_score(Claw* claw, Lift* lift, double lift_height, bool firstPin);
Command* grip_cone(Claw* claw);
void grab_cone(Lift* lift, Claw* claw);
Pose brake_point(drivetrain* chassis, double x, double y, double slow_dist);
void test1_cycle(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw, bool last_cone = false);
void go_to_matchloader_after_second_goal(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw);
void massive_cycle_testing(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw, bool last_cone = false, double lift_height = PIN4_UP, double lift_release = PIN4_RELEASE);
void go_to_first_goal_after_matchloader_test(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw, double lift_height = PIN4_UP, double lift_release = PIN4_RELEASE);
void go_to_second_goal_after_matchloader_test1(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw, double lift_height = PIN1_UP, double lift_release = PIN1_RELEASE, bool lastGoal = false);
