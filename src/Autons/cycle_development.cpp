// field_tool plan: edit this file freely, the field tool reads it back. time_limit=60
#include "Autons/cycle_development.h"
#include "CommandScheduler/commandScheduler.h"
#include "routines.h"
#include "util/mathUtils.h"
#include "Commands/tank_motion_profile.hpp"
#include "Commands/Localization/WallLocalization.h"

void cycle_development(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw){
    constexpr bool PURE_SCORE_ONLY = false;
    constexpr bool START_AT_MATCHLOADER = false;
    constexpr bool START_AT_MATCHLOADER_SECOND_GOAL = false;
    constexpr bool START_AT_SECOND_GOAL = false;
    claw->resetPosition(0);
    claw->setHold(true);
    lift->setHold(true);
    if(PURE_SCORE_ONLY){
        claw->spinSuction(8000);
        grip_cone(claw)->schedule();
        pros::delay(500);
        chassis->set(3000);
        pros::delay(500);
        pure_score(claw, lift, PIN1_UP, true);
    } else if(START_AT_SECOND_GOAL){
        if(!wallLoc->set_initial_pose(0, WallLocalization::Quadrant::NegXNegY, 3, -31, -47.5)){
            chassis->setPose(-31, -47.5, degToRad(0));
        }
        claw_full_open(claw);
        pros::delay(100);
        await(chassis->moveForward(3, true, 15, 0, 1, 0.3));
        go_to_matchloader_after_second_goal(chassis, wallLoc, lift, claw);
    } else if(START_AT_MATCHLOADER){
        //testing just the scoring when starting at matchloader
        claw->spinSuction(8000);
        grip_cone(claw)->schedule();
        if(!wallLoc->set_initial_pose(180, WallLocalization::Quadrant::NegXNegY)){
            chassis->setPose(-58.7, -60.4, degToRad(180));
        }
        pros::delay(100);
        go_to_first_goal_after_matchloader_test(chassis, wallLoc, lift, claw, PIN4_UP, -1550);
    } else if(START_AT_MATCHLOADER_SECOND_GOAL){
        //starts at the matchloader as well, but runs the second goal instead
        claw->spinSuction(8000);
        grip_cone(claw)->schedule();
        if(!wallLoc->set_initial_pose(180, WallLocalization::Quadrant::NegXNegY)){
            chassis->setPose(-58.7, -60.4, degToRad(180));
        }
        pros::delay(100);
        go_to_second_goal_after_matchloader_test1(chassis, wallLoc, lift, claw, -750, -200);
        go_to_matchloader_after_second_goal(chassis, wallLoc, lift, claw); //call this from routines
                go_to_second_goal_after_matchloader_test1(chassis, wallLoc, lift, claw, PIN2_UP, -400);
        go_to_matchloader_after_second_goal(chassis, wallLoc, lift, claw); //call this from routines
        go_to_second_goal_after_matchloader_test1(chassis, wallLoc, lift, claw, -1430, -940);
        go_to_matchloader_after_second_goal(chassis, wallLoc, lift, claw);
        go_to_second_goal_after_matchloader_test1(chassis, wallLoc, lift, claw, -1780, -1340);
        go_to_matchloader_after_second_goal(chassis, wallLoc, lift, claw);
        go_to_second_goal_after_matchloader_test1(chassis, wallLoc, lift, claw, -2280, -1890, true);
        go_to_matchloader_after_second_goal(chassis, wallLoc, lift, claw);
    } else {
        //this is the full code branch
        if(!wallLoc->set_initial_pose(90, WallLocalization::Quadrant::NegXNegY)){
            chassis->setPose(-47.3, -30.2, degToRad(90));
        }
        go_to_third_cone(chassis, lift, claw);
        go_to_first_goal_after_third_cone(chassis, lift, claw);
        massive_cycle_testing(chassis, wallLoc, lift, claw); //call this from routines
        //full code that actually runs
        go_to_first_goal_after_matchloader_test(chassis, wallLoc, lift, claw, PIN4_UP, -1550);

        massive_cycle_testing(chassis, wallLoc, lift, claw);
        go_to_first_goal_after_matchloader_test(chassis, wallLoc, lift, claw, PIN5_UP, -2460);
        massive_cycle_testing(chassis, wallLoc, lift, claw, true);

        go_to_second_goal_after_matchloader_test1(chassis, wallLoc, lift, claw, -750, -200);
        go_to_matchloader_after_second_goal(chassis, wallLoc, lift, claw); //call this from routines
        go_to_second_goal_after_matchloader_test1(chassis, wallLoc, lift, claw, PIN2_UP, -400);
        go_to_matchloader_after_second_goal(chassis, wallLoc, lift, claw); //call this from routines
        go_to_second_goal_after_matchloader_test1(chassis, wallLoc, lift, claw, -1430, -940);
        go_to_matchloader_after_second_goal(chassis, wallLoc, lift, claw);
        go_to_second_goal_after_matchloader_test1(chassis, wallLoc, lift, claw, -1780, -1340);
        go_to_matchloader_after_second_goal(chassis, wallLoc, lift, claw);
        go_to_second_goal_after_matchloader_test1(chassis, wallLoc, lift, claw, -2280, -1890, true);
    }
}
