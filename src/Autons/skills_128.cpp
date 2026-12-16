// field_tool plan: edit this file freely, the field tool reads it back. time_limit=60
#include "Autons/skills_128.h"
#include "CommandScheduler/commandScheduler.h"
#include "util/mathUtils.h"
#include "Commands/Localization/WallLocalization.h"

void skills_128(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw){
    if(!wallLoc->set_initial_pose(0, WallLocalization::Quadrant::NegXNegY, 2, -61.5, -4.7)){ //seed pose from the wall sensors
        chassis->setPose(-61.5, -4.7, degToRad(0)); //sensors missed, use the nominal start pose
    }
    constexpr bool START_AT_SECOND_GOAL = false;
    constexpr bool START_AT_MATCHLOADER = false;
    constexpr bool START_AT_STAGE_2 = false;
    constexpr bool START_AT_SECOND_GOAL_MIRRORED = true;
    claw->resetPosition(START_AT_SECOND_GOAL || START_AT_MATCHLOADER || START_AT_STAGE_2 || START_AT_SECOND_GOAL_MIRRORED ? 0 : -39);
    claw->setHold(true);
    lift->setHold(true);
    if(START_AT_SECOND_GOAL_MIRRORED){
        if(!wallLoc->set_initial_pose(0, WallLocalization::Quadrant::NegXNegY, 3.5, -31.8, -48.4)){
            chassis->setPose(-31.8, -48.4, degToRad(0));
        }
        go_to_third_cone_mirrored(chassis, lift, claw);
        flip_toggle_second_side(chassis, lift, claw);
          chassis->setBrakeMode(DriveSide::LEFT, pros::MotorBrake::coast);
        chassis->setBrakeMode(DriveSide::RIGHT, pros::MotorBrake::coast);
        return;
    }
    if(START_AT_STAGE_2){
        if(!wallLoc->set_initial_pose(180, WallLocalization::Quadrant::NegXNegY, 3.5, -59, -58.4)){
            chassis->setPose(-57.8, -59, degToRad(180));
        }
        // go_to_second_goal_and_score(chassis, wallLoc, lift, claw, -500, -110);
        // go_to_matchloader(chassis, wallLoc, lift, claw);
        // go_to_second_goal_and_score(chassis, wallLoc, lift, claw, -800, -410);
        // go_to_matchloader(chassis, wallLoc, lift, claw);
        // go_to_second_goal_and_score(chassis, wallLoc, lift, claw, -1100, -710);
        // go_to_matchloader(chassis, wallLoc, lift, claw);
        // go_to_second_goal_and_score(chassis, wallLoc, lift, claw, -1400, -1010);
        // go_to_matchloader(chassis, wallLoc, lift, claw);
        // go_to_second_goal_and_score(chassis, wallLoc, lift, claw, -1700, -1310);
        go_to_second_goal_and_score_but_alligned(chassis, wallLoc, lift, claw, -1700, -1310);
        go_to_third_cone_mirrored(chassis, lift, claw);
        flip_toggle_second_side(chassis, lift, claw);
        return;
    }
    if(START_AT_MATCHLOADER){
        if(!wallLoc->set_initial_pose(90, WallLocalization::Quadrant::NegXNegY, 3.5, -48.4, -31.8)){
            chassis->setPose(-48.4, -31.8, degToRad(90));
        }
        go_to_matchloader(chassis, wallLoc, lift, claw);
        go_to_first_goal_after_matchloader(chassis, lift, claw, PIN5_UP, PIN5_RELEASE);
        go_to_matchloader(chassis, wallLoc, lift, claw);
        return;
    }
    if(START_AT_SECOND_GOAL){
        if(!wallLoc->set_initial_pose(90, WallLocalization::Quadrant::NegXNegY, 3.5, -48.4, -31.8)){
            chassis->setPose(-48.4, -31.8, degToRad(90));
        }
        go_to_third_cone(chassis, lift, claw);
        go_to_first_goal_after_third_cone(chassis, lift, claw);
        go_to_matchloader(chassis, wallLoc, lift, claw);
        go_to_first_goal_after_matchloader(chassis, lift, claw);
        return;
    }
    //-67 is the closing position of claw i think for now, may be changed later
    claw->moveTo(-60)->schedule(); //close the claw to grab the init yellow pin
    //CLAW SHOULD NOT MOVE, IT SHOULD BE BRAKED NOW
    claw->spinSuction(7000); //keep the first pin nice and cozy in there so it doesn't fall out
    // part one for toggle (haven't created yet since build not complete, almost complete though(just needs to start up))
    // I plan to use a reusable sequence for the toggle stuff, so I don't have to do it by hand every time
    await(flip_toggle(chassis, lift, claw));
    go_to_first_goal(chassis, lift, claw);
    go_to_first_cone(chassis, lift, claw);
    go_to_first_goal_after_first_cone(chassis, lift, claw);
    go_to_second_cone(chassis, lift, claw);
    go_to_first_goal_after_second_cone(chassis, wallLoc, lift, claw);
    go_to_third_cone(chassis, lift, claw);
    go_to_first_goal_after_third_cone(chassis, lift, claw);
    go_to_matchloader(chassis, wallLoc, lift, claw);
    go_to_first_goal_after_matchloader(chassis, lift, claw);
}
