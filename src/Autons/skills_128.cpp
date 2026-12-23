// field_tool plan: edit this file freely, the field tool reads it back. time_limit=60
#include "Autons/skills_128.h"
#include "CommandScheduler/commandScheduler.h"
#include "util/mathUtils.h"
#include "Commands/Localization/WallLocalization.h"

// FULL SKILLS RUN, UP ABOVE IM CHOPPING AUTON JUST FOR TESTING
//  await(flip_toggle(chassis, lift, claw)); //0.68s (run_1006)
//     go_to_first_goal(chassis, lift, claw); //1.00s (run_1006)
//     go_to_first_cone(chassis, lift, claw); //2.57s (run_1006)
//     go_to_first_goal_after_first_cone(chassis, wallLoc, lift, claw); //2.15s (run_1006)
//     go_to_second_cone(chassis, lift, claw); //2.35s (run_1006)
//     go_to_first_goal_after_second_cone(chassis, wallLoc, lift, claw); //1.88s (run_1006)
//     go_to_third_cone(chassis, lift, claw); //4.62s (run_1015)
//     go_to_first_goal_after_third_cone(chassis, lift, claw); //1.75s (run_1015)
//     go_to_matchloader(chassis, wallLoc, lift, claw); //3.02s (run_1015)
//     go_to_first_goal_after_matchloader(chassis, lift, claw); //~4.2s (run_1007 3.75s + 0.42s back-out from run_572), main path total ~24.2s
//     go_to_matchloader(chassis, wallLoc, lift, claw); //3.02s (run_1015)
//     go_to_first_goal_after_matchloader(chassis, lift, claw, PIN5_UP, PIN5_RELEASE); //5.44s (run_572, PIN5 heights)
//     go_to_matchloader(chassis, wallLoc, lift, claw); //3.02s (run_1015)
//     go_to_second_goal_and_score(chassis, wallLoc, lift, claw, -630, -200, 10000);
//     go_to_matchloader(chassis, wallLoc, lift, claw);
//     go_to_second_goal_and_score(chassis, wallLoc, lift, claw, -930, -540);
//     go_to_matchloader(chassis, wallLoc, lift, claw);
//     go_to_second_goal_and_score(chassis, wallLoc, lift, claw, -1230, -840);
//     go_to_matchloader(chassis, wallLoc, lift, claw);
//     go_to_second_goal_and_score(chassis, wallLoc, lift, claw, -1530, -1140);
//     go_to_matchloader(chassis, wallLoc, lift, claw);
//     go_to_second_goal_and_score(chassis, wallLoc, lift, claw, -1700, -1310);
//     go_to_second_goal_and_score_but_alligned(chassis, wallLoc, lift, claw, -1700, -1310); //3.50s (run_1013)
//     go_to_third_cone_mirrored(chassis, lift, claw); //4.75s (run_593)
//     flip_toggle_second_side(chassis, lift, claw); //3.95s (run_593)

void skills_128(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw){
    if(!wallLoc->set_initial_pose(0, WallLocalization::Quadrant::NegXNegY, 2, -61.5, -4.7)){ //seed pose from the wall sensors
        chassis->setPose(-61.5, -4.7, degToRad(0)); //sensors missed, use the nominal start pose
    }
    constexpr bool START_AT_SECOND_GOAL = false;
    constexpr bool START_AT_MATCHLOADER = false;
    constexpr bool START_AT_STAGE_2 = false;
    constexpr bool START_AT_SECOND_GOAL_MIRRORED = false;
    claw->resetPosition(START_AT_SECOND_GOAL || START_AT_MATCHLOADER || START_AT_STAGE_2 || START_AT_SECOND_GOAL_MIRRORED ? 0 : -39);
    claw->setHold(true);
    lift->setHold(true);
    if(START_AT_SECOND_GOAL_MIRRORED){
        if(!wallLoc->set_initial_pose(0, WallLocalization::Quadrant::NegXNegY, 3.5, -31.8, -48.4)){
            chassis->setPose(-31.8, -48.4, degToRad(0));
        }
        go_to_third_cone_mirrored(chassis, lift, claw); //4.75s (run_593)
        flip_toggle_second_side(chassis, lift, claw); //3.95s (run_593)
          chassis->setBrakeMode(DriveSide::LEFT, pros::MotorBrake::coast);
        chassis->setBrakeMode(DriveSide::RIGHT, pros::MotorBrake::coast);
        return;
    }
    if(START_AT_STAGE_2){
        if(!wallLoc->set_initial_pose(180, WallLocalization::Quadrant::NegXNegY, 3.5, -59, -58.4)){
            chassis->setPose(-57.8, -59, degToRad(180));
        }
        go_to_second_goal_and_score(chassis, wallLoc, lift, claw, -630, -200, 10000);
        go_to_matchloader(chassis, wallLoc, lift, claw, 80);
        go_to_second_goal_and_score(chassis, wallLoc, lift, claw, -930, -540);
        go_to_matchloader(chassis, wallLoc, lift, claw, 80);
        go_to_second_goal_and_score(chassis, wallLoc, lift, claw, -1230, -840);
        go_to_matchloader(chassis, wallLoc, lift, claw, 80);
        go_to_second_goal_and_score(chassis, wallLoc, lift, claw, -1530, -1140);
        go_to_matchloader(chassis, wallLoc, lift, claw, 80);
        go_to_second_goal_and_score(chassis, wallLoc, lift, claw, -1700, -1310);
        go_to_second_goal_and_score_but_alligned(chassis, wallLoc, lift, claw, -1700, -1310); //3.50s (run_1013)
        go_to_third_cone_mirrored(chassis, lift, claw); //4.75s (run_593)
        flip_toggle_second_side(chassis, lift, claw); //3.95s (run_593)
        return;
    }
    if(START_AT_MATCHLOADER){
        if(!wallLoc->set_initial_pose(90, WallLocalization::Quadrant::NegXNegY, 3.5, -48.4, -31.8)){
            chassis->setPose(-48.4, -31.8, degToRad(90));
        }
        go_to_matchloader(chassis, wallLoc, lift, claw); //3.02s (run_1015)
        go_to_first_goal_after_matchloader(chassis, lift, claw, PIN5_UP, PIN5_RELEASE); //5.44s (run_572, PIN5 heights)
        go_to_matchloader(chassis, wallLoc, lift, claw); //3.02s (run_1015)
        return;
    }
    if(START_AT_SECOND_GOAL){
        if(!wallLoc->set_initial_pose(90, WallLocalization::Quadrant::NegXNegY, 3.5, -48.4, -31.8)){
            chassis->setPose(-48.4, -31.8, degToRad(90));
        }
        go_to_third_cone(chassis, lift, claw); //4.62s (run_1015)
        go_to_first_goal_after_third_cone(chassis, lift, claw); //1.75s (run_1015)
        go_to_matchloader(chassis, wallLoc, lift, claw); //3.02s (run_1015)
        go_to_first_goal_after_matchloader(chassis, lift, claw); //~4.2s (run_1007 3.75s + 0.42s back-out from run_572)
        go_to_matchloader(chassis, wallLoc, lift, claw, 127, true); //3.02s (run_1015)
    go_to_second_goal_and_score(chassis, wallLoc, lift, claw, -500, -100, 10000);
    go_to_matchloader(chassis, wallLoc, lift, claw, 80);
    go_to_second_goal_and_score(chassis, wallLoc, lift, claw, -930, -540);
    go_to_matchloader(chassis, wallLoc, lift, claw, 80);
    go_to_second_goal_and_score(chassis, wallLoc, lift, claw, -1430, -1240, 2000, 100);
    go_to_matchloader(chassis, wallLoc, lift, claw, 80);
    go_to_second_goal_and_score(chassis, wallLoc, lift, claw, -1780, -1340, 2000, 300);
    go_to_matchloader(chassis, wallLoc, lift, claw, 80);
    go_to_second_goal_and_score_but_alligned(chassis, wallLoc, lift, claw, -2280, -1890, 300, 950); //3.50s (run_1013)
    await(chassis->moveToPoint(-42.5, -59.3, 1, true));
    lift->moveTo(-200)->schedule();
    flip_toggle_second_side(chassis, lift, claw); //3.95s (run_593)
    await(chassis->moveToPoint(-3.4, -10.8));
        return;
    }
    //-67 is the closing position of claw i think for now, may be changed later
    claw->moveTo(-60)->schedule(); //close the claw to grab the init yellow pin
    //CLAW SHOULD NOT MOVE, IT SHOULD BE BRAKED NOW
    claw->spinSuction(7000); //keep the first pin nice and cozy in there so it doesn't fall out
    // part one for toggle (haven't created yet since build not complete, almost complete though(just needs to start up))
    // I plan to use a reusable sequence for the toggle stuff, so I don't have to do it by hand every time
    await(flip_toggle(chassis, lift, claw)); //0.68s (run_1006)
    go_to_first_goal(chassis, lift, claw); //1.00s (run_1006)
    go_to_first_cone(chassis, lift, claw); //2.57s (run_1006)
    go_to_first_goal_after_first_cone(chassis, wallLoc, lift, claw); //2.15s (run_1006)
    go_to_second_cone(chassis, lift, claw); //2.35s (run_1006)
    go_to_first_goal_after_second_cone(chassis, wallLoc, lift, claw); //1.88s (run_1006)
    go_to_third_cone(chassis, lift, claw); //4.62s (run_1015)
    go_to_first_goal_after_third_cone(chassis, lift, claw); //1.75s (run_1015)
    go_to_matchloader(chassis, wallLoc, lift, claw); //3.02s (run_1015)
    go_to_first_goal_after_matchloader(chassis, lift, claw); //~4.2s (run_1007 3.75s + 0.42s back-out from run_572), main path total ~24.2s
    go_to_matchloader(chassis, wallLoc, lift, claw, 127, true); //3.02s (run_1015)
    go_to_second_goal_and_score(chassis, wallLoc, lift, claw, -500, -100, 10000);
    go_to_matchloader(chassis, wallLoc, lift, claw, 80);
    go_to_second_goal_and_score(chassis, wallLoc, lift, claw, -930, -540);
    go_to_matchloader(chassis, wallLoc, lift, claw, 80);
    go_to_second_goal_and_score(chassis, wallLoc, lift, claw, -1430, -1240, 2000, 100);
    go_to_matchloader(chassis, wallLoc, lift, claw, 80);
    go_to_second_goal_and_score(chassis, wallLoc, lift, claw, -1780, -1340, 2000, 300);
    go_to_matchloader(chassis, wallLoc, lift, claw, 80);
    go_to_second_goal_and_score_but_alligned(chassis, wallLoc, lift, claw, -2280, -1890, 300, 950); //3.50s (run_1013)
    await(chassis->moveToPoint(-42.5, -59.3, 1, true));
        lift->moveTo(-200)->schedule();
    flip_toggle_second_side(chassis, lift, claw); //3.95s (run_593)
    await(chassis->moveToPoint(-3.4, -10.8));
}



//MATCH AUTOS:
void match_autos(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw){
    if(!wallLoc->set_initial_pose(0, WallLocalization::Quadrant::NegXNegY, 2, -61.5, -4.7)){ //seed pose from the wall sensors
        chassis->setPose(-61.5, -4.7, degToRad(0)); //sensors missed, use the nominal start pose
    }
    constexpr bool START_AT_SECOND_GOAL = false;
    constexpr bool START_AT_MATCHLOADER = false;
    constexpr bool START_AT_STAGE_2 = false;
    constexpr bool START_AT_SECOND_GOAL_MIRRORED = false;
    claw->resetPosition(START_AT_SECOND_GOAL || START_AT_MATCHLOADER || START_AT_STAGE_2 || START_AT_SECOND_GOAL_MIRRORED ? 0 : -39);
    claw->setHold(true);
    lift->setHold(true);
    if(START_AT_SECOND_GOAL_MIRRORED){
        if(!wallLoc->set_initial_pose(0, WallLocalization::Quadrant::NegXNegY, 3.5, -31.8, -48.4)){
            chassis->setPose(-31.8, -48.4, degToRad(0));
        }
        go_to_third_cone_mirrored(chassis, lift, claw); //4.75s (run_593)
        flip_toggle_second_side(chassis, lift, claw); //3.95s (run_593)
          chassis->setBrakeMode(DriveSide::LEFT, pros::MotorBrake::coast);
        chassis->setBrakeMode(DriveSide::RIGHT, pros::MotorBrake::coast);
        return;
    }
    if(START_AT_STAGE_2){
        if(!wallLoc->set_initial_pose(180, WallLocalization::Quadrant::NegXNegY, 3.5, -59, -58.4)){
            chassis->setPose(-57.8, -59, degToRad(180));
        }
        go_to_second_goal_and_score(chassis, wallLoc, lift, claw, -630, -200, 10000);
        go_to_matchloader(chassis, wallLoc, lift, claw, 80);
        go_to_second_goal_and_score(chassis, wallLoc, lift, claw, -930, -540);
        go_to_matchloader(chassis, wallLoc, lift, claw, 80);
        go_to_second_goal_and_score(chassis, wallLoc, lift, claw, -1230, -840);
        go_to_matchloader(chassis, wallLoc, lift, claw, 80);
        go_to_second_goal_and_score(chassis, wallLoc, lift, claw, -1530, -1140);
        go_to_matchloader(chassis, wallLoc, lift, claw, 80);
        go_to_second_goal_and_score(chassis, wallLoc, lift, claw, -1700, -1310);
        go_to_second_goal_and_score_but_alligned(chassis, wallLoc, lift, claw, -1700, -1310); //3.50s (run_1013)
        go_to_third_cone_mirrored(chassis, lift, claw); //4.75s (run_593)
        flip_toggle_second_side(chassis, lift, claw); //3.95s (run_593)
        return;
    }
    if(START_AT_MATCHLOADER){
        if(!wallLoc->set_initial_pose(90, WallLocalization::Quadrant::NegXNegY, 3.5, -48.4, -31.8)){
            chassis->setPose(-48.4, -31.8, degToRad(90));
        }
        go_to_matchloader(chassis, wallLoc, lift, claw); //3.02s (run_1015)
        go_to_first_goal_after_matchloader(chassis, lift, claw, PIN5_UP, PIN5_RELEASE); //5.44s (run_572, PIN5 heights)
        go_to_matchloader(chassis, wallLoc, lift, claw); //3.02s (run_1015)
        return;
    }
    if(START_AT_SECOND_GOAL){
        if(!wallLoc->set_initial_pose(90, WallLocalization::Quadrant::NegXNegY, 3.5, -48.4, -31.8)){
            chassis->setPose(-48.4, -31.8, degToRad(90));
        }
        go_to_third_cone(chassis, lift, claw); //4.62s (run_1015)
        go_to_first_goal_after_third_cone(chassis, lift, claw); //1.75s (run_1015)
        go_to_matchloader(chassis, wallLoc, lift, claw); //3.02s (run_1015)
        go_to_first_goal_after_matchloader(chassis, lift, claw); //~4.2s (run_1007 3.75s + 0.42s back-out from run_572)
        go_to_matchloader(chassis, wallLoc, lift, claw); //3.02s (run_1015)
    go_to_second_goal_and_score(chassis, wallLoc, lift, claw, -630, -200, 10000);
    go_to_matchloader(chassis, wallLoc, lift, claw, 80);
    go_to_second_goal_and_score(chassis, wallLoc, lift, claw, -930, -540);
    go_to_matchloader(chassis, wallLoc, lift, claw, 80);
    go_to_second_goal_and_score(chassis, wallLoc, lift, claw, -1430, -1040, 2000, 100);
    go_to_matchloader(chassis, wallLoc, lift, claw, 80);
    go_to_second_goal_and_score(chassis, wallLoc, lift, claw, -1530, -1140, 2000, 300);
    go_to_matchloader(chassis, wallLoc, lift, claw, 80);
    go_to_second_goal_and_score_but_alligned(chassis, wallLoc, lift, claw, -2080, -1690, 300, 950); //3.50s (run_1013)
    await(chassis->moveToPoint(-42.5, -59.3, 1, true));
    flip_toggle_second_side(chassis, lift, claw); //3.95s (run_593)
    await(chassis->moveToPoint(-3.4, -10.8));
        return;
    }
    //-67 is the closing position of claw i think for now, may be changed later
    claw->moveTo(-60)->schedule(); //close the claw to grab the init yellow pin
    //CLAW SHOULD NOT MOVE, IT SHOULD BE BRAKED NOW
    claw->spinSuction(7000); //keep the first pin nice and cozy in there so it doesn't fall out
    // part one for toggle (haven't created yet since build not complete, almost complete though(just needs to start up))
    // I plan to use a reusable sequence for the toggle stuff, so I don't have to do it by hand every time
    await(flip_toggle(chassis, lift, claw)); //0.68s (run_1006)
    go_to_first_goal(chassis, lift, claw); //1.00s (run_1006)

    go_to_first_cone(chassis, lift, claw); //2.57s (run_1006)
    go_to_first_goal_after_first_cone(chassis, wallLoc, lift, claw); //2.15s (run_1006)
    go_to_second_cone(chassis, lift, claw); //2.35s (run_1006)
    go_to_first_goal_after_second_cone(chassis, wallLoc, lift, claw); //1.88s (run_1006)
    pros::delay(300);
    chassis->moveToPoint(-48, -48, 0, true);
    chassis->rotate(180);
}
