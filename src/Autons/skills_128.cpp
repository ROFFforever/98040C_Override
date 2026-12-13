// field_tool plan: edit this file freely, the field tool reads it back. time_limit=60
#include "Autons/skills_128.h"
#include "CommandScheduler/commandScheduler.h"
#include "Autons/routines.h"
#include "util/mathUtils.h"
#include "Commands/Localization/WallLocalization.h"

void skills_128(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw){
    claw->resetPosition(-39);
    claw->setHold(true);
    lift->setHold(true);
    if(!wallLoc->set_initial_pose(0, WallLocalization::Quadrant::NegXNegY, 2, -61.5, -4.7)){ //seed pose from the wall sensors
        chassis->setPose(-61.5, -4.7, degToRad(0)); //sensors missed, use the nominal start pose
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
    go_to_first_goal_after_second_cone(chassis, lift, claw);

  
}
