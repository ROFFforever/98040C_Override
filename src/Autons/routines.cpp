//lift->moveTo(target_deg, exit_range = Units::AUTO (5 deg), max_time = Units::AUTO_TIME (3 s), max_speed = 127, min_speed = 0)
//max_speed/min_speed are -127..127, converted to mV. Exits within exit_range and under 100 deg/s
//up moves: lift->moveTo(-1500)
//down moves: lift->moveTo(-300, Units::AUTO, Units::AUTO_TIME, 80) //capped so the top bar doesn't bounce

#include "Autons/routines.h"
#include "Commands/WaitCommand.h"
#include "Commands/InstantCommand.h"
#include "Commands/tank_motion_profile.hpp"
#include "Commands/Rotate.h"
#include "CommandScheduler/Parallel.h"
#include "CommandScheduler/commandScheduler.h"

static void wait(int millis){
    pros::delay(millis);
}

Sequence* flip_toggle(drivetrain* chassis, Lift* lift, Claw* claw){
    return new Sequence({
        //leave actual toggle stuff for later
        new InstantCommand([claw]{ claw->spinSuction(8500); }), //suction should also be on
        new Parallel({
            chassis->moveForward(5, false, 110, 0.9, 0.6, 0.5), //we want to save time and optimize, so higher settle range
            new Sequence({
                new WaitCommand(200), //wait for bot to move a little first

                //lift should brake after this, we don't want it drooping back down
                lift->moveTo(LiftPos::FIRST_CONE_LOW) //this should be done autonomously in line with moving forward

            })
        })
    });
}

void go_to_first_goal(drivetrain* chassis, Lift* lift, Claw* claw){
    //dont rotate for now, only do that if the move to point is inaccurate
    // await(chassis->rotate_to_point(CENTER_OF_FIELD_GOAL_X, CENTER_OF_FIELD_GOAL_Y)); //we need shorter settle range(doesn't have to be perfect, the move to point later on will get most of it correctly), also test doing early exit

    //go to the first goal
    //coords also have to be tuned, its a pain in the butt to tuning, still tuning right now
    Command* to_goal = chassis->moveToPoint(-51.3,-16.8, 0, false, Speed::NORMAL, 1.3); //set a pretty short max timeout, so that if it never compoletely reaches goal point, it just exits
    to_goal->schedule();
    
    //wait until we're in goal and then cancel the movement
    while(to_goal->scheduled() && chassis->gpos().y > -16.6) wait(10);
    if(to_goal->scheduled()) to_goal->cancel();
    while(to_goal->scheduled()) wait(10);

    chassis->set(3000); //passively push into goal
    //copy the cone drop down method from skills_test because it worked last comp

    //-150 is the down position being used so far, subject to change tho
    await(lift->moveTo(-50, Units::AUTO, 0.5)); // bring lift down into goal hole, 0.8s max
    claw->spin(12000); // open the claw
    claw->spinSuction(0); //stop the suction
    wait(400); //give time to open the claw
    claw->spin(2500); // close the claw
    chassis->set(0); // stop pushing back
}

void go_to_first_cone(drivetrain* chassis, Lift* lift, Claw* claw){

    //back up a bit as to not hit the goal, make this move asnychronous
    Command* back_up = chassis->moveForward(6.9, true, 120, 1); //just get out of the way
    back_up->schedule();
    wait(100);
    claw->spin(2500); //open so we can get new cone
    while(back_up->scheduled()) wait(20);
    
    //get to first cone and slow down as to not knock it over
    //go slow
    // claw->spinSuction(8000);
    claw->spinSuction(8000);
    await(chassis->moveToPoint(-29.5, -20.5, 0, false, Speed::NORMAL, Units::AUTO_TIME, Units::AUTO, 1));
    //now that the pin is there, close the claw
    claw->moveTo(-60)->schedule();
    lift->moveTo(-200)->schedule();
}

void go_to_first_goal_after_first_cone(drivetrain* chassis, Lift* lift, Claw* claw){
    wait(200); //ensure we get that cone in the claws
    Command* lift_up = lift->moveTo(-900); //probably where the first cone position is

    await(chassis->rotate_to_point(-40.9, -22.8, 0, false, Units::AUTO_TIME, Units::AUTO, 90)); //wait til we turn first so that the lift doesn't screw up turning
    lift_up->schedule();
    Command* to_goal = chassis->moveToPoint(-40.9, -22.8, 0, false, Speed::NORMAL, 1.2, Units::AUTO, 0);
    to_goal->schedule();
    while(to_goal->scheduled() && chassis->gpos().x > -41.4) wait(10);
    if(to_goal->scheduled()) to_goal->cancel();
    while(to_goal->scheduled()) wait(10);
    chassis->set(1500);
    while(lift_up->scheduled()) wait(10);
    claw->stopSuction();
    await(lift->moveBy(250, Units::AUTO, 0.8));
    claw->spin(12000); //open up claw
    wait(400);
    claw->spin(2500);
    chassis->set(0);
}

void go_to_second_cone(drivetrain* chassis, Lift* lift, Claw* claw){
    lift->moveTo(-200)->schedule(); //keep a little above ground so that it doesn't drag on floor
    await(chassis->moveForward(13.8, true, 60, 0, Units::AUTO_TIME, 1, 20));
    Command* to_cone = chassis->moveToPoint(-48.2, -47.4, 0, false, Speed::NORMAL, Units::AUTO_TIME, Units::AUTO, Units::AUTO, 0);
    to_cone->schedule();
    claw->spinSuction(8000);
    while(to_cone->scheduled() && chassis->gpos().y > -39.5) wait(10);
    claw->moveTo(-60)->schedule();
    lift->moveTo(-200)->schedule();
    while(to_cone->scheduled()) wait(10);
}

void go_to_first_goal_after_second_cone(drivetrain* chassis, Lift* lift, Claw* claw){
    await(chassis->rotate_to_point(-48.4, -23.9, 0, false, Units::AUTO_TIME, 4, 80));
    Command* lift_up = lift->moveTo(LiftPos::SECOND_CONE);
    lift_up->schedule();
    await(chassis->moveToPoint(-47.3, -31.2, 0, false, Speed::NORMAL, 1.2, Units::AUTO, Units::AUTO, 0, 25));
    while(lift_up->scheduled()) wait(10);
    claw->stopSuction();
    await(lift->moveBy(350, Units::AUTO, 0.8));
    claw->spin(12000);
    wait(400);
    claw->spin(2500);
}
