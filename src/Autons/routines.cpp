//lift->moveTo(target_deg, exit_range = Units::AUTO (5 deg), max_time = Units::AUTO_TIME (3 s), max_speed = 127, min_speed = 0)
//max_speed/min_speed are -127..127, converted to mV. Exits within exit_range and under 100 deg/s
//up moves: lift->moveTo(-1500)
//down moves: lift->moveTo(-300, Units::AUTO, Units::AUTO_TIME, 80) //capped so the top bar doesn't bounce

#include "Autons/routines.h"
#include "Commands/Localization/WallLocalization.h"
#include "Commands/WaitCommand.h"
#include "Commands/InstantCommand.h"
#include "Commands/tank_motion_profile.hpp"
#include "Commands/Rotate.h"
#include "Commands/Swing.h"
#include "Commands/ClawMoveTo.h"
#include "CommandScheduler/Parallel.h"
#include "CommandScheduler/commandScheduler.h"
#include "util/mathUtils.h"
#include <cmath>
#include "api.h"

constexpr int CONE_GRIP_MV = 2500;
constexpr double CONE_CARRY_HEIGHT = -300;

static void wait(int millis){
    pros::delay(millis);
}

Pose brake_point(drivetrain* chassis, double x, double y, double slow_dist){
    Pose start = chassis->gpos();
    Pose target(x, y);
    double d = start.distance(target);
    if(d <= slow_dist) return start;
    double f = (d - slow_dist) / d;
    return Pose(start.x + (x - start.x) * f, start.y + (y - start.y) * f);
}

void seed_y_from_wall(drivetrain* chassis, WallLocalization* wallLoc, double max_err){
    Pose p = chassis->gpos();
    float theta = radToDeg(p.theta);
    float dev = std::fabs(std::remainder(theta, 90.0f));
    if(dev > 30) return;
    double dist_y = wallLoc->get_dist_from_wall(wallLoc->get_side_facing_front(theta) - 2, theta);
    if(dist_y == 9999 || dist_y == PROS_ERR) return;
    double seed_y = -(70 - dist_y);
    if(std::fabs(seed_y - p.y) <= max_err) chassis->setPose(p.x, seed_y);
}

void seed_x_from_wall(drivetrain* chassis, WallLocalization* wallLoc, double max_err){
    Pose p = chassis->gpos();
    float theta = radToDeg(p.theta);
    if(std::fabs(std::remainder(theta, 90.0f)) > 10) return; //if its turned too much then nah, don't risk it
    double dist_x = wallLoc->get_dist_from_wall(wallLoc->get_side_facing_front(theta) + 1, theta); //raw calculation using walloc class
    if(dist_x == 9999 || dist_x == PROS_ERR) return;
    double seed_x = -(70 - dist_x);
    if(std::fabs(seed_x - p.x) <= max_err) chassis->setPose(seed_x, p.y);
}

void claw_full_open(Claw* claw){
    claw->spin(2000);
}

void claw_close(Claw* claw){
    claw->spin(-1500);
}

Command* grip_cone(Claw* claw){
    return new Sequence({claw->moveTo(-60), new InstantCommand([claw]{ claw->spin(-CONE_GRIP_MV); })});
}

void grab_cone(Lift* lift, Claw* claw){
    grip_cone(claw)->schedule();
    wait(250);
    lift->moveTo(CONE_CARRY_HEIGHT)->schedule();
    wait(100);
}

Sequence* flip_toggle(drivetrain* chassis, Lift* lift, Claw* claw){
    return new Sequence({
        //leave actual toggle stuff for later
        new InstantCommand([claw]{ claw->spinSuction(8000); }), //suction should also be on
        claw->moveTo(-60),
           lift->moveTo(-550),
        lift->moveTo(-250),
        new InstantCommand([chassis]{ chassis->set(-3000); }),
        new Parallel({
            chassis->moveForward(5, false, 110, 0.9, 0.6, 0.5), //we want to save time and optimize, so higher settle range
            new Sequence({
                new WaitCommand(200), //wait for bot to move a little first
                //lift should brake after this, we don't want it drooping back down
                lift->moveTo(-450) //this should be done autonomously in line with moving forward

            })
        })
    });
}

void go_to_first_goal(drivetrain* chassis, Lift* lift, Claw* claw){
    //dont rotate for now, only do that if the move to point is inaccurate
    // await(chassis->rotate_to_point(CENTER_OF_FIELD_GOAL_X, CENTER_OF_FIELD_GOAL_Y)); //we need shorter settle range(doesn't have to be perfect, the move to point later on will get most of it correctly), also test doing early exit

    //go to the first goal
    //coords also have to be tuned, its a pain in the butt to tuning, still tuning right now
    Command* to_goal = chassis->moveToPoint(-50.5,-17.8, 0, false, Speed::NORMAL, 1.3); //set a pretty short max timeout, so that if it never compoletely reaches goal point, it just exits
    to_goal->schedule();
    
    //wait until we're in goal and then cancel the movement
    while(to_goal->scheduled() && chassis->gpos().y > -18.1) wait(10);
    if(to_goal->scheduled()) to_goal->cancel();
    while(to_goal->scheduled()) wait(10);

    chassis->set(3000); //passively push into goal
    //copy the cone drop down method from skills_test because it worked last comp


    //TODO TEMPORARILY COMMENT IT OUT, CLAW IS KINDA BROKEN  RIGHT NOW
    //-150 is the down position being used so far, subject to change tho
    (lift->moveTo(-50, Units::AUTO, 0.5))->schedule(); // bring lift down into goal hole, 0.8s max
    wait(250);
    claw->spinSuction(0); //stop the suction
    claw->spin(9000); //open wide 
    wait(150);
    claw->spin(0); //open wide 
    chassis->set(0); // stop pushing back
}

void go_to_first_cone(drivetrain* chassis, Lift* lift, Claw* claw){

    //back up a bit as to not hit the goal, make this move asnychronous
    Command* back_up = chassis->moveForward(6.9, true, 120, 1); //just get out of the way
    back_up->schedule();
    wait(400); //wait til we get out of goal to open claw completely
    lift->moveTo(50)->schedule();
    claw_full_open(claw); //open so we can get new cone
    while(back_up->scheduled()) wait(20);
    
    //get to first cone and slow down as to not knock it over
    //go slow
    // claw->spinSuction(8000);
    claw->spinSuction(8000);
    await(chassis->moveToPointZoned(-29.8, -21, 0, 6.7, 18, 0, false, Speed::NORMAL, Units::AUTO_TIME, Units::AUTO, 6));
    //now that the pin is there, close the claw
    grab_cone(lift, claw);
}

void go_to_first_goal_after_first_cone(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw){
    Command* lift_up = lift->moveTo(-800); //probably where the first cone position is

    await(chassis->rotate_to_point(-42.2, -21.7, 0, false, Units::AUTO_TIME, 4, 80)); //wait til we turn first so that the lift doesn't screw up turning
    seed_y_from_wall(chassis, wallLoc, 5);
    lift_up->schedule();
    Command* to_goal = chassis->moveToPoint(-42.2, -21.5, 0, false, Speed::NORMAL, 1.2, Units::AUTO, 0);
    to_goal->schedule();
    while(to_goal->scheduled() && chassis->gpos().x > -40.4) wait(10);
    if(to_goal->scheduled()) to_goal->cancel();
    while(to_goal->scheduled()) wait(10);
    chassis->set(1500);
    while(lift_up->scheduled()) wait(10);
    claw->stopSuction();
    Command* drop = lift->moveBy(500, Units::AUTO, 0.8, 60);
    drop->schedule();
    while(drop->scheduled() && lift->getAngle() < -408.5) wait(10);
    claw_full_open(claw);
    chassis->set(0);
}

void go_to_second_cone(drivetrain* chassis, Lift* lift, Claw* claw){
    lift->moveTo(0, Units::AUTO, Units::AUTO_TIME, 80)->schedule(); //keep on floor
    await(chassis->moveForward(8, true, 60, 0, Units::AUTO_TIME, 1, 20));
    claw_full_open(claw);
    claw->spinSuction(8000);
    Pose cone2 = brake_point(chassis, -47.33, -47.89, 1.5);
    Command* to_cone = chassis->moveToPointZoned(cone2.x, cone2.y, 0, 7.4, 20, 0, false, Speed::NORMAL, Units::AUTO_TIME, Units::AUTO, 6);
    to_cone->schedule();
    while(to_cone->scheduled() && chassis->gpos().distance(cone2) > 7.4) wait(10);
    grip_cone(claw)->schedule();
    while(to_cone->scheduled()) wait(10);
    wait(200);
     lift->moveTo(CONE_CARRY_HEIGHT)->schedule();
}

void go_to_first_goal_after_second_cone(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw){
    await(chassis->rotate_to_point(-46, -24.1, 0, false, Units::AUTO_TIME, 4, 80));
    wait(60);
    seed_x_from_wall(chassis, wallLoc, 3);
    seed_y_from_wall(chassis, wallLoc);
    Command* lift_up = lift->moveTo(-1100);
    lift_up->schedule();
    await(chassis->moveToPoint(-46, -31.4, 0, false, Speed::NORMAL, 1.2, Units::AUTO, Units::AUTO, 0, 25));
    while(lift_up->scheduled()) wait(10);
    claw->stopSuction();
    Command* drop = lift->moveBy(600, Units::AUTO, 0.8, 60);
    drop->schedule();
    while(drop->scheduled() && lift->getAngle() < -852) wait(10);
    claw_full_open(claw); //we've dropped claw

    lift->moveTo(0, Units::AUTO, Units::AUTO_TIME, 80)->schedule(); //ok set up position for third cone now

    wait(60);
    wallLoc->reset_pose(0.9f); //reset wall position cuz we in good position
}

void go_to_third_cone(drivetrain* chassis, Lift* lift, Claw* claw){
    // Command* back_up = chassis->moveForward(6.9, true, 120, 1); //just get out of the way
    // back_up->schedule();
    // wait(400); //wait til we get out of goal to open claw completely
    // lift->moveTo(50)->schedule();
    // claw_full_open(claw); //open so we can get new cone
    // while(back_up->scheduled()) wait(20);

    lift->moveTo(0, Units::AUTO, Units::AUTO_TIME, 80)->schedule();
    await(chassis->moveToPoint(-47.3, -34.8, 0, true)); //THIS IS BACKWARDS
    await(chassis->rotate(140));
    claw->spin(-1500); //just close the claw with raw V
    claw->spinSuction(0);

    await(chassis->moveToPointZoned(-60.5, -28.1, 0, 4.2, 10, 0, false, Speed::NORMAL, Units::AUTO_TIME, Units::AUTO, 6, 0, 15));

    claw->spin(0);
    Command* swing = chassis->swing(-164, DriveSide::LEFT, false, 55, 0, 0, 0.6);
    swing->schedule();
    wait(150);
    claw->spinSuction(12000);
    claw->spin(4000); //"open up" the claw slighlty to push undesired cones out of the way
    while(swing->scheduled()) wait(10);
    wait(200);
    claw->spin(-CONE_GRIP_MV-1500); //close while lifting up
    await(lift->moveTo(CONE_CARRY_HEIGHT-175)); //lift this extra high so that it clears everything

    //ok we got the tricky cone somewhat in the mouth of the claw now, we just need to 
    //back up slowly so that we can get out of the way and not lose the cone etc.

    //split this into first a rotate, then another movetopoint. the rotate is really fast right now, so the seperate rotate
    //should be max speed 20. 
    await(chassis->moveToPoint(-60, -32.89, 0, true, Speed::NORMAL, Units::AUTO_TIME, Units::AUTO, Units::AUTO, 0, 25)); //lets see if this reliably extracts the cone

}

void go_to_first_goal_after_third_cone(drivetrain* chassis, Lift* lift, Claw* claw){
    Command* lift_up = lift->moveTo(-1667.5);
    lift_up->schedule();
    wait(300);
    Pose score = brake_point(chassis, -48, -24, 7.4);
    await(chassis->moveToPoint(score.x, score.y, 0, false, Speed::NORMAL, 1.2, Units::AUTO, Units::AUTO, 0, 25));
    chassis->set(3000); //keep pushing forward
    while(lift_up->scheduled()) wait(10);
    claw->stopSuction();
    Command* drop = lift->moveBy(600, Units::AUTO, 0.8, 60);
    drop->schedule();
    while(drop->scheduled() && lift->getAngle() < -1228) wait(10);
    claw_full_open(claw);
    lift->moveTo(0, Units::AUTO, Units::AUTO_TIME, 80)->schedule(); 
        //quickly move back a lil so we don't hit goal with our chassis while turning
    await(chassis->moveForward(4, true, 120, 1));
}

void go_to_matchloader(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw, int turn_speed){

    double good_y=-58.4;
    //leave early exit range = 1 for this because this just needs to get us back near the 
    //matchloader, not exactly there there
    await(chassis->moveToPoint(-49.5, good_y, 1, true)); //this coord will probably be changed a lot (tuning)

    wait(60);
    seed_y_from_wall(chassis, wallLoc);

    await(chassis->rotate_to_point(-72.5, good_y, 0, false, Units::AUTO_TIME, 4, turn_speed));

    wait(60);

    //lot of boilerplate, but just test whether resetting with Y will help pos
    seed_y_from_wall(chassis, wallLoc);
    seed_x_from_wall(chassis, wallLoc);

    //leave this async so that we can open claw and do other stuff, COORDS STILL NEED TUNING
    Command* to_loader = chassis->moveToPoint(-59.6, -58.8);
    claw->spinSuction(8000);
    to_loader->schedule(); //go to matchloader to pick up that juicy cone
    claw_full_open(claw);
    lift->moveTo(0)->schedule();  //lift should be zero
    while(to_loader->scheduled() && chassis->gpos().x > -57) wait(10);//tune this -61 coord, im just going on intuitivon
    grip_cone(claw)->schedule();

}

void go_to_first_goal_after_matchloader(drivetrain* chassis, Lift* lift, Claw* claw, double up_height, double release_height){
    claw->spinSuction(8000);
    Command* back_move = chassis->moveToPoint(-51.7, -58.4, 1, true, Speed::NORMAL, Units::AUTO_TIME, Units::AUTO, 4);
    back_move->schedule();
    wait(350);
    lift->moveTo(CONE_CARRY_HEIGHT)->schedule(); //should already be here
    while(back_move->scheduled()) wait(10);
    await(chassis->rotate_to_point(-48, -24.1, 0, false, Units::AUTO_TIME, 4));
    Command* height = lift->moveTo(up_height, Units::AUTO, 1.1);
    height->schedule();
    wait(up_height <= PIN5_UP ? 590 : 450);
    await(chassis->moveToPointZoned(-47.2, -31.5, 0, up_height <= PIN5_UP ? 12 : 6, 27, 0, false, Speed::NORMAL, Units::AUTO_TIME, Units::AUTO, Units::AUTO, 0, 0));
    chassis->set(-100);
    while(height->scheduled()) wait(10);
    claw->stopSuction();
    if(up_height <= PIN5_UP){
        chassis->set(0);
        await(chassis->moveForward(1, true, 60));
    }
    Command* drop = lift->moveBy(600, Units::AUTO, 0.8, 60);
    drop->schedule();
    while(drop->scheduled() && lift->getAngle() < release_height) wait(10);
    claw_full_open(claw);
    wait(100); //wait 100 after opening claw
    chassis->set(0); 
    //back out concurrently while lowering claw so we don't hit pins
    Command* back_out = chassis->moveForward(5, true, 60);
    back_out->schedule();
    lift->moveTo(0, Units::AUTO, Units::AUTO_TIME, 80)->schedule();
    while(back_out->scheduled()) wait(10);
}

void go_to_second_goal_and_score(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw, double up_height, double release_height, int claw_open_mv, int pre_score_wait_ms){
    Command* back_move = chassis->moveToPointZoned(-46, -58.5, 0, 2, 20, 1, true, Speed::NORMAL, Units::AUTO_TIME, Units::AUTO, 6);
    back_move->schedule();
    wait(600);
    lift->moveTo(CONE_CARRY_HEIGHT)->schedule();
    while(back_move->scheduled()) wait(10);
    await(chassis->rotate_to_point(-24, -48, 0, false, Units::AUTO_TIME, 5, 80));
    Command* height = lift->moveTo(up_height);
    height->schedule();
    wait(up_height <= -1530 ? 200 : up_height <= -1230 ? 100 : 0);

    await(chassis->moveToPoint(-29.72, -49.95, 0, false, Speed::NORMAL, Units::AUTO_TIME, Units::AUTO, Units::AUTO, 0, 25));
    chassis->set(1000);
    while(height->scheduled()) wait(10);
    wait(pre_score_wait_ms);
    claw->stopSuction();
    Command* drop = lift->moveTo(std::min(up_height + 600, LiftPos::DOWN), Units::AUTO, 0.8, 60); //make sure we can't go past 0 (like 200-300)
    drop->schedule();
    while(drop->scheduled() && lift->getAngle() < release_height) wait(10);
    claw->spin(claw_open_mv);
    wait(100);
    chassis->set(0);
    Command* back_out = chassis->moveForward(3, true, 60);
    back_out->schedule();
    lift->moveTo(0, Units::AUTO, Units::AUTO_TIME, 80)->schedule();
    while(back_out->scheduled()) wait(10);
}

void go_to_second_goal_and_score_but_alligned(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw, double up_height, double release_height, int pre_score_wait_ms, int lift_wait_ms){
    //drive back 3 inches for the sole purpose of getting out of matchloader way. motion chain to next movement(dont spend much time on this). early exit range =1
    await(chassis->moveForward(3, true, 60, 1, Units::AUTO_TIME, Units::AUTO, 20));

    //movetopoint back to -41.625 -46
    double align_x = -41.625;
    double align_y = -46;
    await(chassis->moveToPoint(align_x, align_y, 0, true));

    //rotate to -24 -48 (face goal)
    await(chassis->rotate_to_point(-24, -48, 0, false, Units::AUTO_TIME, 6));

    //raise lift (this is gonna be at max height just so you know, but still take the arg)
    Command* height = lift->moveTo(up_height);
    height->schedule();
    wait(lift_wait_ms);

    //go to -30 -48 drive up to goal
    await(chassis->moveToPoint(-31.8, -47.5, 0, false, Speed::NORMAL, Units::AUTO_TIME, Units::AUTO, Units::AUTO, 0, 25));

    //do the scoring thingy, but dont move back (planning to add custom code that goes and grabs teh extraneous cone)
    chassis->set(1000);
    while(height->scheduled()) wait(10);
    wait(pre_score_wait_ms);
    claw->stopSuction();
    Command* drop = lift->moveTo(std::min(up_height + 600, LiftPos::DOWN), Units::AUTO, 0.8, 60);
    drop->schedule();
    while(drop->scheduled() && lift->getAngle() < release_height) wait(10);
    claw_full_open(claw);
    wait(100);
    chassis->set(0);
}

void go_to_third_cone_mirrored(drivetrain* chassis, Lift* lift, Claw* claw){
    lift->moveTo(0, Units::AUTO, Units::AUTO_TIME, 80)->schedule();
    await(chassis->moveToPoint(-34.8, -47.3, 0, true));
    await(chassis->rotate(-50));
    claw->spin(-1500);
    claw->spinSuction(0);

    await(chassis->moveToPointZoned(-27.5, -61.1, 0, 4.2, 10, 0, false, Speed::NORMAL, Units::AUTO_TIME, Units::AUTO, 6, 0, 15));

    claw->spin(0);
    Command* swing = chassis->swing(-106, DriveSide::RIGHT, false, 55, 0, 0, 0.6);
    swing->schedule();
    wait(150);
    claw->spinSuction(12000);
    claw->spin(1000);
    while(swing->scheduled()) wait(10);
    wait(200);
    claw->spin(-CONE_GRIP_MV); //close while lifting up
    await(lift->moveTo(CONE_CARRY_HEIGHT-175)); //lift this extra high so that it clears everything 
    await(chassis->rotate_to_point(-32.89, -60, 0, true, Units::AUTO_TIME, Units::AUTO, 20));
}

void flip_toggle_second_side(drivetrain* chassis, Lift* lift, Claw* claw){
    await(chassis->moveToPoint(4.1, -58.2, 1));
    (lift->moveTo(-251, Units::AUTO, Units::AUTO_TIME, 80))->schedule();
    await(chassis->rotate(90, 0, Units::AUTO_TIME, 4));
    
        await(chassis->moveToPoint(chassis->gpos().x, -63.5, 1, true, Speed::NORMAL, 0.8));
        chassis->set(-2500);
    await(lift->moveTo(-200, Units::AUTO, Units::AUTO_TIME, 80));
    await(chassis->moveForward(6, false, 60));
}
