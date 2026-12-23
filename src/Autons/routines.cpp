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

bool seed_y_from_wall(drivetrain* chassis, WallLocalization* wallLoc, double max_err){
    Pose p = chassis->gpos();
    float theta = radToDeg(p.theta);
    float dev = std::fabs(std::remainder(theta, 90.0f));
    if(dev > 30) return false;
    double dist_y = wallLoc->get_dist_from_wall(wallLoc->get_side_facing_front(theta) - 2, theta);
    if(dist_y == 9999 || dist_y == PROS_ERR) return false;
    double seed_y = -(70 - dist_y);
    if(std::fabs(seed_y - p.y) > max_err) return false;
    chassis->setPose(p.x, seed_y);
    return true;
}

bool seed_x_from_wall(drivetrain* chassis, WallLocalization* wallLoc, double max_err, double bias_rate, double max_angle){
    Pose p = chassis->gpos();
    float theta = radToDeg(p.theta);
    if(std::fabs(std::remainder(theta, 90.0f)) > max_angle) return false; //if its turned too much then nah, don't risk it
    double dist_x = wallLoc->get_dist_from_wall(wallLoc->get_side_facing_front(theta) + 1, theta); //raw calculation using walloc class
    if(dist_x == 9999 || dist_x == PROS_ERR) return false;
    double seed_x = -(70 - dist_x);
    seed_x += chassis->get_lateral_velocity() * std::cos(p.theta) * 0.03; //reading is ~30ms old, so add the distance we moved since
    if(std::fabs(seed_x - p.x) > max_err) return false;
    chassis->setPose(p.x + (seed_x - p.x) * bias_rate, p.y);
    return true;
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
        lift->moveTo(-200),
        new InstantCommand([chassis]{ chassis->set(-3000); }),
        new Parallel({
            chassis->moveForward(5, false, 110, 0.9, 0.6, 0.5), //we want to save time and optimize, so higher settle range
            new Sequence({
                new WaitCommand(200), //wait for bot to move a little first
                //lift should brake after this, we don't want it drooping back down
                lift->moveTo(-550) //this should be done autonomously in line with moving forward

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
    wait(300); //ADDED FOR AUTON, NOT FOR SKILLS

    //TODO TEMPORARILY COMMENT IT OUT, CLAW IS KINDA BROKEN  RIGHT NOW
    //-150 is the down position being used so far, subject to change tho
    (lift->moveTo(-100, Units::AUTO, 0.5))->schedule(); // bring lift down into goal hole, 0.8s max
    wait(250);
    claw->spinSuction(0); //stop the suction
    claw->spin(11000); //open wide 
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
    Command* lift_up = lift->moveTo(-880); //probably where the first cone position is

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
    Command* to_cone = chassis->moveToPointZoned(cone2.x, cone2.y, 0, 8.4, 20, 0, false, Speed::NORMAL, Units::AUTO_TIME, Units::AUTO, 6);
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
    Command* lift_up = lift->moveTo(-1250);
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
    wallLoc->reset_pose(0.9f, 0.9f); //reset wall position cuz we in good position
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

    await(chassis->moveToPointZoned(-60, -28.6, 0, 4.2, 10, 0, false, Speed::NORMAL, Units::AUTO_TIME, Units::AUTO, 6, 0, 15));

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
    Command* lift_up = lift->moveTo(-1867.5);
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

void go_to_matchloader(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw, int turn_speed, bool first_pin){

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
    lift->moveTo(50)->schedule();  //lift should be zero
    double stop_x=-57;
    if(first_pin){
        stop_x=-56.5;
    }
    while(to_loader->scheduled() && chassis->gpos().x > stop_x) wait(10);//tune this -61 coord, im just going on intuitivon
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
    await(chassis->moveToPointZoned(-47.2, -31.5, 0, up_height <= PIN5_UP ? 12 : 15, 20, 0, false, Speed::NORMAL, Units::AUTO_TIME, Units::AUTO, Units::AUTO, 0, 0));
    chassis->set(-100);
    while(height->scheduled()) wait(10);
    claw->stopSuction();
    if(up_height <= PIN5_UP){
        chassis->set(0);
        await(chassis->moveForward(1, true, 60));
    }
    wait(400);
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
    wait(400);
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

    wait(230);
    chassis->set(0);
    claw->spinSuction(-800);
    Command* back_out = chassis->moveForward(3, true, 60);
    back_out->schedule();
    lift->moveTo(0, Units::AUTO, Units::AUTO_TIME, 80)->schedule();
    while(back_out->scheduled()) wait(10);
        claw->spinSuction(0);
}

void go_to_second_goal_and_score_but_alligned(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw, double up_height, double release_height, int pre_score_wait_ms, int lift_wait_ms){
    //drive back 3 inches for the sole purpose of getting out of matchloader way. motion chain to next movement(dont spend much time on this). early exit range =1
    await(chassis->moveForward(3, true, 60, 1, Units::AUTO_TIME, Units::AUTO, 20));
    lift->moveTo(-230)->schedule(); //make sure not touching ground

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
    await(chassis->moveToPoint(-31.8, -46.9, 0, false, Speed::NORMAL, Units::AUTO_TIME, Units::AUTO, Units::AUTO, 0, 25));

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
    await(chassis->moveToPoint(4, -53.2, 1));
    (lift->moveTo(-251, Units::AUTO, Units::AUTO_TIME, 80))->schedule();
    await(chassis->rotate(90, 0, Units::AUTO_TIME, 4));
    
    chassis->set(-5000);
    await(lift->moveTo(-240, Units::AUTO, Units::AUTO_TIME, 80));
    wait(700);
    await(chassis->moveForward(6, false, 60));
}
void test1_cycle(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw, bool last_cone){ //first method at cycling
    //back out, extreme motion chain into a turn, then steer into the matchloader off the wall sensors
    if(last_cone) wait(350); //give time for lift to go down all the way
    if(last_cone){
        constexpr double LOADER_Y = -59;
        auto square_up = [&]{
            await(chassis->rotate(180, 0, Units::AUTO_TIME, Units::AUTO, 80));
            wait(120);
            seed_y_from_wall(chassis, wallLoc);
            seed_x_from_wall(chassis, wallLoc);
        };

        await(chassis->moveToPoint(-48, LOADER_Y, 0, true, Speed::NORMAL, Units::AUTO_TIME, 0.5, Units::AUTO, 0, 40));
        square_up();
        if(std::fabs(chassis->gpos().y - LOADER_Y) > 0.5){
            await(chassis->moveToPoint(-40, LOADER_Y, 0, true, Speed::NORMAL, Units::AUTO_TIME, 0.5, Units::AUTO, 0, 30));
            square_up();
        }

        int lift_wait_start = pros::millis();
        while(lift->getAngle() < -60 && pros::millis() - lift_wait_start < 1500) wait(10);

        claw->spinSuction(8000);
        Command* straight_in = chassis->moveToPoint(-60.5, chassis->gpos().y, 0, false, Speed::NORMAL, 2, 0.5, Units::AUTO, 0, 20);
        straight_in->schedule();
        while(straight_in->scheduled() && chassis->gpos().x > -58.5) wait(10);
        grip_cone(claw)->schedule();
        while(straight_in->scheduled()) wait(10);
        wait(200);
        return;
    }
    //doesn't need to be fast, just chained well into the turn. min speed = 38 in/s, early exit = 14 in
    //1.3x accel for this move only, then NORMAL goes back to what it was
    MotionParams normal = chassis->get_lateral_params(Speed::NORMAL);
    MotionParams quick = normal;
    quick.accel *= 1.3;
    chassis->set_speeds_lateral(Speed::NORMAL, quick);
    Command* back_out = chassis->moveToPoint(-48.4, -57, 14, true, Speed::NORMAL, Units::AUTO_TIME, Units::AUTO, Units::AUTO, 38);
    chassis->set_speeds_lateral(Speed::NORMAL, normal);
    await(back_out);
    claw->spinSuction(8000);

    //turn in place to 180. no settling, exits 10 deg early because the next movetopoint will dynamically steer anyways
    await(chassis->rotate(180, 12, Units::AUTO_TIME, Units::AUTO, 127,20)); //set min speed so that we save momentum

    //y bias rate way up (0-1 scale) so wall sensors dominate, we basically need the robot to steer based off wall position right now
    wallLoc->yBiasRate = 0.55;
    //turn gate = 180 so it never turns first, it just steers while driving
    //last 6 inches capped at 25 in/s, concurrent so we can do the x reset and claw below while it drives
    Command* to_loader = chassis->moveToPointZoned(-60.5, -59, 0, 6, 25, 0, false, Speed::NORMAL, Units::AUTO_TIME, Units::AUTO, 180);
    Pose start = chassis->gpos();
    to_loader->schedule();

    bool x_reset = false;
    int last_x_seed = 0;
    bool claw_closed = false;
    while(to_loader->scheduled()){
        Pose p = chassis->gpos();
        double heading = std::fmod(std::fmod(radToDeg(p.theta), 360.0) + 360.0, 360.0);

        //heading is relatively stable and we're low enough, so reset x. first one is 100%, every new reading after that is 55%
        if(heading > 175 && heading < 190 && p.y < -59 && pros::millis() - last_x_seed >= 35){
            if(seed_x_from_wall(chassis, wallLoc, 1.75, x_reset ? 0.55 : 1.0)){ //we have to call walloc instead of passively setting bias rate to 0.55, becuuase I'm too lazy to write up a setting that turns off corner check
                x_reset = true;
                last_x_seed = pros::millis();
            }
        }

        //if x reset worked trust pose for when to close the claw, otherwise fall back on distance travelled
        bool at_loader = x_reset ? p.x < -58.5 : start.distance(p) > 7;
        if(!claw_closed && at_loader){
            grip_cone(claw)->schedule();
            claw_closed = true;
        }
        wait(10);
    }
    if(!claw_closed) grip_cone(claw)->schedule(); //never got there, close anyways
    wallLoc->yBiasRate = WallLocalization::kDefaultBiasRate; //back to normal
}

void go_to_matchloader_after_second_goal(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw){
    claw->spinSuction(8000);

    constexpr bool FORCE_RESET_NEAR_180 = false;
    auto force_reset = [&](bool& x_done, bool& y_done){
        if(!FORCE_RESET_NEAR_180) return;
        double off = std::fabs(std::remainder(radToDeg(chassis->gpos().theta) - 180, 360.0));
        if(off > 5) return;
        if(!x_done) x_done = seed_x_from_wall(chassis, wallLoc, 1000, 1.0, 45);
        if(!y_done) y_done = seed_y_from_wall(chassis, wallLoc, 1000);
    };

    bool swing_x_forced = false;
    bool swing_y_forced = false;
    Command* swing = chassis->swing(180, DriveSide::RIGHT, true, 127, 20, 40);
    swing->schedule();
    while(swing->scheduled()){
        force_reset(swing_x_forced, swing_y_forced);
        wait(10);
    }

    wallLoc->yBiasRate = 0.55;

    Command* to_loader = chassis->moveToPointZoned(-60.5, -58.3, 0, 6, 25, 0, false, Speed::NORMAL, Units::AUTO_TIME, Units::AUTO, 180, 0, 0, false, true);
    Pose start = chassis->gpos();
    to_loader->schedule();

    bool x_reset = false;
    int last_x_seed = 0;
    bool claw_closed = false;
    bool x_forced = false;
    bool y_forced = false;
    while(to_loader->scheduled()){
        bool x_was_forced = x_forced;
        force_reset(x_forced, y_forced);
        if(x_forced && !x_was_forced){
            x_reset = true;
            last_x_seed = pros::millis();
        }

        Pose p = chassis->gpos();
        double heading = std::fmod(std::fmod(radToDeg(p.theta), 360.0) + 360.0, 360.0);

        if(heading > 178 && heading < 190 && p.y < -57 && pros::millis() - last_x_seed >= 35){
            if(seed_x_from_wall(chassis, wallLoc, x_reset ? 1.75 : 3, x_reset ? 0.55 : 1.0)){
                x_reset = true;
                last_x_seed = pros::millis();
            }
        }

        bool at_loader = x_reset ? p.x < -58.5 : start.distance(p) > 7.6;
        if(!claw_closed && at_loader){
            grip_cone(claw)->schedule();
            claw_closed = true;
        }
        wait(10);
    }
    if(!claw_closed) grip_cone(claw)->schedule();
    wallLoc->yBiasRate = WallLocalization::kDefaultBiasRate;
}

void massive_cycle_testing(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw, bool last_cone, double lift_height, double lift_release){
    test1_cycle(chassis, wallLoc, lift, claw, last_cone);
} //this is just a massive function to test how to get the fastest cycling time possible reliably

void go_to_first_goal_after_matchloader_test(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw, double lift_height, double lift_release){ //this part goes after the going to matchloader(massive cycle testing)
    //basically we're applying same principles as test1_cycle

    //back up. no initial turn(all steering), i dont really care that it gets all the way there, as long as it backs up
    Command* back_up = chassis->moveToPoint(-55, -59.4, 3, true, Speed::NORMAL, Units::AUTO_TIME, Units::AUTO, 180, 35);
    back_up->schedule();

    //the moment we pass -57, lift the lift to -350
    while(back_up->scheduled() && chassis->gpos().x < -57) wait(10);
    lift->moveTo(-350)->schedule();
    while(back_up->scheduled()) wait(10);

    //swing to 90 locking left side. reverse = true so it goes the short way (right side drives backwards)
    await(chassis->swing(90, DriveSide::LEFT, true, 90, 20, 4));

    //back sensor/y axis bias rate up while we drive forward
    wallLoc->yBiasRate = 0.35;

    //max speed 40 and 0.7x accel for this move only, we're high up and its hella wobbly
    MotionParams normal = chassis->get_lateral_params(Speed::NORMAL);
    MotionParams gentle = normal;
    gentle.accel *= 0.6;
    chassis->set_speeds_lateral(Speed::NORMAL, gentle);
    Command* to_goal = chassis->moveToPoint(-46.2, -29.5, 0, false, Speed::NORMAL, 1.9, Units::AUTO, 180, 0, 30);
    chassis->set_speeds_lateral(Speed::NORMAL, normal);
    Command* lift_up = lift->moveTo(lift_height, 40, 2);
    lift_up->schedule(); //go up to scoring height while we drive
    to_goal->schedule();

    //once we're past y = -48.67, reset x once with 100%, then set x bias rate to 0.55
    //only thing is, we could accidentally scan matchloader and destroy our position, so only do it within 15 deg of 90
    bool x_reset = false;
    while(to_goal->scheduled()){
        Pose p = chassis->gpos();
        bool straight = std::fabs(std::remainder(radToDeg(p.theta) - 90, 360.0)) < 15;
        if(!x_reset && p.y > -48.67 && straight && seed_x_from_wall(chassis, wallLoc, 1.75, 1.0, 15)){
            x_reset = true;
            wallLoc->xBiasRate = 0.55;
        }
        wait(10);
    }
    wallLoc->xBiasRate = WallLocalization::kDefaultBiasRate; //back to normal
    wallLoc->yBiasRate = WallLocalization::kDefaultBiasRate; //back to normal

    await(chassis->moveForward(1.5, true, 30, 0, 0.6, 0.3));

    //awesome, we're at goal now
    //lower the lift slowly, power capped at 45/127. if it goes down too fast it will spill over cone
    while(lift_up->scheduled()) wait(10);
    claw->stopSuction();
    Command* drop = lift->moveTo(lift_release, 30, 0.8, 45);
    wait(250);
    drop->schedule();
    while(drop->scheduled() && lift->getAngle() < lift_release - 30) wait(10);
    claw_full_open(claw);
    lift->moveTo(0, Units::AUTO, Units::AUTO_TIME, 80)->schedule();
    wait(100);
}

void go_to_second_goal_after_matchloader_test1(drivetrain* chassis, WallLocalization* wallLoc, Lift* lift, Claw* claw, double lift_height, double lift_release, bool lastGoal){ //we are now testing the second movement, we are going to cylce this 5x times
    //back up out of the matchloader and chain into the swing, no initial turn
    MotionParams normal = chassis->get_lateral_params(Speed::NORMAL);
    double speed_scale = lastGoal ? 0.8 : 1.0;
    int full_power = (int)(127 * speed_scale);
    MotionParams scaled = normal;
    scaled.cruise_vel *= speed_scale;
    MotionParams quick = scaled;
    quick.accel *= 2;
    chassis->set_speeds_lateral(Speed::NORMAL, quick);
    Command* back_up = chassis->moveToPoint(chassis->gpos().x + 4.6, chassis->gpos().y+5, 3, true, Speed::NORMAL, Units::AUTO_TIME, Units::AUTO, 180, 45,127,false,true);
    chassis->set_speeds_lateral(Speed::NORMAL, normal);
    back_up->schedule();
    while(back_up->scheduled() && chassis->gpos().x < -57) wait(10);
    bool lift_right_away = !lastGoal && lift_height >= PIN2_UP;
    Command* lift_up = lift->moveTo(lift_height, 40, 2);
    if(lift_right_away) lift_up->schedule();
    else lift->moveTo(lastGoal ? -800 : -350)->schedule();
    while(back_up->scheduled()) wait(10);

    //swing to the second goal
    await(chassis->swing(0, DriveSide::RIGHT, true, full_power, full_power, 90));
    if(!lift_right_away) lift_up->schedule();

    //go to the second goal
    wallLoc->yBiasRate = 0.45;
    wallLoc->yMinGate = 4.5;
    chassis->set_speeds_lateral(Speed::NORMAL, scaled);
    Command* to_goal = chassis->moveToPoint(-30, -48, 0, false, Speed::NORMAL, 1, Units::AUTO, 180, 0, 0, true, true);
    chassis->set_speeds_lateral(Speed::NORMAL, normal);
    await(to_goal);
    chassis->set(3000); //push into goal
    wallLoc->yBiasRate = WallLocalization::kDefaultBiasRate;
    wallLoc->yMinGate = 0;

    if(lastGoal){
        //back up 1.5 inches
        await(chassis->moveForward(1.5, true, 30, 0, 0.6, 0.3));
    }
    while(lift_up->scheduled()) wait(10);
    if(lift_height >= -750){
        pure_score(claw, lift, lift_height, true);
    } else {
        claw->stopSuction();
        Command* drop = lift->moveTo(lift_release, 30, 0.8, 60);
        drop->schedule();
        while(drop->scheduled() && lift->getAngle() < lift_release - 30) wait(10);
        claw_full_open(claw);
    }
    wait(lift_height < -1700 ? 350 : 100);
    (new Sequence({new WaitCommand(250), lift->moveTo(0, Units::AUTO, Units::AUTO_TIME, (int)(80 * speed_scale))}))->schedule();
    await(chassis->moveForward(3, true, 15, 0, 1, 0.3));
}


//-49.675

void pure_score(Claw* claw, Lift* lift, double lift_height, bool firstPin){
    claw->stopSuction();
    if(firstPin) await(lift->moveTo(400, 30, 0.4, 127, 80));
    Command* lift_up = firstPin ? lift->moveTo(-500) : lift->moveBy(-250);
    lift_up->schedule();
    claw_full_open(claw);
    while(lift_up->scheduled()) wait(10);
}