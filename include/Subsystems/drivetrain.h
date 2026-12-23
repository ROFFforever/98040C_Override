#pragma once
#include "CommandScheduler/subsystem.h"
#include "pros/rtos.hpp"
#include "pros/imu.hpp"
#include "pros/motor_group.hpp"
#include "Units.h"
#include "util/timer.h"
#include "pros/rotation.hpp"
#include "util/pose.h"
#include "Controllers/PID.hpp"
#include "Controllers/velocity_feed_forward.hpp"
#include "CommandScheduler/Sequence.h"
#include <functional>

class Rotate; //Need to have in order to build factory methods
class tank_motion_profile;
class Swing;

enum class Speed { SLOW, NORMAL, FAST }; //these are motion params(contains: initial velocity, end velocity, acceleration, and cruise velocity)
enum class DriveSide { LEFT, RIGHT };

class odom_wheel{
    public:
    double get_dist_delta();
    double get_dist();
    double prev_val;
    double current_val;
    odom_wheel(pros::Rotation* odom_sensor, double offset, double wheel_diameter) :
    odom_sensor(odom_sensor), offset(offset), wheel_diameter(wheel_diameter) {}
    pros::Rotation* odom_sensor;
    // signed distance (inches) from the tracking center, measured perpendicular
    // to the wheel's rolling direction. Sign convention (see update_pos - CCW frame):
    //   vert (forward-rolling) wheel: positive = mounted LEFT of center
    //   horiz (sideways-rolling) wheel: positive = mounted BEHIND center
    double offset;
    double wheel_diameter;
};

class drivetrain : public Subsystem{

    private:
        pros::MotorGroup* leftMotors;
        pros::MotorGroup* rightMotors;
        pros::Imu* imu;
        Pose pos; //robot pos, theta stored in radians
        float wheel_diamter; //in inches
        double wheelRPM; // actual output rpm of the wheel after external gearing, e.g. 450, 360

        //motion params for angular and lateral trapazoidal movements
        MotionParams lateral_slow, lateral_normal, lateral_fast;

        // last tick's readings, so periodic() can diff against them to get distance moved since last tick
        double prevLeftDist = 0;
        double prevRightDist = 0;

        double prevDriveDist = 0;
        bool driveDistInitialized = false;

        double getForwardDelta();

        // Lateral velocity: 2-tick delta of the primary drive-direction odom
        // reading (or, with no dead wheel, averaged L/R motor distance),
        // divided by measured dt - one differentiation of a single sensor
        // stream. 2 ticks, not 1: the rotation sensor only gives a new value
        // every ~20 ms on the 10 ms loop, so a 1-tick delta reads 0 then 2v
        // (seen in every camera run). older* = the reading 2 ticks back.
        double lastOdomDist = 0;
        uint32_t lastVelTickTime = 0;
        double olderOdomDist = 0;
        uint32_t olderVelTickTime = 0;
        double lastVel = 0;

        // Angular velocity: no history needed at all - see update_velocities(),
        // which reads the IMU's gyro rate directly instead of differentiating
        // tracked heading. A gyro measures angular velocity natively, so there's
        // no differentiation/noise-amplification step in the loop.
        double lastAngularVel = 0;

        double dummy_var;

        void update_velocities();
  


    public:
    odom_wheel* vert_odom = nullptr; //direction of drive, nullptr if no dead wheel present
    odom_wheel* horiz_odom = nullptr;
    Timer* ticks;
    velocity_feed_forward* ff_lateral;
    velocity_feed_forward* ff_angular;
    PID* residual_angular_pid;
    PID* residual_PID_lateral;

    //used for end of loop residual PID "pushers"
    int angular_kS = 0;
    int lateral_kS = 0;
    int curve_turn_mV = 8500;
    //simple drivetrain without odom tracking(manually track with drive)
    drivetrain(pros::MotorGroup* leftMotors, pros::MotorGroup* rightMotors, pros::Imu* imu, double wheel_diameter, double wheelRPM, PID* angular_pid);
    //Drivetrain with basic odom, if don't have a dead wheel, set nullptr
    drivetrain(pros::MotorGroup* leftMotors, pros::MotorGroup* rightMotors, pros::Imu* imu, double wheel_diameter, double wheelRPM, odom_wheel* vert_odom, odom_wheel* horiz_odom, PID* angular_pid, velocity_feed_forward* ff_lateral, velocity_feed_forward* ff_angular, PID* residual_PID_lateral);
    
    void periodic() override; //put localization in here
    //-127/127

    // Blocks (~2s) until the IMU finishes its startup self-calibration.
    // Call this once from initialize(), before anything reads imu->get_heading() -
    // during calibration it returns garbage, not a real heading.
    void calibrateIMU();

    //heading abiding to standard conventions(flips angle because vex does compass style)
    double getAngle();
    
    bool update_pos();

    Pose gpos(); //get pose of robot
    void setPose(double x, double y, double theta); //theta in radians
    void setPose(double x, double y); //set just x and y
    
    void setPctLeft(int percent);
    void setPctRight(int percent);
    //set milli voltage of both sides of drivetrain
    void set(int mV); 


    double get_lateral_velocity();
    double get_angular_velocity(); // rad/sec, differentiated from getAngle() the same way as get_lateral_velocity()
    void setVoltageLeft(int millivolts);
    void setVoltageRight(int millivolts);
    pros::MotorBrake getBrakeMode(DriveSide side);
    void setBrakeMode(DriveSide side, pros::MotorBrake mode);
    void brake(DriveSide side);

    //these are here for backup tracking in case dead wheel isn't available
    double getLeftDistance();  // total inches the left side has rolled since motor init/tare
    double getRightDistance(); // total inches the right side has rolled since motor init/tare
    double getDriveDistance(); // average of left+right motor distance (inches)
    int get_voltage_all(); // average voltage (mV) across all left+right motors
    int get_angular_voltage(); // (left - right)/2 (mV) - isolates rotational voltage, matches +turn = +left/-right convention

    void arcade(int throttle, int turn);

    // declare a function that takes a Speed
    MotionParams get_lateral_params(Speed speed);

    //Factory method for rotating the chassis
    //min_speed (out of 127, like max_speed) > 0 turns on motion chaining: output never tapers below it, exits when
    //within early_exit_range OR on crossing the target, and the motors keep running into the next motion. 0 = stop at target.
    Rotate* rotate(double target_ang, double early_exit_range = 0,
                    double max_time = Units::AUTO_TIME, double settle_range = Units::AUTO, int max_speed = 127, int min_speed = 0);

    //Same as above, but target_ang_supplier(degrees) is called at initialize() instead of now -
    //use this when the target depends on live pose(e.g. moveToPoint's heading-to-goal)
    Rotate* rotate(std::function<double()> target_ang_supplier, double early_exit_range = 0,
                    double max_time = Units::AUTO_TIME, double settle_range = Units::AUTO, int max_speed = 127, int min_speed = 0);

    //Factory method for turning to face a point (x,y) WITHOUT driving there - target heading is
    //resolved lazily from live pose, same as moveToPoint's rotate step. backwards=true faces the
    //robot's back toward the point instead of its front.
    Rotate* rotate_to_point(double x, double y, double early_exit_range = 0, bool backwards = false,
                    double max_time = Units::AUTO_TIME, double settle_range = Units::AUTO, int max_speed = 127, int min_speed = 0);

    //min_speed: same chaining behavior as rotate()
    Swing* swing(double target_ang, DriveSide locked_side, bool reverse = false, int max_speed = 127, int min_speed = 0,
                    double early_exit_range = 0, double max_time = Units::AUTO_TIME, double settle_range = Units::AUTO);

    tank_motion_profile* Tank_motion_profile(double x, double y, double early_exit_range = 0, Speed speed = Speed::NORMAL, double max_time=Units::AUTO_TIME, double settle_range = Units::AUTO, bool backwards = false, double min_speed = 0);

    //factory method that turns to the point and then moves toward it. Both using a trapazoidal motion profile
    //Uses a sequence under the hood. backwards=true backs into the point instead of driving there nose-first.
    //turn_gate(deg): heading error under this is fixed while driving instead of turning first. 0 = always turn and settle, 15 = old behavior.
    //min_speed(in/s) > 0 turns on motion chaining: the move plans to arrive at that speed and hands off on crossing the target
    //(or early_exit_range before it) with the motors still running; its turn step also keeps spinning instead of tapering. 0 = stop at target.
    //max_speed(in/s) > 0 caps the drive's cruise velocity below the Speed preset's. 0 = use the preset as-is.
    Sequence* moveToPoint(double x, double y, double early_exit_range = 0, bool backwards = false, Speed speed = Speed::NORMAL, double max_time = Units::AUTO_TIME, double settle_range = Units::AUTO, double turn_gate = Units::AUTO, double min_speed = 0, double max_speed = 0, bool turn_near_end = false, bool curve_drive = false);

    //Drives straight forward/backward `distance` inches relative to current position - no rotate step.
    //Uses Speed::NORMAL's accel/final_vel shape but overrides cruise_vel with maxSpeed (inches/sec).
    tank_motion_profile* moveForward(double distance, bool backwards, double maxSpeed, double early_exit_range = 0, double max_time = Units::AUTO_TIME, double settle_range = Units::AUTO, double min_speed = 0);
    //Same as moveToPoint / moveForward, but as ONE motion with slow zones instead of splicing a slow move onto a fast one:
    //the first slow_start inches and the last slow_end inches are capped at slow_speed(in/s), the middle runs at the
    //normal speed. Either zone can be 0. Robot crosses each zone boundary at slow_speed, so it's already slow when it gets there.
    Sequence* moveToPointZoned(double x, double y, double slow_start, double slow_end, double slow_speed, double early_exit_range = 0, bool backwards = false, Speed speed = Speed::NORMAL, double max_time = Units::AUTO_TIME, double settle_range = Units::AUTO, double turn_gate = Units::AUTO, double min_speed = 0, double max_speed = 0, bool turn_near_end = false, bool curve_drive = false);
    tank_motion_profile* moveForwardZoned(double distance, bool backwards, double maxSpeed, double slow_start, double slow_end, double slow_speed, double early_exit_range = 0, double max_time = Units::AUTO_TIME, double settle_range = Units::AUTO, double min_speed = 0);
    void set_speeds_lateral(Speed speed, MotionParams params);

};