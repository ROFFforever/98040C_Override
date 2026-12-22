#include "Subsystems/drivetrain.h"
#include <cmath>
#include <cstdint>
#include <string>
#include <format>
#include "Controllers/velocity_feed_forward.hpp"
#include "Telemetry/telemetry.h"
#include "util/mathUtils.h"
#include "Commands/tank_motion_profile.hpp"
#include "Commands/Rotate.h"
#include "Commands/Swing.h"

//average measured voltage (mV) across one side's motors
static int side_voltage(pros::MotorGroup* motors){
    std::vector<int32_t> volts = motors->get_voltage_all();
    if(volts.empty()) return 0;
    double sum = 0;
    for(int32_t v : volts) sum += v;
    return (int)(sum / volts.size());
}

//"[a, b, c]" list of one value per motor, for the per-motor telemetry line
template <typename T>
static std::string json_list(const std::vector<T>& vals){
    std::string out = "[";
    for(size_t i = 0; i < vals.size(); i++) out += (i ? ", " : "") + std::format("{}", vals[i]);
    return out + "]";
}

//total measured current draw (mA) across one side's motors
static int side_current(pros::MotorGroup* motors){
    int total = 0;
    for(int32_t a : motors->get_current_draw_all()) total += a;
    return total;
}

double odom_wheel::get_dist_delta(){
    if(odom_sensor != nullptr){ 
        get_dist();
        double delta = current_val- prev_val;
        prev_val = current_val;
        return delta;
    }
    return Units::ERROR; //odom_sensor not working
}
double odom_wheel::get_dist(){
    if(odom_sensor != nullptr){ 
        current_val = odom_sensor->get_position()* wheel_diameter * M_PI / 36000;
        return current_val;
    }
    return Units::ERROR; //odom_sensor not working
}
drivetrain::drivetrain(pros::MotorGroup* leftMotors, pros::MotorGroup* rightMotors, pros::Imu* imu, double wheel_diameter, double wheelRPM, PID* angular_pid) {
    this->leftMotors = leftMotors;
    this->rightMotors = rightMotors;
    this->imu = imu;
    this->wheel_diamter = wheel_diameter;
    this->wheelRPM = wheelRPM;
    this-> residual_angular_pid = angular_pid;
}

drivetrain::drivetrain(pros::MotorGroup* leftMotors, pros::MotorGroup* rightMotors, pros::Imu* imu, double wheel_diameter, double wheelRPM, odom_wheel* vert_odom, odom_wheel* horiz_odom, PID* angular_pid, velocity_feed_forward* ff_lateral, velocity_feed_forward* ff_angular, PID* residual_PID_lateral) {
    this->leftMotors = leftMotors;
    this->rightMotors = rightMotors;
    this->imu = imu;
    this->wheel_diamter = wheel_diameter;
    this->wheelRPM = wheelRPM;
    this->vert_odom = vert_odom;
    this->horiz_odom = horiz_odom;
    this-> residual_angular_pid = angular_pid;
    this->ff_lateral=ff_lateral;
    this->ff_angular=ff_angular;
    this->residual_PID_lateral=residual_PID_lateral;
}

double drivetrain::getLeftDistance() {
    std::vector<double> positions = leftMotors->get_position_all(); // degrees, one per motor in the group
    double sum = 0;
    for (double p : positions) sum += p;
    double avgRotations = (sum / positions.size()) / 360.0;
    double gearRatio = wheelRPM / Units::CARTRIDGE_RPM; // wheel speed vs. cartridge's native speed
    return avgRotations * (wheel_diamter * M_PI) * gearRatio;
}

double drivetrain::getRightDistance() {
    std::vector<double> positions = rightMotors->get_position_all();
    double sum = 0;
    for (double p : positions) sum += p;
    double avgRotations = (sum / positions.size()) / 360.0;
    double gearRatio = wheelRPM / Units::CARTRIDGE_RPM;
    return avgRotations * (wheel_diamter * M_PI) * gearRatio;
}

double drivetrain::getDriveDistance() {
    return (getLeftDistance() + getRightDistance()) / 2.0;
}

double drivetrain::getForwardDelta() {
    if (vert_odom != nullptr && vert_odom->odom_sensor != nullptr) {
        return vert_odom->get_dist_delta();
    }

    double dist = getDriveDistance();
    double delta = driveDistInitialized ? (dist - prevDriveDist) : 0.0;
    prevDriveDist = dist;
    driveDistInitialized = true;
    return delta;
}

void drivetrain::calibrateIMU(){
    if(imu == nullptr) return;

    imu->reset(); // despite the name, this STARTS calibration, non-blocking
    // is_calibrating() stays true for ~2s while the gyro/accel settle;
    // the get_status() check lets us bail out early if the sensor errors out
    // (e.g. unplugged) instead of looping forever
    do pros::delay(10);
    while(imu->get_status() != pros::ImuStatus::error && imu->is_calibrating());

    if(std::isnan(imu->get_heading()) || std::isinf(imu->get_heading())){
        TELEMETRY.debug("IMU calibration failed - heading is not a real number!");
    }
}

double drivetrain::getAngle(){
    //flip angle to match mathematical format
    return degToRad(-imu->get_rotation());
}

void drivetrain::periodic(){
    if(update_pos()){
        update_velocities();
    } else {
        TELEMETRY.debug("MISSING SENSOR");
    }

    if(TELEMETRY.isEnabled(Telemetry::Channel::Pose)){
        double vertDist = (vert_odom != nullptr && vert_odom->odom_sensor != nullptr) ? vert_odom->current_val : 0.0;
        double horizDist = (horiz_odom != nullptr && horiz_odom->odom_sensor != nullptr) ? horiz_odom->current_val : 0.0;
        //voltL/voltR: average measured motor voltage per side (mV), so camera runs can check kV and 12V saturation
        //ampL/ampR: total motor current per side (mA). battV/battA: battery voltage (mV) and current (mA) at the brain,
        //so a run shows whether the ~9V motor ceiling is battery sag (battV drops) or the motors limiting themselves (battV stays high)
        TELEMETRY.send(Telemetry::Channel::Pose, std::format("{{\"t\": {}, \"x\": {}, \"y\": {}, \"heading\": {}, \"vert\": {}, \"horiz\": {}, \"motorL\": {}, \"motorR\": {}, \"voltL\": {}, \"voltR\": {}, \"ampL\": {}, \"ampR\": {}, \"battV\": {}, \"battA\": {}}}\n",
            pros::millis(), pos.x, pos.y, radToDeg(pos.theta), vertDist, horizDist, getLeftDistance(), getRightDistance(),
            side_voltage(leftMotors), side_voltage(rightMotors), side_current(leftMotors), side_current(rightMotors),
            pros::battery::get_voltage(), pros::battery::get_current()));

        //per-motor line every 50ms (port order as in the MotorGroup): applied voltage (mV), current (mA),
        //current limit (mA), temperature (C). Shows whether one motor (e.g. a 5.5W one) or heat is what caps a side
        static uint32_t lastMotorLog = 0;
        uint32_t nowMs = pros::millis();
        if(nowMs - lastMotorLog >= 50){
            lastMotorLog = nowMs;
            TELEMETRY.send(Telemetry::Channel::Pose, std::format(
                "{{\"t\": {}, \"motors\": true, \"vL\": {}, \"vR\": {}, \"aL\": {}, \"aR\": {}, \"limL\": {}, \"limR\": {}, \"tempL\": {}, \"tempR\": {}}}\n",
                nowMs, json_list(leftMotors->get_voltage_all()), json_list(rightMotors->get_voltage_all()),
                json_list(leftMotors->get_current_draw_all()), json_list(rightMotors->get_current_draw_all()),
                json_list(leftMotors->get_current_limit_all()), json_list(rightMotors->get_current_limit_all()),
                json_list(leftMotors->get_temperature_all()), json_list(rightMotors->get_temperature_all())));
        }
        }
}

void drivetrain::setPctLeft(int pct){
    leftMotors->move(pct);
}
void drivetrain::setPctRight(int pct){
    rightMotors->move(pct);
}

void drivetrain::setVoltageLeft(int millivolts){
    leftMotors->move_voltage(millivolts);
}
void drivetrain::setVoltageRight(int millivolts){
    rightMotors->move_voltage(millivolts);
}

pros::MotorBrake drivetrain::getBrakeMode(DriveSide side){
    pros::MotorGroup* motors = side == DriveSide::LEFT ? leftMotors : rightMotors;
    return motors->get_brake_mode();
}

void drivetrain::setBrakeMode(DriveSide side, pros::MotorBrake mode){
    pros::MotorGroup* motors = side == DriveSide::LEFT ? leftMotors : rightMotors;
    motors->set_brake_mode_all(mode);
}

void drivetrain::brake(DriveSide side){
    pros::MotorGroup* motors = side == DriveSide::LEFT ? leftMotors : rightMotors;
    motors->brake();
}

//assume we have at least one tracking device
bool drivetrain::update_pos(){
    //use standard method from Pilons.
    //Get delta_x and delta_y. 
    //Use delta_x and y to create a chord(assume robot drives in chords) and find the chord_x and chord_y
    //rotate the chord x and y onto the global frame(rotational matrix)
    //standard mathematical model for angles(positive x = 0 degrees; Increasing angles = counter clockwise)

    //raw theta in rads, already flipped to counterclockwise-positive by getAngle()
    double rawTheta = getAngle();

    //find change in positional values
    //vert wheel rolls along the drive direction -> robot-forward = local +x
    //horiz wheel rolls sideways -> robot-left = local +y
    double delta_forward = getForwardDelta();
    double delta_left = (horiz_odom != nullptr && horiz_odom->odom_sensor != nullptr) ? horiz_odom->get_dist_delta() : 0.0;
    double delta_theta = angleDifference(rawTheta, pos.theta);

    //update current robot heading
    pos.theta = rawTheta;

    //find change in the local frame by calculating delta x y of chord created by dead wheel and imu delta
    double local_x, local_y;

    double forward_offset = (vert_odom != nullptr && vert_odom->odom_sensor != nullptr) ? vert_odom->offset : 0.0;
    double left_offset = (horiz_odom != nullptr && horiz_odom->odom_sensor != nullptr) ? horiz_odom->offset : 0.0;

    //if angle hasn't changed then must be linear
    if(delta_theta == 0){
        local_x = delta_forward;
        local_y = delta_left;
    }else{ //if angle has changed do chord math
    local_x = 2 * std::sin(delta_theta / 2) * (delta_forward / delta_theta + forward_offset);
    local_y = 2 * std::sin(delta_theta / 2) * (delta_left / delta_theta + left_offset);
    }
    
    //global x and y(rotate the vector)
    //use midpoint angle for better accuracy
    double avgHeading = pos.theta - delta_theta / 2;

    //use the Pose.rotate method instead of writing the rotational matrix
    Pose global_delta = Pose(local_x, local_y).rotate(avgHeading);
    pos.x += global_delta.x;
    pos.y += global_delta.y;

    return true;
}

void drivetrain::update_velocities(){
    uint32_t now = pros::millis();

    // Raw signed distance for this tick: prefer the vert dead wheel (already
    // signed forward-positive by construction, see odom_wheel's comment) so
    // this is one plain differentiation of one sensor - no chord math, no
    // heading projection. Falls back to averaged motor distance if there's no dead wheel.
    double rawDist = (vert_odom != nullptr && vert_odom->odom_sensor != nullptr)
                          ? vert_odom->current_val
                          : getDriveDistance();

    // Differenced over the last 2 ticks (~20 ms), which always spans exactly one
    // rotation sensor update. A 1-tick delta alternates 0 / 2v (see drivetrain.h).
    if(olderVelTickTime == 0){
        lastVel = 0;
    }else{
        double dt = (now - olderVelTickTime) / 1000.0;
        if(dt > 0) lastVel = (rawDist - olderOdomDist) / dt;
    }
    olderOdomDist = lastOdomDist;
    olderVelTickTime = lastVelTickTime;
    lastOdomDist = rawDist;
    lastVelTickTime = now;

    // Gyro rate is angular velocity as the sensor's native physical quantity -
    // reading it directly needs no differentiation at all, unlike deriving it
    // from tracked heading. gyro z is already CCW-positive (run_50: negating it read backwards vs getAngle())
    lastAngularVel = imu != nullptr ? degToRad(imu->get_gyro_rate().z) : 0;
}

void drivetrain::setPose(double x, double y, double theta){
    pos.x=x;
    pos.y=y;
    pos.theta=theta;
    imu->set_rotation(-radToDeg(theta));
}
void drivetrain::setPose(double x, double y){
    pos.x=x;
    pos.y=y;
}

void drivetrain::arcade(int throttle, int turn){
    int leftPct = throttle + turn;
    int rightPct = throttle - turn;

    setPctLeft(leftPct);
    setPctRight(rightPct);
}
double drivetrain::get_lateral_velocity(){
    return lastVel; //inches/sec
}
int drivetrain::get_voltage_all(){
    std::vector<int32_t> leftVoltages = leftMotors->get_voltage_all();
    std::vector<int32_t> rightVoltages = rightMotors->get_voltage_all();
    double sum = 0;
    for(int32_t v : leftVoltages) sum += v;
    for(int32_t v : rightVoltages) sum += v;
    return (int)(sum / (leftVoltages.size() + rightVoltages.size())); //millivolts
}

double drivetrain::get_angular_velocity(){
    return lastAngularVel; //rad/sec
}

int drivetrain::get_angular_voltage(){
    std::vector<int32_t> leftVoltages = leftMotors->get_voltage_all();
    std::vector<int32_t> rightVoltages = rightMotors->get_voltage_all();
    double leftSum = 0, rightSum = 0;
    for(int32_t v : leftVoltages) leftSum += v;
    for(int32_t v : rightVoltages) rightSum += v;
    double leftAvg = leftSum / leftVoltages.size();
    double rightAvg = rightSum / rightVoltages.size();
    return (int)((rightAvg - leftAvg) / 2.0); //millivolts
}

//returns angle in radians :)
Pose drivetrain::gpos(){
    return this->pos;
}

void drivetrain::set(int mV){
    leftMotors->move_voltage(mV);
    rightMotors->move_voltage(mV);
}

MotionParams drivetrain::get_lateral_params(Speed speed){
    switch(speed){
        case Speed::SLOW:  return lateral_slow;
        case Speed::FAST:  return lateral_fast;
        default:           return lateral_normal;   // covers Speed::NORMAL
    }
}

void drivetrain::set_speeds_lateral(Speed speed, MotionParams params){
    switch(speed){
        case Speed::SLOW:   lateral_slow = params;   break;
        case Speed::FAST:   lateral_fast = params;   break;
        default:            lateral_normal = params; break;   // covers Speed::NORMAL
    }
}

Rotate* drivetrain::rotate(double target_ang, double early_exit_range, double max_time, double settle_range, int max_speed, int min_speed){
    return new Rotate(target_ang, this, early_exit_range, max_time, settle_range, max_speed, min_speed);
}

Rotate* drivetrain::rotate(std::function<double()> target_ang_supplier, double early_exit_range, double max_time, double settle_range, int max_speed, int min_speed){
    return new Rotate(target_ang_supplier, this, early_exit_range, max_time, settle_range, max_speed, min_speed);
}

tank_motion_profile* drivetrain::Tank_motion_profile(double x, double y, double early_exit_range, Speed speed, double max_time, double settle_range, bool backwards, double min_speed){
    MotionParams p = get_lateral_params(speed);
    return new tank_motion_profile(this, x, y, p, early_exit_range, max_time, settle_range, backwards, min_speed);
}

tank_motion_profile* drivetrain::moveForward(double distance, bool backwards, double maxSpeed, double early_exit_range, double max_time, double settle_range, double min_speed){
    return moveForwardZoned(distance, backwards, maxSpeed, 0, 0, 0, early_exit_range, max_time, settle_range, min_speed);
}

tank_motion_profile* drivetrain::moveForwardZoned(double distance, bool backwards, double maxSpeed, double slow_start, double slow_end, double slow_speed, double early_exit_range, double max_time, double settle_range, double min_speed){
    MotionParams p = get_lateral_params(Speed::NORMAL);
    p.cruise_vel = maxSpeed;

    //goal is resolved lazily(at initialize(), not here) since moveForward() itself runs whenever the
    //enclosing Sequence is being BUILT - if this comes after other motions in a chain, the robot hasn't
    //actually reached this point yet, so gpos() here would be stale/wrong (see moveToPoint's heading fix).
    return new tank_motion_profile(this, [this, distance, backwards](){
        Pose curPos = gpos();
        double dir = backwards ? -1.0 : 1.0;
        return Pose(curPos.x + dir * distance * std::cos(curPos.theta),
                    curPos.y + dir * distance * std::sin(curPos.theta));
    }, p, early_exit_range, max_time, settle_range, backwards, min_speed, slow_start, slow_end, slow_speed);
}


Rotate* drivetrain::rotate_to_point(double x, double y, double early_exit_range, bool backwards, double max_time, double settle_range, int max_speed, int min_speed){
    //Heading is resolved lazily(at the Rotate's initialize(), not here) since this factory runs whenever
    //the enclosing Sequence is being BUILT - if it's nested after other motions in an outer Sequence, the
    //robot hasn't actually reached this point yet, so gpos() here would be stale/wrong.
    return rotate([this, x, y, backwards](){
        return radToDeg(angleDifference(gpos(), x, y)) + (backwards ? 180.0 : 0.0);
    }, early_exit_range, max_time, settle_range, max_speed, min_speed);
}

Swing* drivetrain::swing(double target_ang, DriveSide locked_side, bool reverse, int max_speed, int min_speed, double early_exit_range, double max_time, double settle_range){
    return new Swing(target_ang, locked_side, this, reverse, max_speed, min_speed, early_exit_range, max_time, settle_range);
}

constexpr double move_to_point_turn_gate = 30.0; //was 15
constexpr double move_to_point_turn_early_exit_ratio = 1.0 / 3.0; //turn exits early at gate/3
constexpr int move_to_point_chained_turn_min_speed = 25; //out of 127, floor for moveToPoint's turn step when min_speed > 0(untested, tune from a run)

Sequence* drivetrain::moveToPoint(double x, double y, double early_exit_range, bool backwards, Speed speed, double max_time, double settle_range, double turn_gate, double min_speed, double max_speed, bool turn_near_end, bool curve_drive){
    return moveToPointZoned(x, y, 0, 0, 0, early_exit_range, backwards, speed, max_time, settle_range, turn_gate, min_speed, max_speed, turn_near_end, curve_drive);
}

Sequence* drivetrain::moveToPointZoned(double x, double y, double slow_start, double slow_end, double slow_speed, double early_exit_range, bool backwards, Speed speed, double max_time, double settle_range, double turn_gate, double min_speed, double max_speed, bool turn_near_end, bool curve_drive){
    double gate = (turn_gate == Units::AUTO ? move_to_point_turn_gate : turn_gate);

    //Create the two commands. With min_speed the turn keeps spinning into the drive instead of tapering to a stop.
    Rotate* rotate_command = rotate_to_point(x, y, gate * move_to_point_turn_early_exit_ratio, backwards, Units::AUTO_TIME, Units::AUTO, 127,
                                             min_speed > 0 ? move_to_point_chained_turn_min_speed : 0);
    rotate_command->skip_range = degToRad(gate);
    MotionParams p = get_lateral_params(speed);
    if(max_speed > 0) p.cruise_vel = std::min(p.cruise_vel, max_speed); //only ever slows the preset down
    tank_motion_profile* tank_motion_profile_command = new tank_motion_profile(this, x, y, p, early_exit_range, max_time, settle_range, backwards, min_speed, slow_start, slow_end, slow_speed);

    tank_motion_profile_command->turn_near_end = turn_near_end;
    tank_motion_profile_command->curve_drive = curve_drive;

    //Create a sequence and return it
    return new Sequence({rotate_command, tank_motion_profile_command});
}