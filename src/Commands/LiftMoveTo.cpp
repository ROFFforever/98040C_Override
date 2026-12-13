#include "Commands/LiftMoveTo.h"
#include <algorithm>
#include <cmath>
#include "pros/rtos.hpp"
#include "Telemetry/telemetry.h"
#include <format>

//TODO TUNE: placeholders until the lift's accuracy has been tested
const double lift_default_exit_range = 5; //degrees
const double lift_default_max_time = 3;   //seconds

LiftMoveTo::LiftMoveTo(Lift* lift, double target_deg, double exit_range, double max_time, int max_speed, int min_speed, bool relative){
    this->lift=lift;
    this->target_deg=target_deg;
    this->relative=relative;
    this->offset_deg=target_deg;
    this->exit_range = (exit_range == Units::AUTO ? lift_default_exit_range : exit_range);
    this->max_time = (max_time == Units::AUTO_TIME ? lift_default_max_time : max_time);
    this->max_mV=(int)(max_speed * 12000.0 / 127);
    this->min_mV=(int)(min_speed * 12000.0 / 127);
}

void LiftMoveTo::initialize(){
    //reset so this command can be scheduled/run more than once
    finished = false;
    start_time = pros::millis();
    if(relative) target_deg = lift->getAngle() + offset_deg; //re-resolved on every press

    PID* pid = lift->getPID();
    pid->reset(target_deg - lift->getAngle());
    pid->set_target(target_deg);

    TELEMETRY.send(Telemetry::Channel::Lift, std::format(
        "{{\"t\": {}, \"event\": \"lift_start\", \"target\": {:.1f}, \"pos\": {:.1f}, \"exit_range\": {:.1f}, \"max_time\": {:.2f}, \"max_mV\": {}}}\n",
        pros::millis(), target_deg, lift->getAngle(), exit_range, max_time, max_mV));
}

void LiftMoveTo::execute(){
    if(finished) return;
    
    //max time, then leave
    double dt = (pros::millis() - start_time) / 1000.0;
    if(dt > max_time){
        finished = true;
        return;
    }

    //exit early upon exit range
    double angle = lift->getAngle();
    double speed = lift->getSpeed();
    if(fabs(target_deg - angle) <= exit_range && fabs(speed) < 100){
        finished = true;
        return;
    }

    double error = target_deg - angle;
    double ks = fabs(speed) < 150 ? (error < 0 ? -lift->getKS() : lift->getKS()) : 0;
    double ff = -lift->kGAt(angle) + ks;
    double pid_out = lift->getPID()->update(angle);
    int out = (int)(pid_out + ff);
    //make at least move min_mV
    if(abs(out) < min_mV) out = (out < 0 ? -min_mV : min_mV);
    out = std::clamp(out, -max_mV, max_mV); //cap to whatever max mV is

    //positions get more negative going up(DOWN = 0), so positive output = descending.
    lift->spin(out);

    TELEMETRY.send(Telemetry::Channel::Lift, std::format(
        "{{\"t\": {}, \"event\": \"lift\", \"target\": {:.1f}, \"pos\": {:.1f}, \"speed\": {:.0f}, \"pid\": {:.0f}, \"ff\": {:.0f}, \"out\": {}}}\n",
        pros::millis(), target_deg, angle, speed, pid_out, ff, out));
}

void LiftMoveTo::end(bool interrupted){
    double pos = lift->getAngle();
    double elapsed = (pros::millis() - start_time) / 1000.0;
    const char* reason = interrupted ? "cancel" : (elapsed > max_time ? "timeout" : "range");
    TELEMETRY.send(Telemetry::Channel::Lift, std::format(
        "{{\"t\": {}, \"event\": \"lift_end\", \"target\": {:.1f}, \"pos\": {:.1f}, \"speed\": {:.0f}, \"reason\": \"{}\", \"time\": {:.2f}}}\n",
        pros::millis(), target_deg, pos, lift->getSpeed(), reason, elapsed));

    //only actually holds position if the motors' brake mode is HOLD
    lift->brake();
}

bool LiftMoveTo::isFinished(){
    return finished;
}

std::vector<Subsystem*> LiftMoveTo::getRequirements(){
    return {lift};
}
