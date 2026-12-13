#include "Subsystems/Lift.h"
#include "pros/error.h"
#include "pros/rtos.hpp"
#include "Telemetry/telemetry.h"
#include "Commands/LiftMoveTo.h"
#include <format>
#include <algorithm>

void Lift::periodic(){
    Motors::periodic();

    double angle = getAngle();
    uint32_t now = pros::millis();
    if(now > speed_last_ms){
        double raw = (angle - speed_last_angle) * 1000.0 / (now - speed_last_ms);
        speed = 0.5 * speed + 0.5 * raw;
        speed_last_angle = angle;
        speed_last_ms = now;
    }

    //debug stuff
    if(debug_stream && pros::millis() - last_stream_ms >= 500){
        last_stream_ms = pros::millis();
        TELEMETRY.sendWireless(std::format("{{\"t\": {}, \"event\": \"lift_pos\", \"pos\": {:.2f}}}\n", last_stream_ms, getAngle()));
    }
}

Command* Lift::moveTo(double target_deg, double exit_range, double max_time, int max_speed, int min_speed){
    return new LiftMoveTo(this, target_deg, exit_range, max_time, max_speed, min_speed, false);
}

Command* Lift::moveBy(double offset_deg, double exit_range, double max_time, int max_speed, int min_speed){
    return new LiftMoveTo(this, offset_deg, exit_range, max_time, max_speed, min_speed, true);
}

//find what the kG is at a certain point
double Lift::kGAt(double pos){
    if(kG_table.empty()) return 0;
    pos = std::clamp(pos, kG_table.back().pos, kG_table.front().pos); //clamp the position value so we don't go out of bands
    for(size_t i = 1; i < kG_table.size(); i++){
        FFPoint below = kG_table[i-1]; //find below and above point
        FFPoint above = kG_table[i];
        if(pos >= above.pos){ //since position is negatve(sign is flipped), the moment above is greater than our position(sign is flipped remember) then we've found our "band"
            double t = (pos - below.pos) / (above.pos - below.pos); //find how close we are to the extremeties of the band to create smoother/more accurate kG
            return below.kG + t * (above.kG - below.kG); //apply the "graident"
        }
    }
    return kG_table.front().kG;
}

double Lift::getAngle(){
    if(rotation != nullptr){
        int32_t centidegrees = rotation->get_position();
        if(centidegrees != PROS_ERR){
            last_angle = centidegrees / 100.0; //rotation sensor reports centidegrees
        }
        return last_angle;
    }
    return getPosition();
}

void Lift::resetPosition(){
    Motors::resetPosition();
    if(rotation != nullptr){
        rotation->reset_position();
        last_angle = 0;
    }
    speed_last_angle = 0;
    speed = 0;
}
