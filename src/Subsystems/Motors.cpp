#include "Subsystems/Motors.h"
#include <cmath>
#include "pros/error.h"
#include <algorithm>


void Motors::spin(int voltage){
    voltage = std::clamp(voltage, -12000, 12000);
    for(MotorConfig motor : motors){
        if(motor.reverse){
        motor.motor->move_voltage(-voltage);
    }else{
        motor.motor->move_voltage(voltage);
    }
    }
}

void Motors::periodic(){
    setTemps();
}

void Motors::max(bool intake){
       if(intake){
        for(MotorConfig motor : motors){
        motor.motor->move_voltage(motor.reverse ? -12000 : 12000);
    }
    }else{
        for(MotorConfig motor : motors){
        motor.motor->move_voltage(motor.reverse ? 12000 : -12000);
    }
    }
}

void Motors::stop(){
    for(MotorConfig motor : motors){
        motor.motor->move_voltage(0);
    }
}

void Motors::setTemps(){
    for(int i = 0; i < motors.size(); i++){
        temps[i] = motors[i].motor->get_temperature();
    }
}

double Motors::getPosition(){
    double sum = 0;
    int count = 0;
    for(MotorConfig motor : motors){
        double pos = motor.motor->get_position();
        if(pos == PROS_ERR_F) continue;
        sum += motor.reverse ? -pos : pos;
        count++;
    }
    if(count > 0) last_position = sum / count;
    return last_position;
}

void Motors::setBrakeMode(pros::motor_brake_mode_e_t mode){
    for(MotorConfig motor : motors){
        motor.motor->set_brake_mode(mode);
    }
}

void Motors::brake(){
    for(MotorConfig motor : motors){
        motor.motor->brake();
    }
}

void Motors::resetPosition(double position){
    for(MotorConfig motor : motors){
        motor.motor->set_zero_position(motor.reverse ? -position : position); //getPosition() flips reversed motors back
    }
    last_position = position;
}
