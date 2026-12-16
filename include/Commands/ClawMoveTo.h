#pragma once

#include "CommandScheduler/command.h"
#include "Subsystems/Claw.h"
#include "Units.h"

class ClawMoveTo : public Command{
    private:
    Claw* claw;
    double target_deg;
    double offset_deg; //the offset used when relative
    bool relative; //true = target_deg is an offset from wherever the claw is when the move starts
    double exit_range; //degrees. Finishes once within this of the target
    double max_time;   //seconds
    int max_mV;
    int min_mV;
    bool finished=false;
    bool closing=false;
    double start_time;
    bool use_pid;
    double kS;
    double speed=0;
    double last_angle=0;
    uint32_t last_ms=0;

    public:
    //target_deg is in Claw::getAngle() units(open/close motor degrees).
    //max_speed/min_speed are 0-127 like the other motions. min_speed is the least output used until inside exit_range(helps beat friction)
    //relative=true: target_deg is added to the claw's position at initialize() instead of being absolute
    ClawMoveTo(Claw* claw, double target_deg, double exit_range=Units::AUTO, double max_time=Units::AUTO_TIME, int max_speed=127, int min_speed=0, bool relative=false, bool use_pid=false, double kS=Units::AUTO);
    void initialize() override;
    void execute() override;
    bool isFinished() override;
    void end(bool interrupted) override;
    std::vector<Subsystem*> getRequirements() override;

};
