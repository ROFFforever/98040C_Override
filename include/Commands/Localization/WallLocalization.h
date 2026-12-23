#pragma once

#include "CommandScheduler/command.h"
#include "Subsystems/WallSensor.h"
#include "Subsystems/drivetrain.h"
#include "Commands/Localization/AxisUncertainty.h"
#include "Units.h"
#include <string>
#include <concepts>

// THIS COMMAND'S PURPOSE:

// The purpose of this command is to localize the robot using distance sensors. 
// By localize, I mean the robot checks the distance sensors, and if it deems the readings 
// viable and consistent with the robot's own odometry derived pose, it adjusts its position
// in accordance with the distance sensors. This will help us fix error over time from the 
// odometry system.

// Additionally, it will allow us to get precise starting coordinates during autonomous


class WallLocalization : public Command {
    private:
    std::vector<WallSensor*> sensors;
    drivetrain* chassis;

    AxisUncertainty xUncertainty; //we use this to determine how wide the gate should be to let readings in
    AxisUncertainty yUncertainty;
    double lastOdometer = 0;
    bool travelSeeded = false;
    double baseGate, driftFraction, maxGate; //gate settings

    struct WallEstimate {
        bool hasSensor = false;
        bool inRange = false;
        double distFromWall = 0;
        double coordinate = 0;
        double raw = -1; //sensor's own reading before offsets, -1 = none
    };

    struct AxisLog {
        const char* axisName = "";
        WallSensor::Side side = WallSensor::Side::FRONT;
        WallSensor* sensor = nullptr;
        double distFromWall = 0;
        double poseVal = 0;
        double wallVal = 0;
        double errorIn = 0;
        double gate = 0;
        double travel = 0;
        double hitAlong = 0;
        double raw = -1;
        double bias = 0;
        bool accepted = false;
        const char* reject = "";
        float globalTheta = 0;
        int now = 0;
    };

    double travel_odometer();
    void accrue_travel(); //add odom distance to travel variable
    bool has_fresh_sensor();
    float cardinal_deviation(float globalTheta);
    WallEstimate estimate_from_wall(WallSensor::Side side, float poseVal, float globalTheta, bool isXAxis);
    bool beam_clear_of_corner(WallSensor* sensor, bool isXAxis, float x, float y, float globalTheta, double& hitAlong);
    void apply_axis(float& val, float otherVal, bool isXAxis, WallSensor::Side side, const char* axisName, AxisUncertainty& uncertainty, float globalTheta, float bias_rate, bool override_checks, int now);
    void log_axis(const AxisLog& entry);
    void log_slant_reject(float globalTheta, float angleDeviation, int now);

    public:
    enum class Quadrant { PosXPosY, PosXNegY, NegXPosY, NegXNegY }; //used for start pos and such

    WallLocalization(std::vector<WallSensor*> sensors, drivetrain* chassis,
                     double base_gate = 1.8, double drift_fraction = 0.075, double max_gate = 6.0)
        : sensors(sensors), chassis(chassis),
          xUncertainty(base_gate, drift_fraction, max_gate),
          yUncertainty(base_gate, drift_fraction, max_gate),
          baseGate(base_gate), driftFraction(drift_fraction), maxGate(max_gate) {}
    static constexpr float kDefaultBiasRate = 0.14f;
    float xBiasRate = kDefaultBiasRate;
    float yBiasRate = kDefaultBiasRate;
    double yMinGate = 0;
    WallSensor::Side get_side_facing_front(float globalTheta); //finds which side robot is currently facing
    double get_dist_from_wall(WallSensor::Side side, float globalTheta, double* rawOut = nullptr); //finds distance to wall accounting for offsets of distance sensor from absolute center. rawOut gets the sensor's own reading
    WallSensor* find_sensor(WallSensor::Side side); //returns sensor of that side(we will only ever use a max of one sensor per side)
    /**
     * @brief resets robot if safe using appropiate distance sensors
     * @param x_bias_rate scale from 0-1 which influences how much wall sensor's calculations change x
     * @param y_bias_rate same thing but for y
     * @param override_checks Set this to true if you want to disable checking(you are confident it will reset correctly)
     */
    void reset_pose(float x_bias_rate, float y_bias_rate, bool override_checks=false);
    void reset_pose();
    void reset_pose(float, std::same_as<bool> auto) = delete;
    //max_error_in > 0: each axis whose seed lands further than that from (nominal_x, nominal_y) uses the nominal value instead.
    //returns false (pose untouched) only if neither axis could be seeded
    bool set_initial_pose(float headingDeg, Quadrant quadrant, float max_error_in=0, float nominal_x=0, float nominal_y=0);
    std::string config_json(); //for the config event
    void initialize() override;
    void execute() override;
    bool isFinished() override;
    void end(bool interrupted) override;
    std::vector<Subsystem*> getRequirements() override;
};
