#include "Commands/tank_motion_profile.hpp"
#include "Controllers/trapezoid_profile.hpp"
#include "pros/rtos.hpp"
#include "util/mathUtils.h"
#include "Telemetry/telemetry.h"
#include <format>
#include <algorithm>
#include <cstdlib>

double settle_range_config = 1.5; //1.5 inches is reasonable
double heading_lock_distance = 6.0;
const double kS_kick_deadband = 0.15; //no lateral kS within this many inches of the target
const double kS_kick_stall_vel = 3.0; //in/s, only kick when the robot is basically stopped
//time-warp: profile clock speed = 1 - lag/profile_lag_scale, so it pauses once the robot is this many inches behind. 0 = off
double profile_lag_scale = 6.0;

//leave headroom for turn_mv so a side clipping at 12V doesn't eat the heading correction
static int fwd_with_turn_room(double fwd, int turn_mv) {
  double room = std::max(0, 12000 - std::abs(turn_mv));
  return (int)std::clamp(fwd, -room, room);
}

tank_motion_profile::tank_motion_profile(drivetrain* drive, double x, double y, MotionParams constraints, double early_exit_range, double max_time, double settle_range, bool backwards, double min_speed, double slow_start, double slow_end, double slow_vel) {
  this->slow_start = slow_start;
  this->slow_end = slow_end;
  this->slow_vel = slow_vel;
  this->x = x;
  this->y = y;
  this->constraints = constraints;
  this->min_speed = min_speed;
  if (min_speed > 0) this->constraints.final_vel = min_speed; //plan to arrive moving, not stopped
  this->early_exit_range = early_exit_range;
  this->drive = drive;
  this->max_time = max_time;
  this->settle_range = (settle_range == Units::AUTO ? settle_range_config : settle_range);
  this->backwards = backwards;
}

tank_motion_profile::tank_motion_profile(drivetrain* drive, std::function<Pose()> target_supplier, MotionParams constraints, double early_exit_range, double max_time, double settle_range, bool backwards, double min_speed, double slow_start, double slow_end, double slow_vel) {
  this->slow_start = slow_start;
  this->slow_end = slow_end;
  this->slow_vel = slow_vel;
  this->target_supplier = target_supplier;
  this->constraints = constraints;
  this->min_speed = min_speed;
  if (min_speed > 0) this->constraints.final_vel = min_speed; //plan to arrive moving, not stopped
  this->early_exit_range = early_exit_range;
  this->drive = drive;
  this->max_time = max_time;
  this->settle_range = (settle_range == Units::AUTO ? settle_range_config : settle_range);
  this->backwards = backwards;
}

void tank_motion_profile::initialize() {
  //ensure that if command is reused, it doesn't accidentally immediately exit
  finished = false;
  chained_exit = false;
  drive->residual_angular_pid->reset();

  // get start time
  start_time = pros::millis();
  last_tick_ms = start_time;
  profile_t = 0;

  //resolve a live goal now(using current pose) instead of whatever was true when this command was constructed
  if(target_supplier){
    Pose target = target_supplier();
    x = target.x;
    y = target.y;
  }

  // find linear 1d error first
  Pose curPos = drive->gpos();
  Pose goalPos = Pose(x, y, 0); // i know theta could be an enum, but we don't need it anyway

  double dist = curPos.distance(goalPos);

  // fixed unit direction from start->goal, so execute() can project live
  // position onto this line instead of using distance-to-goal (which stops
  // being monotonic once the robot overshoots the target)
  startX = curPos.x;
  startY = curPos.y;
  if (dist > 1e-6) {
    dirX = (x - startX) / dist;
    dirY = (y - startY) / dist;
  } else {
    dirX = 0;
    dirY = 0;
  }
  // backwards: hold the rear-facing heading (angle-to-goal + 180deg) instead
  targetHeading = curPos.angle(goalPos) + (backwards ? M_PI : 0.0);

  // create the trap prof
  if (constraints.init_vel == Units::CURRENT_VEL) {
    double facing = std::cos(curPos.theta) * dirX + std::sin(curPos.theta) * dirY;
    constraints.init_vel = drive->get_lateral_velocity() * facing;
  }

  segments.clear();
  segment_start_t.clear();
  total_dist = dist;
  total_time = 0;
  double a = constraints.accel;
  bool zoned = slow_vel > 0 && (slow_start > 0 || slow_end > 0) && dist > 1e-6;
  if (!zoned) {
    segments.push_back(new TrapezoidProfile({constraints.cruise_vel, a},
                                            {dist, constraints.final_vel, 0},
                                            {0, constraints.init_vel, 0}));
  } else {
    //split [0, dist] into slow / fast / slow pieces. Zones longer than the move just get clipped
    double fast_cruise = std::max(constraints.cruise_vel, slow_vel);
    double s0 = std::clamp(slow_start, 0.0, dist);
    double s1 = std::clamp(dist - slow_end, s0, dist);
    struct Piece { double from, to, cruise; };
    std::vector<Piece> pieces;
    if (s0 > 1e-6) pieces.push_back({0, s0, slow_vel});
    if (s1 - s0 > 1e-6) pieces.push_back({s0, s1, fast_cruise});
    if (dist - s1 > 1e-6) pieces.push_back({s1, dist, slow_vel});

    double v_in = constraints.init_vel;
    for (size_t i = 0; i < pieces.size(); i++) {
      Piece pc = pieces[i];
      bool last = i + 1 == pieces.size();
      double v_goal = last ? std::min(constraints.final_vel, pc.cruise) : slow_vel; //every boundary is a slow<->fast switch, so it's crossed at slow_vel
      //keep the goal speed physically reachable in this piece, or the trapezoid math goes negative
      double len = pc.to - pc.from;
      double vi = std::clamp(v_in, 0.0, pc.cruise);
      v_goal = std::min(v_goal, std::sqrt(vi * vi + 2 * a * len));                       //can't speed up that much
      v_goal = std::max(v_goal, std::sqrt(std::max(0.0, vi * vi - 2 * a * len)));        //can't slow down that much
      auto* seg = new TrapezoidProfile({pc.cruise, a}, {pc.to, v_goal, 0}, {pc.from, v_in, 0});
      segment_start_t.push_back(total_time);
      total_time += seg->totalTime();
      segments.push_back(seg);
      v_in = v_goal;
    }
  }
  if (segment_start_t.empty()) { //unzoned: single segment
    segment_start_t.push_back(0);
    total_time = segments[0]->totalTime();
  }

  drive->residual_angular_pid->set_target(targetHeading);
  max_time = max_time == Units::AUTO_TIME ? total_time + 1.5 : max_time;

  TELEMETRY.send(Telemetry::Channel::Debug, std::format(
    "{{\"t\": {}, \"event\": \"cmd_start\", \"cmd\": \"profile\", \"x\": {:.3f}, \"y\": {:.3f}, \"start_x\": {:.3f}, \"start_y\": {:.3f}, \"dist\": {:.3f}, \"backwards\": {}, \"early_exit\": {:.2f}, \"settle_range\": {:.2f}, \"cruise_vel\": {:.1f}, \"accel\": {:.1f}, \"init_vel\": {:.1f}, \"final_vel\": {:.1f}, \"profile_time\": {:.3f}, \"max_time\": {:.2f}, \"min_speed\": {:.1f}, \"lag_scale\": {:.1f}, \"slow_start\": {:.1f}, \"slow_end\": {:.1f}, \"slow_vel\": {:.1f}}}\n",
    start_time, x, y, startX, startY, dist, backwards, early_exit_range, settle_range, constraints.cruise_vel, constraints.accel, constraints.init_vel, constraints.final_vel, total_time, max_time, min_speed, profile_lag_scale, slow_start, slow_end, slow_vel));
}

static int share_power(int fwd, int& turn_mv, double heading_error, int max_turn) {
  turn_mv = std::clamp(turn_mv, -max_turn, max_turn);
  double forward = fwd * std::max(0.0, std::cos(heading_error));
  double biggest = std::max(std::fabs(forward - turn_mv), std::fabs(forward + turn_mv));
  if (biggest > 12000) {
    forward *= 12000 / biggest;
    turn_mv *= 12000 / biggest;
  }
  return forward;
}

void tank_motion_profile::execute() {
  double now_ms = pros::millis();
  double curr_time = ((now_ms - start_time) / 1000.0);
  if (curr_time > max_time) { //timeout stays on real time
    finished = true;
    drive->set(0);
    return;
  }

  //get current vars
  double heading = drive->gpos().theta;
  auto result = sample(profile_t);

  //get current position so we can use for residual PID - project live pose onto
  //the start->goal line instead of using distance-to-goal, so this stays correct
  //(and signed) even if the robot overshoots the target
  Pose nowPos = drive->gpos();
  double curr_pos = (nowPos.x - startX) * dirX + (nowPos.y - startY) * dirY;

  //advance the profile clock for next tick, slowed by how far the robot is behind the plan
  double clock_rate = 1.0;
  if (profile_lag_scale > 0 && result.has_value()) {
    double lag = result.value().position - curr_pos;
    clock_rate = std::clamp(1.0 - lag / profile_lag_scale, 0.0, 1.0);
  }
  profile_t += (now_ms - last_tick_ms) / 1000.0 * clock_rate;
  last_tick_ms = now_ms;
  double lateral_error = total_dist - curr_pos;

  if (fabs(lateral_error) > (turn_near_end ? 2.0 : heading_lock_distance)) {
    targetHeading = angleDifference(nowPos, x, y) + (backwards ? M_PI : 0.0);
  }
  double headingError = angleDifference(targetHeading, heading);

  int dirSign = backwards ? -1 : 1; // backwards: negate translational voltage

  //with min_speed set, an early_exit_range of 0 still hands off(the moment we cross the target line) instead of waiting to settle
  if ((early_exit_range > 0 || min_speed > 0) && lateral_error <= early_exit_range) {
    finished = true;
    chained_exit = min_speed > 0;
    return;
  }

  //remeber, ticks run at 100hz so maybe 8 verified ticks(0.08) is good enough
  if (fabs(lateral_error) <= settle_range) {
    exit_consecutive_counter++;
  } else if (exit_consecutive_counter > 0) {
    exit_consecutive_counter = 0;
  }

  if (exit_consecutive_counter >= 8) {
    finished = true;
    drive->set(0); //stop drivetrain
    return;
  }

  if (curve_drive && lateral_error > 2.0) {
    double v = std::min(constraints.cruise_vel, std::sqrt(2 * constraints.accel * lateral_error));
    double a = v < constraints.cruise_vel ? -constraints.accel : 0;
    double speed = dirSign * drive->get_lateral_velocity();
    double forward = drive->ff_lateral->update(v, a) + 100 * (v - speed);

    drive->residual_angular_pid->set_target(headingError);
    int turn_mv = drive->residual_angular_pid->update(0);
    int fwd = share_power(dirSign * std::clamp(forward, -12000.0, 12000.0), turn_mv, headingError, drive->curve_turn_mV);
    drive->setVoltageLeft(fwd - turn_mv);
    drive->setVoltageRight(fwd + turn_mv);
    return;
  }

  //Actual logic for moving straight there
  if (curve_drive || !result.has_value()) {
    if (!profile_over) { //one time way to reset the PID to a new target(just shifted everything)
      drive->residual_PID_lateral->reset(lateral_error);
    }

    //reset PID lateral
    drive->residual_PID_lateral->set_target(total_dist); //just use actual target angle
    drive->residual_angular_pid->set_target(headingError);

    int mV = dirSign * drive->residual_PID_lateral->update(total_dist - lateral_error);
    int turn_mv = fabs(lateral_error) < (turn_near_end ? 1.0 : 2.5) ? 0 : drive->residual_angular_pid->update(0);
    //kS kick follows the error sign (sgn(mV) flipped with kD and jiggled), off near the target
    bool stalled = fabs(drive->get_lateral_velocity()) < kS_kick_stall_vel;
    int kick = (fabs(lateral_error) < kS_kick_deadband || !stalled) ? 0 : dirSign * drive->lateral_kS * (int)sgn(lateral_error);
    int fwd = curve_drive ? share_power(mV + kick, turn_mv, headingError, drive->curve_turn_mV) : fwd_with_turn_room(mV + kick, turn_mv);
    drive->setVoltageLeft(fwd - turn_mv);
    drive->setVoltageRight(fwd + turn_mv);

    profile_over = true;
  } else {
    //reset PID's and unwrap it
    TrapezoidProfile::State state = result.value(); // unwrap it
    drive->residual_PID_lateral->set_target(state.position); //set lateral PID
    drive->residual_angular_pid->set_target(headingError);

    //set the KAV model
    double v = state.velocity;
    double a = state.acceleration;
    int mV = dirSign * drive->ff_lateral->update(v, a);

    //add in lateral residual PID and angular PID to correct heading
    int turn_mv = fabs(lateral_error) < (turn_near_end ? 1.0 : 2.5) ? 0 : drive->residual_angular_pid->update(0);
    int residual = dirSign * drive->residual_PID_lateral->update(curr_pos);

    //apply voltages
    int fwd = fwd_with_turn_room(mV + residual, turn_mv);
    drive->setVoltageLeft(fwd - turn_mv);
    drive->setVoltageRight(fwd + turn_mv);
  }
}

bool tank_motion_profile::isFinished() {
  return finished;
}

void tank_motion_profile::end(bool interrupted) {
  if (!(chained_exit && !interrupted)) { //on a chained exit the next motion takes over at speed, don't zero the motors in between
    drive->setVoltageLeft(0);
    drive->setVoltageRight(0);
  }
  for (auto* seg : segments) delete seg; //don't want memory leaks
  segments.clear();
}

std::optional<TrapezoidProfile::State> tank_motion_profile::sample(double t) const {
  //walk back from the last segment to find the one t falls in
  for (int i = (int)segments.size() - 1; i >= 0; i--) {
    if (t >= segment_start_t[i]) return segments[i]->calculate(t - segment_start_t[i]);
  }
  return std::nullopt;
}

std::vector<Subsystem*> tank_motion_profile::getRequirements() {
  return {drive};
}
