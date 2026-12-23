// Kibo-RPC mission node (C++) — v22_turbo (Two-Stage +-X Sprint-Brake + Chord-Safe Fly-Through + Goal Hover Lock).
#include <ros/ros.h>
#include <actionlib/client/simple_action_client.h>
#include <platform_msgs/UserLogic.h>
#include <platform_msgs/StopProcessingUserNode.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/WrenchStamped.h>
#include <ib2_msgs/Navigation.h>
#include <ib2_msgs/NavigationStatus.h>
#include <ib2_msgs/CtlCommandAction.h>
#include <ib2_msgs/CtlCommandGoal.h>
#include <ib2_msgs/CtlCommandResult.h>
#include <ib2_msgs/CtlStatus.h>
#include <ib2_msgs/CtlStatusType.h>
#include <krpc_ib2_msgs/CheckPoints.h>
#include <krpc_ib2_msgs/MissionFinished.h>
#include <krpc_ib2_msgs/MissionStart.h>
#include <krpc_ib2_msgs/CheckpointPassedAction.h>
#include <krpc_ib2_msgs/CheckpointPassedGoal.h>
#include <boost/property_tree/json_parser.hpp>
#include <boost/property_tree/ptree.hpp>
#include <boost/optional.hpp>
#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <mutex>
#include <thread>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
using namespace std;
using Point = geometry_msgs::Point;
using Quat = geometry_msgs::Quaternion;
using Vec3 = geometry_msgs::Vector3;
using PTree = boost::property_tree::ptree;
using Lock = lock_guard<mutex>;
namespace {
const bool kUseWrenchControl = true;
const double kBodyMass = 3.216;
const double kBodyInertia = 0.0136;
const double kWrenchFanTotalLimit = 0.0598;
const double kWrenchFanFarTorqueLimit = 0.016;
const double kWrenchFanTorqueLimit = 0.028;
const double kWrenchFanCloseTorqueLimit = 0.036;
const double kWrenchControlDt = 0.02;
const double kLinearMaxSpeed = 0.72;
const double kLinearVelocityGain = 4.35;
const double kLinearAccelGain = 5.40;
const double kWrenchBrakeSafety = 0.87;
const double kWrenchRotBrakeSafety = 0.76;
const double kWrenchNavDelayComp = 0.16;
const double kWrenchRotDelayComp = 0.11;
const double kAngularMaxSpeed = 0.98;
const double kAngularRateGain = 2.75;
const double kAngularTorqueGain = 4.45;
const double kCrossTrackDampScale = 1.55;
const double kOverspeedBrakeDist = 0.78;
const double kOverspeedBrakeMargin = 0.012;
const double kOverspeedBrakeScale = 1.75;
const double kWrenchPosTol = 0.074;
const double kWrenchAttTolDeg = 6.6;
const double kWrenchVelTol = 0.078;
const double kWrenchOmegaTol = 0.100;
const double kWrenchHoldTime = 0.03;
const bool kFlybyEnable = true;
const double kFlybyEntryDist = 0.074;
const double kFlybyMaxInwardSpeed = 0.145;
const double kFlybyMaxCrossSpeed = 0.052;
const double kFlybyAttTolDeg = 6.0;
const double kWrenchRotFarDist = 0.85;
const double kWrenchRotNearDist = 0.35;
const double kWrenchRotFarScale = 0.22;
const double kWrenchVelEmaAlpha = 0.28;
const double kWrenchHoverKi = 0.65;
const double kWrenchHoverIntDist = 0.16;
const double kWrenchHoverIntVel = 0.085;
const double kWrenchHoverIntLimit = 0.024;
const double kWrenchHoverThreadDt = 0.02;
const double kWrenchSoftPosTol = 0.076;
const double kWrenchSoftProjTol = 0.084;
const double kWrenchSoftAngTolDeg = 7.4;
const double kWrenchSoftCritTolDeg = 7.2;
const double kWrenchSoftVelTol = 0.076;
const double kWrenchSoftOmegaTol = 0.100;
const double kWrenchSoftHoldTime = 0.05;
const double kStopCancelWait = 1.5;
const double kLookaheadStartDist = 0.50;
const double kLookaheadSpanDist = 1.00;
const double kLookaheadMaxWeight = 0.62;
const double kApexFlythroughMaxTurnDeg = 65.0;
const double kApexFlythroughMaxPass = 0.220;
const double kApexFlythroughMinPass = 0.075;
const double kApexNextLegSafeAccel = 0.022;
const double kSprintXMinLegDist = 1.65;
const double kSprintXMaxEndForce = 0.130;
const double kSprintXMaxExtraSlewDeg = 65.0;
const double kSprintXMinSavingsSec = 0.35;
const double kMissionLimit = 300.0;
const double kMoveTimeout = 65.0;
const double kCheckpointTimeout = 6.0;
const double kCancelTimeout = 10.0;
const double kCheckpointCancelTimeout = 4.0;
const double kFinishReserve = 8.0;
const double kNavigationStartupTimeout = 30.0;
const double kCheckpointEventReserve = 2.0;
const double kMoveTimeoutScale = 1.50;
const double kMinMoveTimeout = 16.0;
const double kScoreRetrySlack = 3.0;
const double kScoreRetryMarginFactor = 1.25;
const double kPositionLockMarginRatio = 0.55;
const double kTopBandSafeMarginRatio = 0.86;
const int kMaxMoveRetries = 1;
const int kMaxScoreCorrections = 1;
const bool kAsyncCheckpointEvent = true;
const double kAsyncEdgeHoldSec = 0.12;
const double kAsyncEdgePosThresh = 0.078;
const double kAsyncEdgeTurnDeg = 90.0;
const double kTransSkipThreshold = 0.03;
const double kTransAccelEff = 0.024;
const double kTransCruiseDist = 1.4;
const double kTransCruiseSpeed = 0.28;
const double kRotSkipThreshold = 0.02;
const double kRotAccelEff = 0.24;
const double kRotCruiseAngle = 1.0;
const double kRotCruiseSpeed = 0.60;
const double kRotTiebreakWeight = 0.15;
const double kSettleTime = 0.85;
const double kStableLinearSpeed = 0.072;
const double kStableAngularSpeed = 0.095;
const double kStableHoldTime = 0.05;
const double kStableWaitTimeout = 0.40;
const size_t kExactRouteLimit = 14;
struct CheckpointTarget {
 int id;
 geometry_msgs::PoseStamped pose;
 Point marker_position;
 bool has_marker;
 vector<pair<double, int> > distance_bands;
 vector<pair<double, int> > centering_bands;
 vector<pair<double, int> > roll_bands;
};
struct ScoreCriterion {
 string name;
 double error;
 int level;
 vector<pair<double, int> > bands;
};
struct CheckpointScoreEstimate {
 bool valid;
 int level;
 int best_level;
 bool near_margins;
 bool position_locked;
 bool safely_inside_top;
 string details;
};
vector<pair<double, int> > readBands( const boost::optional<const PTree&>& source, bool attitude) {
 vector<pair<double, int> > bands;
 if (!source) return bands;
 for (PTree::const_iterator it = source->begin();
  it != source->end(); ++it) {
  const string threshold_key = attitude ? "angle" : "radius";
  double threshold = it->second.get<double>(threshold_key, it->second.get<double>("margin", it->second.get<double>("threshold",
       it->second.get<double>("distance", -1.0))));
  int level = it->second.get<int>("level", it->second.get<int>("score", it->second.get<int>("point", it->second.get<int>("points", 0))));
  if (isfinite(threshold) && threshold >= 0.0 && level > 0) {
   bands.push_back(make_pair(threshold, level));
  }
 }
 sort(bands.begin(), bands.end());
 return bands;
}
int bandLevel(double value, const vector<pair<double, int> >& bands) {
 for (vector<pair<double, int> >::const_iterator band = bands.begin();
  band != bands.end(); ++band) {
  if (value <= band->first) return band->second;
 }
 return 0;
}
vector<double> unitVector(const vector<double>& v) {
 const double norm = sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
 if (norm <= 1e-9) return vector<double>(3, 0.0);
 return vector<double>{v[0] / norm, v[1] / norm, v[2] / norm};
}
Quat normalizedQuaternion(const Quat& input) {
 Quat q = input;
 const double norm = sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
 if (norm <= 1e-9) {
  q.x = q.y = q.z = 0.0;
  q.w = 1.0;
 } else {
  q.x /= norm; q.y /= norm; q.z /= norm; q.w /= norm;
 }
 return q;
}
vector<double> rotateForward(const Quat& input) {
 const Quat q = normalizedQuaternion(input);
 return unitVector(vector<double>{
  q.w*q.w + q.x*q.x - q.y*q.y - q.z*q.z, 2.0*(q.x*q.y + q.w*q.z), 2.0*(q.x*q.z - q.w*q.y)});
}
double vectorAngleDeg(const vector<double>& a, const vector<double>& b) {
 const double dot = max(-1.0, min(1.0, a[0]*b[0] + a[1]*b[1] + a[2]*b[2]));
 return acos(dot) * 180.0 / acos(-1.0);
}
double twistAngleDeg(const Quat& input, const vector<double>& axis) {
 Quat q = normalizedQuaternion(input);
 if (q.w < 0.0) { q.x=-q.x; q.y=-q.y; q.z=-q.z; q.w=-q.w; }
 const double projection = q.x*axis[0] + q.y*axis[1] + q.z*axis[2];
 return 2.0 * atan2(projection, q.w) * 180.0 / acos(-1.0);
}
double wrappedAngleDifference(double angle) {
 double wrapped = fmod(angle + 180.0, 360.0);
 if (wrapped < 0.0) wrapped += 360.0;
 return fabs(wrapped - 180.0);
}
double wrappedSignedAngleDeg(double angle) {
 double wrapped = fmod(angle + 180.0, 360.0);
 if (wrapped < 0.0) wrapped += 360.0;
 return wrapped - 180.0;
}
Quat multiplyQuaternions(const Quat& a, const Quat& b) {
 Quat out;
 out.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
 out.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
 out.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
 out.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
 return out;
}
Quat quaternionFromVectors(const vector<double>& source, const vector<double>& target) {
 const vector<double> src = unitVector(source);
 const vector<double> dst = unitVector(target);
 const double dot = max(-1.0, min(1.0, src[0]*dst[0] + src[1]*dst[1] + src[2]*dst[2]));
 Quat q;
 if (dot > 0.999999) {
  q.x = q.y = q.z = 0.0;
  q.w = 1.0;
  return q;
 }
 if (dot < -0.999999) {
  const vector<double> ortho = fabs(src[0]) > 0.9 ? vector<double>{0.0, 1.0, 0.0}
         : vector<double>{1.0, 0.0, 0.0};
  const vector<double> axis = unitVector(vector<double>{
   src[1]*ortho[2] - src[2]*ortho[1], src[2]*ortho[0] - src[0]*ortho[2], src[0]*ortho[1] - src[1]*ortho[0]});
  q.x = axis[0]; q.y = axis[1]; q.z = axis[2]; q.w = 0.0;
  return q;
 }
 q.x = src[1]*dst[2] - src[2]*dst[1];
 q.y = src[2]*dst[0] - src[0]*dst[2];
 q.z = src[0]*dst[1] - src[1]*dst[0];
 q.w = 1.0 + dot;
 return normalizedQuaternion(q);
}
Quat markerAimedQuaternion(const Point& position, const Point& marker_position, bool has_marker, const Quat& reference_q) {
 const Quat ref = normalizedQuaternion(reference_q);
 if (!has_marker) return ref;
 const vector<double> diff{
  marker_position.x - position.x, marker_position.y - position.y, marker_position.z - position.z};
 const vector<double> view = unitVector(diff);
 if (view[0]*view[0] + view[1]*view[1] + view[2]*view[2] < 1e-12) return ref;
 const vector<double> ref_forward = rotateForward(ref);
 Quat aligned = normalizedQuaternion( multiplyQuaternions(quaternionFromVectors(ref_forward, view), ref));
 const double target_twist = twistAngleDeg(ref, view);
 const double pi = acos(-1.0);
 for (int iter = 0; iter < 4; ++iter) {
  const double roll_delta = wrappedSignedAngleDeg(target_twist - twistAngleDeg(aligned, view));
  if (fabs(roll_delta) < 1e-5) break;
  const double half = (roll_delta * pi / 180.0) * 0.5;
  const double sin_half = sin(half);
  Quat q_roll;
  q_roll.x = view[0] * sin_half;
  q_roll.y = view[1] * sin_half;
  q_roll.z = view[2] * sin_half;
  q_roll.w = cos(half);
  aligned = normalizedQuaternion(multiplyQuaternions(q_roll, aligned));
 }
 return aligned;
}
string toLowerCopy(const char* raw) {
 string value = raw ? raw : "regular";
 transform(value.begin(), value.end(), value.begin(), [](unsigned char character) { return static_cast<char>(tolower(character)); });
 return value;
}
vector<double> readArray(const PTree& parent, const string& key, size_t length) {
 const PTree& values = parent.get_child(key);
 vector<double> result;
 for (PTree::const_iterator it = values.begin();
  it != values.end() && result.size() < length; ++it) {
  const double value = it->second.get_value<double>();
  if (!isfinite(value)) {
   throw runtime_error(key + " contains a non-finite number");
  }
  result.push_back(value);
 }
 if (result.size() != length) {
  throw runtime_error(key + " has too few values");
 }
 return result;
}
double quaternionDot(const Quat& a, const Quat& b) {
 return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
}
array<double,3> rotateVector(const array<double,3>& v, const Quat& q) {
 const double x = q.x, y = q.y, z = q.z, w = q.w;
 return {{
  (w*w + x*x - y*y - z*z) * v[0] + 2.0 * (x*y - w*z) * v[1] + 2.0 * (x*z + w*y) * v[2],
  2.0 * (x*y + w*z) * v[0] + (w*w - x*x + y*y - z*z) * v[1] + 2.0 * (y*z - w*x) * v[2],
  2.0 * (x*z - w*y) * v[0] + 2.0 * (y*z + w*x) * v[1] + (w*w - x*x - y*y + z*z) * v[2]
 }};
}
double maxFanForce(double fx, double fy, double fz, double tx, double ty, double tz) {
 double o0 = 0.0, o1 = 0.0, o2 = 0.0, o3 = 0.0, o4 = 0.0, o5 = 0.0, o6 = 0.0, o7 = 0.0;
 if (fx >= 0.0) {
  const double a = fx * 0.3315;
  o4 = o5 = o6 = o7 = a;
 } else {
  const double a = -fx * 0.3315;
  o0 = o1 = o2 = o3 = a;
 }
 if (fy >= 0.0) {
  const double a = fy * 0.6027;
  o1 += a; o2 += a; o6 += a; o7 += a;
 } else {
  const double a = -fy * 0.6027;
  o0 += a; o3 += a; o4 += a; o5 += a;
 }
 if (fz >= 0.0) {
  const double a = fz * 0.4911;
  o2 += a; o3 += a; o4 += a; o7 += a;
 } else {
  const double a = -fz * 0.4911;
  o0 += a; o1 += a; o5 += a; o6 += a;
 }
 if (tx >= 0.0) {
  const double a = tx * 19.8198;
  o1 += a; o3 += a; o4 += a; o6 += a;
 } else {
  const double a = -tx * 19.8198;
  o0 += a; o2 += a; o5 += a; o7 += a;
 }
 if (ty >= 0.0) {
  const double a = ty * 13.1935;
  o2 += a; o3 += a; o5 += a; o6 += a;
 } else {
  const double a = -ty * 13.1935;
  o0 += a; o1 += a; o4 += a; o7 += a;
 }
 if (tz >= 0.0) {
  const double a = tz * 7.3257;
  o0 += a; o3 += a; o6 += a; o7 += a;
 } else {
  const double a = -tz * 7.3257;
  o1 += a; o2 += a; o4 += a; o5 += a;
 }
 double mn = o0, mx = o0;
 if (o1 < mn) mn = o1; else if (o1 > mx) mx = o1;
 if (o2 < mn) mn = o2; else if (o2 > mx) mx = o2;
 if (o3 < mn) mn = o3; else if (o3 > mx) mx = o3;
 if (o4 < mn) mn = o4; else if (o4 > mx) mx = o4;
 if (o5 < mn) mn = o5; else if (o5 > mx) mx = o5;
 if (o6 < mn) mn = o6; else if (o6 > mx) mx = o6;
 if (o7 < mn) mn = o7; else if (o7 > mx) mx = o7;
 return mx - mn;
}
double availableAxisForce(const array<double,3>& dir_body, const array<double,3>& torque_body, double headroom_scale = 1.0) {
 const double tx = torque_body[0] * headroom_scale;
 const double ty = torque_body[1] * headroom_scale;
 const double tz = torque_body[2] * headroom_scale;
 if (maxFanForce(0.0, 0.0, 0.0, tx, ty, tz) >= kWrenchFanTotalLimit) {
  return 0.01;
 }
 double lo = 0.0;
 double hi = 0.19;
 for (int iter = 0; iter < 12; ++iter) {
  const double mid = 0.5 * (lo + hi);
  if (maxFanForce(dir_body[0] * mid, dir_body[1] * mid, dir_body[2] * mid, tx, ty, tz) <= kWrenchFanTotalLimit) {
   lo = mid;
  } else {
   hi = mid;
  }
 }
 return max(0.01, lo);
}
array<double,3> scaleForceForFanLimit(const array<double,3>& force_body, const array<double,3>& torque_body) {
 const double fx = force_body[0], fy = force_body[1], fz = force_body[2];
 const double tx = torque_body[0], ty = torque_body[1], tz = torque_body[2];
 if (maxFanForce(fx, fy, fz, tx, ty, tz) <= kWrenchFanTotalLimit) {
  return force_body;
 }
 if (maxFanForce(0.0, 0.0, 0.0, tx, ty, tz) >= kWrenchFanTotalLimit) {
  return {{0.0, 0.0, 0.0}};
 }
 double lo = 0.0;
 double hi = 1.0;
 for (int iter = 0; iter < 12; ++iter) {
  const double mid = 0.5 * (lo + hi);
  if (maxFanForce(fx * mid, fy * mid, fz * mid, tx, ty, tz) <= kWrenchFanTotalLimit) {
   lo = mid;
  } else {
   hi = mid;
  }
 }
 return {{fx * lo, fy * lo, fz * lo}};
}
double maxAxisTorque(const array<double,3>& axis_body) {
 const double max_t = maxFanForce(0.0, 0.0, 0.0, axis_body[0], axis_body[1], axis_body[2]);
 return max_t > 1e-9 ? 0.026 / max_t : 0.005;
}
double pointDistance(const Point& p1, const Point& p2) {
 const double dx = p1.x - p2.x;
 const double dy = p1.y - p2.y;
 const double dz = p1.z - p2.z;
 return sqrt(dx * dx + dy * dy + dz * dz);
}
double pathTurnAngleDeg(const Point& p_prev, const Point& p_curr, const Point& p_next) {
 const double ax = p_curr.x - p_prev.x, ay = p_curr.y - p_prev.y, az = p_curr.z - p_prev.z;
 const double bx = p_next.x - p_curr.x, by = p_next.y - p_curr.y, bz = p_next.z - p_curr.z;
 const double na = sqrt(ax * ax + ay * ay + az * az);
 const double nb = sqrt(bx * bx + by * by + bz * bz);
 if (na < 1e-6 || nb < 1e-6) return 180.0;
 const double dot = max(-1.0, min(1.0, (ax * bx + ay * by + az * bz) / (na * nb)));
 return acos(dot) * 180.0 / acos(-1.0);
}
double legTime(const Point& p1, const Quat& q1, const Point& p2, const Quat& q2, bool use_wrench = kUseWrenchControl) {
 const double dist = pointDistance(p1, p2);
 const double dot = min(1.0, fabs(quaternionDot(q1, q2)));
 const double angle = 2.0 * acos(dot);
 if (use_wrench) {
  double trans_time = 0.0;
  if (dist > kTransSkipThreshold) {
   if (dist <= kTransCruiseDist) {
    trans_time = 2.0 * sqrt(dist / kTransAccelEff);
   } else {
    trans_time = 2.0 * sqrt(kTransCruiseDist / kTransAccelEff) + (dist - kTransCruiseDist) / kTransCruiseSpeed;
   }
  }
  double rot_time = 0.0;
  if (angle > kRotSkipThreshold) {
   if (angle <= kRotCruiseAngle) {
    rot_time = 2.0 * sqrt(angle / kRotAccelEff);
   } else {
    rot_time = 2.0 * sqrt(kRotCruiseAngle / kRotAccelEff) + (angle - kRotCruiseAngle) / kRotCruiseSpeed;
   }
  }
  return max(trans_time, rot_time) + kRotTiebreakWeight * angle + kSettleTime;
 }
 const double trans_time = (dist <= kTransSkipThreshold) ? 0.0 : (4.0 + dist * 13.0);
 const double rot_time = (angle <= kRotSkipThreshold) ? 0.0 : (4.2 * angle);
 return max(trans_time, rot_time) + 3.5;
}
}
class UserTemplate {
public:
 explicit UserTemplate(ros::NodeHandle& nh) : nh_(nh), command_client_("/ctl/command", true),
  checkpoint_client_("/event/checkpoint_passed", true), stop_requested_(false), hover_stop_(false), hover_zero_on_exit_(true),
  action_active_(false), command_safe_(true), checkpoint_safe_(true), wrench_runtime_(kUseWrenchControl), started_(false),
  have_navigation_(false), have_velocity_(false), have_nav_stamp_(false), have_ctl_status_(false),
  navigation_status_(ib2_msgs::NavigationStatus::NAV_OFF), ctl_status_(-1), goalpoint_id_(-1), sim_mode_(toLowerCopy(getenv("SIM_MODE"))),
  linear_speed_(0.0), angular_speed_(0.0), nav_sim_sec_(-1.0), mission_started_at_sec_(-1.0) {
  current_orientation_.w = 1.0;
  wrench_pub_ = nh_.advertise<geometry_msgs::WrenchStamped>("/ctl/wrench", 1);
  ctl_status_sub_ = nh_.subscribe("/ctl/status", 1, &UserTemplate::ctlStatusCallback, this);
  start_sub_ = nh_.subscribe("/ib2_user/start", 1,
                                   &UserTemplate::startCallback, this);  // DO NOT REMOVE THIS LINE
  navigation_sub_ = nh_.subscribe("/sensor_fusion/navigation", 1, &UserTemplate::navigationCallback, this);
  stop_service_ = nh_.advertiseService("/ib2_user/stop",
                                              &UserTemplate::stopProcessing, this);  // DO NOT REMOVE THIS LINE
  mission_start_ = nh_.serviceClient<krpc_ib2_msgs::MissionStart>("/event/mission_start");
  mission_finished_ = nh_.serviceClient<krpc_ib2_msgs::MissionFinished>("/event/mission_finished");
  checkpoints_ = nh_.serviceClient<krpc_ib2_msgs::CheckPoints>("/mission/get_checkpoints");
  last_hover_int_err_ = {{0.0, 0.0, 0.0}};
        ros::param::set("/ib2_user/ready", true);  // DO NOT REMOVE THIS LINE
 }
 ~UserTemplate() {
  stopHoverHold();
 }
 void run() {
  ros::AsyncSpinner spinner(4);
  spinner.start();
  ros::waitForShutdown();
 }
private:
 enum WrenchMoveResult {
  kWrenchFallback = -1, kWrenchFailed = 0, kWrenchSuccess = 1
 };
 ros::NodeHandle nh_;
 ros::Publisher wrench_pub_;
 ros::Subscriber ctl_status_sub_;
 ros::Subscriber start_sub_;
 ros::Subscriber navigation_sub_;
 ros::ServiceServer stop_service_;
 actionlib::SimpleActionClient<ib2_msgs::CtlCommandAction> command_client_;
 actionlib::SimpleActionClient<krpc_ib2_msgs::CheckpointPassedAction> checkpoint_client_;
 ros::ServiceClient mission_start_;
 ros::ServiceClient mission_finished_;
 ros::ServiceClient checkpoints_;
 mutex state_mutex_;
 atomic<bool> stop_requested_;
 atomic<bool> hover_stop_;
 atomic<bool> hover_zero_on_exit_;
 thread hover_thread_;
 array<double,3> last_hover_int_err_;
 bool action_active_;
 bool command_safe_;
 bool checkpoint_safe_;
 int pending_event_id_ = -1;
 bool wrench_runtime_;
 bool started_;
 bool have_navigation_;
 bool have_velocity_;
 bool have_nav_stamp_;
 bool have_ctl_status_;
 int navigation_status_;
 int ctl_status_;
 int goalpoint_id_;
 string sim_mode_;
 double linear_speed_;
 double angular_speed_;
 Point current_position_;
 Quat current_orientation_;
 Vec3 linear_velocity_;
 Vec3 angular_velocity_;
 ros::Time nav_stamp_;
 double nav_sim_sec_;
 ros::WallTime nav_received_at_;
 double mission_started_at_sec_;
 static double nowSec() {
  const double sim_now = ros::Time::now().toSec();
  if (sim_now > 0.0) return sim_now;
  return ros::WallTime::now().toSec();
 }
 void ctlStatusCallback(const ib2_msgs::CtlStatus::ConstPtr& message) {
  Lock lock(state_mutex_);
  ctl_status_ = message->type.type;
  have_ctl_status_ = true;
 }
 void navigationCallback(const ib2_msgs::Navigation::ConstPtr& message) {
  const Point& p = message->pose.pose.position;
  if (!isfinite(p.x) || !isfinite(p.y) || !isfinite(p.z)) return;
  const double stamp_sec = message->pose.header.stamp.toSec();
  Lock lock(state_mutex_);
  current_position_ = p;
  current_orientation_ = message->pose.pose.orientation;
  const Vec3& linear = message->twist.linear;
  const Vec3& angular = message->twist.angular;
  linear_velocity_ = linear;
  angular_velocity_ = angular;
  linear_speed_ = sqrt(linear.x * linear.x + linear.y * linear.y + linear.z * linear.z);
  angular_speed_ = sqrt(angular.x * angular.x + angular.y * angular.y + angular.z * angular.z);
  have_velocity_ = isfinite(linear.x) && isfinite(linear.y) && isfinite(linear.z) &&
      isfinite(angular.x) && isfinite(angular.y) && isfinite(angular.z);
  nav_stamp_ = message->pose.header.stamp;
  have_nav_stamp_ = true;
  nav_sim_sec_ = stamp_sec > 0.0 ? stamp_sec : nowSec();
  nav_received_at_ = ros::WallTime::now();
  navigation_status_ = message->status.status;
  have_navigation_ = true;
 }
 bool isSettled() {
  Lock lock(state_mutex_);
  return have_velocity_ && linear_speed_ <= kStableLinearSpeed && angular_speed_ <= kStableAngularSpeed;
 }
 bool waitUntilStable() {
  const double max_wait = min(kStableWaitTimeout, max(0.0, remainingMissionTime() - kFinishReserve));
  const double start_sim = nowSec();
  const double deadline = start_sim + max_wait;
  const ros::WallTime wall_deadline = ros::WallTime::now() + ros::WallDuration(max(2.0, max_wait * 4.0));
  double stable_since = -1.0;
  while (ros::ok() && !stop_requested_ && nowSec() < deadline && ros::WallTime::now() < wall_deadline) {
   const bool stable = isSettled();
   const double now = nowSec();
   if (stable) {
    if (stable_since < 0.0) {
     stable_since = now;
    } else if (now - stable_since >= kStableHoldTime) {
     return true;
    }
   } else {
    stable_since = -1.0;
   }
   ros::WallDuration(0.04).sleep();
  }
  ROS_WARN("Robot did not fully settle before checkpoint evaluation; evaluating current pose");
  return false;
 }
 bool commandSafe() {
  Lock lock(state_mutex_);
  return command_safe_;
 }
 bool checkpointSafe() {
  Lock lock(state_mutex_);
  return checkpoint_safe_;
 }
 Quat checkpointRouteOrientation( const CheckpointTarget& checkpoint) const {
  return markerAimedQuaternion( checkpoint.pose.pose.position, checkpoint.marker_position,
   checkpoint.has_marker && sim_mode_ != "beginners", checkpoint.pose.pose.orientation);
 }
 double estimateRouteTime(const vector<CheckpointTarget>& route) {
  Point position;
  Quat orientation;
  {
   Lock lock(state_mutex_);
   if (!have_navigation_) return numeric_limits<double>::infinity();
   position = current_position_;
   orientation = current_orientation_;
  }
  double total = 0.0;
  for (vector<CheckpointTarget>::const_iterator item = route.begin();
   item != route.end(); ++item) {
   total += legTime(position, orientation, item->pose.pose.position, checkpointRouteOrientation(*item), wrench_runtime_);
   position = item->pose.pose.position;
   orientation = checkpointRouteOrientation(*item);
  }
  return total;
 }
 double moveTimeoutForPose(const Point& target_position, const Quat& target_orientation, bool is_goal = false) {
  const double reserve = is_goal ? 3.0 : (kFinishReserve + kCheckpointEventReserve);
  const double max_affordable = remainingMissionTime() - reserve;
  if (max_affordable <= 2.0) return 0.0;
  Point position;
  Quat orientation;
  {
   Lock lock(state_mutex_);
   if (!have_navigation_) return min(kMoveTimeout, max_affordable);
   position = current_position_;
   orientation = current_orientation_;
  }
  const double leg_est = legTime(position, orientation, target_position, target_orientation, wrench_runtime_);
  const double allocation = max(kMinMoveTimeout, leg_est * kMoveTimeoutScale);
  return min(kMoveTimeout, min(max_affordable, allocation));
 }
 CheckpointScoreEstimate estimateCheckpointScore(const CheckpointTarget& checkpoint) {
  CheckpointScoreEstimate result;
  result.valid = false;
  result.level = 0;
  result.best_level = 0;
  result.near_margins = false;
  result.position_locked = false;
  Point position;
  Quat orientation;
  {
   Lock lock(state_mutex_);
   if (!have_navigation_) return result;
   position = current_position_;
   orientation = current_orientation_;
  }
  vector<ScoreCriterion> criteria;
  const Point& target = checkpoint.pose.pose.position;
  const double dx = position.x - target.x;
  const double dy = position.y - target.y;
  const double dz = position.z - target.z;
  ScoreCriterion dist_crit;
  dist_crit.name = "position";
  dist_crit.error = sqrt(dx*dx + dy*dy + dz*dz);
  dist_crit.bands = checkpoint.distance_bands;
  dist_crit.level = bandLevel(dist_crit.error, dist_crit.bands);
  criteria.push_back(dist_crit);
  if (checkpoint.has_marker && sim_mode_ != "beginners") {
   const vector<double> view = unitVector(vector<double>{
    checkpoint.marker_position.x - position.x, checkpoint.marker_position.y - position.y, checkpoint.marker_position.z - position.z});
   if (!checkpoint.centering_bands.empty()) {
    ScoreCriterion centering;
    centering.name = "centering";
    centering.error = vectorAngleDeg(rotateForward(orientation), view);
    centering.bands = checkpoint.centering_bands;
    centering.level = bandLevel(centering.error, centering.bands);
    criteria.push_back(centering);
   }
   if (!checkpoint.roll_bands.empty()) {
    ScoreCriterion roll;
    roll.name = "roll";
    roll.error = wrappedAngleDifference( twistAngleDeg(orientation, view) - twistAngleDeg(checkpoint.pose.pose.orientation, view));
    roll.bands = checkpoint.roll_bands;
    roll.level = bandLevel(roll.error, roll.bands);
    criteria.push_back(roll);
   }
  }
  result.valid = !criteria.empty();
  result.level = numeric_limits<int>::max();
  result.best_level = numeric_limits<int>::max();
  result.near_margins = true;
  result.safely_inside_top = true;
  ostringstream details;
  for (size_t i = 0; i < criteria.size(); ++i) {
   const ScoreCriterion& criterion = criteria[i];
   result.level = criterion.level == 0 ? 0 :
      (result.level == 0 ? 0 : min(result.level, criterion.level));
   int criterion_max = 0;
   for (size_t b = 0; b < criterion.bands.size(); ++b) {
    criterion_max = max(criterion_max, criterion.bands[b].second);
   }
   result.best_level = min(result.best_level, criterion_max);
   if (criterion.error > criterion.bands.back().first * kScoreRetryMarginFactor) {
    result.near_margins = false;
   }
   if (!criterion.bands.empty() && criterion.error > criterion.bands.front().first * kTopBandSafeMarginRatio) {
    result.safely_inside_top = false;
   }
   if (i) details << ", ";
   details << criterion.name << "=" << criterion.error << ":" << criterion.level;
  }
  if (!result.valid) {
   result.level = 0;
   result.best_level = 0;
   result.near_margins = false;
   result.safely_inside_top = false;
  } else {
   if (result.level < result.best_level) {
    result.safely_inside_top = false;
   }
   if (!dist_crit.bands.empty() && dist_crit.level >= result.best_level &&
    dist_crit.error <= dist_crit.bands.front().first * kPositionLockMarginRatio) {
    result.position_locked = true;
   }
  }
  result.details = details.str();
  return result;
 }
 void buildScoreCorrectionTarget(const CheckpointTarget& checkpoint, const CheckpointScoreEstimate& estimate, Point& target_position,
         Quat& target_orientation) {
  Point current_pos;
  bool have_nav = false;
  {
   Lock lock(state_mutex_);
   current_pos = current_position_;
   have_nav = have_navigation_;
  }
  target_position = checkpoint.pose.pose.position;
  if (have_nav && checkpoint.has_marker && sim_mode_ != "beginners" && estimate.position_locked) {
   target_position = current_pos;
  }
  if (sim_mode_ != "beginners") {
   target_orientation = markerAimedQuaternion( target_position, checkpoint.marker_position, checkpoint.has_marker,
    checkpoint.pose.pose.orientation);
  } else {
   target_orientation = checkpoint.pose.pose.orientation;
  }
 }
 bool scoreRetryAffordable(const CheckpointTarget& checkpoint, const vector<CheckpointTarget>& remaining_route,
       const CheckpointScoreEstimate& estimate, Point& corr_pos, Quat& corr_ori, bool is_goal = false) {
  if (!estimate.valid || estimate.safely_inside_top || !estimate.near_margins) {
   return false;
  }
  Point position;
  Quat orientation;
  {
   Lock lock(state_mutex_);
   if (!have_navigation_) return false;
   position = current_position_;
   orientation = current_orientation_;
  }
  buildScoreCorrectionTarget(checkpoint, estimate, corr_pos, corr_ori);
  const double retry_time = max(kMinMoveTimeout, legTime(position, orientation, corr_pos, corr_ori, wrench_runtime_));
  const double reserve_base = is_goal ? 3.0 : kFinishReserve;
  const double reserve = reserve_base + kScoreRetrySlack + (remaining_route.size() + 1) * kCheckpointEventReserve +
   estimateRouteTime(remaining_route) * 1.15 + retry_time * kMoveTimeoutScale;
  return remainingMissionTime() > reserve;
 }
 bool waitForNavigation() {
  const ros::WallTime deadline = ros::WallTime::now() + ros::WallDuration(kNavigationStartupTimeout);
  while (ros::ok() && !stop_requested_ && ros::WallTime::now() < deadline) {
   bool ready = false;
   {
    Lock lock(state_mutex_);
    ready = have_navigation_ && (navigation_status_ == ib2_msgs::NavigationStatus::NAV_FUSION ||
      navigation_status_ == ib2_msgs::NavigationStatus::NAV_SLAM);
   }
   if (ready) {
    ROS_INFO("Navigation is ready; connecting to action servers");
    if (!command_client_.waitForServer(ros::Duration(5.0)) || !checkpoint_client_.waitForServer(ros::Duration(5.0))) {
     ROS_ERROR("Required action server unavailable before mission start");
     return false;
    }
    ROS_INFO("Starting mission");
    return true;
   }
   ros::WallDuration(0.1).sleep();
  }
  ROS_ERROR("Navigation did not become ready before mission start");
  return false;
 }
 vector<CheckpointTarget> planShortRoute( const vector<CheckpointTarget>& checkpoints, int goalpoint_id, bool log_route = true) {
  Point position;
  Quat orientation;
  bool have_navigation = false;
  {
   Lock lock(state_mutex_);
   position = current_position_;
   orientation = current_orientation_;
   have_navigation = have_navigation_;
  }
  const vector<CheckpointTarget>::const_iterator goal_it = find_if(
   checkpoints.begin(), checkpoints.end(), [goalpoint_id](const CheckpointTarget& item) {
    return goalpoint_id >= 0 && item.id == goalpoint_id;
   });
  const bool has_goal = goal_it != checkpoints.end();
  vector<CheckpointTarget> remaining;
  for (vector<CheckpointTarget>::const_iterator item = checkpoints.begin();
   item != checkpoints.end(); ++item) {
   if (!has_goal || item->id != goalpoint_id) remaining.push_back(*item);
  }
  vector<CheckpointTarget> route;
  route.reserve(checkpoints.size());
  if (remaining.empty()) {
  } else if (!have_navigation) {
   ROS_WARN("Navigation pose not ready; visiting checkpoints by ID");
   route = remaining;
  } else if (remaining.size() <= kExactRouteLimit) {
   const size_t count = remaining.size();
   const size_t state_count = static_cast<size_t>(1) << count;
   const double infinity = numeric_limits<double>::infinity();
   vector<Quat> route_orientation(count);
   vector<vector<double> > leg(count, vector<double>(count, 0.0));
   for (size_t a = 0; a < count; ++a) {
    route_orientation[a] = checkpointRouteOrientation(remaining[a]);
    for (size_t b = 0; b < count; ++b) {
     leg[a][b] = legTime(remaining[a].pose.pose.position, route_orientation[a], remaining[b].pose.pose.position,
          checkpointRouteOrientation(remaining[b]), wrench_runtime_);
    }
   }
   vector<vector<double> > costs( state_count, vector<double>(count, infinity));
   vector<vector<int> > parents( state_count, vector<int>(count, -1));
   for (size_t index = 0; index < count; ++index) {
    costs[static_cast<size_t>(1) << index][index] = legTime(position, orientation, remaining[index].pose.pose.position,
       route_orientation[index], wrench_runtime_);
   }
   for (size_t mask = 1; mask < state_count; ++mask) {
    for (size_t last = 0; last < count; ++last) {
     if (!(mask & (static_cast<size_t>(1) << last)) || !isfinite(costs[mask][last])) continue;
     for (size_t next = 0; next < count; ++next) {
      const size_t bit = static_cast<size_t>(1) << next;
      if (mask & bit) continue;
      const size_t next_mask = mask | bit;
      const double candidate = costs[mask][last] + leg[last][next];
      if (candidate < costs[next_mask][next]) {
       costs[next_mask][next] = candidate;
       parents[next_mask][next] = static_cast<int>(last);
      }
     }
    }
   }
   const size_t full_mask = state_count - 1;
   size_t last = 0;
   double best_cost = infinity;
   for (size_t index = 0; index < count; ++index) {
    double candidate = costs[full_mask][index];
    if (has_goal) {
     candidate += legTime( remaining[index].pose.pose.position, route_orientation[index],
      goal_it->pose.pose.position, checkpointRouteOrientation(*goal_it), wrench_runtime_);
    }
    if (candidate < best_cost) {
     best_cost = candidate;
     last = index;
    }
   }
   if (log_route) ROS_INFO("Estimated cycle route time: %.1f s", best_cost);
   vector<size_t> order;
   size_t mask = full_mask;
   int previous = static_cast<int>(last);
   while (previous >= 0) {
    const size_t index = static_cast<size_t>(previous);
    order.push_back(index);
    previous = parents[mask][index];
    mask ^= static_cast<size_t>(1) << index;
   }
   for (vector<size_t>::const_reverse_iterator it = order.rbegin();
    it != order.rend(); ++it) route.push_back(remaining[*it]);
  } else {
   const Point start_pos = position;
   const Quat start_ori = orientation;
   while (!remaining.empty()) {
    size_t nearest_index = 0;
    double nearest_leg_time = numeric_limits<double>::max();
    for (size_t index = 0; index < remaining.size(); ++index) {
     const double candidate = legTime(position, orientation, remaining[index].pose.pose.position,
      checkpointRouteOrientation(remaining[index]), wrench_runtime_);
     if (candidate < nearest_leg_time) {
      nearest_leg_time = candidate;
      nearest_index = index;
     }
    }
    route.push_back(remaining[nearest_index]);
    position = remaining[nearest_index].pose.pose.position;
    orientation = checkpointRouteOrientation(remaining[nearest_index]);
    remaining.erase(remaining.begin() + nearest_index);
   }
   const auto routeCost = [&](const vector<CheckpointTarget>& seq) -> double {
    if (seq.empty()) return 0.0;
    double total = legTime(start_pos, start_ori, seq.front().pose.pose.position, checkpointRouteOrientation(seq.front()), wrench_runtime_);
    for (size_t idx = 0; idx + 1 < seq.size(); ++idx) {
     total += legTime(seq[idx].pose.pose.position, checkpointRouteOrientation(seq[idx]), seq[idx + 1].pose.pose.position,
         checkpointRouteOrientation(seq[idx + 1]), wrench_runtime_);
    }
    if (has_goal) {
     total += legTime(seq.back().pose.pose.position, checkpointRouteOrientation(seq.back()), goal_it->pose.pose.position,
         checkpointRouteOrientation(*goal_it), wrench_runtime_);
    }
    return total;
   };
   double best_cost = routeCost(route);
   bool improved = true;
   while (improved && route.size() > 2) {
    improved = false;
    for (size_t i = 0; i + 1 < route.size(); ++i) {
     for (size_t j = i + 1; j < route.size(); ++j) {
      vector<CheckpointTarget> candidate = route;
      reverse(candidate.begin() + i, candidate.begin() + j + 1);
      const double candidate_cost = routeCost(candidate);
      if (candidate_cost + 1e-6 < best_cost) {
       route = candidate;
       best_cost = candidate_cost;
       improved = true;
      }
     }
    }
   }
  }
  if (!has_goal && goalpoint_id >= 0) {
   ROS_WARN("Goal checkpoint %d is missing from the checkpoint list", goalpoint_id);
  }
  if (has_goal) route.push_back(*goal_it);
  if (log_route) {
   ostringstream route_ids;
   for (size_t index = 0; index < route.size(); ++index) {
    if (index) route_ids << ", ";
    route_ids << route[index].id;
   }
   ROS_INFO("Cycle route (%lu checkpoints): %s", static_cast<unsigned long>(route.size()), route_ids.str().c_str());
  }
  return route;
 }
 double remainingMissionTime() const {
  if (mission_started_at_sec_ < 0.0) return kMissionLimit;
  return max(0.0, kMissionLimit - (nowSec() - mission_started_at_sec_));
 }
 bool notifyMissionStart() {
  const double timeout = min(10.0, remainingMissionTime() - kFinishReserve);
  if (timeout <= 0.0 || !mission_start_.waitForExistence(ros::Duration(timeout))) {
   ROS_ERROR("Timed out waiting for /event/mission_start");
   return false;
  }
  krpc_ib2_msgs::MissionStart service;
  if (!mission_start_.call(service)) {
   ROS_ERROR("Could not call /event/mission_start");
   return false;
  }
  ROS_INFO("mission_start: success=%s message=%s", service.response.success ? "true" : "false", service.response.message.c_str());
  return service.response.success;
 }
 bool notifyMissionFinished() {
  const double timeout = min(5.0, remainingMissionTime());
  if (timeout <= 0.0 || !mission_finished_.waitForExistence(ros::Duration(timeout))) {
   ROS_ERROR("Timed out waiting for /event/mission_finished");
   return false;
  }
  krpc_ib2_msgs::MissionFinished service;
  if (!mission_finished_.call(service)) {
   ROS_ERROR("Could not call /event/mission_finished");
   return false;
  }
  ROS_INFO("mission_finished: success=%s message=%s", service.response.success ? "true" : "false", service.response.message.c_str());
  return service.response.success;
 }
 bool getCheckpointTargets(vector<CheckpointTarget>& targets) {
  const double timeout = min(10.0, remainingMissionTime() - kFinishReserve);
  if (timeout <= 0.0 || !checkpoints_.waitForExistence(ros::Duration(timeout))) {
   ROS_ERROR("Timed out waiting for /mission/get_checkpoints");
   return false;
  }
  krpc_ib2_msgs::CheckPoints service;
  if (!checkpoints_.call(service) || !service.response.success) {
   ROS_ERROR("Could not get checkpoints: %s", service.response.message.c_str());
   return false;
  }
  int goalpoint_id = -1;
  try {
   istringstream json(service.response.message);
   PTree root;
   boost::property_tree::read_json(json, root);
   const PTree& const_root = root;
   goalpoint_id = const_root.get<int>("goalpoint_id", -1);
   if (goalpoint_id < 0) {
    if (const boost::optional<const PTree&> goal = const_root.get_child_optional("Goal")) {
     goalpoint_id = goal->get<int>("checkpoint_id", -1);
    }
   }
   const boost::optional<const PTree&> lower_items = const_root.get_child_optional("checkpoints");
   const PTree& items = lower_items ? *lower_items : const_root.get_child("Checkpoints");
   for (PTree::const_iterator item = items.begin();
    item != items.end(); ++item) {
    const PTree& checkpoint = item->second;
    CheckpointTarget target;
    target.has_marker = false;
    target.id = checkpoint.get<int>("checkpoint_id", checkpoint.get<int>("checkpointid", checkpoint.get<int>("id", -1)));
    if (target.id < 0) throw runtime_error("checkpoint has no valid ID");
    const vector<double> position = readArray(checkpoint, "position", 3);
    target.pose.header.frame_id = "iss_body";
    target.pose.pose.position.x = position[0];
    target.pose.pose.position.y = position[1];
    target.pose.pose.position.z = position[2];
    vector<double> quaternion(4, 0.0);
    quaternion[3] = 1.0;
    const boost::optional<const PTree&> attitude = checkpoint.get_child_optional("attitude");
    if (attitude && attitude->get_child_optional("quaternion")) {
     quaternion = readArray(*attitude, "quaternion", 4);
    } else if (checkpoint.get_child_optional("quaternion")) {
     quaternion = readArray(checkpoint, "quaternion", 4);
    }
    const double norm = sqrt(quaternion[0] * quaternion[0] + quaternion[1] * quaternion[1] + quaternion[2] * quaternion[2] +
           quaternion[3] * quaternion[3]);
    if (norm < 1e-9) throw runtime_error("quaternion cannot be zero");
    for (size_t i = 0; i < 4; ++i) quaternion[i] /= norm;
    target.pose.pose.orientation.x = quaternion[0];
    target.pose.pose.orientation.y = quaternion[1];
    target.pose.pose.orientation.z = quaternion[2];
    target.pose.pose.orientation.w = quaternion[3];
    const boost::optional<const PTree&> marker_pose = checkpoint.get_child_optional("marker_pose");
    if (marker_pose && marker_pose->get_child_optional("position")) {
     const vector<double> marker = readArray(*marker_pose, "position", 3);
     target.marker_position.x = marker[0];
     target.marker_position.y = marker[1];
     target.marker_position.z = marker[2];
     target.has_marker = true;
    }
    target.distance_bands = readBands(checkpoint.get_child_optional("score_bands"), false);
    if (target.distance_bands.empty()) {
     target.distance_bands.push_back(make_pair(0.2, 3));
     target.distance_bands.push_back(make_pair(0.4, 2));
     target.distance_bands.push_back(make_pair(0.6, 1));
    }
    if (attitude) {
     target.centering_bands = readBands( attitude->get_child_optional("centering_bands"), true);
     target.roll_bands = readBands( attitude->get_child_optional("roll_bands"), true);
    }
    targets.push_back(target);
   }
  } catch (const exception& error) {
   ROS_ERROR("Invalid checkpoint response: %s", error.what());
   targets.clear();
   return false;
  }
  if (targets.empty()) {
   ROS_ERROR("Checkpoint response contains no checkpoints");
   return false;
  }
  sort(targets.begin(), targets.end(), [](const CheckpointTarget& left, const CheckpointTarget& right) {
     return left.id < right.id;
    });
  set<int> ids;
  for (vector<CheckpointTarget>::const_iterator item = targets.begin();
   item != targets.end(); ++item) {
   if (!ids.insert(item->id).second) {
    ROS_ERROR("Checkpoint response contains duplicate ID %d", item->id);
    targets.clear();
    return false;
   }
  }
  goalpoint_id_ = goalpoint_id;
  const vector<CheckpointTarget> parsed_targets = targets;
  targets = planShortRoute(parsed_targets, goalpoint_id);
  set<int> planned_ids;
  for (vector<CheckpointTarget>::const_iterator item = targets.begin();
   item != targets.end(); ++item) {
   planned_ids.insert(item->id);
  }
  if (planned_ids != ids || targets.size() != ids.size()) {
   ROS_ERROR("Route planner returned an incomplete route; falling back to checkpoint ID order");
   targets = parsed_targets;
   sort(targets.begin(), targets.end(), [](const CheckpointTarget& left, const CheckpointTarget& right) {
      return left.id < right.id;
     });
   if (goalpoint_id >= 0) {
    const vector<CheckpointTarget>::iterator goal = find_if( targets.begin(), targets.end(), [goalpoint_id](const CheckpointTarget& item) {
      return item.id == goalpoint_id;
     });
    if (goal != targets.end()) {
     const CheckpointTarget target = *goal;
     targets.erase(goal);
     targets.push_back(target);
    }
   }
  }
  ROS_INFO("Loaded %lu checkpoints", static_cast<unsigned long>(targets.size()));
  return true;
 }
 template <typename ClientType> bool ensureClientIdle(const char* name, ClientType& client, double cancel_timeout) {
  if (client.getState().isDone()) return true;
  ROS_WARN("%s still has an active/pending goal; waiting before issuing next", name);
  const double wait_limit = min( cancel_timeout, max(0.0, remainingMissionTime() - kFinishReserve));
  if (wait_limit > 0.0 && client.waitForResult(ros::Duration(wait_limit * 0.5))) {
   return true;
  }
  client.cancelGoal();
  if (wait_limit > 0.0 && client.waitForResult(ros::Duration(wait_limit))) {
   return true;
  }
  ROS_ERROR("%s cancellation is still pending; cannot send overlapping goal", name);
  return false;
 }
 void publishWrench(const array<double,3>& force_body, const array<double,3>& torque_body) {
  geometry_msgs::WrenchStamped msg;
  msg.header.stamp = ros::Time::now();
  msg.header.frame_id = "body";
  msg.wrench.force.x = force_body[0];
  msg.wrench.force.y = force_body[1];
  msg.wrench.force.z = force_body[2];
  msg.wrench.torque.x = torque_body[0];
  msg.wrench.torque.y = torque_body[1];
  msg.wrench.torque.z = torque_body[2];
  wrench_pub_.publish(msg);
 }
 void publishZeroWrench() {
  publishWrench({{0.0, 0.0, 0.0}}, {{0.0, 0.0, 0.0}});
 }
 struct ZeroWrenchGuard {
  UserTemplate* owner;
  bool active;
  explicit ZeroWrenchGuard(UserTemplate* self) : owner(self), active(true) {}
  void release() { active = false; }
  ~ZeroWrenchGuard() {
   if (active) owner->publishZeroWrench();
  }
 };
 void stopHoverHold(bool zero_wrench = true) {
  hover_zero_on_exit_ = zero_wrench;
  hover_stop_ = true;
  if (hover_thread_.joinable() && hover_thread_.get_id() != this_thread::get_id()) {
   hover_thread_.join();
  }
 }
 void startHoverHold(const Point& target_position, const Quat& target_orientation) {
  stopHoverHold();
  if (!wrench_runtime_) return;
  array<double,3> int_seed{{0.0, 0.0, 0.0}};
  {
   Lock lock(state_mutex_);
   if (stop_requested_ || (have_ctl_status_ && ctl_status_ != ib2_msgs::CtlStatusType::STAND_BY)) {
    return;
   }
   int_seed = last_hover_int_err_;
  }
  const Point t_pos = target_position;
  const Quat t_ori = normalizedQuaternion(target_orientation);
  hover_zero_on_exit_ = true;
  hover_stop_ = false;
  hover_thread_ = thread([this, t_pos, t_ori, int_seed]() {
   array<double,3> int_err = int_seed;
   double last_sim = nowSec();
   const double max_i = kWrenchHoverIntLimit / max(1e-6, kWrenchHoverKi);
   while (ros::ok() && !hover_stop_ && !stop_requested_) {
    const double now = nowSec();
    const double step_dt = (now > last_sim) ? max(0.01, min(0.15, now - last_sim)) : kWrenchHoverThreadDt;
    last_sim = now;
    bool have_ctl = false;
    int ctl_status = -1;
    bool have_nav = false;
    bool have_vel = false;
    double nav_age = 999.0;
    Point pos;
    Quat ori;
    Vec3 vel;
    Vec3 omega;
    {
     Lock lock(state_mutex_);
     have_ctl = have_ctl_status_;
     ctl_status = ctl_status_;
     have_nav = have_navigation_;
     have_vel = have_velocity_;
     pos = current_position_;
     ori = current_orientation_;
     vel = linear_velocity_;
     omega = angular_velocity_;
     if (have_nav) nav_age = max(0.0, now - nav_sim_sec_);
    }
    if (have_ctl && ctl_status != ib2_msgs::CtlStatusType::STAND_BY) break;
    if (!have_nav || !have_vel || nav_age > 1.5) {
     publishZeroWrench();
     ros::WallDuration(kWrenchHoverThreadDt).sleep();
     continue;
    }
    const Quat q_m = normalizedQuaternion(ori);
    Quat q_m_conj;
    q_m_conj.x = -q_m.x; q_m_conj.y = -q_m.y; q_m_conj.z = -q_m.z; q_m_conj.w = q_m.w;
    const double dx = t_pos.x - pos.x;
    const double dy = t_pos.y - pos.y;
    const double dz = t_pos.z - pos.z;
    const double dist = sqrt(dx * dx + dy * dy + dz * dz);
    Quat q_target = t_ori;
    if (quaternionDot(t_ori, q_m) < 0.0) {
     q_target.x = -q_target.x; q_target.y = -q_target.y;
     q_target.z = -q_target.z; q_target.w = -q_target.w;
    }
    Quat q_target_conj;
    q_target_conj.x = -q_target.x; q_target_conj.y = -q_target.y;
    q_target_conj.z = -q_target.z; q_target_conj.w = q_target.w;
    Quat qe = multiplyQuaternions(q_target_conj, q_m);
    if (qe.w < 0.0) {
     qe.x = -qe.x; qe.y = -qe.y; qe.z = -qe.z; qe.w = -qe.w;
    }
    const double sin_half = sqrt(qe.x * qe.x + qe.y * qe.y + qe.z * qe.z);
    const double theta = 2.0 * atan2(sin_half, qe.w);
    array<double,3> wc{{0.0, 0.0, 0.0}};
    if (sin_half > 1e-7) {
     const array<double,3> err_axis{{-qe.x / sin_half, -qe.y / sin_half, -qe.z / sin_half}};
     const double alpha_avail = (maxAxisTorque(err_axis) * (kWrenchFanCloseTorqueLimit / 0.026) * 0.62) / kBodyInertia;
     const double w_speed = min( 0.82, min(sqrt(2.0 * alpha_avail * theta), 2.15 * theta));
     wc[0] = w_speed * err_axis[0];
     wc[1] = w_speed * err_axis[1];
     wc[2] = w_speed * err_axis[2];
    }
    const double t_scale = 3.85 * kBodyInertia;
    array<double,3> t_body{{
     t_scale * (wc[0] - omega.x), t_scale * (wc[1] - omega.y), t_scale * (wc[2] - omega.z)
    }};
    const double max_fj_t = maxFanForce(0.0, 0.0, 0.0, t_body[0], t_body[1], t_body[2]);
    if (max_fj_t > kWrenchFanCloseTorqueLimit) {
     const double ratio_t = kWrenchFanCloseTorqueLimit / max_fj_t;
     t_body[0] *= ratio_t; t_body[1] *= ratio_t; t_body[2] *= ratio_t;
    }
    if (dist < kWrenchHoverIntDist) {
     int_err[0] = max(-max_i, min(max_i, int_err[0] + dx * step_dt));
     int_err[1] = max(-max_i, min(max_i, int_err[1] + dy * step_dt));
     int_err[2] = max(-max_i, min(max_i, int_err[2] + dz * step_dt));
    }
    const double vx_ref = max(-0.22, min(0.22, 3.75 * dx));
    const double vy_ref = max(-0.22, min(0.22, 3.75 * dy));
    const double vz_ref = max(-0.22, min(0.22, 3.75 * dz));
    const array<double,3> f_world{{
     4.65 * (vx_ref - vel.x) * kBodyMass + kWrenchHoverKi * int_err[0], 4.65 * (vy_ref - vel.y) * kBodyMass + kWrenchHoverKi * int_err[1],
     4.65 * (vz_ref - vel.z) * kBodyMass + kWrenchHoverKi * int_err[2]
    }};
    const array<double,3> f_body = scaleForceForFanLimit(rotateVector(f_world, q_m_conj), t_body);
    publishWrench(f_body, t_body);
    ros::WallDuration(kWrenchHoverThreadDt).sleep();
   }
   {
    Lock lock(state_mutex_);
    last_hover_int_err_ = int_err;
   }
   if (hover_zero_on_exit_) {
    publishZeroWrench();
   }
  });
 }
 bool ensureWrenchStandby() {
  bool have_ctl = false;
  int ctl_status = -1;
  bool have_stamp = false;
  ros::Time nav_stamp;
  {
   Lock lock(state_mutex_);
   have_ctl = have_ctl_status_;
   ctl_status = ctl_status_;
   have_stamp = have_nav_stamp_;
   nav_stamp = nav_stamp_;
  }
  if (have_ctl && ctl_status == ib2_msgs::CtlStatusType::STAND_BY) {
   return true;
  }
  const double server_timeout = min(2.0, max(0.0, remainingMissionTime() - kFinishReserve));
  if (server_timeout <= 0.0 || !command_client_.waitForServer(ros::Duration(server_timeout))) {
   return false;
  }
  if (!ensureClientIdle("/ctl/command", command_client_, kCancelTimeout)) {
   return false;
  }
  ib2_msgs::CtlCommandGoal goal;
  goal.target.header.stamp = have_stamp ? nav_stamp : ros::Time::now();
  goal.target.header.frame_id = "iss_body";
  goal.target.pose.orientation.w = 1.0;
  goal.type.type = ib2_msgs::CtlStatusType::STAND_BY;
  command_client_.sendGoal(goal);
  if (!command_client_.waitForResult(ros::Duration(2.5))) {
   command_client_.cancelGoal();
   command_client_.waitForResult(ros::Duration(2.0));
   Lock lock(state_mutex_);
   return have_ctl_status_ && ctl_status_ == ib2_msgs::CtlStatusType::STAND_BY;
  }
  const double deadline = nowSec() + 2.5;
  const ros::WallTime wall_deadline = ros::WallTime::now() + ros::WallDuration(20.0);
  while (ros::ok() && !stop_requested_ && nowSec() < deadline && ros::WallTime::now() < wall_deadline) {
   {
    Lock lock(state_mutex_);
    if (have_ctl_status_ && ctl_status_ == ib2_msgs::CtlStatusType::STAND_BY) {
     ros::WallDuration(0.01).sleep();
     return true;
    }
   }
   ros::WallDuration(0.01).sleep();
  }
  Lock lock(state_mutex_);
  return !have_ctl_status_ || ctl_status_ == ib2_msgs::CtlStatusType::STAND_BY;
 }
 WrenchMoveResult moveToPoseWrench(int checkpoint_id, const Point& target_position, const Quat& aimed_orientation, double timeout,
         const CheckpointTarget* score_checkpoint, bool is_goal = false, const Point* next_position = nullptr) {
  stopHoverHold(false);
  if (!ensureWrenchStandby()) {
   ROS_WARN("Could not confirm ctl_only STAND_BY; switching to /ctl/command mode");
   wrench_runtime_ = false;
   return kWrenchFallback;
  }
  const Quat q_goal_static = normalizedQuaternion(aimed_orientation);
  double pos_tol = kWrenchPosTol;
  double soft_pos_limit = max(pos_tol, kWrenchSoftPosTol);
  double proj_pos_limit = max(pos_tol * 1.18, 0.066);
  double soft_proj_limit = max(proj_pos_limit, kWrenchSoftProjTol);
  double att_tol_deg = kWrenchAttTolDeg;
  double soft_att_tol_deg = kWrenchSoftAngTolDeg;
  bool use_dynamic_marker = false;
  Point marker_pos;
  Quat ref_q = q_goal_static;
  double cent_limit = -1.0;
  double roll_limit = -1.0;
  double soft_cent_limit = -1.0;
  double soft_roll_limit = -1.0;
  if (score_checkpoint) {
   if (!score_checkpoint->distance_bands.empty()) {
    pos_tol = min(pos_tol, score_checkpoint->distance_bands.front().first * 0.74);
    soft_pos_limit = min( soft_pos_limit, score_checkpoint->distance_bands.front().first * 0.76);
    proj_pos_limit = min( proj_pos_limit, score_checkpoint->distance_bands.front().first * 0.82);
    soft_proj_limit = min( soft_proj_limit, score_checkpoint->distance_bands.front().first * 0.84);
   }
   if (sim_mode_ != "beginners") {
    if (score_checkpoint->has_marker) {
     use_dynamic_marker = true;
     marker_pos = score_checkpoint->marker_position;
    }
    ref_q = normalizedQuaternion(score_checkpoint->pose.pose.orientation);
    if (!score_checkpoint->centering_bands.empty()) {
     att_tol_deg = min( kWrenchAttTolDeg, score_checkpoint->centering_bands.front().first * 0.72);
     soft_att_tol_deg = min( soft_att_tol_deg, score_checkpoint->centering_bands.front().first * 0.78);
     cent_limit = score_checkpoint->centering_bands.front().first * 0.76;
     soft_cent_limit = min( kWrenchSoftCritTolDeg, score_checkpoint->centering_bands.front().first * 0.76);
    }
    if (!score_checkpoint->roll_bands.empty()) {
     const double base_att = score_checkpoint->centering_bands.empty() ? kWrenchAttTolDeg : att_tol_deg;
     att_tol_deg = min( base_att, score_checkpoint->roll_bands.front().first * 0.72);
     soft_att_tol_deg = min( soft_att_tol_deg, score_checkpoint->roll_bands.front().first * 0.78);
     roll_limit = score_checkpoint->roll_bands.front().first * 0.68;
     soft_roll_limit = min( kWrenchSoftCritTolDeg, score_checkpoint->roll_bands.front().first * 0.76);
    }
   }
  }
  ROS_INFO("Moving robot to checkpoint %d via v22_turbo /ctl/wrench (timeout=%.1f s)", checkpoint_id, timeout);
  const double pi = acos(-1.0);
  const double start_sim = nowSec();
  const double deadline = start_sim + max(0.0, timeout);
  const double soft_deadline = start_sim + max(2.0, timeout * 0.72);
  const ros::WallTime wall_deadline = ros::WallTime::now() + ros::WallDuration(max(120.0, timeout * 20.0));
  double stable_since = -1.0;
  double soft_stable_since = -1.0;
  array<double,3> int_err{{0.0, 0.0, 0.0}};
  array<double,3> v_ema{{0.0, 0.0, 0.0}};
  bool have_v_ema = false;
  double last_sim = start_sim;
  double leg_v_pass = 0.0;
  bool use_sel_x = false;
  double sprint_d_rel = 0.45;
  double sprint_v_rel = 0.12;
  Quat q_sel_x = q_goal_static;
  {
   Point init_pos;
   Quat init_ori;
   bool have_init_nav = false;
   {
    Lock lock(state_mutex_);
    init_pos = current_position_;
    init_ori = current_orientation_;
    have_init_nav = have_navigation_;
   }
   if (have_init_nav) {
    const double ix = target_position.x - init_pos.x;
    const double iy = target_position.y - init_pos.y;
    const double iz = target_position.z - init_pos.z;
    const double idist = sqrt(ix * ix + iy * iy + iz * iz);
    if (!is_goal && next_position && kFlybyEnable && idist >= 0.45) {
     const double out_turn = pathTurnAngleDeg(init_pos, target_position, *next_position);
     if (out_turn <= kApexFlythroughMaxTurnDeg) {
      const double next_dist = pointDistance(target_position, *next_position);
      const double v_next_cap = sqrt( max(0.0, 2.0 * kApexNextLegSafeAccel * max(0.0, next_dist - 0.16)));
      const double scaled = kApexFlythroughMaxPass * cos(out_turn * pi / 180.0);
      const double cand_vp = min(kApexFlythroughMaxPass, min(scaled, v_next_cap));
      if (cand_vp >= 0.070) {
       leg_v_pass = max(kApexFlythroughMinPass, cand_vp);
       ROS_INFO("Checkpoint %d apex fly-through enabled (out_turn=%.1f deg next=%.2f m v_pass=%.3f m/s)",
         checkpoint_id, out_turn, next_dist, leg_v_pass);
      }
     }
    }
    if (idist >= kSprintXMinLegDist) {
     const vector<double> dir0{ix / idist, iy / idist, iz / idist};
     const Quat q0 = normalizedQuaternion(init_ori);
     const vector<double> bx0 = rotateForward(q0);
     const double dot_x = bx0[0] * dir0[0] + bx0[1] * dir0[1] + bx0[2] * dir0[2];
     const vector<double> bx_signed = (dot_x >= 0.0) ? bx0 : vector<double>{-bx0[0], -bx0[1], -bx0[2]};
     const Quat q_cand = normalizedQuaternion( multiplyQuaternions(quaternionFromVectors(bx_signed, dir0), q0));
     auto quatSlew = [](const Quat& qa, const Quat& qb, array<double,3>& axis_out) -> double {
      Quat qac; qac.x = -qa.x; qac.y = -qa.y; qac.z = -qa.z; qac.w = qa.w;
      Quat qd = multiplyQuaternions(qac, qb);
      if (qd.w < 0.0) { qd.x = -qd.x; qd.y = -qd.y; qd.z = -qd.z; qd.w = -qd.w; }
      const double sh = sqrt(qd.x * qd.x + qd.y * qd.y + qd.z * qd.z);
      if (sh > 1e-7) {
       axis_out = {{qd.x / sh, qd.y / sh, qd.z / sh}};
      } else {
       axis_out = {{0.0, 0.0, 1.0}};
      }
      return 2.0 * atan2(sh, qd.w);
     };
     array<double,3> ax_to_x{{0.0, 0.0, 1.0}};
     array<double,3> ax_back{{0.0, 0.0, 1.0}};
     array<double,3> ax_dir{{0.0, 0.0, 1.0}};
     const double slew_to_x = quatSlew(q0, q_cand, ax_to_x);
     const double slew_back = quatSlew(q_cand, q_goal_static, ax_back);
     const double slew_direct = quatSlew(q0, q_goal_static, ax_dir);
     const double extra_slew_deg = (slew_to_x + slew_back - slew_direct) * 180.0 / pi;
     Quat q_goal_conj;
     q_goal_conj.x = -q_goal_static.x;
     q_goal_conj.y = -q_goal_static.y;
     q_goal_conj.z = -q_goal_static.z;
     q_goal_conj.w = q_goal_static.w;
     const array<double,3> dir_end_body = rotateVector({{dir0[0], dir0[1], dir0[2]}}, q_goal_conj);
     const double f_end_pure = availableAxisForce(dir_end_body, {{0.0, 0.0, 0.0}}, 1.0);
     const double a_end = (f_end_pure * kWrenchBrakeSafety) / kBodyMass;
     const double a_x = (0.1804 * kWrenchBrakeSafety) / kBodyMass;
     const double alpha_to_x = max(0.05, (maxAxisTorque(ax_to_x) * (0.030 / 0.026) * kWrenchRotBrakeSafety) / kBodyInertia);
     const double alpha_back = max(0.05, (maxAxisTorque(ax_back) * (0.036 / 0.026) * kWrenchRotBrakeSafety) / kBodyInertia);
     const double t_slew_to_x = 2.0 * sqrt(slew_to_x / alpha_to_x);
     const double t_slew_back = 2.0 * sqrt(slew_back / alpha_back);
     const double a_slew_br = max(0.015, 0.58 * a_end);
     const double v_end_ref = is_goal ? 0.04 : max(leg_v_pass, 0.06);
     const double v_rel = min(0.24, max(v_end_ref + 0.02, min(v_end_ref + 0.04, 0.22)));
     const double d_slew = 0.5 * (v_rel + v_end_ref) * (t_slew_back * 1.10) + (is_goal ? 0.14 : 0.10);
     const double d_brake = (v_rel * v_rel - v_end_ref * v_end_ref) / (2.0 * a_slew_br) + 0.08;
     const double d_rel = max(0.32, min(0.85, max(d_slew, d_brake)));
     const double L_sp = idist - d_rel;
     if (L_sp >= 0.75 && f_end_pure < kSprintXMaxEndForce && extra_slew_deg <= kSprintXMaxExtraSlewDeg) {
      const double vp_dir = sqrt(a_end * idist + 0.5 * v_end_ref * v_end_ref);
      const double t_direct_est = (vp_dir / a_end) + ((vp_dir - v_end_ref) / a_end);
      const double v_peak = sqrt(a_x * L_sp + 0.5 * v_rel * v_rel);
      const double t_sprint_est = (v_peak / a_x) + ((v_peak - v_rel) / a_x) +
       0.30 * t_slew_to_x + d_rel / max(0.10, 0.5 * (v_rel + v_end_ref));
      if (t_sprint_est + kSprintXMinSavingsSec < t_direct_est) {
       q_sel_x = q_cand;
       sprint_d_rel = d_rel;
       sprint_v_rel = v_rel;
       use_sel_x = true;
       ROS_INFO("Checkpoint %d v21 +-X sprint-brake enabled (d=%.2f m f_end=%.3f N " "extra=%.0f deg rel=%.2f m@%.2f m/s est_save=%.1f s)",
         checkpoint_id, idist, f_end_pure, extra_slew_deg, sprint_d_rel, sprint_v_rel, t_direct_est - t_sprint_est);
      }
     }
    }
   }
  }
  ZeroWrenchGuard guard(this);
  double last_diag_sim = start_sim - 10.0;
  while (ros::ok() && nowSec() < deadline && ros::WallTime::now() < wall_deadline) {
   const double now = nowSec();
   const double step_dt = (now > last_sim) ? max(0.01, min(0.20, now - last_sim)) : kWrenchControlDt;
   last_sim = now;
   bool stop_now = false;
   bool have_ctl = false;
   int ctl_status = -1;
   bool have_nav = false;
   bool have_vel = false;
   double nav_age = 999.0;
   double wall_nav_age = 999.0;
   Point pos;
   Quat ori;
   Vec3 vel;
   Vec3 omega;
   {
    Lock lock(state_mutex_);
    stop_now = stop_requested_.load();
    have_ctl = have_ctl_status_;
    ctl_status = ctl_status_;
    have_nav = have_navigation_;
    have_vel = have_velocity_;
    pos = current_position_;
    ori = current_orientation_;
    vel = linear_velocity_;
    omega = angular_velocity_;
    if (have_nav) {
     nav_age = max(0.0, now - nav_sim_sec_);
     wall_nav_age = (ros::WallTime::now() - nav_received_at_).toSec();
    }
   }
   if (stop_now) return kWrenchFailed;
   if (have_ctl && ctl_status != ib2_msgs::CtlStatusType::STAND_BY) {
    ROS_WARN("ctl_only left STAND_BY (status=%d); stopping /ctl/wrench", ctl_status);
    publishZeroWrench();
    return kWrenchFailed;
   }
   if (!have_nav || !have_vel || nav_age > 1.5 || wall_nav_age > 20.0) {
    publishZeroWrench();
    ros::WallDuration(kWrenchControlDt).sleep();
    continue;
   }
   const Quat q_m = normalizedQuaternion(ori);
   Quat q_m_conj;
   q_m_conj.x = -q_m.x;
   q_m_conj.y = -q_m.y;
   q_m_conj.z = -q_m.z;
   q_m_conj.w = q_m.w;
   const double dx = target_position.x - pos.x;
   const double dy = target_position.y - pos.y;
   const double dz = target_position.z - pos.z;
   const double dist = sqrt(dx * dx + dy * dy + dz * dz);
   const double speed_lin = sqrt(vel.x * vel.x + vel.y * vel.y + vel.z * vel.z);
   if (!have_v_ema) {
    v_ema = {{vel.x, vel.y, vel.z}};
    have_v_ema = true;
   } else {
    v_ema[0] = (1.0 - kWrenchVelEmaAlpha) * v_ema[0] + kWrenchVelEmaAlpha * vel.x;
    v_ema[1] = (1.0 - kWrenchVelEmaAlpha) * v_ema[1] + kWrenchVelEmaAlpha * vel.y;
    v_ema[2] = (1.0 - kWrenchVelEmaAlpha) * v_ema[2] + kWrenchVelEmaAlpha * vel.z;
   }
   const double speed_ema = sqrt( v_ema[0] * v_ema[0] + v_ema[1] * v_ema[1] + v_ema[2] * v_ema[2]);
   bool in_score_band = true;
   bool in_soft_score_band = true;
   if (use_dynamic_marker && (cent_limit > 0.0 || roll_limit > 0.0 || soft_cent_limit > 0.0 || soft_roll_limit > 0.0)) {
    const vector<double> view_axis = unitVector(vector<double>{
     marker_pos.x - pos.x, marker_pos.y - pos.y, marker_pos.z - pos.z
    });
    if (cent_limit > 0.0 || soft_cent_limit > 0.0) {
     const double cent_err = vectorAngleDeg(rotateForward(q_m), view_axis);
     if (cent_limit > 0.0 && cent_err > cent_limit) {
      in_score_band = false;
     }
     if (soft_cent_limit > 0.0 && cent_err > soft_cent_limit) {
      in_soft_score_band = false;
     }
    }
    if (roll_limit > 0.0 || soft_roll_limit > 0.0) {
     const double roll_err = wrappedAngleDifference( twistAngleDeg(q_m, view_axis) - twistAngleDeg(ref_q, view_axis));
     if (roll_limit > 0.0 && roll_err > roll_limit) {
      in_score_band = false;
     }
     if (soft_roll_limit > 0.0 && roll_err > soft_roll_limit) {
      in_soft_score_band = false;
     }
    }
   }
   if (use_sel_x && dist <= sprint_d_rel + 0.04) {
    use_sel_x = false;
   }
   const Quat q_goal = use_sel_x ? q_sel_x : q_goal_static;
   const double dot_q = quaternionDot(q_goal, q_m);
   Quat q_target = q_goal;
   if (dot_q < 0.0) {
    q_target.x = -q_target.x;
    q_target.y = -q_target.y;
    q_target.z = -q_target.z;
    q_target.w = -q_target.w;
   }
   Quat q_target_conj;
   q_target_conj.x = -q_target.x;
   q_target_conj.y = -q_target.y;
   q_target_conj.z = -q_target.z;
   q_target_conj.w = q_target.w;
   Quat qe = multiplyQuaternions(q_target_conj, q_m);
   if (qe.w < 0.0) {
    qe.x = -qe.x;
    qe.y = -qe.y;
    qe.z = -qe.z;
    qe.w = -qe.w;
   }
   const double sin_half = sqrt(qe.x * qe.x + qe.y * qe.y + qe.z * qe.z);
   const double theta = 2.0 * atan2(sin_half, qe.w);
   const double ang_deg = theta * 180.0 / pi;
   array<double,3> err_axis{{0.0, 0.0, 1.0}};
   if (sin_half > 1e-7) {
    err_axis = {{-qe.x / sin_half, -qe.y / sin_half, -qe.z / sin_half}};
   }
   const double speed_ang = sqrt(omega.x * omega.x + omega.y * omega.y + omega.z * omega.z);
   const double v_along_pre = (dist > 1e-6) ? ((vel.x * dx + vel.y * dy + vel.z * dz) / dist) : 0.0;
   double torque_limit = kWrenchFanTorqueLimit;
   if (use_sel_x) {
    torque_limit = (ang_deg <= 5.5 && speed_ang <= 0.08) ? 0.006 : 0.032;
   } else if (dist <= 0.12 && speed_ema <= 0.08) {
    torque_limit = kWrenchFanCloseTorqueLimit;
   } else if (ang_deg <= 5.0 && speed_ang <= 0.08) {
    torque_limit = 0.006;
   } else if (ang_deg <= 14.0 && speed_ang > 0.12) {
    torque_limit = kWrenchFanCloseTorqueLimit;
   } else if (dist > 0.50) {
    const double alpha_low = (maxAxisTorque(err_axis) * (0.016 / 0.026) * 0.72) / kBodyInertia;
    const double t_rot_est = 2.0 * sqrt(theta / max(0.05, alpha_low));
    const double t_trans_est = 2.0 * sqrt(dist / 0.032);
    if (dist <= 1.50 && ang_deg > 18.0 && t_rot_est > t_trans_est * 0.55) {
     torque_limit = kWrenchFanCloseTorqueLimit;
    } else if (t_rot_est > t_trans_est * 0.68) {
     torque_limit = kWrenchFanTorqueLimit;
    } else {
     torque_limit = kWrenchFanFarTorqueLimit;
    }
   } else {
    if (ang_deg > 18.0) {
     torque_limit = kWrenchFanCloseTorqueLimit;
    } else if (ang_deg > 7.5) {
     torque_limit = 0.024;
    } else {
     torque_limit = (speed_ang > 0.08) ? kWrenchFanTorqueLimit : 0.015;
    }
   }
   if (dist > 0.25 && v_along_pre < -0.015) {
    torque_limit = min(torque_limit, 0.011);
   } else if (dist > 0.25 && v_along_pre < -0.005) {
    torque_limit = min(torque_limit, 0.022);
   }
   array<double,3> wc{{0.0, 0.0, 0.0}};
   if (sin_half > 1e-7) {
    const double omega_along = omega.x * err_axis[0] + omega.y * err_axis[1] + omega.z * err_axis[2];
    const double theta_eff = max(0.0, theta - kWrenchRotDelayComp * max(0.0, omega_along));
    const double alpha_avail = (maxAxisTorque(err_axis) * (torque_limit / 0.026) * kWrenchRotBrakeSafety) / kBodyInertia;
    const double w_speed = min( kAngularMaxSpeed, min(sqrt(2.0 * alpha_avail * theta_eff), kAngularRateGain * theta_eff));
    wc[0] = w_speed * err_axis[0];
    wc[1] = w_speed * err_axis[1];
    wc[2] = w_speed * err_axis[2];
   }
   const double t_scale = kAngularTorqueGain * kBodyInertia;
   array<double,3> t_body{{
    t_scale * (wc[0] - omega.x), t_scale * (wc[1] - omega.y), t_scale * (wc[2] - omega.z)
   }};
   const double max_fj_t = maxFanForce(0.0, 0.0, 0.0, t_body[0], t_body[1], t_body[2]);
   if (max_fj_t > torque_limit) {
    const double ratio_t = torque_limit / max_fj_t;
    for (int i = 0; i < 3; ++i) t_body[i] *= ratio_t;
   }
   array<double,3> v_ref{{0.0, 0.0, 0.0}};
   array<double,3> dir_world{{0.0, 0.0, 0.0}};
   bool have_dir = false;
   bool overspeed_brake = false;
   if (dist > 1e-6) {
    dir_world = {{dx / dist, dy / dist, dz / dist}};
    have_dir = true;
    const array<double,3> brake_dir_world{{-dir_world[0], -dir_world[1], -dir_world[2]}};
    const array<double,3> brake_dir_body = rotateVector(brake_dir_world, q_m_conj);
    const array<double,3> brake_dir_target = rotateVector(brake_dir_world, q_target_conj);
    const double rot_headroom_scale = (!use_sel_x && ang_deg <= 7.0 && speed_ang <= 0.08) ? kWrenchRotFarScale :
     ((dist > kWrenchRotFarDist) ? kWrenchRotFarScale :
     ((dist < kWrenchRotNearDist) ? 1.0 :
     (1.0 - (1.0 - kWrenchRotFarScale) * (dist - kWrenchRotNearDist) / (kWrenchRotFarDist - kWrenchRotNearDist))));
    const double v_along = vel.x * dir_world[0] + vel.y * dir_world[1] + vel.z * dir_world[2];
    double v_speed = 0.0;
    if (use_sel_x) {
     const double af_x = availableAxisForce(brake_dir_body, t_body, kWrenchRotFarScale);
     const double a_brake_x = (af_x * kWrenchBrakeSafety) / kBodyMass;
     const double d_to_rel = max(0.0, (dist - sprint_d_rel) - kWrenchNavDelayComp * max(0.0, v_along));
     const double v_brake_x = sqrt(sprint_v_rel * sprint_v_rel + 2.0 * a_brake_x * d_to_rel);
     v_speed = min(kLinearMaxSpeed, v_brake_x);
    } else {
     const double af_now = availableAxisForce(brake_dir_body, t_body, rot_headroom_scale);
     const double af_tgt = availableAxisForce(brake_dir_target, t_body, rot_headroom_scale);
     const double af_min = min(af_now, af_tgt);
     double avail_force = af_min;
     if (dist > kLookaheadStartDist) {
      const double lam = max( 0.0, min(kLookaheadMaxWeight, (dist - kLookaheadStartDist) / kLookaheadSpanDist));
      avail_force = (1.0 - lam) * af_min + lam * af_tgt;
     }
     const double a_brake = (avail_force * kWrenchBrakeSafety) / kBodyMass;
     const double d_eff = max(0.0, dist - kWrenchNavDelayComp * max(0.0, v_along));
     const double active_v_pass = (leg_v_pass > 0.0 && ang_deg <= 12.0) ? leg_v_pass : 0.0;
     const double v_brake = sqrt(active_v_pass * active_v_pass + 2.0 * a_brake * d_eff);
     const double v_lin = max(active_v_pass, kLinearVelocityGain * d_eff);
     v_speed = min(kLinearMaxSpeed, min(v_brake, v_lin));
    }
    if (dist < kOverspeedBrakeDist && v_along > v_speed + kOverspeedBrakeMargin) {
     overspeed_brake = true;
     if (ang_deg < 14.0 && speed_ang < 0.09) {
      const double brake_t_cap = 0.010;
      const double cur_t = maxFanForce(0.0, 0.0, 0.0, t_body[0], t_body[1], t_body[2]);
      if (cur_t > brake_t_cap) {
       const double rt = brake_t_cap / cur_t;
       t_body[0] *= rt; t_body[1] *= rt; t_body[2] *= rt;
      }
     }
    }
    v_ref[0] = v_speed * dir_world[0];
    v_ref[1] = v_speed * dir_world[1];
    v_ref[2] = v_speed * dir_world[2];
   }
   if (dist < kWrenchHoverIntDist && speed_ema < kWrenchHoverIntVel) {
    const double max_i = kWrenchHoverIntLimit / max(1e-6, kWrenchHoverKi);
    int_err[0] = max(-max_i, min(max_i, int_err[0] + dx * step_dt));
    int_err[1] = max(-max_i, min(max_i, int_err[1] + dy * step_dt));
    int_err[2] = max(-max_i, min(max_i, int_err[2] + dz * step_dt));
   } else {
    int_err[0] *= 0.85;
    int_err[1] *= 0.85;
    int_err[2] *= 0.85;
   }
   const double accel_gain = (speed_lin > kLinearMaxSpeed || overspeed_brake) ? (kLinearAccelGain * kOverspeedBrakeScale)
     : kLinearAccelGain;
   array<double,3> dv{{v_ref[0] - vel.x, v_ref[1] - vel.y, v_ref[2] - vel.z}};
   array<double,3> f_world{{0.0, 0.0, 0.0}};
   if (have_dir && dist > 0.06) {
    const double dv_along = dv[0] * dir_world[0] + dv[1] * dir_world[1] + dv[2] * dir_world[2];
    const double dv_px = dv[0] - dv_along * dir_world[0];
    const double dv_py = dv[1] - dv_along * dir_world[1];
    const double dv_pz = dv[2] - dv_along * dir_world[2];
    const double cross_gain = kLinearAccelGain * kCrossTrackDampScale;
    f_world[0] = (accel_gain * dv_along * dir_world[0] + cross_gain * dv_px) * kBodyMass + kWrenchHoverKi * int_err[0];
    f_world[1] = (accel_gain * dv_along * dir_world[1] + cross_gain * dv_py) * kBodyMass + kWrenchHoverKi * int_err[1];
    f_world[2] = (accel_gain * dv_along * dir_world[2] + cross_gain * dv_pz) * kBodyMass + kWrenchHoverKi * int_err[2];
   } else {
    f_world[0] = accel_gain * dv[0] * kBodyMass + kWrenchHoverKi * int_err[0];
    f_world[1] = accel_gain * dv[1] * kBodyMass + kWrenchHoverKi * int_err[1];
    f_world[2] = accel_gain * dv[2] * kBodyMass + kWrenchHoverKi * int_err[2];
   }
   const array<double,3> f_body = scaleForceForFanLimit(rotateVector(f_world, q_m_conj), t_body);
   publishWrench(f_body, t_body);
   const double proj_dx = (pos.x + v_ema[0] * kWrenchNavDelayComp) - target_position.x;
   const double proj_dy = (pos.y + v_ema[1] * kWrenchNavDelayComp) - target_position.y;
   const double proj_dz = (pos.z + v_ema[2] * kWrenchNavDelayComp) - target_position.z;
   const double dist_proj = sqrt(proj_dx * proj_dx + proj_dy * proj_dy + proj_dz * proj_dz);
   const double flyby_inward_cap = max(kFlybyMaxInwardSpeed, leg_v_pass + 0.025);
   if (!is_goal && !use_sel_x && kFlybyEnable && dist <= kFlybyEntryDist && ang_deg <= kFlybyAttTolDeg && in_score_band &&
    speed_ang <= kWrenchOmegaTol) {
    double v_inward = 0.0;
    double v_cross = speed_ema;
    if (dist > 1e-5) {
     const double ux = dx / dist, uy = dy / dist, uz = dz / dist;
     v_inward = v_ema[0] * ux + v_ema[1] * uy + v_ema[2] * uz;
     v_cross = sqrt(max(0.0, speed_ema * speed_ema - v_inward * v_inward));
    }
    if (v_inward >= -0.01 && v_inward <= flyby_inward_cap && v_cross <= kFlybyMaxCrossSpeed && dist_proj <= 0.082) {
     ROS_INFO("Checkpoint %d rolling fly-by trigger (dist=%.3f m v_in=%.3f m/s ang=%.1f deg)", checkpoint_id, dist, v_inward, ang_deg);
     {
      Lock lock(state_mutex_);
      last_hover_int_err_ = int_err;
     }
     guard.release();
     return kWrenchSuccess;
    }
   }
   if (!is_goal && !use_sel_x && kFlybyEnable && dist <= 0.082 && ang_deg <= 4.0 && in_score_band && speed_ang <= kWrenchOmegaTol) {
    double v_inward = 0.0;
    double v_cross = speed_ema;
    if (dist > 1e-5) {
     const double ux = dx / dist, uy = dy / dist, uz = dz / dist;
     v_inward = v_ema[0] * ux + v_ema[1] * uy + v_ema[2] * uz;
     v_cross = sqrt(max(0.0, speed_ema * speed_ema - v_inward * v_inward));
    }
    if (v_inward >= -0.01 && v_inward <= max(0.115, leg_v_pass + 0.020) && v_cross <= 0.048 && dist_proj <= 0.084) {
     ROS_INFO("Checkpoint %d near-rim fly-by trigger (dist=%.3f m v_in=%.3f m/s ang=%.1f deg)", checkpoint_id, dist, v_inward, ang_deg);
     {
      Lock lock(state_mutex_);
      last_hover_int_err_ = int_err;
     }
     guard.release();
     return kWrenchSuccess;
    }
   }
   if (!is_goal && !use_sel_x && dist <= 0.045 && dist_proj <= 0.068 && ang_deg <= 6.5 && in_score_band &&
    speed_ema <= max(0.115, leg_v_pass + 0.015) && speed_ang <= 0.120) {
    ROS_INFO("Checkpoint %d bullseye capture (dist=%.3f m v=%.3f m/s ang=%.1f deg)", checkpoint_id, dist, speed_ema, ang_deg);
    {
     Lock lock(state_mutex_);
     last_hover_int_err_ = int_err;
    }
    guard.release();
    return kWrenchSuccess;
   }
   const double hold_now = nowSec();
   if (dist <= pos_tol && dist_proj <= proj_pos_limit && ang_deg <= att_tol_deg && in_score_band &&
    speed_ema <= kWrenchVelTol && speed_ang <= kWrenchOmegaTol) {
    if (stable_since < 0.0) {
     stable_since = hold_now;
    } else if (hold_now - stable_since >= kWrenchHoldTime) {
     ROS_INFO("Checkpoint %d clean-settle trigger (dist=%.3f m v=%.3f m/s ang=%.1f deg)", checkpoint_id, dist, speed_ema, ang_deg);
     {
      Lock lock(state_mutex_);
      last_hover_int_err_ = int_err;
     }
     guard.release();
     return kWrenchSuccess;
    }
   } else {
    stable_since = -1.0;
   }
   if (hold_now >= soft_deadline && dist <= soft_pos_limit && dist_proj <= soft_proj_limit &&
    ang_deg <= soft_att_tol_deg && in_soft_score_band && speed_ema <= kWrenchSoftVelTol && speed_ang <= kWrenchSoftOmegaTol) {
    if (soft_stable_since < 0.0) {
     soft_stable_since = hold_now;
    } else if (hold_now - soft_stable_since >= kWrenchSoftHoldTime) {
     ROS_INFO("Checkpoint %d soft-settled inside scoring band (dist=%.3f m v=%.3f m/s)", checkpoint_id, dist, speed_ema);
     {
      Lock lock(state_mutex_);
      last_hover_int_err_ = int_err;
     }
     guard.release();
     return kWrenchSuccess;
    }
   } else {
    soft_stable_since = -1.0;
   }
   if (hold_now - last_diag_sim >= 1.0) {
    last_diag_sim = hold_now;
    ROS_INFO("DIAG cp%d t=%.1f dist=%.3f proj=%.3f att=%.1f vlin=%.3f vang=%.3f band=%d",
      checkpoint_id, hold_now - start_sim, dist, dist_proj, ang_deg, speed_ema, speed_ang, in_score_band ? 1 : 0);
   }
   ros::WallDuration(kWrenchControlDt).sleep();
  }
  ROS_ERROR("Linear wrench movement to checkpoint %d timed out", checkpoint_id);
  return kWrenchFailed;
 }
 bool moveToPose(int checkpoint_id, const Point& target_position, const Quat& target_orientation, const Point& marker_position,
     bool has_marker, double move_timeout, const CheckpointTarget* score_checkpoint = nullptr, bool is_goal = false,
     const Point* next_position = nullptr) {
  if (stop_requested_ || !commandSafe()) return false;
  const Quat aimed_orientation = (sim_mode_ != "beginners" && has_marker)
    ? markerAimedQuaternion(target_position, marker_position, true, target_orientation) : normalizedQuaternion(target_orientation);
  const double reserve = is_goal ? 3.0 : kFinishReserve;
  const double bounded_timeout = min(kMoveTimeout, min(move_timeout, remainingMissionTime() - reserve));
  if (bounded_timeout <= 0.0) return false;
  if (wrench_runtime_) {
   const WrenchMoveResult wrench_result = moveToPoseWrench(
    checkpoint_id, target_position, aimed_orientation, bounded_timeout, score_checkpoint, is_goal, next_position);
   if (wrench_result != kWrenchFallback) {
    return wrench_result == kWrenchSuccess;
   }
  }
  const double server_timeout = min(kCheckpointEventReserve, remainingMissionTime() - reserve);
  if (server_timeout <= 0.0 || !command_client_.waitForServer(ros::Duration(server_timeout))) {
   ROS_ERROR("Timed out waiting for /ctl/command");
   return false;
  }
  if (!ensureClientIdle("/ctl/command", command_client_, kCancelTimeout)) {
   Lock lock(state_mutex_);
   command_safe_ = false;
   return false;
  }
  ib2_msgs::CtlCommandGoal goal;
  {
   Lock lock(state_mutex_);
   goal.target.header.stamp = have_nav_stamp_ ? nav_stamp_ : ros::Time::now();
  }
  goal.target.header.frame_id = "iss_body";
  goal.target.pose.position = target_position;
  goal.target.pose.orientation = aimed_orientation;
  goal.type.type = ib2_msgs::CtlStatusType::MOVE_TO_ABSOLUTE_TARGET;
  {
   Lock lock(state_mutex_);
   if (stop_requested_) return false;
   if (have_navigation_ && quaternionDot(current_orientation_, goal.target.pose.orientation) < 0.0) {
    goal.target.pose.orientation.x = -goal.target.pose.orientation.x;
    goal.target.pose.orientation.y = -goal.target.pose.orientation.y;
    goal.target.pose.orientation.z = -goal.target.pose.orientation.z;
    goal.target.pose.orientation.w = -goal.target.pose.orientation.w;
   }
   action_active_ = true;
   command_safe_ = false;
  }
  const double action_timeout = min(kMoveTimeout, min(move_timeout, remainingMissionTime() - kFinishReserve));
  if (action_timeout <= 0.0) {
   Lock lock(state_mutex_);
   action_active_ = false;
   command_safe_ = true;
   return false;
  }
  ROS_INFO("Moving robot to checkpoint %d while aiming camera at marker (timeout=%.1f s)", checkpoint_id, action_timeout);
  command_client_.sendGoal(goal);
  const bool finished = !stop_requested_ && command_client_.waitForResult(ros::Duration(action_timeout));
  if (!finished) {
   ROS_ERROR("Movement to checkpoint %d timed out or was stopped", checkpoint_id);
   command_client_.cancelGoal();
   const double cancel_timeout = min(kCancelTimeout, max(0.0, remainingMissionTime() - kFinishReserve));
   const bool cancelled = cancel_timeout > 0.0 && command_client_.waitForResult(ros::Duration(cancel_timeout));
   {
    Lock lock(state_mutex_);
    action_active_ = false;
    command_safe_ = cancelled;
   }
   if (!cancelled) ROS_ERROR("Movement cancellation is still pending; stopping route attempts");
   return false;
  }
  {
   Lock lock(state_mutex_);
   action_active_ = false;
   command_safe_ = true;
  }
  const ib2_msgs::CtlCommandResultConstPtr result = command_client_.getResult();
  const bool success = result && result->type == ib2_msgs::CtlCommandResult::TERMINATE_SUCCESS;
  if (!success) {
   ROS_ERROR("Controller did not reach checkpoint %d successfully (result=%d)",
     checkpoint_id, result ? static_cast<int>(result->type) : -1);
  }
  return success;
 }
 bool moveToCheckpoint(const CheckpointTarget& checkpoint, double move_timeout, bool is_goal = false,
      const Point* next_position = nullptr) {
  return moveToPose(checkpoint.id, checkpoint.pose.pose.position, checkpoint.pose.pose.orientation, checkpoint.marker_position,
      checkpoint.has_marker, move_timeout, &checkpoint, is_goal, next_position);
 }
 bool notifyCheckpointPassed(int checkpoint_id, string* judge_msg_out = nullptr) {
  if (stop_requested_ || !checkpointSafe()) return false;
  const double server_timeout = min(kCheckpointEventReserve, remainingMissionTime() - kFinishReserve);
  if (server_timeout <= 0.0 || !checkpoint_client_.waitForServer(ros::Duration(server_timeout))) {
   ROS_ERROR("Timed out waiting for /event/checkpoint_passed");
   return false;
  }
  if (!ensureClientIdle("/event/checkpoint_passed", checkpoint_client_, kCheckpointCancelTimeout)) {
   Lock lock(state_mutex_);
   checkpoint_safe_ = false;
   return false;
  }
  krpc_ib2_msgs::CheckpointPassedGoal goal;
  goal.checkpoint_id = checkpoint_id;
  {
   Lock lock(state_mutex_);
   checkpoint_safe_ = false;
  }
  checkpoint_client_.sendGoal(goal);
  const double action_timeout = min(kCheckpointTimeout, max(0.0, remainingMissionTime() - kFinishReserve));
  if (action_timeout <= 0.0 || !checkpoint_client_.waitForResult(ros::Duration(action_timeout))) {
   ROS_ERROR("Checkpoint evaluation timed out for ID %d", checkpoint_id);
   checkpoint_client_.cancelGoal();
   const double cancel_timeout = min(kCheckpointCancelTimeout, max(0.0, remainingMissionTime() - kFinishReserve));
   const bool cancelled = cancel_timeout > 0.0 && checkpoint_client_.waitForResult(ros::Duration(cancel_timeout));
   {
    Lock lock(state_mutex_);
    checkpoint_safe_ = cancelled;
   }
   return false;
  }
  {
   Lock lock(state_mutex_);
   checkpoint_safe_ = true;
  }
  const krpc_ib2_msgs::CheckpointPassedResultConstPtr result = checkpoint_client_.getResult();
  if (!result) return false;
  if (judge_msg_out) *judge_msg_out = result->message;
  ROS_INFO("Checkpoint %d event accepted=%s message=%s", checkpoint_id, result->success ? "true" : "false", result->message.c_str());
  return true;
 }
 bool collectPendingEvent() {
  if (pending_event_id_ < 0) return true;
  const int event_id = pending_event_id_;
  const double action_timeout = min(kCheckpointTimeout, max(0.0, remainingMissionTime() - kFinishReserve));
  if (action_timeout <= 0.0 || !checkpoint_client_.waitForResult(ros::Duration(action_timeout))) {
   ROS_ERROR("Checkpoint evaluation timed out for ID %d (async)", event_id);
   checkpoint_client_.cancelGoal();
   const double cancel_timeout = min(kCheckpointCancelTimeout, max(0.0, remainingMissionTime() - kFinishReserve));
   const bool cancelled = cancel_timeout > 0.0 && checkpoint_client_.waitForResult(ros::Duration(cancel_timeout));
   {
    Lock lock(state_mutex_);
    checkpoint_safe_ = cancelled;
   }
   pending_event_id_ = -1;
   return false;
  }
  {
   Lock lock(state_mutex_);
   checkpoint_safe_ = true;
  }
  pending_event_id_ = -1;
  const krpc_ib2_msgs::CheckpointPassedResultConstPtr result = checkpoint_client_.getResult();
  if (!result) return false;
  ROS_INFO("Checkpoint %d event accepted=%s message=%s (async result)",
    event_id, result->success ? "true" : "false", result->message.c_str());
  return true;
 }
 bool notifyCheckpointPassedAsync(int checkpoint_id) {
  if (!collectPendingEvent()) return false;
  if (stop_requested_ || !checkpointSafe()) return false;
  const double server_timeout = min(kCheckpointEventReserve, remainingMissionTime() - kFinishReserve);
  if (server_timeout <= 0.0 || !checkpoint_client_.waitForServer(ros::Duration(server_timeout))) {
   ROS_ERROR("Timed out waiting for /event/checkpoint_passed");
   return false;
  }
  if (!ensureClientIdle("/event/checkpoint_passed", checkpoint_client_, kCheckpointCancelTimeout)) {
   Lock lock(state_mutex_);
   checkpoint_safe_ = false;
   return false;
  }
  krpc_ib2_msgs::CheckpointPassedGoal goal;
  goal.checkpoint_id = checkpoint_id;
  {
   Lock lock(state_mutex_);
   checkpoint_safe_ = false;
  }
  checkpoint_client_.sendGoal(goal);
  pending_event_id_ = checkpoint_id;
  ROS_INFO("Checkpoint %d event sent (async), moving on without waiting", checkpoint_id);
  return true;
 }
 void startCallback(const platform_msgs::UserLogic::ConstPtr& msg) {
  {
   Lock lock(state_mutex_);
   if (started_) {
    ROS_WARN("Start request already handled");
    return;
   }
   started_ = true;
  }
  ROS_INFO_STREAM("Starting mission: " << *msg);
  if (!waitForNavigation()) return;
  mission_started_at_sec_ = nowSec();
  if (!notifyMissionStart()) return;
  vector<CheckpointTarget> targets;
  if (!getCheckpointTargets(targets)) return;
  if (wrench_runtime_ && !ensureWrenchStandby()) {
   ROS_WARN("Could not confirm ctl_only STAND_BY during pre-flight; switching to /ctl/command mode");
   wrench_runtime_ = false;
  }
  ROS_INFO("v22_turbo Route estimate=%.1f s wrench=%s v_max=%.2f w_max=%.2f "
    "trans_a=%.3f rot_a=%.3f settle=%.1f s; move scale=%.2f timeout=[%.1f, %.1f] s "
    "cancel=%.1f s; retries move=%d score=%d slack=%.1f s margin=%.2f; "
    "event reserve=%.1f s finish reserve=%.1f s; settle thresholds=%.3f m/s %.3f rad/s " "hold=%.2f s wait=%.2f s",
    estimateRouteTime(targets), kUseWrenchControl ? "true" : "false", kLinearMaxSpeed, kAngularMaxSpeed,
    kTransAccelEff, kRotAccelEff, kSettleTime, kMoveTimeoutScale, kMinMoveTimeout, kMoveTimeout, kCancelTimeout,
    kMaxMoveRetries, kMaxScoreCorrections, kScoreRetrySlack, kScoreRetryMarginFactor, kCheckpointEventReserve, kFinishReserve,
    kStableLinearSpeed, kStableAngularSpeed, kStableHoldTime, kStableWaitTimeout);
  vector<CheckpointTarget> pending = targets;
  set<int> evaluated;
  vector<int> failed;
  const auto appendPendingFailed = [&](const vector<CheckpointTarget>& rest) {
   for (size_t i = 0; i < rest.size(); ++i) {
    if (find(failed.begin(), failed.end(), rest[i].id) == failed.end()) {
     failed.push_back(rest[i].id);
    }
   }
  };
  while (!pending.empty() && ros::ok() && !stop_requested_) {
   if (remainingMissionTime() <= 2.5) {
    ROS_ERROR("Out of time; skipping remaining checkpoints");
    appendPendingFailed(pending);
    break;
   }
   if (pending.size() >= 2 && goalpoint_id_ >= 0 && pending.back().id == goalpoint_id_) {
    const CheckpointTarget goal_candidate = pending.back();
    Point curr_pos;
    Quat curr_ori;
    bool have_nav = false;
    {
     Lock lock(state_mutex_);
     curr_pos = current_position_;
     curr_ori = current_orientation_;
     have_nav = have_navigation_;
    }
    if (have_nav) {
     const double avail = remainingMissionTime() - kFinishReserve - kCheckpointEventReserve;
     const double t_next = legTime(curr_pos, curr_ori, pending.front().pose.pose.position, checkpointRouteOrientation(pending.front()),
            wrench_runtime_);
     const double t_next_to_goal = legTime(pending.front().pose.pose.position, checkpointRouteOrientation(pending.front()),
              goal_candidate.pose.pose.position, checkpointRouteOrientation(goal_candidate), wrench_runtime_);
     const double t_direct_goal = legTime(curr_pos, curr_ori, goal_candidate.pose.pose.position, checkpointRouteOrientation(goal_candidate),
              wrench_runtime_);
     if (avail < t_next + t_next_to_goal * 0.85 + kCheckpointEventReserve && t_direct_goal <= avail * 1.15 &&
      t_direct_goal < t_next + t_next_to_goal * 0.85) {
      ostringstream skipped;
      for (size_t i = 0; i + 1 < pending.size(); ++i) {
       if (i) skipped << ", ";
       skipped << pending[i].id;
       if (find(failed.begin(), failed.end(), pending[i].id) == failed.end()) {
        failed.push_back(pending[i].id);
       }
      }
      ROS_WARN("Time budget tight (%.1f s avail); skipping intermediate [%s] to reach final checkpoint %d",
        avail, skipped.str().c_str(), goal_candidate.id);
      pending.assign(1, goal_candidate);
     }
    }
   }
   const CheckpointTarget target = pending.front();
   const vector<CheckpointTarget> remaining_after(pending.begin() + 1, pending.end());
   ROS_INFO("Processing checkpoint %d", target.id);
   const bool is_goal_last = remaining_after.empty() && goalpoint_id_ >= 0 && target.id == goalpoint_id_;
   const double move_timeout = moveTimeoutForPose( target.pose.pose.position, checkpointRouteOrientation(target), is_goal_last);
   if (move_timeout <= 0.0) {
    ROS_ERROR("No movement budget remains for checkpoint %d", target.id);
    appendPendingFailed(pending);
    break;
   }
   pending.erase(pending.begin());
   const Point* next_pt_for_fly = (!pending.empty() && !is_goal_last) ? &pending.front().pose.pose.position : nullptr;
   const double leg_start = nowSec();
   bool movement_ok = moveToCheckpoint(target, move_timeout, is_goal_last, next_pt_for_fly);
   ROS_INFO("Leg to %d took %.1f s (ok=%s, timeout=%.1f)", target.id, nowSec() - leg_start, movement_ok ? "true" : "false", move_timeout);
   CheckpointScoreEstimate estimate;
   estimate.valid = false;
   if (!movement_ok) {
    ROS_WARN("First movement attempt failed for checkpoint %d", target.id);
    if (!commandSafe()) {
     failed.push_back(target.id);
     appendPendingFailed(pending);
     break;
    }
    waitUntilStable();
    estimate = estimateCheckpointScore(target);
    const bool already_top_band = estimate.valid && estimate.safely_inside_top;
    if (!already_top_band) {
     const double reserve = (is_goal_last ? 3.0 : kFinishReserve) + kScoreRetrySlack +
      (remaining_after.size() + 1) * kCheckpointEventReserve + estimateRouteTime(remaining_after) * 1.10;
     if (kMaxMoveRetries > 0 && remainingMissionTime() > reserve + kMinMoveTimeout) {
      Point current_position;
      Quat current_orientation;
      bool have_nav = false;
      {
       Lock lock(state_mutex_);
       current_position = current_position_;
       current_orientation = current_orientation_;
       have_nav = have_navigation_;
      }
      const double retry_estimate = have_nav ? legTime(current_position, current_orientation, target.pose.pose.position,
         checkpointRouteOrientation(target), wrench_runtime_) : kMinMoveTimeout;
      const double retry_budget = remainingMissionTime() - reserve;
      const double retry_timeout = min(kMoveTimeout, min(retry_budget, max(kMinMoveTimeout, retry_estimate * kMoveTimeoutScale)));
      const double retry_start = nowSec();
      movement_ok = moveToCheckpoint(target, retry_timeout, is_goal_last);
      ROS_INFO("Retry leg to %d took %.1f s (ok=%s, timeout=%.1f)", target.id, nowSec() - retry_start,
        movement_ok ? "true" : "false", retry_timeout);
      if (!commandSafe()) {
       failed.push_back(target.id);
       appendPendingFailed(pending);
       break;
      }
     }
    }
    waitUntilStable();
    estimate = estimateCheckpointScore(target);
    if (!movement_ok && (!estimate.valid || estimate.level == 0)) {
     ROS_ERROR("Could not reach checkpoint %d; skipping safely", target.id);
     failed.push_back(target.id);
     if (pending.size() > 1) {
      int replan_goal_id = -1;
      if (goalpoint_id_ >= 0) {
       for (size_t i = 0; i < pending.size(); ++i) {
        if (pending[i].id == goalpoint_id_) {
         replan_goal_id = goalpoint_id_;
         break;
        }
       }
      }
      pending = planShortRoute(pending, replan_goal_id);
     }
     continue;
    }
    if (!movement_ok && estimate.valid && estimate.level > 0) {
     ROS_WARN("Checkpoint %d move ended incomplete, but pose is already in scoring band level=%d/%d",
       target.id, estimate.level, estimate.best_level);
    }
   } else {
    if (!wrench_runtime_) waitUntilStable();
    estimate = estimateCheckpointScore(target);
   }
   if (estimate.valid) {
    ROS_INFO("Checkpoint %d estimated level=%d/%d criteria={%s}", target.id, estimate.level, estimate.best_level, estimate.details.c_str());
   }
   int score_retry_used = 0;
   Point corr_pos;
   Quat corr_ori;
   if (score_retry_used < kMaxScoreCorrections &&
    scoreRetryAffordable(target, remaining_after, estimate, corr_pos, corr_ori, is_goal_last)) {
    const double correction_timeout = moveTimeoutForPose( corr_pos, corr_ori, is_goal_last);
    if (correction_timeout > 0.0) {
     ROS_INFO("Score correction for checkpoint %d: micro-adjusting toward marker (timeout=%.1f s)", target.id, correction_timeout);
     if (moveToPose(target.id, corr_pos, corr_ori, target.marker_position, target.has_marker, correction_timeout, &target, is_goal_last)) {
      ++score_retry_used;
      if (!wrench_runtime_) waitUntilStable();
      estimate = estimateCheckpointScore(target);
      if (estimate.valid) {
       ROS_INFO("Checkpoint %d after correction estimated level=%d/%d criteria={%s}", target.id, estimate.level, estimate.best_level,
         estimate.details.c_str());
      }
     } else if (!commandSafe()) {
      ROS_ERROR("Score-correction move is still pending; stopping route attempts");
      failed.push_back(target.id);
      appendPendingFailed(pending);
      break;
     } else {
      waitUntilStable();
      estimate = estimateCheckpointScore(target);
     }
    }
   }
   if (evaluated.insert(target.id).second) {
    string judge_msg;
    bool ok_event = false;
    if (kAsyncCheckpointEvent && !pending.empty() && wrench_runtime_) {
     bool need_edge_hold = false;
     {
      Point cur_pos;
      Quat cur_ori;
      Vec3 cur_vel;
      bool have_nav = false;
      {
       Lock lock(state_mutex_);
       cur_pos = current_position_;
       cur_ori = current_orientation_;
       cur_vel = linear_velocity_;
       have_nav = have_navigation_;
      }
      if (have_nav) {
       const double edx = target.pose.pose.position.x - cur_pos.x;
       const double edy = target.pose.pose.position.y - cur_pos.y;
       const double edz = target.pose.pose.position.z - cur_pos.z;
       const double edge_dist = sqrt(edx * edx + edy * edy + edz * edz);
       const double v_in = (edge_dist > 1e-5) ? ((cur_vel.x * edx + cur_vel.y * edy + cur_vel.z * edz) / edge_dist) : 0.0;
       const Quat next_q = checkpointRouteOrientation(pending.front());
       const double next_dot = min(1.0, fabs(quaternionDot(normalizedQuaternion(cur_ori), next_q)));
       const double next_turn_deg = 2.0 * acos(next_dot) * 180.0 / acos(-1.0);
       if (edge_dist > kAsyncEdgePosThresh && v_in < 0.03 && next_turn_deg > kAsyncEdgeTurnDeg) {
        need_edge_hold = true;
       }
      }
     }
     ok_event = notifyCheckpointPassedAsync(target.id);
     if (ok_event && need_edge_hold) {
      ROS_INFO("Checkpoint %d async edge-turn guard: holding %.2f s to lock Lv3", target.id, kAsyncEdgeHoldSec);
      startHoverHold(target.pose.pose.position, checkpointRouteOrientation(target));
      const double hold_end = nowSec() + kAsyncEdgeHoldSec;
      const ros::WallTime wall_end = ros::WallTime::now() + ros::WallDuration(3.0);
      while (ros::ok() && !stop_requested_ && nowSec() < hold_end && ros::WallTime::now() < wall_end) {
       ros::WallDuration(0.02).sleep();
      }
      stopHoverHold(false);
      judge_msg = "async-sent+edgehold";
     } else {
      judge_msg = "async-sent";
     }
    } else {
     collectPendingEvent();
     startHoverHold(target.pose.pose.position, checkpointRouteOrientation(target));
     ok_event = notifyCheckpointPassed(target.id, &judge_msg);
     if (!pending.empty()) stopHoverHold(false);
    }
    ROS_INFO("[AUDIT] CP=%d ok=%s est_lv=%d/%d rem=%.1fs judge=\"%s\" criteria={%s}", target.id, ok_event ? "true" : "false",
      estimate.valid ? estimate.level : -1, estimate.valid ? estimate.best_level : -1, remainingMissionTime(), judge_msg.c_str(),
      estimate.valid ? estimate.details.c_str() : "none");
    if (!ok_event) {
     ROS_ERROR("Checkpoint %d event could not be completed", target.id);
     failed.push_back(target.id);
     if (!checkpointSafe()) {
      appendPendingFailed(pending);
      break;
     }
    }
   }
  }
  if (!failed.empty()) {
   ostringstream ids;
   for (size_t i = 0; i < failed.size(); ++i) {
    if (i) ids << ", ";
    ids << failed[i];
   }
   ROS_WARN("Checkpoints not completed: %s", ids.str().c_str());
  }
  if (stop_requested_ || !ros::ok()) {
   stopHoverHold();
   return;
  }
  collectPendingEvent();
  if (!notifyMissionFinished()) ROS_ERROR("Mission finish notification failed");
  stopHoverHold();
 }
 bool stopProcessing(platform_msgs::StopProcessingUserNode::Request& request, platform_msgs::StopProcessingUserNode::Response& response) {
  (void)request;
  stop_requested_ = true;
  stopHoverHold();
  publishZeroWrench();
  bool action_active = false;
  {
   Lock lock(state_mutex_);
   action_active = action_active_;
  }
  if (action_active || !command_client_.getState().isDone()) {
   command_client_.cancelGoal();
   command_client_.waitForResult(ros::Duration(kStopCancelWait));
  }
  if (!checkpoint_client_.getState().isDone()) {
   checkpoint_client_.cancelGoal();
   checkpoint_client_.waitForResult(ros::Duration(kStopCancelWait));
  }
  ROS_INFO("Stopped user mission processing");
  response.result = platform_msgs::StopProcessingUserNodeResponse::SUCCESS;
  return true;
 }
};
int main(int argc, char** argv) {
 ros::init(argc, argv, "krpc_user_cpp");
 ros::NodeHandle nh("~");
 UserTemplate user(nh);
 user.run();
 return 0;
}         