#ifndef PATH_FOLLOW_H
#define PATH_FOLLOW_H
#include "grid_nav.h"
#include "range_obstacle.h"
#define PATH_STRAIGHT_MAX_MM_S 65535.0f /* command representation: uint16 mm/s */
#define PATH_SPEED_PROFILE_MAX_MM_S 6553.5f /* uint16 tenths; goal braking binds first on this map */
/* a new route after an obstacle keeps its straight legs long and rounds a corner only as much as the 60 mm radius and the clearance need. */
#define PATH_DETOUR_TURN_CLEARANCE_MM (NAV_CLEARANCE_MM+10.0f)
#define PATH_CURVE_MAX_MM_S 150.0f /* default fixed curve speed */
/* optional automatic curve speed, selected from the dashboard (limits packet with curve = 0). */
#define PATH_CURVE_AUTO 0U
#define PATH_CURVE_YAW_REFERENCE_MM_S 150.0f
#define PATH_AUTO_LATERAL_ACCEL_MM_S2 165.0f
#define PATH_STRAIGHT_ACCEL_MM_S2 600.0f
#define PATH_CURVE_ACCEL_MM_S2 150.0f
#define PATH_RECOVERY_ACCEL_MM_S2 30.0f /* straight, not yet settled */
#define PATH_GENTLE_CURVATURE .001f /* R>1 m counts as straight for speed */
#define PATH_SPEED_LEAD_MM_S 60 /* reference may lead the measured speed by this */
/* Pivot onto the diagonal first leg; the car is still placed facing +Y. */
#define PATH_ALIGN_MAX_RAD_S 3.0f
#define PATH_ALIGN_MIN_RAD_S .8f
#define PATH_ALIGN_GAIN 5.0f
#define PATH_ALIGN_DONE_RAD .03f
#define PATH_ALIGN_SLEW_RAD_S2 20.0f
#define PATH_FINAL_MIN_MM_S 12.0f /* stays above static friction near the goal */
#define PATH_CURVE_YAW_RAD_S 1.375f /* curve speed profile; below the yaw limit */
#define PATH_YAW_MAX_RAD_S 1.875f
#define PATH_YAW_SLEW_RAD_S2 6.0f
#define PATH_HEADING_GAIN 4.0f
/* High-speed profile: checked with host motor loads; requires vehicle validation. */
#define PATH_CRUISE_HEADING_GAIN 8.0f
#define PATH_CRUISE_YAW_SLEW_RAD_S2 20.0f
#define PATH_TURN_LAG_GAIN .1f
#define PATH_TURN_LAG_MAX_RAD_S .5f
#define PATH_TURN_LAG_CROSS_MM 3.0f
#define PATH_CROSS_GAIN .18f
/* Cross gain falls as 1/speed above ~83 mm/s. */
#define PATH_CROSS_STIFFNESS 15.0f
/* Continuous recovery for warning-only runs, where deviations can exceed the original 5 mm stopping envelope. */
#define PATH_RECOVERY_LOOKAHEAD_MM 60.0f
#define PATH_RECOVERY_MAX_MM 35.0f /* 30 mm terminal offset plus 5 mm tracking tolerance */
#define PATH_RECOVERY_PREVIEW_S .3f
#define PATH_RECOVERY_SCALE_MIN .35f
#define PATH_RECOVERY_SCALE_SLEW_PER_S 1.5f
#define PATH_RECOVERY_WHEEL_MIN_RATIO .2f
#define PATH_PREVIEW_S .1f
#define PATH_PREVIEW_HALF_MM 12.0f
#define PATH_OVERSPEED_GAIN 1.0f
#define PATH_OVERSPEED_FREE_MM_S 10.0f
#define PATH_LAG_FREE_MM_S 20.0f
#define PATH_LAG_FREE_RATIO .15f /* of measured speed; keeps the scale from flickering when fast */
#define PATH_LAG_RANGE_MM_S 40.0f
#define PATH_LAG_SCALE_MIN .5f
#define PATH_LAG_SCALE_FALL_PER_S 1.5f
#define PATH_LAG_SCALE_RISE_PER_S 2.0f
#define PATH_BRAKE_MM_S2 600.0f
#define PATH_PROFILE_RESPONSE_S .25f /* braking-envelope allowance of the speed profile; was PATH_BRAKE_RESPONSE_S */
#define PATH_BRAKE_RESPONSE_S .6f
/* Jerk-limited longitudinal reference (FW105). Lower caps stay immediate. */
#define PATH_JERK_MM_S3 6000.0f /* slew limit of the planned acceleration */
#define PATH_JERK_DOWN_MM_S3 8000.0f /* slew limit while the planned acceleration falls */
#define PATH_JERK_LOOK_S .015f /* braking envelope previewed this far ahead */
#define PATH_JERK_REACH 1.0f /* share of the jerk budget used to close a speed gap */
#define PATH_JERK_T .10f /* near the target, gap/T bounds the goal acceleration */
#define PATH_SETTLE_RAD .015f /* full ramp below, gentle above twice this */
#define PATH_SETTLE_MM 1.0f
enum {PATH_LIMIT_CURVE=1,PATH_LIMIT_BRAKE=2,PATH_LIMIT_TRACKING=4,
 PATH_LIMIT_WHEEL_LAG=8,PATH_LIMIT_ACCEL=16,PATH_LIMIT_SPEED_LEAD=32,PATH_LIMIT_GOAL=64};
typedef struct {float x_mm,y_mm,yaw_rad;} FollowPose;
typedef struct {
 unsigned index,segment_start;
 unsigned char done,fault,aligning,prepared;
 unsigned char terminal_route;
 unsigned char warning_only,warning,run_on; /* run_on: off route only warns */
 unsigned char finish_sprint; /* new obstacle mapped and a route to the finish: accelerate harder on straights */
 unsigned char wheel_feedback_valid,yaw_feedback_valid;
 float left_mm_s,right_mm_s,speed_mm_s,omega;
 float tracking_error_mm,heading_error_rad,speed_scale;
 float wheel_speed_scale;
 float lag_scale; /* slewed wheel_speed_scale */
 float accel_state; /* acceleration of speed_mm_s this tick (wheel feed-forward), mm/s2 */
 float accel_plan; /* jerk-limited planner state, mm/s2 */
 float measured_speed_mm_s,measured_yaw_rate_rad_s;
 float yaw_compensation_rad_s;
 float curvature;
 uint16_t limit_flags;
 uint16_t curve_index;
 uint32_t epoch;
} PathFollower;
/* One active curve uses the inactive planner arena; next plan/map change invalidates it. */
uint16_t PathFollow_Build(const NavCell *path,unsigned count);
uint16_t PathFollow_BuildTerminals(const NavCell *path,unsigned count);
/* Motors off. Selects nav_survey_guides for the next terminal route. */
void PathFollow_SetSurveyRoute(uint8_t on);
/* Bounds on the detour guide search; same values in nav-planner.js. */
#define PATH_DETOUR_LINES 6000U
#define PATH_DETOUR_CORNERS 240U
/* Stopped only: actual axle pose -> raw A* detour -> rejoin point on the fixed route -> remaining nav_route_guides[next..]. next==NAV_ROUTE_GUIDES means the rejoin point is the destination. */
uint16_t PathFollow_BuildRejoin(const NavCell *path,unsigned count,NavXY start,NavXY rejoin,unsigned next);
/* Same, straight to the physical goal; path must end at the exit cell. */
uint16_t PathFollow_BuildDetour(const NavCell *path,unsigned count,NavXY start);
/* Finish an O detour with a checked vertical leg through entry.x_mm. */
uint16_t PathFollow_BuildLane(const NavCell *path,unsigned count,NavXY start,NavXY entry);
/* Try visible finish corridors without allocating/searching a grid path. */
/* Bounded tangent departure for a moving car; swept geometry is checked. */
uint8_t PathFollow_DiagonalFinish(NavCell path[2],NavXY start,float yaw,
                                 const RangeObstacle *obstacles,unsigned count,NavXY *finish);
typedef enum {PATH_OUTER_NOT_APPLICABLE,PATH_OUTER_READY,PATH_OUTER_BLOCKED} PathOuterResult;
/* A lower-entry obstacle requires the wide upper passage and outer finish lane. */
PathOuterResult PathFollow_OuterFinish(NavCell path[2],NavXY start,
                                      const RangeObstacle *obstacles,unsigned count,NavXY *finish);
/* User-drawn detour below (125,85) and beside the forbidden region; preferred over PathFollow_OuterFinish. */
uint8_t PathFollow_UnderFinish(NavCell path[2],NavXY start,
                               const RangeObstacle *obstacles,unsigned count,NavXY *finish);
uint8_t PathFollow_RollingFinish(NavCell path[2],NavXY start,float yaw,NavXY *finish);
uint8_t PathFollow_QuickFinish(NavCell path[2],NavCell from,NavXY start,NavXY *finish);
uint8_t PathFollow_SprintLeg(NavCell path[2],NavCell from,NavXY start,NavCell end,NavXY point);
uint8_t PathFollow_EscapeEntry(NavXY start,NavCell *cell,NavXY *point);
uint8_t PathFollow_ExitProbe(NavXY start,unsigned probe,NavXY *finish);
/* Fixed route as a polyline through nav_route_guides, by arc length (mm). */
float PathFollow_RouteLength(void);
NavXY PathFollow_RouteAt(float s,unsigned *next);
float PathFollow_RouteProject(NavXY p,float from); /* nearest arc >= from */
uint8_t PathFollow_RouteTailClear(NavXY p,unsigned next);
/* Cheap test while driving: does p lie within radius of the remaining curve? */
uint8_t PathFollow_NearRoute(const PathFollower *f,NavXY p,float radius);
/* After a map change made at `epoch` with no planning since. */
uint8_t PathFollow_KeepRoute(PathFollower *f,uint32_t epoch,uint8_t verify);
uint8_t PathFollow_BindDetour(PathFollower *f);
const NavCurvePoint *PathFollow_Curve(uint16_t *count);
float PathFollow_Length(void);
float PathFollow_MinRadius(void);
/* Live test limits: curve speed 30..65535 mm/s (or PATH_CURVE_AUTO) and straight accel/brake 50..1500 mm/s2. */
#define PATH_LIMIT_CURVE_MIN 30U
#define PATH_LIMIT_CURVE_MAX 65535U /* sentinel: use the straight cruise speed in corners */
#define PATH_AUTO_CURVE_MAX_MM_S 300U
#define PATH_LIMIT_ACCEL_MIN 50U
#define PATH_LIMIT_ACCEL_MAX 1500U
uint8_t PathFollow_SetLimits(uint32_t curve_mm_s,uint32_t accel_mm_s2);
/* Full-course fast cruise; legacy setter name retained for callers. */
void PathFollow_SetFastZone(uint8_t on);
/* Bow of the finish lane beside the block at (175,25). */
#define PATH_BOW_X_MM 1556.0f
#define PATH_BOW_TOP_MM 420.0f
#define PATH_BOW_MID_MM 300.0f
#define PATH_BOW_LOW_MM 180.0f
#define PATH_BOW_STUB_MM 100.0f
/* Speed by room: from x >= PATH_GAP_X0_MM the profile is the requested cruise speed times the smaller of two linear factors. */
#define PATH_GAP_X0_MM 900.0f
#define PATH_GAP_SAMPLE 2U
#define PATH_GAP_SPEED_MM_S 600.0f
#define PATH_GAP_STRAIGHT_MM_S 300.0f
#define PATH_GAP_NARROW_MM 72.0f
#define PATH_GAP_WIDE_MM 137.0f
#define PATH_GAP_NARROW_FACTOR .26f
#define PATH_EDGE_NARROW_MM 66.0f
#define PATH_EDGE_WIDE_MM 116.0f
#define PATH_EDGE_NARROW_FACTOR .51f
/* Passage under (125,85): from PATH_GAP_X0_MM to X1. */
#define PATH_PASS_X1_MM 1350.0f
#define PATH_PASS_Y0_MM 560.0f
#define PATH_PASS_Y1_MM 820.0f
#define PATH_PASS_FACTOR .5f
/* the bend from under (125,85) down to the descent beside the forbidden region is capped at this speed in every mode, after every other rule. */
#define PATH_BEND_X0_MM 1050.0f
#define PATH_BEND_X1_MM 1360.0f
#define PATH_BEND_Y0_MM 450.0f
#define PATH_BEND_Y1_MM 800.0f
#define PATH_BEND_MAX_MM_S 200.0f
/* mode O (gap speed on) never exceeds this in squares 4-5 (x >= PATH_ZONE45_X0_MM), straight finish legs included. */
#define PATH_ZONE45_X0_MM 1200.0f
#define PATH_ZONE45_MAX_MM_S 400.0f
/* Motors off. Applies to the next profile built. */
void PathFollow_SetGapSpeed(uint8_t on);
/* Motors off only. Applies the requested cruise to the room/braking profile. */
void PathFollow_SetGapCruise(uint16_t speed);
float PathFollow_BrakeRate(void);
void PathFollow_Reset(PathFollower *f);
void PathFollow_ResetTerminals(PathFollower *f);
/* Fresh bias-corrected gyro rate, rad/s, positive for a left turn. */
void PathFollow_ObserveYawRate(PathFollower *f,float rate_rad_s);
/* Call before the next step with signed, filtered wheel speeds. */
void PathFollow_ObserveWheels(PathFollower *f,float left_mm_s,float right_mm_s);
void PathFollow_Step(PathFollower *f,const NavCell *path,unsigned count,FollowPose pose);
void PathFollow_StepSpeed(PathFollower *f,const NavCell *path,unsigned count,FollowPose pose,float cruise_mm_s);
void PathFollow_StepTimed(PathFollower *f,const NavCell *path,unsigned count,FollowPose pose,float cruise_mm_s,float dt);
#endif
