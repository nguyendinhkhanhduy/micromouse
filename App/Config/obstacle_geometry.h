#ifndef OBSTACLE_GEOMETRY_H
#define OBSTACLE_GEOMETRY_H
/* Looking forward: J4/J5 right, J6/J7 left; positive angle is left. */
#define OBSTACLE_FACE_DISTANCE_MM 60.0f
/* Mark a small observed surface patch. */
#define OBSTACLE_HIT_RADIUS_MM 10.0f
/* Provisional minimum planning footprint about the measured surface point. */
#define OBSTACLE_MODEL_RADIUS_MM 50.0f
#define OBSTACLE_KNOWN_MARGIN_MM 20.0f
/* An echo marks the near face of a 100 mm block. */
#define OBSTACLE_BODY_DEPTH_MM 30.0f
#define OBSTACLE_BODY_RADIUS_MM 70.0f
#define OBSTACLE_BEAM_HALF_RAD .2181661565f /* 25 degree system FoV */
#define OBSTACLE_BEAM_MARGIN_MM 10.0f /* left after the pose is aligned on fixed blocks */
#define OBSTACLE_CONFIRM_MM 20U
#define OBSTACLE_MOVING_CONFIRM_MS 200U /* discard stale candidate evidence */
/* A surface waited out (WAIT_CLEAR) that comes back at the same place before the car has moved is a flickering sensor, not a temporary object. */
#define OBSTACLE_FLICKER_MM 30.0f
#define OBSTACLE_FLICKER_TRAVEL_MM 20.0f
#define OBSTACLE_RANGE_RETRIES 2U /* extra fresh shots, stationary only */
#define OBSTACLE_MIN_RANGE_MM 30U
#define OBSTACLE_MAP_RANGE_MM 1000U /* maximum range for a projected candidate, was 750 */
#define OBSTACLE_STOP_RESERVE_MM 150U /* target standoff for an approaching, on-route surface */
#define OBSTACLE_DANGER_MM 60U /* clearance reserve, measured from the optical face */
/* While driving, an on-route echo stops the car once it is inside the distance covered before that sensor can report again. */
#define OBSTACLE_STOP_LATENCY_FORWARD_S .12f
#define OBSTACLE_STOP_LATENCY_OUTER_S .30f /* conservative budget retained for six-slot scanning */
#define OBSTACLE_STOP_COAST_S .05f
/* Early stop needs the range to close with travel since the first sighting. */
#define OBSTACLE_STOP_MIN_TRAVEL_MM 25.0f
#define OBSTACLE_RECHECK_INTERVAL_MS 100U /* allow another priority shot after a new sighting */
#define OBSTACLE_STOP_CLOSURE_RATIO .6f
#define OBSTACLE_APPROACH_CLOSURE_MM 30U /* independent approach evidence before an early detour */
#define OBSTACLE_SCAN_ALLOWANCE_S .30f /* allow a full six-slot scan before braking */
#define OBSTACLE_ALIGN_RANGE_MM 300.0f /* known blocks may still be used far away */
#define OBSTACLE_TOF_MOVING_VARIANCE_MM2 400.0f
#define OBSTACLE_TOF_STILL_VARIANCE_MM2 100.0f
#define OBSTACLE_SETTLE_MS 80U /* motors off and wheels still before a confirming shot; was 150 */
#define OBSTACLE_SETTLE_TIMEOUT_MS 2000U
/* Rejoin points on the fixed route, beyond the obstacle in travel direction. */
#define OBSTACLE_NOISE_LIMIT 5U /* false stops within OBSTACLE_NOISE_TRAVEL_MM of each other */
#define OBSTACLE_NOISE_TRAVEL_MM 500.0f
#define OBSTACLE_REJOIN_OFFSET_MM 100.0f
#define OBSTACLE_REJOIN_STEP_MM 50.0f
/* Scanning covers the whole field from the start line. */
#define OBSTACLE_ZONE_X0_MM 1200.0f
#define OBSTACLE_FIXED_MARGIN_MM 45.0f
/* Pose heading error moves a far echo further than a near one, so the margin around printed blocks grows with the measured range. */
#define OBSTACLE_FIXED_MARGIN_PER_MM .1f
static inline float Obstacle_FixedMargin(uint16_t mm){
    return OBSTACLE_FIXED_MARGIN_MM+OBSTACLE_FIXED_MARGIN_PER_MM*mm;
}
/* Fixed blocks seen in squares 1-3 (no random block there by the rules) tell how far the pose is off. */
#define OBSTACLE_ALIGN_X1_MM 600.0f
#define OBSTACLE_ALIGN_GAIN .2f
#define OBSTACLE_ALIGN_GATE_MM 45.0f
#define OBSTACLE_ALIGN_GATE3_MM 25.0f /* conservative alignment gate in square 3 */
#define OBSTACLE_ALIGN_LIMIT_MM 40.0f
#define OBSTACLE_ALIGN_SPREAD_MM 12.0f
static inline int Obstacle_InZone45(float x){return x>=OBSTACLE_ZONE_X0_MM-OBSTACLE_HIT_RADIUS_MM;}
/* New obstacles exist only in squares 4-5. */
/* a block standing on the x=1200 line shows its near face up to 70 mm west of it. */
#define OBSTACLE_FACE_X0_MM 1130.0f
#define OBSTACLE_FACE_MIN_Y_MM 620.0f
static inline int Obstacle_HitInField(float x,float y,float radius){
    return (x>=OBSTACLE_ZONE_X0_MM || (x>=OBSTACLE_FACE_X0_MM && y>=OBSTACLE_FACE_MIN_Y_MM)) && x<=1800+radius &&
           y>=-radius && y<=1200+radius;
}
#define OBSTACLE_BACK_SPEED_MM_S 60.0f
/* Floor echo, learned in squares 1-2 where the map says clear and no random block may stand. */
#define OBSTACLE_FLOOR_CLEAR_MM 250U
#define OBSTACLE_FLOOR_MIN_HITS 5U
#define OBSTACLE_FLOOR_JUDGE_X_MM 350.0f /* an echo in the band cannot reach square 3 before this */
#define OBSTACLE_FLOOR_MAX_SD_MM 30.0f
#define OBSTACLE_FLOOR_MARGIN_MM 12.0f
/* When no detour exists: forget old patches that cannot belong to the one random block, then back up along the way just driven, then give up. */
#define OBSTACLE_HIT_HISTORY 8U
#define OBSTACLE_FORGET_LIMIT 3U
#define OBSTACLE_BACK_LIMIT 3U
#define OBSTACLE_BACK_MM 60.0f
#define OBSTACLE_BACK_CLEARANCE_MM 57.0f /* straight: half width 45 mm */
#define OBSTACLE_BACK_TIMEOUT_MS 2000U
#define OBSTACLE_SAME_BLOCK_MM 190.0f /* another face of the block already verified */
#define OBSTACLE_PARTIAL_LEGS 3U /* partial routes driven to their end before the run stops */
#endif
