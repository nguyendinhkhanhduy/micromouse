#ifndef GRID_NAV_H
#define GRID_NAV_H
#include <stdint.h>
#define NAV_COLS 72
#define NAV_ROWS 48
#define NAV_CELLS (NAV_COLS * NAV_ROWS)
#define NAV_CELL_MM 25
#define NAV_CELL_CM 2.5f
#define NAV_CLEARANCE_MM 78 /* ceil(half diagonal 67.27 mm + 10 mm margin) */
#define NAV_CLEARANCE_CM (NAV_CLEARANCE_MM / 10.0f)
/* Proximity cost: the A* step cost grows near solid things so paths keep to the middle of open ground. */
#define NAV_PROX_NEAR_MM 95
#define NAV_PROX_MID_MM 112
#define NAV_PROX_FAR_MM 130
/* Measured on 62 random replans. */
#define NAV_PROX_PENALTY_1 0
#define NAV_PROX_PENALTY_2 2
#define NAV_PROX_PENALTY_3 5
/* Open floor at two terminals below the X-axis, not a bottom wall. */
#define NAV_START_X_MM 180.0f
#define NAV_START_CELL_X 7
#define NAV_START_CELL_Y 5
#define NAV_GOAL_X_MM 1312.5f
#define NAV_TERMINAL_Y_MM (-60.0f) /* start */
/* The whole car must clear the finish line. */
#define NAV_GOAL_Y_MM (-200.0f)
#define NAV_PORTAL_HALF_MM 100.0f
/* The preferred route exits at x=1312.5. */
/* Opening is centred on the requested X=180 mm start. */
#define NAV_START_OPEN_X0_MM 80.0f
#define NAV_START_OPEN_X1_MM (NAV_START_X_MM+NAV_PORTAL_HALF_MM)
#define NAV_EXIT_OPEN_X0_MM 1200.0f
#define NAV_EXIT_OPEN_X1_MM (NAV_COLS*NAV_CELL_MM)
/* the default route crosses the finish line slanted toward the forbidden region to offset the car's rightward drift. */
#define NAV_EXIT_DEFAULT_SLACK_MM 35.0f
void Nav_SetExitSlack(uint8_t on);
uint8_t Nav_ExitSlack(void);
#define NAV_EXIT_CELL_X 51
#define NAV_EXIT_CELL_Y 5
/* Preferred O detour through the inner finish corridor, in grid cells. */
#define NAV_LANE_CELL_X 52
#define NAV_LANE_CELL_Y 24
#define NAV_LANE_RIGHT_MM 1400.0f
/* fmaxf/fminf without the library call (a software routine on the MCU, hot in the segment tests). */
static inline float NavMaxF(float a,float b){return (a>b||b!=b)?a:b;}
static inline float NavMinF(float a,float b){return (a<b||b!=b)?a:b;}
typedef struct { uint8_t x, y; } NavCell;
typedef struct {float x_mm,y_mm;} NavXY;
/* Preferred route corners: wide around T9, then almost straight, few and large turns (R>=60 mm) while keeping >=83 mm from every obstacle. */
#define NAV_ROUTE_GUIDES 12
extern const NavXY nav_route_guides[NAV_ROUTE_GUIDES];
/* Survey run only (mode P): same as above up to square 4. */
#define NAV_SURVEY_GUIDES 14
extern const NavXY nav_survey_guides[NAV_SURVEY_GUIDES];
typedef struct {float x_mm,y_mm,heading_rad,curvature;uint16_t source;} NavCurvePoint;
#define NAV_CURVE_CAPACITY 1024U
#define NAV_GUIDE_CAPACITY 256U
/* Shares the inactive A* arena. Replanning/map changes invalidate a curve. */
typedef struct {
    NavCurvePoint points[NAV_CURVE_CAPACITY];
    NavXY guides[NAV_GUIDE_CAPACITY];
    uint16_t source[NAV_GUIDE_CAPACITY];
    float trim[NAV_GUIDE_CAPACITY];
} NavSmoothWorkspace;
NavSmoothWorkspace *Nav_SmoothWorkspace(void);
uint16_t *Nav_CurveDistances(void); /* cumulative 0.1 mm; shares planner costs */
uint16_t *Nav_CurveSpeeds(void); /* backward geometry speed envelope x10 */
uint32_t Nav_RouteEpoch(void);
void Nav_InvalidateRoute(void);
/* Exact swept-circle test for arbitrary millimeter segments. */
uint8_t Nav_SegmentClear(float ax,float ay,float bx,float by,float clearance_mm);
/* Same test against the printed map only (tape and fixed blocks), no measured cells. */
uint8_t Nav_SegmentClearFixed(float ax,float ay,float bx,float by,float clearance_mm);
/* Surfaces a ToF beam can see. */
uint8_t Nav_NearDynamic(float x,float y,float r);
#define NAV_FIXED_EDGE_MARGIN_MM 45.0f /* same as OBSTACLE_FIXED_MARGIN_MM */
uint8_t Nav_NearFixed(float x,float y,float r);
uint8_t Nav_ProximityPenalty(int x,int y); /* extra step cost near solid things, 0 elsewhere */ /* the 17 foam blocks */
typedef struct { uint8_t x_cm, y_cm; } NavObstacle;
/* Estimated centers read from the supplied arena image; verify on real field. */
extern const NavObstacle nav_fixed_obstacles[17];
/* contest rule, two random blocks, one from each pair: spot 1 or 2, and spot 3 or 4 (setups 1&3, 2&3, 1&4, 2&4). */
#define NAV_RANDOM_SPOTS 4
#define NAV_RANDOM_BLOCKS 2
extern const NavObstacle nav_random_spots[NAV_RANDOM_SPOTS];
/* Compiled into Flash with the firmware; dimensions in centimeters. */
typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t width_cm, height_cm;
    uint16_t forbidden_x0, forbidden_y0, forbidden_x1, forbidden_y1;
    uint16_t obstacle_size_cm, robot_length_cm, robot_width_cm;
} NavMapInfo;
extern const NavMapInfo nav_map_info;
typedef enum {
    NAV_OK, NAV_INVALID, NAV_BLOCKED, NAV_NO_PATH, NAV_CAPACITY
} NavResult;
void Nav_Init(void);
/* Dynamic cells represent measured obstacle AREA, not robot-center clearance. */
uint8_t Nav_SetDynamic(uint8_t x, uint8_t y, uint8_t occupied);
void Nav_ClearDynamic(void);
uint8_t Nav_IsBlocked(int x, int y);
/* Uses the shared planner workspace and invalidates the previous curve. */
uint8_t Nav_ExitCell(int x,int y);
uint8_t Nav_ReachableEndpoint(NavCell start, NavCell *end, uint8_t *reaches_goal);
/* Swept circular footprint check on an adjacent edge, including diagonals. */
uint8_t Nav_CanStep(int x, int y, int nx, int ny);
/* Eight-neighbor reverse A*. */
NavResult Nav_Plan(NavCell start, NavCell goal, NavCell *path,
                   uint16_t capacity, uint16_t *length);
/* Same search seeded from every exit cell (row NAV_EXIT_CELL_Y, X >= 1200 mm, clear straight drop to NAV_GOAL_Y_MM). */
NavResult Nav_PlanToExit(NavCell start, NavCell *path, uint16_t capacity, uint16_t *length);

/* Forbidden-zone centreline check, with optional curve interpolation allowance. */
uint8_t Nav_ForbiddenSegmentClear(float ax,float ay,float bx,float by,float radius);
#endif
