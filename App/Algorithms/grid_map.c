#include "grid_nav.h"

/* KEEP(.robot_map) in the linker prevents removal in manual test modes. */
#define MAP_FLASH __attribute__((section(".robot_map"), used, aligned(4)))
const NavMapInfo nav_map_info MAP_FLASH = {
    .magic=0x4D415031U, .version=1,
    .width_cm=180, .height_cm=120,
    .forbidden_x0=60, .forbidden_y0=0, .forbidden_x1=120, .forbidden_y1=60,
    .obstacle_size_cm=10, .robot_length_cm=10, .robot_width_cm=9
};
const NavObstacle nav_fixed_obstacles[17] MAP_FLASH = {
    {5,15}, {55,25}, {30,35}, {55,45}, {5,55}, {5,75},
    {35,90}, {45,115}, {65,75}, {75,65}, {85,100},
    {95,65}, {115,115}, {125,85}, {145,45}, {145,15}, {175,25}
};
const NavObstacle nav_random_spots[NAV_RANDOM_SPOTS] MAP_FLASH = {
    {145,65}, {155,95}, {155,35}, {135,55}
};
const NavXY nav_route_guides[NAV_ROUTE_GUIDES] MAP_FLASH = {
    {NAV_START_X_MM,NAV_TERMINAL_Y_MM}, {187.5f,245}, {150,300}, {142.5f,412.5f},
    {556.5f,902}, {629,928}, {1055,768}, {1112,674}, {1295,647}, {1272,333.5f}, {1248,20},
    {NAV_GOAL_X_MM,NAV_GOAL_Y_MM}
};
const NavXY nav_survey_guides[NAV_SURVEY_GUIDES] MAP_FLASH = {
    {NAV_START_X_MM,NAV_TERMINAL_Y_MM}, {187.5f,245}, {150,300}, {142.5f,412.5f},
    {557.5f,890}, {618,910}, {972,803}, {1315,635}, {1282,479}, {1282,340},
    {1345,290}, {1540,290}, {1587,232}, {1587,NAV_GOAL_Y_MM}
};
