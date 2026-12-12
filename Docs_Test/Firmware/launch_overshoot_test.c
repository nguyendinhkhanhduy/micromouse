#define main ExistingPathMain
#include "path_follow_test.c"
#undef main
int main(void){
 Nav_Init();uint16_t n=0;
 assert(Nav_Plan((NavCell){NAV_START_CELL_X,NAV_START_CELL_Y},(NavCell){NAV_EXIT_CELL_X,NAV_EXIT_CELL_Y},path,256,&n)==NAV_OK);
 assert(PathFollow_BuildTerminals(path,n)>2);
 assert(PathFollow_SetLimits(PATH_LIMIT_CURVE_MAX,PATH_LIMIT_ACCEL_MAX));
 terminal_test=recovery_test=1;PathFollow_SetFastZone(1);
 SimulateClosedLoop(n,2000,15,.16f);
 SimulateClosedLoop(n,2000,30,.16f);
 return 0;
}
