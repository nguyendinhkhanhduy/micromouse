#include "path_follow.h"
#include "robot_geometry.h"
#include <stdio.h>
static NavCell path[256];
int main(int argc,char **argv){
 (void)argv;
 Nav_Init();uint16_t n=0;
 if(Nav_Plan(argc>1?(NavCell){NAV_START_CELL_X,NAV_START_CELL_Y}:(NavCell){12,5},argc>1?(NavCell){NAV_EXIT_CELL_X,NAV_EXIT_CELL_Y}:(NavCell){52,5},path,256,&n)!=NAV_OK)return 1;
 uint16_t points=argc>1?PathFollow_BuildTerminals(path,n):PathFollow_Build(path,n);if(!points)return 2;
 const NavCurvePoint *curve=PathFollow_Curve(&points);
 printf("{\"raw_count\":%u,\"count\":%u,\"length_mm\":%.6f,\"min_radius_mm\":%.6f,\"points\":[",n,points,PathFollow_Length(),PathFollow_MinRadius());
 for(unsigned i=0;i<points;++i)printf("%s[%.6f,%.6f,%.8f,%.8f,%u]",i?",":"",curve[i].x_mm,curve[i].y_mm,curve[i].heading_rad,curve[i].curvature,curve[i].source);
 puts("]}");return 0;
}
