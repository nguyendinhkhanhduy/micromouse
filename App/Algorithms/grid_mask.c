/* Pure main-loop arithmetic, no data shared with interrupts. */
#pragma GCC optimize("O2","no-strict-aliasing","fp-contract=off")
#include "grid_mask.h"

static int Touches(int ax,int ay,int bx,int by,int x0,int y0,int x1,int y1,int r)
{
    /* For axis-aligned segments, interval distance gives exact minimum segment-to-rectangle distance. */
    if(ax!=bx && ay!=by) {
        /* Exact segment/rectangle intersection followed by endpoint and corner distances. */
        float vx=(float)(bx-ax),vy=(float)(by-ay),t0=0,t1=1;
        float tx0=(x0-ax)/vx,tx1=(x1-ax)/vx;
        float ty0=(y0-ay)/vy,ty1=(y1-ay)/vy;
        if(tx0>tx1){float t=tx0;tx0=tx1;tx1=t;}
        if(ty0>ty1){float t=ty0;ty0=ty1;ty1=t;}
        if(tx0>t0)t0=tx0;
        if(ty0>t0)t0=ty0;
        if(tx1<t1)t1=tx1;
        if(ty1<t1)t1=ty1;
        if(t0<=t1)return 1;
        if(Touches(ax,ay,ax,ay,x0,y0,x1,y1,r)||Touches(bx,by,bx,by,x0,y0,x1,y1,r))return 1;
        float rr=(float)r*r;
        for(int i=0;i<4;++i){
            float dx=(float)((i&1?x1:x0)-ax),dy=(float)((i&2?y1:y0)-ay);
            float t=(dx*vx+dy*vy)/(vx*vx+vy*vy);
            if(t<0)t=0;
            if(t>1)t=1;
            dx-=t*vx;dy-=t*vy;
            if(dx*dx+dy*dy<=rr)return 1;
        }
        return 0;
    }
    int lo_x=ax<bx?ax:bx, hi_x=ax>bx?ax:bx;
    int lo_y=ay<by?ay:by, hi_y=ay>by?ay:by;
    int dx=hi_x<x0?x0-hi_x:lo_x>x1?lo_x-x1:0;
    int dy=hi_y<y0?y0-hi_y:lo_y>y1?lo_y-y1:0;
    return dx*dx+dy*dy<=r*r;
}
uint8_t Grid_RectMaskRadius(int x,int y,int x0,int y0,int x1,int y1,int radius_mm)
{
    int px=2*NAV_CELL_MM*x+NAV_CELL_MM, py=2*NAV_CELL_MM*y+NAV_CELL_MM;
    uint8_t mask=0;
    int r=2*radius_mm;
    /* Every probe lies in [px-50,px+50]x[py,py+50] mm (half-mm units: 2*CELL). */
    {
        int rr=r,reach=2*NAV_CELL_MM;
        if(x1<px-reach-rr||x0>px+reach+rr||y1<py-rr||y0>py+reach+rr)return 0;
    }
    if(Touches(px,py,px,py,x0,y0,x1,y1,r)) mask|=GRID_CENTER;
    if(Touches(px,py,px+2*NAV_CELL_MM,py,x0,y0,x1,y1,r)) mask|=GRID_EAST;
    if(Touches(px,py,px,py+2*NAV_CELL_MM,x0,y0,x1,y1,r)) mask|=GRID_NORTH;
    if(Touches(px,py,px+2*NAV_CELL_MM,py+2*NAV_CELL_MM,x0,y0,x1,y1,r)) mask|=GRID_NORTH_EAST;
    if(Touches(px,py,px-2*NAV_CELL_MM,py+2*NAV_CELL_MM,x0,y0,x1,y1,r)) mask|=GRID_NORTH_WEST;
    return mask;
}

uint8_t Grid_RectMask(int x,int y,int x0,int y0,int x1,int y1)
{
    return Grid_RectMaskRadius(x,y,x0,y0,x1,y1,NAV_CLEARANCE_MM);
}
