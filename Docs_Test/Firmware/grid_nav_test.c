#include "grid_nav.h"
#include <assert.h>
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include <limits.h>
static NavCell path[NAV_CELLS];
static int Dijkstra(NavCell s,NavCell g)
{
    static unsigned dist[NAV_CELLS];static unsigned char seen[NAV_CELLS];
    for(int i=0;i<NAV_CELLS;++i){dist[i]=UINT_MAX;seen[i]=0;}
    dist[s.y*NAV_COLS+s.x]=0;
    for(;;){
        int best=-1;
        for(int i=0;i<NAV_CELLS;++i)if(!seen[i]&&dist[i]!=UINT_MAX&&(best<0||dist[i]<dist[best]))best=i;
        if(best<0)return -1;
        int x=best%NAV_COLS,y=best/NAV_COLS;
        if(x==g.x&&y==g.y)return (int)dist[best];
        seen[best]=1;
        for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx){
            if(!Nav_CanStep(x,y,x+dx,y+dy))continue;
            int next=(y+dy)*NAV_COLS+x+dx;
            unsigned d=dist[best]+(dx&&dy?14:10)+((Nav_ProximityPenalty(x,y)+Nav_ProximityPenalty(x+dx,y+dy)+1)>>1);
            if(d<dist[next])dist[next]=d;
        }
    }
}
static double RectDistance(double x,double y,double x0,double y0,double x1,double y1)
{
    double dx=fmax(fmax(x0-x,0),x-x1),dy=fmax(fmax(y0-y,0),y-y1);
    return sqrt(dx*dx+dy*dy);
}
static void Geometry(const NavCell *p,uint16_t n)
{
    /* Independent dense samples of every segment in physical cm. */
    for(uint16_t i=0;i<n;++i){
        NavCell a=i?p[i-1]:p[i],b=p[i];
        for(int j=0;j<=100;++j){
            double t=j/100.0,x=(a.x+.5+(b.x-a.x)*t)*NAV_CELL_CM;
            double y=(a.y+.5+(b.y-a.y)*t)*NAV_CELL_CM;
            assert(x>NAV_CLEARANCE_CM && x<180-NAV_CLEARANCE_CM);
            assert(y>NAV_CLEARANCE_CM && y<120-NAV_CLEARANCE_CM);
            assert(RectDistance(x,y,60,0,120,60)>NAV_CLEARANCE_CM-1e-5);
            for(int k=0;k<17;++k){
                double ox=nav_fixed_obstacles[k].x_cm,oy=nav_fixed_obstacles[k].y_cm;
                assert(RectDistance(x,y,ox-5,oy-5,ox+5,oy+5)>NAV_CLEARANCE_CM-1e-5);
            }
        }
    }
}
static int Check(uint16_t n)
{
    int cost=0;assert(n>0);
    for(int i=0;i<n;++i){
        assert(!Nav_IsBlocked(path[i].x,path[i].y));
        if(i){
            int dx=abs(path[i].x-path[i-1].x),dy=abs(path[i].y-path[i-1].y);
            assert(Nav_CanStep(path[i-1].x,path[i-1].y,path[i].x,path[i].y));
            cost+=(dx&&dy?14:10)+((Nav_ProximityPenalty(path[i-1].x,path[i-1].y)+Nav_ProximityPenalty(path[i].x,path[i].y)+1)>>1);
        }
    }
    Geometry(path,n);return cost;
}
int main(void)
{
    uint16_t n;Nav_Init();
    assert(Nav_SegmentClear(NAV_START_X_MM,0,NAV_START_X_MM,137.5f,78));
    assert(Nav_SegmentClear(NAV_GOAL_X_MM,137.5f,NAV_GOAL_X_MM,0,78));
    assert(!Nav_SegmentClear(450,0,450,137.5f,78));
    assert(!Nav_SegmentClear(NAV_START_X_MM,0,NAV_GOAL_X_MM,0,78));
    assert(Nav_SegmentClear(NAV_GOAL_X_MM,100,NAV_GOAL_X_MM,NAV_GOAL_Y_MM,78));
    assert(!Nav_SegmentClear(NAV_GOAL_X_MM,100,NAV_GOAL_X_MM,NAV_GOAL_Y_MM-6,78));
    assert(NAV_GOAL_Y_MM+50<=-150); /* whole body beyond the line */
    assert(Nav_SegmentClear(NAV_START_X_MM,NAV_TERMINAL_Y_MM,NAV_START_X_MM,100,78));
    assert(!Nav_SegmentClear(NAV_START_X_MM,NAV_TERMINAL_Y_MM-6,NAV_START_X_MM,100,78));
    assert(!Nav_SegmentClear(NAV_START_X_MM,0,500,500,78));
    Nav_SetDynamic(12,0,1);assert(!Nav_SegmentClear(NAV_START_X_MM,0,NAV_START_X_MM,137.5f,78));Nav_ClearDynamic();
    assert(NAV_CLEARANCE_MM>=ceil(sqrt(100*100+90*90)/2+10));
    for(int i=0;i<17;++i)assert(Nav_IsBlocked((int)(nav_fixed_obstacles[i].x_cm/NAV_CELL_CM),(int)(nav_fixed_obstacles[i].y_cm/NAV_CELL_CM)));
    assert(Nav_IsBlocked(64,10)&&!Nav_IsBlocked(63,10));
    assert(!Nav_SegmentClear(1612.5f,200,1612.5f,300,NAV_CLEARANCE_MM));
    assert(Nav_SegmentClear(1587.5f,200,1587.5f,300,NAV_CLEARANCE_MM));
    assert(!Nav_SegmentClearFixed(1594,250,1594,250,NAV_CLEARANCE_MM));
    assert(!Nav_SegmentClearFixed(1250,718,1250,718,NAV_CLEARANCE_MM));
    assert(Nav_SegmentClearFixed(1250,715,1250,715,NAV_CLEARANCE_MM));
    assert(!Nav_NearFixed(1680,250,1)); /* padding is not a physical ToF surface */
    NavCell free_cells[NAV_CELLS];int count=0;
    for(int y=0;y<NAV_ROWS;++y)for(int x=0;x<NAV_COLS;++x)if(!Nav_IsBlocked(x,y))free_cells[count++]=(NavCell){x,y};
    assert(count>0);
    /* Proximity penalty levels against independent geometry (cell centre to wall, forbidden block, foam blocks). */
    unsigned near_cells=0;
    for(int y=0;y<NAV_ROWS;++y)for(int x=0;x<NAV_COLS;++x){
        double cx=(x+.5)*NAV_CELL_CM,cy=(y+.5)*NAV_CELL_CM;
        double d=fmin(fmin(cx,180-cx),fmin(cy,120-cy));
        d=fmin(d,RectDistance(cx,cy,60,0,120,60));
        for(int k=0;k<17;++k){
            double ox=nav_fixed_obstacles[k].x_cm,oy=nav_fixed_obstacles[k].y_cm;
            double half=ox==175&&oy==25?8:ox==125&&oy==85?5.6:5;
            d=fmin(d,RectDistance(cx,cy,ox-half,oy-half,ox+half,oy+half));
        }
        unsigned level=d<NAV_PROX_NEAR_MM/10.0?3:d<NAV_PROX_MID_MM/10.0?2:d<NAV_PROX_FAR_MM/10.0?1:0;
        unsigned want=level==3?NAV_PROX_PENALTY_3:level==2?NAV_PROX_PENALTY_2:level==1?NAV_PROX_PENALTY_1:0;
        assert(Nav_ProximityPenalty(x,y)==want);
        if(want&&!Nav_IsBlocked(x,y))++near_cells;
    }
    assert(near_cells>100);
    /* Dynamic-cell bounding box. */
    {
        srand(11);unsigned checked=0,blocked_by_dynamic=0;
        for(int scenario=0;scenario<40;++scenario){
            Nav_ClearDynamic();int cells[12][2],count=1+rand()%12;
            for(int k=0;k<count;++k){cells[k][0]=8+rand()%56;cells[k][1]=8+rand()%32;Nav_SetDynamic((uint8_t)cells[k][0],(uint8_t)cells[k][1],1);}
            if(scenario%3==0){Nav_SetDynamic((uint8_t)cells[0][0],(uint8_t)cells[0][1],0);cells[0][0]=-1;}
            for(int i=0;i<300;++i){
                float ax=(float)(rand()%1800),ay=(float)(rand()%1200),bx=ax+(float)(rand()%600-300),by=ay+(float)(rand()%600-300),r=78.0f+(float)(rand()%3)*20;
                if(i&1){int k=rand()%count;if(cells[k][0]>=0){ax=cells[k][0]*25.0f+(float)(rand()%400-200);ay=cells[k][1]*25.0f+(float)(rand()%400-200);bx=ax+(float)(rand()%400-200);by=ay+(float)(rand()%400-200);}}
                uint8_t with=Nav_SegmentClear(ax,ay,bx,by,r);
                int touched=0;double margin=1e9;
                for(int k=0;k<count;++k){
                    if(cells[k][0]<0)continue;
                    double x0=cells[k][0]*25.0,y0=cells[k][1]*25.0;
                    for(int j=0;j<=800;++j){double t=j/800.0,x=ax+(bx-ax)*t,y=ay+(by-ay)*t;
                        double d=RectDistance(x,y,x0,y0,x0+25,y0+25);if(d<r)touched=1;margin=fmin(margin,fabs(d-r));}
                }
                if(margin<0.5)continue; /* sampling cannot decide a grazing contact */
                Nav_SegmentClear(ax,ay,bx,by,r); /* same call twice: no hidden state */
                /* with = fixed-clear AND dynamic-clear; compare against the dynamic cells alone */
                uint8_t without;{int saved[12][2];for(int k=0;k<count;++k){saved[k][0]=cells[k][0];saved[k][1]=cells[k][1];if(cells[k][0]>=0)Nav_SetDynamic((uint8_t)cells[k][0],(uint8_t)cells[k][1],0);}
                    without=Nav_SegmentClear(ax,ay,bx,by,r);
                    for(int k=0;k<count;++k)if(saved[k][0]>=0)Nav_SetDynamic((uint8_t)saved[k][0],(uint8_t)saved[k][1],1);}
                assert(with==(without&&!touched));++checked;if(without&&touched)++blocked_by_dynamic;
            }
        }
        assert(checked>3000&&blocked_by_dynamic>=30);
        Nav_ClearDynamic();
    }
    /* Map rebuild with dynamic cells (the refresh skips cells too far to matter). */
    {
        srand(21);
        for(int scenario=0;scenario<30;++scenario){
            Nav_ClearDynamic();int cells[160][2],count=0;
            int shape=scenario%3;
            if(shape==0){int bx=10+rand()%50,by=8+rand()%28;for(int dx=0;dx<4;++dx)for(int dy=0;dy<4;++dy){cells[count][0]=bx+dx;cells[count][1]=by+dy;++count;}}
            else if(shape==1){int bx=8+rand()%40,by=8+rand()%20;for(int dx=0;dx<12;++dx)for(int dy=0;dy<9;++dy){cells[count][0]=bx+dx;cells[count][1]=by+dy;++count;}}
            else{for(int k=0;k<25;++k){cells[count][0]=2+rand()%68;cells[count][1]=2+rand()%44;++count;}}
            static int fixed_blocked[NAV_CELLS];static unsigned fixed_pen[NAV_CELLS];
            for(int y=0;y<NAV_ROWS;++y)for(int x=0;x<NAV_COLS;++x){fixed_blocked[y*NAV_COLS+x]=Nav_IsBlocked(x,y);fixed_pen[y*NAV_COLS+x]=Nav_ProximityPenalty(x,y);}
            for(int k=0;k<count;++k)Nav_SetDynamic((uint8_t)cells[k][0],(uint8_t)cells[k][1],1);
            for(int y=0;y<NAV_ROWS;++y)for(int x=0;x<NAV_COLS;++x){
                double cx=(x+.5)*25.0,cy=(y+.5)*25.0,dmin=1e9;
                for(int k=0;k<count;++k)dmin=fmin(dmin,RectDistance(cx,cy,cells[k][0]*25.0,cells[k][1]*25.0,cells[k][0]*25.0+25,cells[k][1]*25.0+25));
                if(dmin>NAV_CLEARANCE_MM-1e-3&&dmin<NAV_CLEARANCE_MM+1e-3)continue; /* exactly on the limit */
                assert(Nav_IsBlocked(x,y)==(fixed_blocked[y*NAV_COLS+x]||dmin<=NAV_CLEARANCE_MM));
                unsigned level=dmin<NAV_PROX_NEAR_MM?NAV_PROX_PENALTY_3:dmin<NAV_PROX_MID_MM?NAV_PROX_PENALTY_2:dmin<NAV_PROX_FAR_MM?NAV_PROX_PENALTY_1:0;
                unsigned want=level>fixed_pen[y*NAV_COLS+x]?level:fixed_pen[y*NAV_COLS+x];
                assert(Nav_ProximityPenalty(x,y)==want);
            }
        }
        Nav_ClearDynamic();
    }
    /* A dynamic cell raises the level of its surroundings and Nav_ClearDynamic removes it again. */
    {int cx=60,cy=40;assert(Nav_ProximityPenalty(cx+3,cy)==0);Nav_SetDynamic((uint8_t)cx,(uint8_t)cy,1);
     assert(Nav_ProximityPenalty(cx+3,cy)>0);Nav_ClearDynamic();assert(Nav_ProximityPenalty(cx+3,cy)==0);}
    for(int i=0;i<200;++i){
        NavCell s=free_cells[(i*17)%count],g=free_cells[(i*31+7)%count];
        int expected=Dijkstra(s,g);NavResult r=Nav_Plan(s,g,path,NAV_CELLS,&n);
        if(expected<0){assert(r==NAV_NO_PATH&&n==0);continue;}
        assert(r==NAV_OK&&Check(n)==expected);
        if(n>1){uint16_t required=n;assert(Nav_Plan(s,g,path,1,&n)==NAV_CAPACITY&&n==required);}
        NavCell obs=path[n/2];Nav_SetDynamic(obs.x,obs.y,1);
        r=Nav_Plan(s,g,path,NAV_CELLS,&n);
        if(Nav_IsBlocked(s.x,s.y)||Nav_IsBlocked(g.x,g.y))assert(r==NAV_BLOCKED&&n==0);
        else {expected=Dijkstra(s,g);if(expected<0)assert(r==NAV_NO_PATH&&n==0);else{assert(r==NAV_OK&&Check(n)==expected);
            for(int j=0;j<n;++j){NavCell a=j?path[j-1]:path[j];for(int k=0;k<=100;++k){
                double t=k/100.0,x=(a.x+.5+(path[j].x-a.x)*t)*NAV_CELL_CM,y=(a.y+.5+(path[j].y-a.y)*t)*NAV_CELL_CM;
                assert(RectDistance(x,y,obs.x*NAV_CELL_CM,obs.y*NAV_CELL_CM,(obs.x+1)*NAV_CELL_CM,(obs.y+1)*NAV_CELL_CM)>NAV_CLEARANCE_CM-1e-5);
            }}
        }}
        Nav_ClearDynamic();
    }
    NavCell s=free_cells[0];assert(Nav_Plan(s,s,path,NAV_CELLS,&n)==NAV_OK&&n==1);
    assert(Nav_Plan((NavCell){NAV_COLS,0},s,path,NAV_CELLS,&n)==NAV_INVALID);
    assert(Nav_Plan((NavCell){0,0},s,path,NAV_CELLS,&n)==NAV_BLOCKED);
    assert(!Nav_CanStep(-1,0,0,0)&&!Nav_CanStep(0,0,2,2));
    assert(!Nav_SetDynamic(NAV_COLS,0,1));
    puts("PASS: 200 A*/Dijkstra comparisons, dynamic replans, independent swept geometry, footprint margin, bounds and capacity.");
}
