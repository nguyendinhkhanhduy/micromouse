/* Host benchmark of the route planner (grid_nav / grid_mask / path_follow), seeded and deterministic. */
#include "path_follow.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <windows.h>

static NavCell path[256];
static uint32_t rng=12345U;
static uint32_t Rnd(void){rng=rng*1664525U+1013904223U;return rng>>8;}
static uint64_t digest=1469598103934665603ULL;
static void Mix(const void *p,size_t n){const unsigned char *b=p;for(size_t i=0;i<n;++i){digest^=b[i];digest*=1099511628211ULL;}}
static void MixU(uint32_t v){Mix(&v,sizeof v);}
static void MixCurve(void){ /* field by field: the struct has padding that holds stale workspace bytes */
    uint16_t c=0;const NavCurvePoint *p=PathFollow_Curve(&c);
    for(unsigned i=0;i<c;++i){Mix(&p[i].x_mm,4);Mix(&p[i].y_mm,4);Mix(&p[i].heading_rad,4);Mix(&p[i].curvature,4);Mix(&p[i].source,2);}
}
static double Now(void){LARGE_INTEGER f,c;QueryPerformanceFrequency(&f);QueryPerformanceCounter(&c);return (double)c.QuadPart/(double)f.QuadPart*1e6;}
static double t_boot,t_mask,t_exit,t_plan,t_rejoin,t_lane,t_seg;
static unsigned n_boot,n_mask,n_exit,n_plan,n_rejoin,n_lane,n_seg;
#define TIME(acc,cnt,expr) do{double t0_=Now();expr;acc+=Now()-t0_;++cnt;}while(0)

static void Scenario(unsigned blocks){
    uint32_t t0;
    (void)t0;
    TIME(t_mask,n_mask,Nav_ClearDynamic());
    /* 1..3 blocks of 4x4 cells (100 mm) at random places over the field right of the start. */
    for(unsigned b=0;b<blocks;++b){
        unsigned bx=8+Rnd()%58,by=4+Rnd()%36;
        double t=Now();
        for(unsigned y=0;y<4;++y)for(unsigned x=0;x<4;++x)Nav_SetDynamic((uint8_t)(bx+x),(uint8_t)(by+y),1);
        (void)Nav_IsBlocked(1,1); /* forces the mask rebuild */
        t_mask+=Now()-t;++n_mask;
    }
    /* the whole refreshed map: blocked centre, proximity penalty and every legal step of every cell */
    for(int y=0;y<NAV_ROWS;++y)for(int x=0;x<NAV_COLS;++x){
        uint32_t v=Nav_IsBlocked(x,y)|(uint32_t)Nav_ProximityPenalty(x,y)<<1;
        for(int k=0;k<8;++k){static const int dx[8]={1,0,-1,0,1,-1,-1,1},dy[8]={0,1,0,-1,1,1,-1,-1};v|=(uint32_t)Nav_CanStep(x,y,x+dx[k],y+dy[k])<<(4+k);}
        MixU(v);
    }
    NavCell from={0,0};
    for(unsigned tries=0;tries<500;++tries){ /* a free cell with room around it, like a real pose */
        from=(NavCell){(uint8_t)(3+Rnd()%50),(uint8_t)(6+Rnd()%34)};
        if(!Nav_IsBlocked(from.x,from.y))break;
    }
    uint16_t n=0;
    NavResult r;
    TIME(t_exit,n_exit,r=Nav_PlanToExit(from,path,256,&n));
    MixU((uint32_t)r);MixU(n);
    if(r==NAV_OK){
        Mix(path,n*sizeof path[0]);
        uint16_t *d=Nav_CurveDistances();Mix(d,NAV_CELLS*sizeof d[0]);
        NavCell end=path[n-1];
        NavXY start={(from.x+.5f)*NAV_CELL_MM,(from.y+.5f)*NAV_CELL_MM};
        NavXY rejoin={(end.x+.5f)*NAV_CELL_MM,NAV_GOAL_Y_MM};
        uint16_t built;
        if(n==1){path[1]=path[0];n=2;}
        TIME(t_rejoin,n_rejoin,built=PathFollow_BuildRejoin(path,n,start,rejoin,NAV_ROUTE_GUIDES));
        MixU(built);
        if(built){MixCurve();float l=PathFollow_Length(),m=PathFollow_MinRadius();Mix(&l,4);Mix(&m,4);}
        /* lane: vertical finish through the inner corridor, as nav_run.c does after PlanToExit */
        NavCell lane={NAV_LANE_CELL_X,NAV_LANE_CELL_Y};
        NavXY entry={(lane.x+.5f)*NAV_CELL_MM,(lane.y+.5f)*NAV_CELL_MM};
        uint16_t m2=0;NavResult r2;
        TIME(t_plan,n_plan,r2=Nav_Plan(from,lane,path,256,&m2));
        MixU((uint32_t)r2);MixU(m2);
        if(r2==NAV_OK){
            Mix(path,m2*sizeof path[0]);
            if(m2==1){path[1]=path[0];m2=2;}
            TIME(t_lane,n_lane,built=PathFollow_BuildLane(path,m2,start,entry));
            MixU(built);
            if(built){MixCurve();float l=PathFollow_Length();Mix(&l,4);}
        }
    }
    /* segment clearance probes, as the guide search and the pose checks do */
    for(unsigned i=0;i<200;++i){
        float ax=(float)(Rnd()%1700),ay=(float)(Rnd()%1100),bx=(float)(Rnd()%1700),by=(float)(Rnd()%1100);
        uint8_t ok;
        TIME(t_seg,n_seg,ok=Nav_SegmentClear(ax,ay,bx,by,NAV_CLEARANCE_MM));
        MixU(ok);
    }
}
/* Every single occupied cell, and pairs side by side: the whole refreshed map must match the reference build. */
static void HashMap(void){
    for(int y=0;y<NAV_ROWS;++y)for(int x=0;x<NAV_COLS;++x){
        uint32_t v=Nav_IsBlocked(x,y)|(uint32_t)Nav_ProximityPenalty(x,y)<<1;
        for(int k=0;k<8;++k){static const int dx[8]={1,0,-1,0,1,-1,-1,1},dy[8]={0,1,0,-1,1,1,-1,-1};v|=(uint32_t)Nav_CanStep(x,y,x+dx[k],y+dy[k])<<(4+k);}
        MixU(v);
    }
}
static void VerifyMasks(void){
    Nav_Init();
    for(int y=0;y<NAV_ROWS;++y)for(int x=0;x<NAV_COLS;++x){
        Nav_ClearDynamic();Nav_SetDynamic((uint8_t)x,(uint8_t)y,1);
        if(x+1<NAV_COLS&&(x+y)%3==0)Nav_SetDynamic((uint8_t)(x+1),(uint8_t)(y+((x&1)?1:0)),1);
        HashMap();
    }
    Nav_ClearDynamic();
}
int main(int argc,char **argv){
    if(argc>2){VerifyMasks();printf("mask digest %016llx\n",(unsigned long long)digest);return 0;}
    unsigned rounds=argc>1?(unsigned)atoi(argv[1]):60;
    for(unsigned i=0;i<10;++i){
        double t=Now();Nav_Init();t_boot+=Now()-t;++n_boot;
        uint16_t n=0;t=Now();NavResult r=Nav_Plan((NavCell){12,5},(NavCell){NAV_EXIT_CELL_X,NAV_EXIT_CELL_Y},path,256,&n);t_boot+=Now()-t;
        MixU((uint32_t)r);MixU(n);Mix(path,n*sizeof path[0]);
        MixU(PathFollow_BuildTerminals(path,n));
        MixCurve();
    }
    Nav_Init();
    for(unsigned r=0;r<rounds;++r)for(unsigned b=1;b<=3;++b)Scenario(b);
    printf("boot (Nav_Init + Nav_Plan + BuildTerminals) %9.1f us x%u\n",t_boot/n_boot,n_boot);
    printf("mask   (ClearDynamic / SetDynamic+Refresh)  %9.1f us x%u\n",t_mask/n_mask,n_mask);
    printf("Nav_PlanToExit                              %9.1f us x%u\n",t_exit/n_exit,n_exit);
    printf("Nav_Plan (to lane cell)                     %9.1f us x%u\n",t_plan/n_plan,n_plan);
    printf("PathFollow_BuildRejoin (exit)               %9.1f us x%u\n",t_rejoin/n_rejoin,n_rejoin);
    printf("PathFollow_BuildLane                        %9.1f us x%u\n",t_lane/n_lane,n_lane);
    printf("Nav_SegmentClear                            %9.3f us x%u\n",t_seg/n_seg,n_seg);
    printf("digest %016llx\n",(unsigned long long)digest);
    return 0;
}
