/* Pure main-loop arithmetic, no data shared with interrupts. */
#pragma GCC optimize("O2","no-strict-aliasing","fp-contract=off")
#include "grid_nav.h"
#include <string.h>
#include <stddef.h>
#include <stdlib.h>
#include <limits.h>
#include <math.h>

#include "grid_mask.h"
static uint8_t fixed[NAV_CELLS], blocked[NAV_CELLS];
/* Measured occupancy shares the static mask byte (GRID_* use the low five bits). */
#define DYNAMIC 0x80U
#define IS_DYNAMIC(i) (fixed[(i)]&DYNAMIC)
/* Bits 5-6: how close the cell centre is to anything solid, in four levels (0 = far). */
#define PROX_SHIFT 5U
#define PROX_MASK 0x60U
static const unsigned char prox_penalty[4]={0,NAV_PROX_PENALTY_1,NAV_PROX_PENALTY_2,NAV_PROX_PENALTY_3};
static float PointRectSquared(float x,float y,float x0,float y0,float x1,float y1);
static uint8_t ProxLevel(float d2);
static uint16_t cost[NAV_CELLS];
static uint32_t route_epoch;
static unsigned dynamic_count;
/* Bounding box (cells) of every cell that has been dynamic since the last Nav_ClearDynamic. */
static int dyn_x0,dyn_y0,dyn_x1,dyn_y1;
/* Reuse the A* workspace for refinement; no extra heading-state allocation on the 64 KB MCU. */
static union {
    struct {uint16_t order[NAV_CELLS],heap[NAV_CELLS],position[NAV_CELLS];uint8_t visited[(NAV_CELLS+7)/8];} search;
    struct {uint16_t order[NAV_CELLS];uint8_t turns[NAV_CELLS][4];} refine;
    NavSmoothWorkspace smooth;
} workspace;
#define visited workspace.search.visited
#define SEEN(i) ((visited[(i)>>3]>>((i)&7))&1U)
#define MARK(i) (visited[(i)>>3]|=(uint8_t)(1U<<((i)&7)))
#define open_heap workspace.search.heap
#define open_position workspace.search.position
/* Indexed binary heap inspired by the reference project's local A*. */
static uint16_t open_count;
static NavCell search_goal;
static unsigned Score(uint16_t cell)
{
    return cost[cell]+workspace.search.order[cell];
}
/* Heap order on already computed scores: the element being sifted keeps its score, so it is computed once. */
static inline int Less(unsigned fa,uint16_t a,unsigned fb,uint16_t b)
{
    return fa<fb || (fa==fb && a<b);
}
static void SwapOpen(uint16_t a, uint16_t b)
{
    uint16_t cell=open_heap[a];
    open_heap[a]=open_heap[b]; open_heap[b]=cell;
    open_position[open_heap[a]]=a; open_position[open_heap[b]]=b;
}
static void OpenImprove(uint16_t cell)
{
    uint16_t i=open_position[cell];
    if(i==UINT16_MAX) {
        /* The start is fixed for this search. */
        int dx=abs(cell%NAV_COLS-search_goal.x),dy=abs(cell/NAV_COLS-search_goal.y);
        workspace.search.order[cell]=(uint16_t)(10*(dx+dy)-6*(dx<dy?dx:dy));
        i=open_count++;
        open_heap[i]=cell; open_position[cell]=i;
    }
    unsigned f=Score(cell);
    while(i>0) {
        uint16_t p=(uint16_t)((i-1)/2);
        if(!Less(f,cell,Score(open_heap[p]),open_heap[p])) break;
        SwapOpen(i,p); i=p;
    }
}
static uint16_t OpenPop(void)
{
    uint16_t cell=open_heap[0];
    open_position[cell]=UINT16_MAX;
    if(--open_count) {
        uint16_t moved=open_heap[open_count];
        open_heap[0]=moved; open_position[moved]=0;
        unsigned f=Score(moved);
        uint16_t i=0;
        for(;;) {
            uint16_t child=(uint16_t)(2*i+1);
            if(child>=open_count) break;
            unsigned fc=Score(open_heap[child]);
            if(child+1<open_count) {
                unsigned fn=Score(open_heap[child+1]);
                if(Less(fn,open_heap[child+1],fc,open_heap[child])) {++child; fc=fn;}
            }
            if(!Less(fc,open_heap[child],f,moved)) break;
            SwapOpen(i,child); i=child;
        }
    }
    return cell;
}
static uint8_t dirty;
static int Index(int x, int y) { return y*NAV_COLS+x; }
void Nav_ClearDynamic(void)
{
    for(unsigned i=0;i<NAV_CELLS;++i)fixed[i]&=(uint8_t)~DYNAMIC;
    dynamic_count=0;dyn_x0=NAV_COLS;dyn_y0=NAV_ROWS;dyn_x1=dyn_y1=-1;++route_epoch;dirty=1;
}
/* Extra tracking room beside the finish-side box. ToF uses its physical faces. */
static int PlanningHalfMm(unsigned k){
    NavObstacle box=nav_fixed_obstacles[k];
    int pad=0;
    /* The two blocks the car kept hitting. raised (175,25) to 34, the most that keeps the x=1587 lane beside it. */
    if(box.x_cm==175&&box.y_cm==25)pad=34;
    if(box.x_cm==125&&box.y_cm==85)pad=6;
    return 5*nav_map_info.obstacle_size_cm+pad;
}
void Nav_Init(void)
{
    for(int y=0;y<NAV_ROWS;++y) for(int x=0;x<NAV_COLS;++x) {
        int px=2*NAV_CELL_MM*x+NAV_CELL_MM, py=2*NAV_CELL_MM*y+NAV_CELL_MM;
        int r=2*NAV_CLEARANCE_MM;
        int w=20*nav_map_info.width_cm,h=20*nav_map_info.height_cm;
        uint8_t b=(px<=r || px>=w-r || py<=r || py>=h-r)?GRID_CENTER:0;
        if((b&GRID_CENTER) || px+2*NAV_CELL_MM>=w-r) b|=GRID_EAST;
        if((b&GRID_CENTER) || py+2*NAV_CELL_MM>=h-r) b|=GRID_NORTH;
        b |= Grid_RectMaskRadius(x,y,20*nav_map_info.forbidden_x0,20*nav_map_info.forbidden_y0,
                     20*nav_map_info.forbidden_x1,20*nav_map_info.forbidden_y1,0);
        for(int k=0;k<17;++k) {
            int ox=20*nav_fixed_obstacles[k].x_cm, oy=20*nav_fixed_obstacles[k].y_cm;
            int half=2*PlanningHalfMm(k);
            b |= Grid_RectMask(x,y,ox-half,oy-half,ox+half,oy+half);
        }
        {
            /* Proximity of the cell centre to the walls, the forbidden block and the 17 foam blocks. */
            float cx=(x+.5f)*NAV_CELL_MM,cy=(y+.5f)*NAV_CELL_MM;
            float wmm=10.0f*nav_map_info.width_cm,hmm=10.0f*nav_map_info.height_cm;
            float edge=NavMinF(NavMinF(cx,wmm-cx),NavMinF(cy,hmm-cy));
            float d2=edge>0?edge*edge:0;
            d2=NavMinF(d2,PointRectSquared(cx,cy,10.0f*nav_map_info.forbidden_x0,10.0f*nav_map_info.forbidden_y0,
                                         10.0f*nav_map_info.forbidden_x1,10.0f*nav_map_info.forbidden_y1));
            for(int k=0;k<17;++k){
                float ox=10.0f*nav_fixed_obstacles[k].x_cm,oy=10.0f*nav_fixed_obstacles[k].y_cm;
                float half=PlanningHalfMm(k);
                d2=NavMinF(d2,PointRectSquared(cx,cy,ox-half,oy-half,ox+half,oy+half));
            }
            b|=(uint8_t)(ProxLevel(d2)<<PROX_SHIFT);
        }
        fixed[Index(x,y)]=b;
    }
    Nav_ClearDynamic();
}
uint8_t Nav_SetDynamic(uint8_t x,uint8_t y,uint8_t occupied)
{
    if(x>=NAV_COLS || y>=NAV_ROWS) return 0;
    unsigned i=(unsigned)Index(x,y);uint8_t value=(uint8_t)(occupied?DYNAMIC:0);
    if(IS_DYNAMIC(i)!=value){if(value)++dynamic_count;else --dynamic_count;++route_epoch;}
    if(value){
        if(x<dyn_x0)dyn_x0=x;
        if(x>dyn_x1)dyn_x1=x;
        if(y<dyn_y0)dyn_y0=y;
        if(y>dyn_y1)dyn_y1=y;
    }
    fixed[i]=(uint8_t)((fixed[i]&~DYNAMIC)|value);dirty=1;return 1;
}
/* Level of a squared centre-to-surface distance (mm^2); 0 beyond NAV_PROX_FAR_MM. */
static uint8_t ProxLevel(float d2)
{
    if(d2<(float)NAV_PROX_NEAR_MM*NAV_PROX_NEAR_MM)return 3;
    if(d2<(float)NAV_PROX_MID_MM*NAV_PROX_MID_MM)return 2;
    if(d2<(float)NAV_PROX_FAR_MM*NAV_PROX_FAR_MM)return 1;
    return 0;
}
/* What one occupied cell (x,y) adds to the cell (xx,yy). */
static uint8_t RectEffect(int x,int y,int xx,int yy)
{
    /* A cell centre farther than NAV_PROX_FAR_MM from the occupied cell gets neither a mask bit (those need under 78 mm plus one cell) nor a proximity level: skip it before the costly mask. */
    float d2=PointRectSquared((xx+.5f)*NAV_CELL_MM,(yy+.5f)*NAV_CELL_MM,
        (float)NAV_CELL_MM*x,(float)NAV_CELL_MM*y,(float)NAV_CELL_MM*(x+1),(float)NAV_CELL_MM*(y+1));
    if(d2>=(float)NAV_PROX_FAR_MM*NAV_PROX_FAR_MM) return 0;
    uint8_t e=0;
    /* The mask probes lie up to 25*sqrt(2) = 35.4 mm from the centre and reach 78 mm: 114 mm covers them. */
    if(d2<114.0f*114.0f)
        e=Grid_RectMask(xx,yy,2*NAV_CELL_MM*x,2*NAV_CELL_MM*y,2*NAV_CELL_MM*(x+1),2*NAV_CELL_MM*(y+1));
    return (uint8_t)(e|(ProxLevel(d2)<<PROX_SHIFT));
}
/* A cell k steps away has its centre (k-1)*CELL+CELL/2 from the occupied cell. */
#define EFFECT_REACH ((2*NAV_PROX_FAR_MM-NAV_CELL_MM+2*NAV_CELL_MM-1)/(2*NAV_CELL_MM))
#define EFFECT_SIDE (2*EFFECT_REACH+1)
/* The effect only depends on the offset between the two cells (every value above is an exact small number). */
static uint8_t effect_table[EFFECT_SIDE*EFFECT_SIDE],effect_ready;
static void Refresh(void)
{
    if(!dirty) return;
    memcpy(blocked,fixed,sizeof blocked);
    if(!effect_ready){
        for(int oy=-EFFECT_REACH;oy<=EFFECT_REACH;++oy) for(int ox=-EFFECT_REACH;ox<=EFFECT_REACH;++ox)
            effect_table[(oy+EFFECT_REACH)*EFFECT_SIDE+ox+EFFECT_REACH]=
                RectEffect(EFFECT_REACH,EFFECT_REACH,EFFECT_REACH+ox,EFFECT_REACH+oy);
        effect_ready=1;
    }
    /* Only cells inside the dynamic bounding box can be occupied. */
    for(int y=dyn_y0;y<=dyn_y1;++y) for(int x=dyn_x0;x<=dyn_x1;++x) {
        if(!IS_DYNAMIC(Index(x,y))) continue;
        int y0=y-EFFECT_REACH<0?0:y-EFFECT_REACH,y1=y+EFFECT_REACH>=NAV_ROWS?NAV_ROWS-1:y+EFFECT_REACH;
        int x0=x-EFFECT_REACH<0?0:x-EFFECT_REACH,x1=x+EFFECT_REACH>=NAV_COLS?NAV_COLS-1:x+EFFECT_REACH;
        for(int yy=y0;yy<=y1;++yy) for(int xx=x0;xx<=x1;++xx) {
            uint8_t e=effect_table[(yy-y+EFFECT_REACH)*EFFECT_SIDE+xx-x+EFFECT_REACH];
            if(!e) continue;
            uint8_t b=blocked[Index(xx,yy)];
            if((e&PROX_MASK)>(b&PROX_MASK)) b=(uint8_t)((b&~PROX_MASK)|(e&PROX_MASK));
            blocked[Index(xx,yy)]=(uint8_t)(b|(e&~PROX_MASK));
        }
    }
    dirty=0;
}
uint8_t Nav_IsBlocked(int x,int y)
{
    if(x<0||x>=NAV_COLS||y<0||y>=NAV_ROWS) return 1;
    Refresh(); return (blocked[Index(x,y)]&GRID_CENTER)!=0;
}
/* The search only calls this with a free source on the refreshed map. */
static inline uint8_t CanStepOnMap(int x,int y,int nx,int ny)
{
    if((unsigned)nx>=NAV_COLS||(unsigned)ny>=NAV_ROWS||(blocked[Index(nx,ny)]&GRID_CENTER))return 0;
    if(nx!=x && ny!=y){
        if(ny>y)return !(blocked[Index(x,y)]&(nx>x?GRID_NORTH_EAST:GRID_NORTH_WEST));
        return !(blocked[Index(nx,ny)]&(x>nx?GRID_NORTH_EAST:GRID_NORTH_WEST));
    }
    if(nx>x) return !(blocked[Index(x,y)]&GRID_EAST);
    if(nx<x) return !(blocked[Index(nx,ny)]&GRID_EAST);
    if(ny>y) return !(blocked[Index(x,y)]&GRID_NORTH);
    return !(blocked[Index(nx,ny)]&GRID_NORTH);
}
uint8_t Nav_CanStep(int x,int y,int nx,int ny)
{
    if((unsigned)x>=NAV_COLS||(unsigned)y>=NAV_ROWS||(unsigned)nx>=NAV_COLS||
       (unsigned)ny>=NAV_ROWS||(nx==x&&ny==y)||abs(nx-x)>1||abs(ny-y)>1)return 0;
    Refresh();
    return !(blocked[Index(x,y)]&GRID_CENTER)&&CanStepOnMap(x,y,nx,ny);
}
NavSmoothWorkspace *Nav_SmoothWorkspace(void){return &workspace.smooth;}
uint8_t Nav_ReachableEndpoint(NavCell start,NavCell *end,uint8_t *reaches_goal){
    if(!end||!reaches_goal||Nav_IsBlocked(start.x,start.y))return 0;
    ++route_epoch;
    memset(visited,0,sizeof visited);
    uint16_t *queue=workspace.search.order;
    unsigned head=0,tail=0;
    int first=Index(start.x,start.y);
    queue[tail++]=(uint16_t)first;MARK(first);
    float best=INFINITY;
    *reaches_goal=0;
    while(head<tail){
        int cell=queue[head++],x=cell%NAV_COLS,y=cell/NAV_COLS;
        float cx=(x+.5f)*NAV_CELL_MM,cy=(y+.5f)*NAV_CELL_MM;
        float dx=cx-NAV_GOAL_X_MM,dy=cy-NAV_GOAL_Y_MM,d=dx*dx+dy*dy;
        if(!*reaches_goal||d<best){
            uint8_t exit=Nav_SegmentClear(cx,cy,cx,NAV_GOAL_Y_MM,NAV_CLEARANCE_MM);
            if((exit&&!*reaches_goal)||(exit==*reaches_goal&&d<best)){
                best=d;*end=(NavCell){(uint8_t)x,(uint8_t)y};*reaches_goal=exit;
            }
        }
        for(int yy=y-1;yy<=y+1;++yy)for(int xx=x-1;xx<=x+1;++xx){
            if(xx<0||xx>=NAV_COLS||yy<0||yy>=NAV_ROWS)continue;
            int next=Index(xx,yy);
            if(SEEN(next)||!Nav_CanStep(x,y,xx,yy))continue;
            MARK(next);queue[tail++]=(uint16_t)next;
        }
    }
    return *reaches_goal||end->x!=start.x||end->y!=start.y;
}
uint16_t *Nav_CurveDistances(void){return cost;}
uint16_t *Nav_CurveSpeeds(void){return cost+NAV_CURVE_CAPACITY;}
uint32_t Nav_RouteEpoch(void){return route_epoch;}
void Nav_InvalidateRoute(void){++route_epoch;}
static float PointRectSquared(float x,float y,float x0,float y0,float x1,float y1){
    float dx=NavMaxF(NavMaxF(x0-x,0),x-x1),dy=NavMaxF(NavMaxF(y0-y,0),y-y1);
    return dx*dx+dy*dy;
}
static uint8_t SegmentTouches(float ax,float ay,float bx,float by,float x0,float y0,float x1,float y1,float r){
    /* Exact early out: farther than r along one axis cannot touch. */
    if(NavMaxF(ax,bx)<x0-r||NavMinF(ax,bx)>x1+r||NavMaxF(ay,by)<y0-r||NavMinF(ay,by)>y1+r)return 0;
    float vx=bx-ax,vy=by-ay,l2=vx*vx+vy*vy,rr=r*r;
    if(PointRectSquared(ax,ay,x0,y0,x1,y1)<=rr||PointRectSquared(bx,by,x0,y0,x1,y1)<=rr)return 1;
    if(l2<1e-10f)return 0;
    float t0=0,t1=1;
    if(fabsf(vx)>1e-8f){float a=(x0-ax)/vx,b=(x1-ax)/vx;if(a>b){float t=a;a=b;b=t;}t0=NavMaxF(t0,a);t1=NavMinF(t1,b);}
    else if(ax<x0||ax>x1)t1=-1;
    if(fabsf(vy)>1e-8f){float a=(y0-ay)/vy,b=(y1-ay)/vy;if(a>b){float t=a;a=b;b=t;}t0=NavMaxF(t0,a);t1=NavMinF(t1,b);}
    else if(ay<y0||ay>y1)t1=-1;
    if(t0<=t1)return 1;
    for(unsigned i=0;i<4;++i){
        float dx=(i&1?x1:x0)-ax,dy=(i&2?y1:y0)-ay,t=(dx*vx+dy*vy)/l2;
        t=NavMaxF(0,NavMinF(1,t));dx-=t*vx;dy-=t*vy;
        if(dx*dx+dy*dy<=rr)return 1;
    }
    return 0;
}
/* The printed solids in mm: rectangle 0 is the forbidden middle of the U (checked first, it ends most searches), 1-17 the foam blocks. */
#define SOLID_RECTS 18U
#define NEAR_SOLID_R 110.0f /* largest radius served from the window */
#define NEAR_SOLID_PAD 40.0f
static float near_x0,near_y0,near_x1,near_y1;
static uint32_t near_set;
static uint8_t near_valid;
static void SolidRect(unsigned i,float *x0,float *y0,float *x1,float *y1){
    if(i==0){
        *x0=nav_map_info.forbidden_x0*10;*y0=nav_map_info.forbidden_y0*10;
        *x1=nav_map_info.forbidden_x1*10;*y1=nav_map_info.forbidden_y1*10;
        return;
    }
    float half=PlanningHalfMm(i-1);
    float x=nav_fixed_obstacles[i-1].x_cm*10.0f,y=nav_fixed_obstacles[i-1].y_cm*10.0f;
    *x0=x-half;*y0=y-half;*x1=x+half;*y1=y+half;
}
/* The forbidden region constrains the centreline. */
uint8_t Nav_ForbiddenSegmentClear(float ax,float ay,float bx,float by,float radius){
    if(!isfinite(ax)||!isfinite(ay)||!isfinite(bx)||!isfinite(by)||!isfinite(radius)||radius<0)return 0;
    return !SegmentTouches(ax,ay,bx,by,10.0f*nav_map_info.forbidden_x0,10.0f*nav_map_info.forbidden_y0,
                           10.0f*nav_map_info.forbidden_x1,10.0f*nav_map_info.forbidden_y1,radius);
}
static uint8_t exit_slack;
void Nav_SetExitSlack(uint8_t on){exit_slack=on?1:0;}
uint8_t Nav_ExitSlack(void){return exit_slack;}
uint8_t Nav_SegmentClearFixed(float ax,float ay,float bx,float by,float r){
    if(!isfinite(ax)||!isfinite(ay)||!isfinite(bx)||!isfinite(by)||!isfinite(r)||r<0)return 0;
    float width=nav_map_info.width_cm*10.0f,height=nav_map_info.height_cm*10.0f;
    if(NavMinF(ax,bx)<=r||NavMaxF(ax,bx)>=width-r||NavMaxF(ay,by)>=height-r)return 0;
    if(NavMinF(ay,by)<=r){
        if(r>=NAV_PORTAL_HALF_MM)return 0;
        /* Clip to the part near the bottom. */
        float a=ax,b=bx;
        if(ay>r)a=ax+(bx-ax)*(ay-r)/(ay-by);
        if(by>r)b=bx+(ax-bx)*(by-r)/(by-ay);
        uint8_t start=NavMinF(a,b)>=NAV_START_OPEN_X0_MM+r&&NavMaxF(a,b)<=NAV_START_OPEN_X1_MM-r&&NavMinF(ay,by)>=NAV_TERMINAL_Y_MM-5;
        uint8_t goal=NavMinF(a,b)>=NAV_EXIT_OPEN_X0_MM+r-(exit_slack?NAV_EXIT_DEFAULT_SLACK_MM:0)&&NavMaxF(a,b)<=NAV_EXIT_OPEN_X1_MM-r&&NavMinF(ay,by)>=NAV_GOAL_Y_MM-5;
        if(!start&&!goal)return 0;
    }
    if(!Nav_ForbiddenSegmentClear(ax,ay,bx,by,0))return 0;
    /* The same axis-aligned early out SegmentTouches starts with, on bounds computed once. */
    float sx0=NavMinF(ax,bx),sx1=NavMaxF(ax,bx),sy0=NavMinF(ay,by),sy1=NavMaxF(ay,by);
    if(r>NEAR_SOLID_R||sx1-sx0>NEAR_SOLID_PAD||sy1-sy0>NEAR_SOLID_PAD){ /* long segment: scan them all */
        for(unsigned i=1;i<SOLID_RECTS;++i){
            float x0,y0,x1,y1;SolidRect(i,&x0,&y0,&x1,&y1);
            if(sx1<x0-r||sx0>x1+r||sy1<y0-r||sy0>y1+r)continue;
            if(SegmentTouches(ax,ay,bx,by,x0,y0,x1,y1,r))return 0;
        }
        return 1;
    }
    /* Consecutive tests (the samples of one curve) lie close together. */
    if(!near_valid||sx0<near_x0||sx1>near_x1||sy0<near_y0||sy1>near_y1){
        near_x0=sx0-NEAR_SOLID_PAD;near_x1=sx1+NEAR_SOLID_PAD;near_y0=sy0-NEAR_SOLID_PAD;near_y1=sy1+NEAR_SOLID_PAD;
        near_set=0;
        for(unsigned i=1;i<SOLID_RECTS;++i){
            float x0,y0,x1,y1;SolidRect(i,&x0,&y0,&x1,&y1);
            if(!(near_x1<x0-NEAR_SOLID_R||near_x0>x1+NEAR_SOLID_R||near_y1<y0-NEAR_SOLID_R||near_y0>y1+NEAR_SOLID_R))near_set|=1UL<<i;
        }
        near_valid=1;
    }
    for(uint32_t set=near_set;set;set&=set-1){
        unsigned i=(unsigned)__builtin_ctzl(set);
        float x0,y0,x1,y1;SolidRect(i,&x0,&y0,&x1,&y1);
        if(sx1<x0-r||sx0>x1+r||sy1<y0-r||sy0>y1+r)continue;
        if(SegmentTouches(ax,ay,bx,by,x0,y0,x1,y1,r))return 0;
    }
    return 1;
}
/* (int)floorf(q) without the library call (software on the MCU); same value for any q that fits an int. */
static inline int FloorInt(float q){int i=(int)q;return i-(q<(float)i);}
uint8_t Nav_SegmentClear(float ax,float ay,float bx,float by,float r){
    if(!Nav_SegmentClearFixed(ax,ay,bx,by,r))return 0;
    if(dynamic_count){
        /* Only cells inside the swept bounding box can be touched. */
        int x0=FloorInt((NavMinF(ax,bx)-r)/NAV_CELL_MM)-1,x1=FloorInt((NavMaxF(ax,bx)+r)/NAV_CELL_MM)+1;
        int y0=FloorInt((NavMinF(ay,by)-r)/NAV_CELL_MM)-1,y1=FloorInt((NavMaxF(ay,by)+r)/NAV_CELL_MM)+1;
        if(x0<dyn_x0)x0=dyn_x0;
        if(y0<dyn_y0)y0=dyn_y0;
        if(x1>dyn_x1)x1=dyn_x1;
        if(y1>dyn_y1)y1=dyn_y1;
        for(int y=y0;y<=y1;++y)for(int x=x0;x<=x1;++x)
            if(IS_DYNAMIC(Index(x,y))&&SegmentTouches(ax,ay,bx,by,x*NAV_CELL_MM,y*NAV_CELL_MM,
                (x+1)*NAV_CELL_MM,(y+1)*NAV_CELL_MM,r))return 0;
    }
    return 1;
}
uint8_t Nav_NearDynamic(float x,float y,float r){
    if(!dynamic_count)return 0;
    int reach=(int)ceilf(r/NAV_CELL_MM)+1;
    int cx=(int)floorf(x/NAV_CELL_MM),cy=(int)floorf(y/NAV_CELL_MM);
    for(int yy=cy-reach;yy<=cy+reach;++yy)for(int xx=cx-reach;xx<=cx+reach;++xx)
        if(xx>=0&&yy>=0&&xx<NAV_COLS&&yy<NAV_ROWS&&IS_DYNAMIC(Index(xx,yy))&&
           SegmentTouches(x,y,x,y,xx*NAV_CELL_MM,yy*NAV_CELL_MM,(xx+1)*NAV_CELL_MM,(yy+1)*NAV_CELL_MM,r))return 1;
    return 0;
}
uint8_t Nav_NearFixed(float x,float y,float r){
    float half=nav_map_info.obstacle_size_cm*5.0f;
    for(unsigned i=0;i<17;++i){
        float ox=nav_fixed_obstacles[i].x_cm*10.0f,oy=nav_fixed_obstacles[i].y_cm*10.0f;
        /* The two blocks on the upper edge of squares 4-5. */
        float margin=(i==12||i==13)&&r<NAV_FIXED_EDGE_MARGIN_MM?NAV_FIXED_EDGE_MARGIN_MM:r;
        if(SegmentTouches(x,y,x,y,ox-half,oy-half,ox+half,oy+half,margin))return 1;
    }
    return 0;
}
/* Step cost between two neighbouring cells: 10 or 14 plus the mean proximity penalty. */
static unsigned StepCost(unsigned k,int a,int b){
    unsigned pa=prox_penalty[(blocked[a]&PROX_MASK)>>PROX_SHIFT],pb=prox_penalty[(blocked[b]&PROX_MASK)>>PROX_SHIFT];
    return (k<4?10U:14U)+((pa+pb+1U)>>1);
}
uint8_t Nav_ProximityPenalty(int x,int y){
    if(x<0||x>=NAV_COLS||y<0||y>=NAV_ROWS)return 0;
    Refresh();return prox_penalty[(blocked[Index(x,y)]&PROX_MASK)>>PROX_SHIFT];
}
static const int plan_dx[8]={1,0,-1,0,1,-1,-1,1};
static const int plan_dy[8]={0,1,0,-1,1,1,-1,-1};
static unsigned Axis(unsigned direction){
    return direction<4?(direction&1U):((direction==4||direction==6)?2U:3U);
}
static uint8_t CostAfter(uint16_t a,uint16_t b){
    return cost[a]!=cost[b]?cost[a]>cost[b]:a>b;
}
static void SiftOrder(unsigned root,unsigned n){
    uint16_t *order=workspace.search.order;
    while(root*2+1<n){
        unsigned child=root*2+1;
        if(child+1<n&&CostAfter(order[child+1],order[child]))++child;
        if(!CostAfter(order[child],order[root]))break;
        uint16_t value=order[root];order[root]=order[child];order[child]=value;root=child;
    }
}
static void SortOrder(unsigned n){
    /* Runtime replans run under RemoteControl_Task on a 64 KB MCU. */
    for(unsigned i=n/2;i>0;--i)SiftOrder(i-1,n);
    for(unsigned end=n;end>1;){
        --end;uint16_t value=workspace.search.order[0];
        workspace.search.order[0]=workspace.search.order[end];workspace.search.order[end]=value;
        SiftOrder(0,end);
    }
}
/* UINT8_MAX means the secondary metric is unrepresentable. */
static int NextOnShortest(int cell,unsigned previous_axis,unsigned *direction){
    int chosen=-1;unsigned best=UINT_MAX;
    int x=cell%NAV_COLS,y=cell/NAV_COLS;
    for(unsigned k=0;k<8;++k){
        int nx=x+plan_dx[k],ny=y+plan_dy[k];
        if(!CanStepOnMap(x,y,nx,ny))continue;
        int next=Index(nx,ny);unsigned step=StepCost(k,cell,next);
        if(cost[next]==UINT16_MAX||cost[cell]!=cost[next]+step)continue;
        unsigned axis=Axis(k),turns=workspace.refine.turns[next][axis];
        if(previous_axis<4&&previous_axis!=axis)++turns;
        if(chosen<0||turns<best||(turns==best&&next<chosen)){
            best=turns;chosen=next;*direction=k;
        }
    }
    return chosen;
}
/* Exit cells: the exit row inside the open part of the finish line, with a swept-clear straight drop to the goal line. */
uint8_t Nav_ExitCell(int x,int y){
    float cx=(x+.5f)*NAV_CELL_MM,cy=(y+.5f)*NAV_CELL_MM;
    return y==NAV_EXIT_CELL_Y&&cx>=NAV_EXIT_OPEN_X0_MM&&!Nav_IsBlocked((uint8_t)x,(uint8_t)y)&&
           Nav_SegmentClear(cx,cy,cx,NAV_GOAL_Y_MM,NAV_CLEARANCE_MM);
}
/* Reverse A* from one goal cell, or (exits) from every exit cell at once. */
static NavResult PlanSeeds(NavCell start, NavCell goal, uint8_t exits, NavCell *path,
                           uint16_t capacity, uint16_t *length)
{
    ++route_epoch;
    if(length)*length=0;
    if(!length||!path||start.x>=NAV_COLS||start.y>=NAV_ROWS||
       (!exits&&(goal.x>=NAV_COLS||goal.y>=NAV_ROWS)))return NAV_INVALID;
    if(Nav_IsBlocked(start.x,start.y)||(!exits&&Nav_IsBlocked(goal.x,goal.y)))return NAV_BLOCKED;
    memset(visited,0,sizeof visited);
    for(int i=0;i<NAV_CELLS;++i)cost[i]=open_position[i]=UINT16_MAX;
    int last=Index(start.x,start.y);
    search_goal=start;open_count=0;
    if(exits){
        for(int x=0;x<NAV_COLS;++x)if(Nav_ExitCell(x,NAV_EXIT_CELL_Y)){
            int seed=Index(x,NAV_EXIT_CELL_Y);cost[seed]=0;OpenImprove((uint16_t)seed);
        }
        if(!open_count)return NAV_NO_PATH;
    }else{int seed=Index(goal.x,goal.y);cost[seed]=0;OpenImprove((uint16_t)seed);}
    unsigned shortest=UINT_MAX,ordered=0;
    /* Reverse A*: finish the equal-f frontier after reaching start. */
    while(open_count){
        int best=OpenPop();
        if(Score((uint16_t)best)>shortest)break;
        MARK(best);
        if(best==last)shortest=cost[best];
        int x=best%NAV_COLS,y=best/NAV_COLS;
        for(unsigned k=0;k<8;++k){
            int nx=x+plan_dx[k],ny=y+plan_dy[k];
            if(!CanStepOnMap(x,y,nx,ny))continue;
            int next=Index(nx,ny);
            if(SEEN(next))continue; /* closed: its cost is final */
            unsigned step=StepCost(k,best,next);
            if(cost[best]+step<cost[next]){
                cost[next]=(uint16_t)(cost[best]+step);OpenImprove((uint16_t)next);
            }
        }
    }
    if(shortest==UINT_MAX)return NAV_NO_PATH;
    /* Only descendants of the actual start along optimal edges can affect its turn count. */
    memset(visited,0,sizeof visited);
    MARK(last);workspace.search.order[ordered++]=(uint16_t)last;
    for(unsigned i=0;i<ordered;++i){
        int cell=workspace.search.order[i],x=cell%NAV_COLS,y=cell/NAV_COLS;
        for(unsigned k=0;k<8;++k){
            int nx=x+plan_dx[k],ny=y+plan_dy[k];
            if(!CanStepOnMap(x,y,nx,ny))continue;
            int next=Index(nx,ny);
            if(SEEN(next)||cost[cell]!=cost[next]+StepCost(k,cell,next))continue;
            MARK(next);workspace.search.order[ordered++]=(uint16_t)next;
        }
    }
    SortOrder(ordered);
    /* order has the same offset in both union views. */
    memset(workspace.refine.turns,UINT8_MAX,sizeof workspace.refine.turns);
    for(unsigned i=0;i<ordered;++i){
        int cell=workspace.refine.order[i];
        if(cost[cell]==0){for(unsigned axis=0;axis<4;++axis)workspace.refine.turns[cell][axis]=0;continue;}
        int x=cell%NAV_COLS,y=cell/NAV_COLS;
        for(unsigned k=0;k<8;++k){
            int nx=x+plan_dx[k],ny=y+plan_dy[k];
            if(!CanStepOnMap(x,y,nx,ny))continue;
            int next=Index(nx,ny);unsigned step=StepCost(k,cell,next),axis=Axis(k);
            if(cost[next]==UINT16_MAX||cost[cell]!=cost[next]+step)continue;
            for(unsigned before=0;before<4;++before){
                unsigned turns=workspace.refine.turns[next][axis]+(before!=axis);
                if(turns<workspace.refine.turns[cell][before])
                    workspace.refine.turns[cell][before]=(uint8_t)turns;
            }
        }
    }
    unsigned n=1,axis=4,direction=0;int cursor=last;
    workspace.refine.order[0]=(uint16_t)cursor;
    while(cost[cursor]!=0&&n<NAV_CELLS){
        cursor=NextOnShortest(cursor,axis,&direction);
        if(cursor<0)return NAV_NO_PATH;
        axis=Axis(direction);workspace.refine.order[n++]=(uint16_t)cursor;
    }
    if(cost[cursor]!=0)return NAV_NO_PATH;
    *length=(uint16_t)n;
    if(n>capacity)return NAV_CAPACITY; /* Do not overwrite caller's old path. */
    for(unsigned i=0;i<n;++i){
        cursor=workspace.refine.order[i];
        path[i]=(NavCell){(uint8_t)(cursor%NAV_COLS),(uint8_t)(cursor/NAV_COLS)};
    }
    return NAV_OK;
}
NavResult Nav_Plan(NavCell start, NavCell goal, NavCell *path,
                   uint16_t capacity, uint16_t *length)
{
    return PlanSeeds(start,goal,0,path,capacity,length);
}
NavResult Nav_PlanToExit(NavCell start, NavCell *path, uint16_t capacity, uint16_t *length)
{
    return PlanSeeds(start,start,1,path,capacity,length);
}
