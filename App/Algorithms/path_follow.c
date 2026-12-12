/* Pure main-loop arithmetic, no data shared with interrupts. */
#pragma GCC optimize("O2","no-strict-aliasing","fp-contract=off")
#include "path_follow.h"
#include "robot_geometry.h"
#include "obstacle_geometry.h"
#include <math.h>
#include <stddef.h>
#include <string.h>
static const NavCell *cached_path;
static uint32_t cached_epoch,cached_hash;
static unsigned cached_raw_count;
static uint8_t cached_terminals;
static uint8_t survey_route; /* terminal route follows nav_survey_guides */
static NavXY detour_start,detour_rejoin;
static uint8_t detour_lane; /* rejoin is the lane entry, then straight to the finish */
static uint16_t curve_count;
static uint8_t route_slack; /* the prepared curve was checked with the default finish slack */
/* Detours first request extra fixed-map clearance, then baseline clearance. */
enum {CURVE_STANDARD,CURVE_DETOUR,CURVE_WIDE_DETOUR};
static float curve_length,minimum_radius;
static uint32_t curve_setting=(uint32_t)PATH_CURVE_MAX_MM_S; /* fixed mm/s, or PATH_CURVE_AUTO */
static float straight_accel=PATH_STRAIGHT_ACCEL_MM_S2,brake_rate=PATH_BRAKE_MM_S2;
static uint8_t fast_zone;
static uint8_t gap_speed;
static float gap_cruise=PATH_GAP_SPEED_MM_S;
/* Full-speed mode: the acceleration setting is at its maximum. */
static uint8_t FullSpeed(void){return straight_accel>=(float)PATH_LIMIT_ACCEL_MAX;}
static uint8_t CruiseCorners(void){return curve_setting==PATH_LIMIT_CURVE_MAX;}
static float ProfileResponse(void){return FullSpeed()?PATH_PROFILE_RESPONSE_S:PATH_BRAKE_RESPONSE_S;}
static float YawScale(void){return curve_setting>PATH_CURVE_AUTO?curve_setting/PATH_CURVE_YAW_REFERENCE_MM_S:1.0f;}
static float Clamp(float v,float lo,float hi){return NavMaxF(lo,NavMinF(hi,v));}
static NavXY CellPoint(NavCell p){return (NavXY){(p.x+.5f)*NAV_CELL_MM,(p.y+.5f)*NAV_CELL_MM};}
static float Distance(NavXY a,NavXY b){return hypotf(b.x_mm-a.x_mm,b.y_mm-a.y_mm);}
/* Used only while building a checked direct detour. */
static const RangeObstacle *precise_obstacles;
static unsigned precise_count;
static uint8_t Clear(NavXY a,NavXY b,float radius){
 if(!precise_obstacles)return Nav_SegmentClear(a.x_mm,a.y_mm,b.x_mm,b.y_mm,radius);
 if(!Nav_SegmentClearFixed(a.x_mm,a.y_mm,b.x_mm,b.y_mm,radius))return 0;
 float dx=b.x_mm-a.x_mm,dy=b.y_mm-a.y_mm,d2=dx*dx+dy*dy;
 for(unsigned i=0;i<precise_count;++i){
  const RangeObstacle *h=&precise_obstacles[i];
  float t=d2>0?Clamp(((h->x_mm-a.x_mm)*dx+(h->y_mm-a.y_mm)*dy)/d2,0,1):0;
  float r=radius+fmaxf(h->radius_mm,OBSTACLE_MODEL_RADIUS_MM);
  if(hypotf(a.x_mm+t*dx-h->x_mm,a.y_mm+t*dy-h->y_mm)<=r)return 0;
 }
 return 1;
}
static uint8_t Append(NavXY p,float heading,float curvature,uint16_t source){
 NavSmoothWorkspace *m=Nav_SmoothWorkspace();
 if(curve_count>=NAV_CURVE_CAPACITY)return 0;
 if(curve_count){
  NavCurvePoint *last=&m->points[curve_count-1];
  float d=hypotf(p.x_mm-last->x_mm,p.y_mm-last->y_mm);
  if(d<1e-5f&&fabsf(remainderf(heading-last->heading_rad,2*ROBOT_PI))<1e-5f&&fabsf(curvature-last->curvature)<1e-6f)return 1;
  curve_length+=d;
 }
 if(curve_length>6553.0f)return 0;
 m->points[curve_count]=(NavCurvePoint){p.x_mm,p.y_mm,heading,curvature,source};
 Nav_CurveDistances()[curve_count]=(uint16_t)lroundf(curve_length*10);
 ++curve_count;return 1;
}
static uint8_t Line(NavXY a,NavXY b,uint16_t sa,uint16_t sb){
 if(!Clear(a,b,NAV_CLEARANCE_MM))return 0;
 float length=Distance(a,b);if(length<1e-5f)return 1;
 float heading=atan2f(b.y_mm-a.y_mm,b.x_mm-a.x_mm);
 unsigned steps=(unsigned)NavMaxF(1,ceilf(length/4-.001f));
 for(unsigned i=0;i<=steps;++i){
  float t=(float)i/steps;
  NavXY p={a.x_mm+(b.x_mm-a.x_mm)*t,a.y_mm+(b.y_mm-a.y_mm)*t};
  if(!Append(p,heading,0,(uint16_t)lroundf(sa+(sb-sa)*t)))return 0;
 }
 return 1;
}
static uint8_t Bezier(NavXY a,NavXY c,NavXY b,uint16_t source,uint8_t emit,uint8_t detour){
 float dx=b.x_mm-2*c.x_mm+a.x_mm,dy=b.y_mm-2*c.y_mm+a.y_mm;
 float ux=c.x_mm-a.x_mm,uy=c.y_mm-a.y_mm,dd=dx*dx+dy*dy;
 float tmin=dd>1e-8f?Clamp(-(ux*dx+uy*dy)/dd,0,1):0;
 float vx=2*(ux+dx*tmin),vy=2*(uy+dy*tmin),speed=hypotf(vx,vy);
 if(speed<.001f)return 0;
 float max_k=fabsf(vx*2*dy-vy*2*dx)/(speed*speed*speed);
 /* Radius >=60 mm keeps both wheels forward (track half-width 42.5 mm). */
 if(max_k>1.0f/60.0f)return 0;
 unsigned steps=(unsigned)NavMaxF(8,ceilf((Distance(a,c)+Distance(c,b))/4-.001f));
 /* For a quadratic, curve/chord error on each uniform interval is bounded by |B-2C+A|/(4*n*n). */
 float bend=hypotf(dx,dy);
 float allowance=bend/(4*steps*steps)+.005f;
 /* Every point of the quadratic lies within bend/4 of its full chord. */
 float margin=bend*.25f+allowance+.005f;
 uint8_t wide=detour==CURVE_WIDE_DETOUR&&max_k>1e-6f;
 float sweep=(wide?PATH_DETOUR_TURN_CLEARANCE_MM:NAV_CLEARANCE_MM)+margin;
 /* Emit is called only after CornerTrim validated these exact points and trim, in this same Emit call. */
 uint8_t clear=emit||(NavMinF(a.y_mm,b.y_mm)>sweep&&Clear(a,b,sweep)&&
                      Nav_ForbiddenSegmentClear(a.x_mm,a.y_mm,b.x_mm,b.y_mm,margin));
 if(clear&&!emit)return 1;
 NavXY previous=a;
 for(unsigned i=0;i<=steps;++i){
  float t=(float)i/steps;
  NavXY p={a.x_mm+2*ux*t+dx*t*t,a.y_mm+2*uy*t+dy*t*t};
  if(i&&!clear&&(!Clear(previous,p,NAV_CLEARANCE_MM+allowance)||
     !Nav_ForbiddenSegmentClear(previous.x_mm,previous.y_mm,p.x_mm,p.y_mm,allowance)))return 0;
  if(i&&!clear&&wide&&
     !Nav_SegmentClearFixed(previous.x_mm,previous.y_mm,p.x_mm,p.y_mm,PATH_DETOUR_TURN_CLEARANCE_MM+allowance))return 0;
  if(emit){ /* heading and curvature only feed the emitted samples */
   vx=2*(ux+dx*t);vy=2*(uy+dy*t);speed=hypotf(vx,vy);
   float k=(vx*2*dy-vy*2*dx)/(speed*speed*speed);
   if(!Append(p,atan2f(vy,vx),k,source))return 0;
  }
  previous=p;
 }
 if(emit&&max_k>1e-6f)minimum_radius=NavMinF(minimum_radius,1/max_k);
 return 1;
}
static float RoomFactor(float value,float narrow,float wide,float least){
 return least+(1-least)*Clamp((value-narrow)/(wide-narrow),0,1);
}
/* Speed the room around p allows, before the floor for straight pieces. */
static float RoomSpeed(NavCurvePoint p){
 float x=p.x_mm,y=p.y_mm,half=nav_map_info.obstacle_size_cm*5.0f;
 float gap=PATH_GAP_WIDE_MM;
 for(unsigned i=0;i<=17;++i){ /* 17: the forbidden region */
  float x0,y0,x1,y1;
  if(i<17){
   x0=nav_fixed_obstacles[i].x_cm*10.0f-half;y0=nav_fixed_obstacles[i].y_cm*10.0f-half;
   x1=x0+2*half;y1=y0+2*half;
  }else{
   x0=nav_map_info.forbidden_x0*10.0f;y0=nav_map_info.forbidden_y0*10.0f;
   x1=nav_map_info.forbidden_x1*10.0f;y1=nav_map_info.forbidden_y1*10.0f;
  }
  float dx=NavMaxF(NavMaxF(x0-x,0),x-x1),dy=NavMaxF(NavMaxF(y0-y,0),y-y1);
  if(dx<gap&&dy<gap)gap=NavMinF(gap,hypotf(dx,dy));
 }
 /* Observed surfaces, to the nearest step between narrow and wide. */
 if(Nav_NearDynamic(x,y,PATH_GAP_WIDE_MM))
  for(float r=PATH_GAP_NARROW_MM;r<gap;r+=13.0f)
   if(Nav_NearDynamic(x,y,r)){gap=r;break;}
 float edge=NavMinF(NavMinF(x,nav_map_info.width_cm*10.0f-x),nav_map_info.height_cm*10.0f-y);
 return gap_cruise*NavMinF(
  RoomFactor(gap,PATH_GAP_NARROW_MM,PATH_GAP_WIDE_MM,PATH_GAP_NARROW_FACTOR),
  RoomFactor(edge,PATH_EDGE_NARROW_MM,PATH_EDGE_WIDE_MM,PATH_EDGE_NARROW_FACTOR));
}
/* Reserve yaw authority for feedback and brake before a tighter curve, rather than discovering its lower speed at the curve entry. */
static void SpeedProfile(void){
 const NavCurvePoint *q=Nav_SmoothWorkspace()->points;
 uint16_t *arc=Nav_CurveDistances(),*speed=Nav_CurveSpeeds();
 /* The room is looked up every PATH_GAP_SAMPLE points (at most 8 mm apart, to keep replanning short). */
 float room=0,next_room=0;
 for(unsigned i=0;i<curve_count;++i){
  if(gap_speed&&i%PATH_GAP_SAMPLE==0){
   unsigned ahead=i+PATH_GAP_SAMPLE<curve_count?i+PATH_GAP_SAMPLE:curve_count-1;
   room=i?next_room:RoomSpeed(q[0]);next_room=RoomSpeed(q[ahead]);
  }
  /* No arbitrary 100 mm/s wheel ceiling. */
  float k=fabsf(q[i].curvature),v=PATH_SPEED_PROFILE_MAX_MM_S;
  if(CruiseCorners()&&i>0){
   /* Anticipate how fast differential wheel speed must change at a bend. */
   float delta=fabsf(q[i].curvature-q[i-1].curvature);
   float span=(arc[i]-arc[i-1])*.1f;
   if(span>0&&delta>1e-6f)v=NavMinF(v,sqrtf(PATH_CRUISE_YAW_SLEW_RAD_S2*span/delta));
  }

  if(k>1e-6f&&!CruiseCorners()){
   float yaw_limit=PATH_CURVE_YAW_RAD_S;
   v=NavMinF(v,yaw_limit*YawScale()/k);
   /* Automatic: yaw and lateral bounds, and never above the 300 mm/s the fixed setting allows (the 220 mm obstacle range is sized for that). */
   if(curve_setting==PATH_CURVE_AUTO){
    v=NavMinF(v,sqrtf(PATH_AUTO_LATERAL_ACCEL_MM_S2/k));
    if(k>PATH_GENTLE_CURVATURE)v=NavMinF(v,(float)PATH_AUTO_CURVE_MAX_MM_S);
   }else if(k>PATH_GENTLE_CURVATURE)v=NavMinF(v,(float)curve_setting);
  }
  if(gap_speed&&q[i].x_mm>=PATH_GAP_X0_MM&&q[i].y_mm>0){
   float limit=i%PATH_GAP_SAMPLE?NavMinF(room,next_room):room;
   if(q[i].x_mm<PATH_PASS_X1_MM&&q[i].y_mm>PATH_PASS_Y0_MM&&q[i].y_mm<PATH_PASS_Y1_MM&&
      !Nav_NearDynamic(q[i].x_mm,q[i].y_mm,PATH_GAP_WIDE_MM))
    limit=NavMaxF(limit,gap_cruise*PATH_PASS_FACTOR);
   if(fabsf(q[i].curvature)<=PATH_GENTLE_CURVATURE)limit=NavMaxF(limit,gap_cruise*(PATH_GAP_STRAIGHT_MM_S/PATH_GAP_SPEED_MM_S));
   v=NavMinF(v,limit);
  }
  if(q[i].x_mm>=PATH_BEND_X0_MM&&q[i].x_mm<=PATH_BEND_X1_MM&&q[i].y_mm>=PATH_BEND_Y0_MM&&q[i].y_mm<=PATH_BEND_Y1_MM)
   v=NavMinF(v,PATH_BEND_MAX_MM_S);
  if(gap_speed&&q[i].x_mm>=PATH_ZONE45_X0_MM)v=NavMinF(v,PATH_ZONE45_MAX_MM_S);
  speed[i]=(uint16_t)floorf(v*10);
 }
 speed[curve_count-1]=0;
 float reserve=brake_rate*ProfileResponse();
 /* Propagate the braking envelope in (v + a*response_time)^2 so the response allowance is applied once over distance, not once per sample. */
 for(unsigned i=curve_count-1;i>0;--i){
  float next=speed[i]/10.0f+reserve,limit=sqrtf(next*next+.2f*brake_rate*(arc[i]-arc[i-1]))-reserve;
  speed[i-1]=(uint16_t)NavMinF(speed[i-1],floorf(limit*10));
 }
}
/* Envelope at arc length s (mm) along the curve, same units as the step.
   The search starts at sample i, which must lie at or before s. */
static float PreviewEnvelope(const uint16_t *speed,const uint16_t *arc,unsigned i,float s){
 while(i+2<curve_count&&arc[i+1]*.1f<=s)++i;
 float span=(arc[i+1]-arc[i])*.1f,t=span>1e-3f?Clamp((s-arc[i]*.1f)/span,0,1):0;
 return (speed[i]+t*(speed[i+1]-speed[i]))/10;
}
/* Use the widest tested fillet that clears the map. */
static float CornerTrim(NavXY a,NavXY c,NavXY b,uint8_t detour){
 float in=Distance(a,c),out=Distance(c,b),trim=NavMinF(detour?120:90,(detour ? .49f : .45f)*NavMinF(in,out));
 for(unsigned attempt=0;attempt<16&&trim>=1;++attempt,trim*=.8f){
  NavXY entry={c.x_mm+(a.x_mm-c.x_mm)*trim/in,c.y_mm+(a.y_mm-c.y_mm)*trim/in};
  NavXY exit={c.x_mm+(b.x_mm-c.x_mm)*trim/out,c.y_mm+(b.y_mm-c.y_mm)*trim/out};
  if(Bezier(entry,c,exit,0,0,detour))return trim;
 }
 return 0;
}
/* Round and sample the prepared guide list. Leaves curve_count=0 on failure. */
static uint8_t Emit(unsigned guides,uint8_t detour){
 NavSmoothWorkspace *m=Nav_SmoothWorkspace();
 route_slack=Nav_ExitSlack();
 curve_count=0;curve_length=0;minimum_radius=1e9f;
 for(unsigned i=1;i+1<guides;++i){
  m->trim[i]=CornerTrim(m->guides[i-1],m->guides[i],m->guides[i+1],detour);
  if(m->trim[i]<1){curve_count=0;return 0;}
 }
 NavXY previous=m->guides[0];uint16_t source=0;
 for(unsigned i=1;i+1<guides;++i){
  NavXY a=m->guides[i-1],c=m->guides[i],b=m->guides[i+1];float in=Distance(a,c),out=Distance(c,b),trim=m->trim[i];
  NavXY entry={c.x_mm+(a.x_mm-c.x_mm)*trim/in,c.y_mm+(a.y_mm-c.y_mm)*trim/in};
  NavXY exit={c.x_mm+(b.x_mm-c.x_mm)*trim/out,c.y_mm+(b.y_mm-c.y_mm)*trim/out};
  if(!Line(previous,entry,source,m->source[i])||!Bezier(entry,c,exit,m->source[i],1,detour)){curve_count=0;return 0;}
  previous=exit;source=m->source[i];
 }
 if(!Line(previous,m->guides[guides-1],source,m->source[guides-1])){curve_count=0;return 0;}
 SpeedProfile();
 return 1;
}
static uint16_t Build(const NavCell *path,unsigned count,uint8_t terminals){
 if(!path||count<2||count>NAV_GUIDE_CAPACITY||terminals>1)return 0;
 if(terminals==1&&((path[0].x!=NAV_START_CELL_X&&path[0].x!=12)||path[0].y!=NAV_START_CELL_Y||path[count-1].x!=NAV_EXIT_CELL_X||path[count-1].y!=NAV_EXIT_CELL_Y))return 0;
 uint32_t hash=2166136261U;
 for(unsigned i=0;i<count;++i){hash=(hash^path[i].x)*16777619U;hash=(hash^path[i].y)*16777619U;}
 if(curve_count&&cached_path==path&&cached_raw_count==count&&cached_hash==hash&&cached_epoch==Nav_RouteEpoch()&&cached_terminals==terminals)return curve_count;
 curve_count=0;
 NavSmoothWorkspace *m=Nav_SmoothWorkspace();unsigned guides=1;
 m->guides[0]=CellPoint(path[0]);m->source[0]=0;m->trim[0]=0;
 if(terminals!=1)for(unsigned i=0;i<count-1;){
  unsigned j=count-1;NavXY a=m->guides[guides-1];
  while(j>i+1&&!Clear(a,CellPoint(path[j]),NAV_CLEARANCE_MM))--j;
  if(!Clear(a,CellPoint(path[j]),NAV_CLEARANCE_MM))return 0;
  m->guides[guides]=CellPoint(path[j]);m->source[guides]=(uint16_t)j;m->trim[guides]=0;
  ++guides;i=j;
 }
 const NavXY *fixed=survey_route?nav_survey_guides:nav_route_guides;
 unsigned fixed_count=survey_route?NAV_SURVEY_GUIDES:NAV_ROUTE_GUIDES;
 if(terminals==1)for(guides=0;guides<fixed_count;++guides){
  m->guides[guides]=fixed[guides];m->trim[guides]=0;
  m->source[guides]=(uint16_t)(guides*(count-1)/(fixed_count-1));
 }
 /* Greedy visibility shortcuts are validated for the full circular body, not merely free endpoint cells. */
 Nav_SetExitSlack(terminals==1&&!survey_route);
 uint8_t ok=Emit(guides,CURVE_STANDARD);
 Nav_SetExitSlack(0);
 if(!ok)return 0;
 /* Startup/acceleration is time-ramped in the follower. */
 cached_path=path;cached_raw_count=count;cached_hash=hash;cached_epoch=Nav_RouteEpoch();cached_terminals=terminals;
 return curve_count;
}
float PathFollow_BrakeRate(void){return brake_rate;}
void PathFollow_SetFastZone(uint8_t on){fast_zone=on?1:0;}
void PathFollow_SetGapSpeed(uint8_t on){
 on=on?1:0;
 if(on!=gap_speed){gap_speed=on;curve_count=0;}
}
void PathFollow_SetGapCruise(uint16_t speed){
 float next=fminf(speed,PATH_SPEED_PROFILE_MAX_MM_S);
 if(speed<10||next==gap_cruise)return;
 gap_cruise=next;
 if(gap_speed&&curve_count&&cached_epoch==Nav_RouteEpoch())SpeedProfile();
}
void PathFollow_SetSurveyRoute(uint8_t on){
 on=on?1:0;
 if(on!=survey_route){survey_route=on;curve_count=0;} /* cached curve is the other route */
}
uint8_t PathFollow_SetLimits(uint32_t curve,uint32_t accel){
 if((curve!=PATH_CURVE_AUTO&&(curve<PATH_LIMIT_CURVE_MIN||curve>PATH_LIMIT_CURVE_MAX))||
    accel<PATH_LIMIT_ACCEL_MIN||accel>PATH_LIMIT_ACCEL_MAX)return 0;
 curve_setting=curve;straight_accel=brake_rate=(float)accel;
 if(curve_count&&cached_epoch==Nav_RouteEpoch())SpeedProfile();
 return 1;
}
uint16_t PathFollow_Build(const NavCell *path,unsigned count){return Build(path,count,0);}
uint16_t PathFollow_BuildTerminals(const NavCell *path,unsigned count){return Build(path,count,1);}
/* Detour nodes: actual pose, every raw A* cell, then the rejoin point. */
static NavXY Node(const NavCell *path,unsigned nodes,unsigned i){
 return i==0?detour_start:i+1==nodes?detour_rejoin:CellPoint(path[i-1]);
}
/* Depth-first choice of visible nodes, farthest first, whose every corner can be rounded. */
static unsigned ChooseGuides(const NavCell *path,unsigned nodes,unsigned next,uint8_t detour){
 NavSmoothWorkspace *m=Nav_SmoothWorkspace();
 uint8_t *failed=(uint8_t*)m->points;
 memset(failed,0,(nodes*nodes+7)/8);
 unsigned depth=0,candidate=nodes-1,corners=0,lines=0;
 m->source[0]=0;
 for(;;){
  unsigned current=m->source[depth];
  if(candidate<=current){
   if(!depth)return 0;
   unsigned bit=m->source[depth-1]*nodes+current;
   failed[bit>>3]|=(uint8_t)(1U<<(bit&7));
   candidate=current-1;--depth;continue;
  }
  unsigned bit=current*nodes+candidate;
  uint8_t ok=!(failed[bit>>3]&(1U<<(bit&7)));
  if(ok){
   NavXY c=Node(path,nodes,current),b=Node(path,nodes,candidate);
   if(++lines>PATH_DETOUR_LINES)return 0;
   ok=Distance(c,b)>=1&&Clear(c,b,NAV_CLEARANCE_MM);
   /* Visibility of this pair is independent of the previous guide. */
   if(!ok)failed[bit>>3]|=(uint8_t)(1U<<(bit&7));
   if(ok&&depth){
    if(++corners>PATH_DETOUR_CORNERS)return 0;
    ok=CornerTrim(Node(path,nodes,m->source[depth-1]),c,b,detour)>=1;
   }
   if(ok&&candidate+1==nodes&&(next<NAV_ROUTE_GUIDES||detour_lane)){
    if(++corners>PATH_DETOUR_CORNERS)return 0;
    ok=CornerTrim(c,b,next<NAV_ROUTE_GUIDES?nav_route_guides[next]:(NavXY){detour_rejoin.x_mm,NAV_GOAL_Y_MM},detour)>=1;
   }
  }
  if(!ok){--candidate;continue;}
  if(depth+1>=NAV_GUIDE_CAPACITY-NAV_ROUTE_GUIDES)return 0;
  m->source[++depth]=(uint16_t)candidate;
  if(candidate+1==nodes)break;
  candidate=nodes-1;
 }
 for(unsigned i=0;i<=depth;++i){
  unsigned node=m->source[i];
  m->guides[i]=Node(path,nodes,node);
  m->source[i]=(uint16_t)(node==0?0:node+1>=nodes?nodes-3:node-1);
 }
 return depth+1;
}
/* A finish lane that passes the block at (175,25) bows away from it. */
static unsigned BowPastLastBlock(unsigned guides){
 NavSmoothWorkspace *m=Nav_SmoothWorkspace();
 unsigned i,j;
 for(i=guides;i>0&&m->guides[i-1].y_mm<PATH_BOW_TOP_MM+40;--i);
 if(!i)return guides;
 --i; /* last guide above the bow */
 for(j=i+1;j<guides&&m->guides[j].y_mm>PATH_BOW_LOW_MM-40;++j);
 if(j>=guides)return guides;
 float x[3];const float y[3]={PATH_BOW_TOP_MM,PATH_BOW_MID_MM,PATH_BOW_LOW_MM};
 for(unsigned k=0,at=i;k<3;++k){
  while(at+1<j&&m->guides[at+1].y_mm>y[k])++at;
  NavXY p=m->guides[at],q=m->guides[at+1];
  if(p.y_mm-q.y_mm<1)return guides;
  x[k]=p.x_mm+(q.x_mm-p.x_mm)*(p.y_mm-y[k])/(p.y_mm-q.y_mm);
 }
 if(x[1]<PATH_BOW_X_MM||x[1]>PATH_BOW_X_MM+60)return guides;
 /* A guide just above the bow already starts it. */
 unsigned head=m->guides[i].y_mm-PATH_BOW_TOP_MM>PATH_BOW_STUB_MM?1:0;
 unsigned total=i+3+head+(guides-j);
 if(total>NAV_GUIDE_CAPACITY)return guides;
 /* Blocked straight pieces would only cost a second build: skip the bow. */
 NavXY bend={PATH_BOW_X_MM,y[1]},tail={x[2],y[2]},from=head?(NavXY){x[0],y[0]}:m->guides[i];
 if((head&&!Clear(m->guides[i],from,NAV_CLEARANCE_MM))||!Clear(from,bend,NAV_CLEARANCE_MM)||
    !Clear(bend,tail,NAV_CLEARANCE_MM)||!Clear(tail,m->guides[j],NAV_CLEARANCE_MM))return guides;
 uint16_t source=m->source[j];
 memmove(&m->guides[i+3+head],&m->guides[j],(guides-j)*sizeof m->guides[0]);
 memmove(&m->source[i+3+head],&m->source[j],(guides-j)*sizeof m->source[0]);
 if(head)m->guides[i+1]=(NavXY){x[0],y[0]};
 m->guides[i+1+head]=(NavXY){PATH_BOW_X_MM,y[1]};
 m->guides[i+2+head]=(NavXY){x[2],y[2]};
 for(unsigned k=i+1;k<i+3+head;++k)m->source[k]=source;
 return total;
}
static uint16_t DetourCurve(const NavCell *path,unsigned count,NavXY start,NavXY rejoin,unsigned next,uint8_t detour){
 curve_count=0;
 if(!path||!count||count+2>NAV_GUIDE_CAPACITY||next>NAV_ROUTE_GUIDES||!isfinite(start.x_mm)||
    !isfinite(start.y_mm)||!isfinite(rejoin.x_mm)||!isfinite(rejoin.y_mm))return 0;
 detour_start=start;detour_rejoin=rejoin;
 /* Try the bowed lane first; if it does not clear, build the straight one. */
 for(unsigned bow=1,tail=next;;bow=0){
  unsigned guides=ChooseGuides(path,count+2,next,detour);
  if(!guides)return 0;
  NavSmoothWorkspace *m=Nav_SmoothWorkspace();
  for(tail=next;tail<NAV_ROUTE_GUIDES;++tail){
   m->guides[guides]=nav_route_guides[tail];m->source[guides++]=(uint16_t)(count-1);
  }
  if(detour_lane){m->guides[guides]=(NavXY){detour_rejoin.x_mm,NAV_GOAL_Y_MM};m->source[guides++]=(uint16_t)(count-1);}
  unsigned total=bow?BowPastLastBlock(guides):guides;
  /* The bow passes between two printed blocks: baseline clearance, not wide. */
  if(Emit(total,total==guides?detour:CURVE_DETOUR))break;
  if(total==guides)return 0;
 }
 cached_path=path;cached_raw_count=count;cached_hash=0;cached_epoch=Nav_RouteEpoch();cached_terminals=2;
 return curve_count;
}
/* A rejoin onto the default route keeps its finish-line slack. */
static uint16_t BuildDetourCurve(const NavCell *path,unsigned count,NavXY start,NavXY rejoin,unsigned next,uint8_t detour){
 Nav_SetExitSlack(next<NAV_ROUTE_GUIDES);
 uint16_t n=DetourCurve(path,count,start,rejoin,next,detour);
 Nav_SetExitSlack(0);return n;
}
/* Try extra clearance from the printed map first, then baseline clearance. */
uint16_t PathFollow_BuildRejoin(const NavCell *path,unsigned count,NavXY start,NavXY rejoin,unsigned next){
 uint16_t n=BuildDetourCurve(path,count,start,rejoin,next,CURVE_WIDE_DETOUR);
 return n?n:BuildDetourCurve(path,count,start,rejoin,next,CURVE_DETOUR);
}
uint16_t PathFollow_BuildLane(const NavCell *path,unsigned count,NavXY start,NavXY entry){
 detour_lane=1;
 uint16_t n=PathFollow_BuildRejoin(path,count,start,entry,NAV_ROUTE_GUIDES);
 detour_lane=0;return n;
}
uint16_t PathFollow_BuildDetour(const NavCell *path,unsigned count,NavXY start){
 if(!path||count<2||path[count-1].x!=NAV_EXIT_CELL_X||path[count-1].y!=NAV_EXIT_CELL_Y){curve_count=0;return 0;}
 return PathFollow_BuildRejoin(path,count,start,nav_route_guides[NAV_ROUTE_GUIDES-1],NAV_ROUTE_GUIDES);
}
/* The follower computes the braking distance to the endpoint each tick. */
uint8_t PathFollow_SprintLeg(NavCell path[2],NavCell from,NavXY start,NavCell end,NavXY point){
 if(!Clear(start,point,NAV_CLEARANCE_MM)||Distance(start,point)<1)return 0;
 Nav_InvalidateRoute();curve_count=0;curve_length=0;minimum_radius=1e9f;route_slack=0;
 float heading=atan2f(point.y_mm-start.y_mm,point.x_mm-start.x_mm);
 if(!Append(start,heading,0,0)||!Append(point,heading,0,1))return 0;
 SpeedProfile();path[0]=from;path[1]=end;cached_path=path;cached_raw_count=2;
 cached_hash=0;cached_epoch=Nav_RouteEpoch();cached_terminals=2;return 1;
}
/* Staging cells at the two gaps between the fixed boxes in the finish area. */
uint8_t PathFollow_EscapeEntry(NavXY start,NavCell *cell,NavXY *point){
 static const struct { NavCell cell; uint8_t exit_x; } entries[]={
  {{63,10},63},{{62,11},67},{{63,23},63},{{63,28},63}
 };
 if(start.x_mm<NAV_EXIT_OPEN_X0_MM||start.y_mm<0||start.y_mm>700)return 0;
 float best=INFINITY;
 for(unsigned i=0;i<sizeof entries/sizeof entries[0];++i){
  NavXY p=CellPoint(entries[i].cell);
  float leg=Distance(start,p),cost=leg+p.y_mm-NAV_GOAL_Y_MM;
  if(leg<NAV_CLEARANCE_MM||cost>=best||!Clear(start,p,NAV_CLEARANCE_MM))continue;
  float exit_x=(entries[i].exit_x+.5f)*NAV_CELL_MM;
  if(!Nav_SegmentClearFixed(p.x_mm,p.y_mm,exit_x,NAV_GOAL_Y_MM,NAV_CLEARANCE_MM))continue;
  best=cost;*point=p;*cell=entries[i].cell;
 }
 return isfinite(best);
}
/* Nearest exit columns first, one swept-segment test per call. */
uint8_t PathFollow_ExitProbe(NavXY start,unsigned probe,NavXY *finish){
 int offset=(int)((probe+1)/2);
 int x=(int)floorf(start.x_mm/NAV_CELL_MM)+(probe%2?-offset:offset);
 if(x<NAV_EXIT_OPEN_X0_MM/NAV_CELL_MM||x>=NAV_COLS)return 0;
 NavXY p={(x+.5f)*NAV_CELL_MM,NAV_GOAL_Y_MM};
 /* The follower can finish the first leg a few mm before its planned end. */
 if(!Clear(start,p,NAV_CLEARANCE_MM+3))return 0;
 *finish=p;return 1;
}
/* Prefer the upper passage and the outer right lane for a block at the lower entry beside (1250,850). */
PathOuterResult PathFollow_OuterFinish(NavCell path[2],NavXY start,
                                      const RangeObstacle *obstacles,unsigned count,NavXY *finish){
 static const NavXY crests[]={{1340,1060},{1370,1020}};
 /* the lane beside (145,45) moves from x=1585 to x=1630, 130 mm from its face instead of 85. */
 static const NavXY tails[2][6]={
  {{1630,970},{1630,600},{1630,440},{1562,300},{1585,180},{1585,NAV_GOAL_Y_MM}},
  {{1585,970},{1585,600},{1585,420},{1562,300},{1585,180},{1585,NAV_GOAL_Y_MM}}};
 if(!path||!finish||!obstacles||!count||count>OBSTACLE_HIT_HISTORY||
    !isfinite(start.x_mm)||!isfinite(start.y_mm)||start.x_mm<800||start.x_mm>=1170||
    start.y_mm<760||start.y_mm>=1010)return PATH_OUTER_NOT_APPLICABLE;
 uint8_t applicable=0;
 for(unsigned i=0;i<count;++i){
  const RangeObstacle *hit=&obstacles[i];
  if(!isfinite(hit->x_mm)||!isfinite(hit->y_mm)||!isfinite(hit->radius_mm)||
     hit->radius_mm<0||hit->radius_mm>200)return PATH_OUTER_NOT_APPLICABLE;
  if(hit->x_mm>=1130&&hit->x_mm<=1370&&hit->y_mm>=620&&hit->y_mm<=780&&
     hit->y_mm<=start.y_mm)applicable=1;
 }
 if(!applicable)return PATH_OUTER_NOT_APPLICABLE;
 precise_obstacles=obstacles;precise_count=count;Nav_InvalidateRoute();
 NavSmoothWorkspace *m=Nav_SmoothWorkspace();uint8_t ok=0;
 for(unsigned lane=0;lane<2&&!ok;++lane)
 for(unsigned candidate=0;candidate<sizeof crests/sizeof crests[0];++candidate){
  const NavXY *tail=tails[lane];
  unsigned guides=1;m->guides[0]=start;
  if(start.y_mm<960)m->guides[guides++]=(NavXY){1080,960};
  m->guides[guides++]=(NavXY){1170,1010};m->guides[guides++]=crests[candidate];
  for(unsigned i=0;i<6;++i)m->guides[guides++]=tail[i];
  for(unsigned i=0;i<guides;++i)m->source[i]=i?1:0;
  if(Emit(guides,CURVE_DETOUR)){ok=1;break;}
 }
 precise_obstacles=NULL;precise_count=0;
 if(!ok)return PATH_OUTER_BLOCKED;
 NavXY goal=tails[0][5];
 path[0]=(NavCell){(uint8_t)(start.x_mm/NAV_CELL_MM),(uint8_t)(start.y_mm/NAV_CELL_MM)};
 path[1]=(NavCell){(uint8_t)(goal.x_mm/NAV_CELL_MM),NAV_EXIT_CELL_Y};
 cached_path=path;cached_raw_count=2;cached_hash=0;cached_epoch=Nav_RouteEpoch();cached_terminals=2;
 *finish=goal;return PATH_OUTER_READY;
}
/* User-drawn detour: below (125,85) between it and the forbidden region. */
uint8_t PathFollow_UnderFinish(NavCell path[2],NavXY start,
                               const RangeObstacle *obstacles,unsigned count,NavXY *finish){
 static const float corridor_y[]={700,680,720};
 static const NavXY cross[]={{1300,360},{1360,295},{1540,295},{1587,232},{1587,NAV_GOAL_Y_MM}};
 static const NavXY drop[]={{1300,0},{1300,NAV_GOAL_Y_MM}};
 if(!path||!finish||count>OBSTACLE_HIT_HISTORY||(count&&!obstacles)||
    !isfinite(start.x_mm)||!isfinite(start.y_mm)||
    start.x_mm<700||start.x_mm>=1240||start.y_mm<740||start.y_mm>1000)return 0;
 for(unsigned i=0;i<count;++i)
  if(!isfinite(obstacles[i].x_mm)||!isfinite(obstacles[i].y_mm)||
     !isfinite(obstacles[i].radius_mm)||obstacles[i].radius_mm<0||obstacles[i].radius_mm>200)return 0;
 precise_obstacles=obstacles;precise_count=count;Nav_InvalidateRoute();
 NavSmoothWorkspace *m=Nav_SmoothWorkspace();uint8_t ok=0;NavXY goal={0,0};
 for(unsigned tail=0;tail<2&&!ok;++tail)
  for(unsigned c=0;c<sizeof corridor_y/sizeof corridor_y[0]&&!ok;++c){
   float y=corridor_y[c];unsigned g=0;
   m->guides[g++]=start;
   if(start.x_mm<1100)m->guides[g++]=(NavXY){1160,y};
   /* Chamfered turn: a square corner at (1300,y) fails the wide-turn sweep. */
   m->guides[g++]=(NavXY){1240,y};m->guides[g++]=(NavXY){1300,y-70};
   const NavXY *t=tail?drop:cross;unsigned tn=tail?2:5;
   for(unsigned i=0;i<tn;++i)m->guides[g++]=t[i];
   for(unsigned i=0;i<g;++i)m->source[i]=i?1:0;
   if(Emit(g,CURVE_DETOUR)){ok=1;goal=t[tn-1];}
  }
 precise_obstacles=NULL;precise_count=0;
 if(!ok)return 0;
 path[0]=(NavCell){(uint8_t)(start.x_mm/NAV_CELL_MM),(uint8_t)(start.y_mm/NAV_CELL_MM)};
 path[1]=(NavCell){(uint8_t)(goal.x_mm/NAV_CELL_MM),NAV_EXIT_CELL_Y};
 cached_path=path;cached_raw_count=2;cached_hash=0;cached_epoch=Nav_RouteEpoch();cached_terminals=2;
 *finish=goal;return 1;
}
/* Printed-map passage below the (1250,850) box. */
uint8_t PathFollow_DiagonalFinish(NavCell path[2],NavXY start,float yaw,
                                 const RangeObstacle *obstacles,unsigned count,NavXY *finish){
 static const float corridor_y[]={690,710};
 /* stay on the corridor to x=1500, then down the x=1630 lane, 130 mm from the face of (145,45) instead of 85 and a wider turn. */
 static const float run_x[2]={1500,1350};
 static const NavXY tails[2][5]={
  {{1630,600},{1630,440},{1562,300},{1585,180},{1585,NAV_GOAL_Y_MM}},
  {{1585,600},{1585,420},{1562,300},{1585,180},{1585,NAV_GOAL_Y_MM}}};
 if(!path||!finish||!obstacles||!count||count>OBSTACLE_HIT_HISTORY||
    !isfinite(start.x_mm)||!isfinite(start.y_mm)||!isfinite(yaw)||
    start.x_mm<600||start.x_mm>=1170||start.y_mm<=corridor_y[0])return 0;
 for(unsigned i=0;i<count;++i)
  if(!isfinite(obstacles[i].x_mm)||!isfinite(obstacles[i].y_mm)||
     !isfinite(obstacles[i].radius_mm)||obstacles[i].radius_mm<0||obstacles[i].radius_mm>200)return 0;
 precise_obstacles=obstacles;precise_count=count;
 Nav_InvalidateRoute();
 NavSmoothWorkspace *m=Nav_SmoothWorkspace();uint8_t ok=0;
 /* Keep the original direct entry first, then try a short heading-preserving departure. */
 static const float departure_mm[]={0,60,100,140};
 for(unsigned lane=0;lane<2&&!ok;++lane)
 for(unsigned departure=0;departure<sizeof departure_mm/sizeof departure_mm[0]&&!ok;++departure){
  NavXY tangent={start.x_mm+departure_mm[departure]*cosf(yaw),
                 start.y_mm+departure_mm[departure]*sinf(yaw)};
  if(departure&&!Clear(start,tangent,PATH_DETOUR_TURN_CLEARANCE_MM))continue;
  for(unsigned candidate=0;candidate<sizeof corridor_y/sizeof corridor_y[0];++candidate){
   float y=corridor_y[candidate];
   if(tangent.x_mm>=1170||tangent.y_mm<=y)continue;
   if(!departure&&fabsf(remainderf(atan2f(y-start.y_mm,1170-start.x_mm)-yaw,2*ROBOT_PI))>.35f)continue;
   unsigned entry=departure?2:1;
   m->guides[0]=start;
   if(departure)m->guides[1]=tangent;
   m->guides[entry]=(NavXY){1170,y};m->guides[entry+1]=(NavXY){run_x[lane],y};
   for(unsigned i=0;i<5;++i)m->guides[i+entry+2]=tails[lane][i];
   unsigned guides=entry+7;
   for(unsigned i=0;i<guides;++i)m->source[i]=i?1:0;
   if(Emit(guides,CURVE_DETOUR)){ok=1;break;}
  }
 }
 precise_obstacles=NULL;precise_count=0;
 if(!ok)return 0;
 NavXY goal=tails[0][4];
 path[0]=(NavCell){(uint8_t)(start.x_mm/NAV_CELL_MM),(uint8_t)(start.y_mm/NAV_CELL_MM)};
 path[1]=(NavCell){(uint8_t)(goal.x_mm/NAV_CELL_MM),NAV_EXIT_CELL_Y};
 cached_path=path;cached_raw_count=2;cached_hash=0;cached_epoch=Nav_RouteEpoch();cached_terminals=2;
 *finish=goal;return 1;
}
uint8_t PathFollow_RollingFinish(NavCell path[2],NavXY start,float yaw,NavXY *finish){
 if(!path||!finish||!isfinite(yaw)||!isfinite(start.x_mm)||!isfinite(start.y_mm)||
    start.x_mm<NAV_EXIT_OPEN_X0_MM||start.y_mm<=0)return 0;
 /* Three tangent lengths and the exit columns bound the work. */
 static const float lengths[]={120,180,240};
 for(unsigned k=0;k<sizeof lengths/sizeof lengths[0];++k){
  NavXY tangent={start.x_mm+lengths[k]*cosf(yaw),start.y_mm+lengths[k]*sinf(yaw)};
  if(!Clear(start,tangent,PATH_DETOUR_TURN_CLEARANCE_MM))continue;
  for(unsigned x=NAV_EXIT_OPEN_X0_MM/NAV_CELL_MM;x<NAV_COLS;++x){
   NavXY goal={x*NAV_CELL_MM,NAV_GOAL_Y_MM};
   NavXY bend={goal.x_mm,tangent.y_mm};
   if(!Clear(tangent,bend,PATH_DETOUR_TURN_CLEARANCE_MM)||
      !Clear(bend,goal,PATH_DETOUR_TURN_CLEARANCE_MM)||
      CornerTrim(start,tangent,bend,CURVE_WIDE_DETOUR)<1||
      CornerTrim(tangent,bend,goal,CURVE_WIDE_DETOUR)<1)continue;
   Nav_InvalidateRoute();
   NavSmoothWorkspace *m=Nav_SmoothWorkspace();
   m->guides[0]=start;m->guides[1]=tangent;m->guides[2]=bend;m->guides[3]=goal;
   m->source[0]=0;m->source[1]=m->source[2]=m->source[3]=1;
   if(!Emit(4,CURVE_WIDE_DETOUR))return 0;
   path[0]=(NavCell){(uint8_t)(start.x_mm/NAV_CELL_MM),(uint8_t)(start.y_mm/NAV_CELL_MM)};
   path[1]=(NavCell){(uint8_t)x,NAV_EXIT_CELL_Y};
   cached_path=path;cached_raw_count=2;cached_hash=0;cached_epoch=Nav_RouteEpoch();cached_terminals=2;
   *finish=goal;return 1;
  }
 }
 return 0;
}
uint8_t PathFollow_QuickFinish(NavCell path[2],NavCell from,NavXY start,NavXY *finish){
 if(!path||!finish||!isfinite(start.x_mm)||!isfinite(start.y_mm)||
    start.x_mm<nav_map_info.forbidden_x0*10||start.x_mm>=NAV_COLS*NAV_CELL_MM||
    start.y_mm<=NAV_GOAL_Y_MM+5)return 0;
 /* Try the nearest visible crossing first. */
 NavSmoothWorkspace *m=Nav_SmoothWorkspace();
 int nearest=(int)floorf(start.x_mm/NAV_CELL_MM);
 int first=NAV_EXIT_OPEN_X0_MM/NAV_CELL_MM;
 if(nearest<first)nearest=first;
 for(unsigned pass=0;pass<2;++pass){
  for(int d=0;d<NAV_COLS-first;++d){
   for(int side=0;side<=(d!=0);++side){
    int x=nearest+(side?d:-d);
    if(x<first||x>=NAV_COLS)continue;
    NavXY goal={(x+.5f)*NAV_CELL_MM,NAV_GOAL_Y_MM};
    NavXY entry={goal.x_mm,(NAV_LANE_CELL_Y+.5f)*NAV_CELL_MM};
    if(pass&&(start.y_mm<=entry.y_mm||!Clear(entry,goal,PATH_DETOUR_TURN_CLEARANCE_MM)))continue;
    if(!Clear(start,pass?entry:goal,PATH_DETOUR_TURN_CLEARANCE_MM))continue;
    if(!pass){*finish=goal;return PathFollow_SprintLeg(path,from,start,(NavCell){(uint8_t)x,NAV_EXIT_CELL_Y},goal);}
    /* At most one rounded candidate. A rejected corner falls back to A*. */
    Nav_InvalidateRoute();
    m->guides[0]=start;m->source[0]=0;
    m->guides[1]=entry;m->source[1]=1;
    m->guides[2]=goal;m->source[2]=1;
    if(!Emit(3,CURVE_WIDE_DETOUR))return 0;
    path[0]=from;path[1]=(NavCell){(uint8_t)x,NAV_EXIT_CELL_Y};
    cached_path=path;cached_raw_count=2;cached_hash=0;cached_epoch=Nav_RouteEpoch();cached_terminals=2;
    *finish=goal;return 1;
   }
  }
 }
 return 0;
}
float PathFollow_RouteLength(void){
 float s=0;
 for(unsigned k=1;k<NAV_ROUTE_GUIDES;++k)s+=Distance(nav_route_guides[k-1],nav_route_guides[k]);
 return s;
}
NavXY PathFollow_RouteAt(float s,unsigned *next){
 for(unsigned k=1;k<NAV_ROUTE_GUIDES;++k){
  NavXY a=nav_route_guides[k-1],b=nav_route_guides[k];float d=Distance(a,b);
  if(s<d-1){
   float t=NavMaxF(0,s)/d;*next=k;
   return (NavXY){a.x_mm+(b.x_mm-a.x_mm)*t,a.y_mm+(b.y_mm-a.y_mm)*t};
  }
  s-=d;
 }
 *next=NAV_ROUTE_GUIDES;return nav_route_guides[NAV_ROUTE_GUIDES-1];
}
float PathFollow_RouteProject(NavXY p,float from){
 float s=0,chosen=from,best=1e20f;
 for(unsigned k=1;k<NAV_ROUTE_GUIDES;++k){
  NavXY a=nav_route_guides[k-1],b=nav_route_guides[k];float d=Distance(a,b);
  if(s+d>=from){
   float t=((p.x_mm-a.x_mm)*(b.x_mm-a.x_mm)+(p.y_mm-a.y_mm)*(b.y_mm-a.y_mm))/(d*d);
   t=Clamp(t,NavMaxF(0,(from-s)/d),1);
   float ex=a.x_mm+(b.x_mm-a.x_mm)*t-p.x_mm,ey=a.y_mm+(b.y_mm-a.y_mm)*t-p.y_mm,e=ex*ex+ey*ey;
   if(e<best){best=e;chosen=s+d*t;}
  }
  s+=d;
 }
 return chosen;
}
static uint8_t RouteTailClear(NavXY p,unsigned next){
 if(!Clear(p,p,NAV_CLEARANCE_MM))return 0;
 for(;next<NAV_ROUTE_GUIDES;++next){
  if(!Clear(p,nav_route_guides[next],NAV_CLEARANCE_MM))return 0;
  if(next+1<NAV_ROUTE_GUIDES&&CornerTrim(p,nav_route_guides[next],nav_route_guides[next+1],CURVE_STANDARD)<1)return 0;
  p=nav_route_guides[next];
 }
 return 1;
}
/* The default route tail: same finish-line slack as its build. */
uint8_t PathFollow_RouteTailClear(NavXY p,unsigned next){
 Nav_SetExitSlack(1);uint8_t ok=RouteTailClear(p,next);Nav_SetExitSlack(0);return ok;
}
uint8_t PathFollow_NearRoute(const PathFollower *f,NavXY p,float radius){
 if(!f||!curve_count||cached_epoch!=Nav_RouteEpoch())return 1;
 const NavCurvePoint *q=Nav_SmoothWorkspace()->points;
 if(curve_count==2){
  float dx=q[1].x_mm-q[0].x_mm,dy=q[1].y_mm-q[0].y_mm;
  float t=Clamp(((p.x_mm-q[0].x_mm)*dx+(p.y_mm-q[0].y_mm)*dy)/fmaxf(1e-8f,dx*dx+dy*dy),0,1);
  return hypotf(p.x_mm-q[0].x_mm-t*dx,p.y_mm-q[0].y_mm-t*dy)<=radius;
 }
 for(unsigned i=f->curve_index;i<curve_count;++i){
  float dx=q[i].x_mm-p.x_mm,dy=q[i].y_mm-p.y_mm;
  if(dx*dx+dy*dy<=radius*radius)return 1;
 }
 return 0;
}
uint8_t PathFollow_KeepRoute(PathFollower *f,uint32_t epoch,uint8_t verify){
 if(!f||!f->prepared||!curve_count||f->epoch!=epoch||cached_epoch!=epoch)return 0;
 const NavCurvePoint *q=Nav_SmoothWorkspace()->points;
 /* A curve on the default finish keeps its slack while it is re-verified. */
 if(verify){
  uint8_t ok=1;Nav_SetExitSlack(route_slack);
  for(unsigned i=f->curve_index;ok&&i+1<curve_count;++i)
   ok=Clear((NavXY){q[i].x_mm,q[i].y_mm},(NavXY){q[i+1].x_mm,q[i+1].y_mm},NAV_CLEARANCE_MM);
  Nav_SetExitSlack(0);
  if(!ok)return 0;
 }
 cached_epoch=f->epoch=Nav_RouteEpoch();return 1;
}
uint8_t PathFollow_BindDetour(PathFollower *f){
 if(!f||cached_terminals!=2||!curve_count||cached_epoch!=Nav_RouteEpoch())return 0;
 PathFollow_Reset(f);f->terminal_route=2;f->prepared=1;f->epoch=cached_epoch;return 1;
}
const NavCurvePoint *PathFollow_Curve(uint16_t *count){
 if(count)*count=cached_epoch==Nav_RouteEpoch()?curve_count:0;
 return Nav_SmoothWorkspace()->points;
}
float PathFollow_Length(void){return curve_length;}
float PathFollow_MinRadius(void){return minimum_radius<1e8f?minimum_radius:0;}
void PathFollow_Reset(PathFollower *f){if(f)*f=(PathFollower){.index=1,.aligning=1,.wheel_speed_scale=1};}
void PathFollow_ResetTerminals(PathFollower *f){PathFollow_Reset(f);if(f)f->terminal_route=1;}
void PathFollow_ObserveWheels(PathFollower *f,float left,float right){
 if(!f)return;
 f->wheel_feedback_valid=isfinite(left)&&isfinite(right);
 if(f->wheel_feedback_valid)f->measured_speed_mm_s=fmaxf(0,(left+right)*.5f);
 f->wheel_speed_scale=1;
 if(!f->aligning&&isfinite(left)&&isfinite(right)){
  /* Wheel-speed difference produces yaw. */
  float gap=fabsf((f->right_mm_s-f->left_mm_s)-(right-left));
  f->wheel_speed_scale=Clamp(1-(gap-fmaxf(PATH_LAG_FREE_MM_S,PATH_LAG_FREE_RATIO*f->measured_speed_mm_s))/PATH_LAG_RANGE_MM_S,PATH_LAG_SCALE_MIN,1);
 }
}
void PathFollow_ObserveYawRate(PathFollower *f,float rate_rad_s){
 if(!f)return;
 f->yaw_feedback_valid=isfinite(rate_rad_s);
 f->measured_yaw_rate_rad_s=f->yaw_feedback_valid?rate_rad_s:0;
}
/* The line/Bezier joins step in curvature; wheels cannot. */
static float PreviewCurvature(const NavCurvePoint *q,const uint16_t *arc,float progress,float speed){
 float centre=progress+speed*PATH_PREVIEW_S,half=PATH_PREVIEW_HALF_MM,sum=0;unsigned i=0;
 unsigned lo=0,hi=curve_count-1;float first=centre-half;
 while(lo+1<hi){unsigned mid=(lo+hi)/2;if(arc[mid]*.1f<=first)lo=mid;else hi=mid;}
 for(unsigned sample=0;sample<9;++sample){
  float s=first+half*.25f*sample;
  for(i=lo;i+2<curve_count&&arc[i+1]*.1f<=s;)++i;
  lo=i;
  float span=(arc[i+1]-arc[i])*.1f,t=span>1e-3f?Clamp((s-arc[i]*.1f)/span,0,1):0;
  float a=q[i].curvature,b=q[i+1].curvature;
  sum+=(s<0||s>curve_length)?0:a+t*(b-a);
 }
 return sum/9;
}
void PathFollow_StepTimed(PathFollower *f,const NavCell *path,unsigned count,FollowPose p,float cruise,float dt){
 if(!f)return;
 f->left_mm_s=f->right_mm_s=f->accel_state=0;
 f->yaw_compensation_rad_s=0;
 f->limit_flags=0;f->warning=0;
 if(f->fault||f->done)return;
 if(!path||count<2||count>NAV_GUIDE_CAPACITY||!isfinite(p.x_mm)||!isfinite(p.y_mm)||!isfinite(p.yaw_rad)||!isfinite(cruise)||cruise<=0||!isfinite(dt)||dt<=0||dt>.1f){f->fault=1;return;}
 if(f->prepared&&(path!=cached_path||count!=cached_raw_count||f->terminal_route!=cached_terminals)){f->fault=1;return;}
 if(!f->prepared){
  if(Build(path,count,f->terminal_route)<2){f->fault=1;return;}
  f->prepared=1;f->epoch=Nav_RouteEpoch();
 }
 if(f->epoch!=Nav_RouteEpoch()){f->fault=1;return;}
 const NavCurvePoint *q=Nav_SmoothWorkspace()->points;const uint16_t *arc=Nav_CurveDistances();
 unsigned begin=f->curve_index>1?f->curve_index-1:0,end=f->curve_index+24;
 if(end>=(unsigned)curve_count-1)end=curve_count-2;
 float best=1e20f,tbest=0;unsigned chosen=begin;
 for(unsigned i=begin;i<=end;++i){
  float dx=q[i+1].x_mm-q[i].x_mm,dy=q[i+1].y_mm-q[i].y_mm,l2=dx*dx+dy*dy;
  if(l2<1e-8f)continue;
  float t=Clamp(((p.x_mm-q[i].x_mm)*dx+(p.y_mm-q[i].y_mm)*dy)/l2,0,1);
  float ex=p.x_mm-q[i].x_mm-t*dx,ey=p.y_mm-q[i].y_mm-t*dy,d=ex*ex+ey*ey;
  if(d<=best+1e-6f){best=d;tbest=t;chosen=i;}
 }
 float heading=q[chosen].heading_rad+tbest*remainderf(q[chosen+1].heading_rad-q[chosen].heading_rad,2*ROBOT_PI);
 float error=remainderf(heading-p.yaw_rad,2*ROBOT_PI);
 f->tracking_error_mm=sqrtf(best);f->heading_error_rad=error;
 if(best>25){
  f->warning=3;
  if(!f->warning_only||(!f->run_on&&f->tracking_error_mm>PATH_RECOVERY_MAX_MM)){f->fault=3;return;}
 }
 if(!Nav_SegmentClear(p.x_mm,p.y_mm,p.x_mm,p.y_mm,NAV_CLEARANCE_MM-5)){if(f->warning_only)f->warning=4;else{f->fault=4;return;}}
 f->curve_index=(uint16_t)chosen;f->segment_start=q[chosen].source;
 f->index=q[chosen+1].source?q[chosen+1].source:1;
 float progress=(arc[chosen]+tbest*(arc[chosen+1]-arc[chosen]))/10;
 float remaining=fmaxf(0,curve_length-progress);
 float goal=hypotf(p.x_mm-q[curve_count-1].x_mm,p.y_mm-q[curve_count-1].y_mm);
 if((goal<=2.5f&&remaining<=4)||(goal<=5&&remaining<=.5f)){f->done=1;f->index=count-1;return;}
 /* Past the finish plane: stop even when sideways error keeps the car out of the 5 mm circle, instead of creeping on without ever finishing. */
 const NavCurvePoint *finish=&q[curve_count-1];
 if(f->terminal_route&&remaining<=.5f&&(p.x_mm-finish->x_mm)*cosf(finish->heading_rad)+(p.y_mm-finish->y_mm)*sinf(finish->heading_rad)>=0){
  f->done=1;f->index=count-1;return;
 }
 float px=q[chosen].x_mm+tbest*(q[chosen+1].x_mm-q[chosen].x_mm);
 float py=q[chosen].y_mm+tbest*(q[chosen+1].y_mm-q[chosen].y_mm);
 float cross=-(p.x_mm-px)*sinf(heading)+(p.y_mm-py)*cosf(heading);
 /* Tighten lateral convergence on the final straight before braking removes the distance needed to reach the 2-D goal tolerance. */
 if(remaining<60&&fabsf(q[chosen].curvature)<1e-6f){
  error=remainderf(error-atan2f(cross,fmaxf(20,remaining)),2*ROBOT_PI);
  f->heading_error_rad=error;
 }
 if(f->warning_only&&fabsf(error)>1.05f){f->warning=5;f->aligning=1;}
 if(f->aligning){
  if(fabsf(error)<=PATH_ALIGN_DONE_RAD){f->aligning=0;f->omega=0;}
  else{
   float desired=copysignf(fmaxf(PATH_ALIGN_MIN_RAD_S,fminf(PATH_ALIGN_MAX_RAD_S,PATH_ALIGN_GAIN*fabsf(error))),error);
   f->omega=Clamp(desired,f->omega-PATH_ALIGN_SLEW_RAD_S2*dt,f->omega+PATH_ALIGN_SLEW_RAD_S2*dt);
   f->accel_plan=0; /* a pivot carries no forward acceleration */
   f->left_mm_s=-f->omega*ROBOT_TRACK_WIDTH_MM*.5f;f->right_mm_s=-f->left_mm_s;return;
  }
 }
 /* No align/pivot state at intermediate waypoints. */
 if(fabsf(error)>1.05f){f->fault=5;return;}
 float k=q[chosen].curvature+tbest*(q[chosen+1].curvature-q[chosen].curvature);
 f->curvature=k;
 if(fabsf(k)>1e-6f)f->limit_flags|=PATH_LIMIT_CURVE;
 /* Requested cruise is a ceiling, not a demand to keep pushing ahead while steering lags. */
 float previous_scale=f->speed_scale>0?f->speed_scale:1;
 float cross_scale=Clamp((5-f->tracking_error_mm)/3,.1f,1);
 if(f->warning_only)cross_scale=Clamp((20-f->tracking_error_mm)/15,PATH_RECOVERY_SCALE_MIN,1);
 float heading_scale=Clamp(1-(fabsf(error)-.035f)/.2f,.1f,1);
 if(f->warning_only)heading_scale=Clamp(1-(fabsf(error)-.1f)/.5f,PATH_RECOVERY_SCALE_MIN,1);
 f->speed_scale=fminf(cross_scale,heading_scale);
 /* Wheel lag is brief at a curve entry/exit. */
 if(f->wheel_speed_scale>0){
  if(f->lag_scale<=0)f->lag_scale=1;
  f->lag_scale=Clamp(f->wheel_speed_scale,f->lag_scale-PATH_LAG_SCALE_FALL_PER_S*dt,f->lag_scale+PATH_LAG_SCALE_RISE_PER_S*dt);
  f->speed_scale=fminf(f->speed_scale,f->lag_scale);
 }
 if(f->warning_only){
  float change=PATH_RECOVERY_SCALE_SLEW_PER_S*dt;
  f->speed_scale=Clamp(f->speed_scale,previous_scale-change,previous_scale+change);
 }
 float reserve=brake_rate*ProfileResponse();
 float stop_speed=sqrtf(reserve*reserve+2*brake_rate*fmaxf(0,remaining-1))-reserve;
 /* The fast profile applies all the way to the finish. */
 if(fast_zone)cruise=PATH_STRAIGHT_MAX_MM_S;
 float desired=fminf(fminf(cruise,PATH_STRAIGHT_MAX_MM_S),stop_speed);
 if(gap_speed&&p.x_mm>=PATH_ZONE45_X0_MM)desired=fminf(desired,PATH_ZONE45_MAX_MM_S);
 const uint16_t *speed=Nav_CurveSpeeds();
 float envelope=(speed[chosen]+tbest*(speed[chosen+1]-speed[chosen]))/10;
 if(curve_count==2&&cached_terminals==2&&k==0)envelope=stop_speed;
 if(envelope<fminf(cruise,PATH_STRAIGHT_MAX_MM_S)-1)f->limit_flags|=PATH_LIMIT_BRAKE;
 if(f->speed_scale<.99f)f->limit_flags|=PATH_LIMIT_TRACKING;
 if(f->wheel_speed_scale>0&&f->wheel_speed_scale<.99f)f->limit_flags|=PATH_LIMIT_WHEEL_LAG;
 if(remaining<60)f->limit_flags|=PATH_LIMIT_GOAL;
 /* Keep a small forward reference near the end of the stored envelope. */
 desired=fminf(desired,fmaxf(3,envelope));
 /* A lagging drive can still be above the braking profile. */
 if(f->wheel_feedback_valid&&envelope<PATH_STRAIGHT_MAX_MM_S&&f->measured_speed_mm_s>envelope+PATH_OVERSPEED_FREE_MM_S)
  desired=fmaxf(.5f*desired,desired-PATH_OVERSPEED_GAIN*(f->measured_speed_mm_s-envelope-PATH_OVERSPEED_FREE_MM_S));
 /* Scale the reachable curve speed, not the speed setpoint. */
 desired*=f->speed_scale;
 /* Recovery must not produce two sub-1 mm/s references which WheelStep treats as stopped while the position is still outside goal tolerance. */
 if(goal>2.5f)desired=fmaxf(desired,remaining<60?PATH_FINAL_MIN_MM_S:3);
 /* Accelerating while still rotated or displaced converts a small heading error into lateral drift. */
 float settled=Clamp(1-(fabsf(error)-PATH_SETTLE_RAD)/PATH_SETTLE_RAD,0,1)*Clamp(1-(f->tracking_error_mm-PATH_SETTLE_MM)/PATH_SETTLE_MM,0,1);
 /* Only the straight ramp changes; braking, curve speeds and the curve ramp stay. */
 float cruise_accel=f->finish_sprint||fast_zone?PATH_LIMIT_ACCEL_MAX:straight_accel;
 float acceleration=CruiseCorners()?cruise_accel:
  PATH_RECOVERY_ACCEL_MM_S2+settled*(cruise_accel-PATH_RECOVERY_ACCEL_MM_S2);
 if(!CruiseCorners()&&fabsf(k)>PATH_GENTLE_CURVATURE)
  acceleration=FullSpeed()?fmaxf(PATH_CURVE_ACCEL_MM_S2,.5f*cruise_accel):PATH_CURVE_ACCEL_MM_S2;
 if(desired>f->speed_mm_s+acceleration*dt+.01f)f->limit_flags|=PATH_LIMIT_ACCEL;
 float before_speed=f->speed_mm_s;
 {
  /* FW104 command: the jerk-limited one never exceeds it, so every lower
     cap folded into desired (stop, envelope, overspeed, scale) stays immediate. */
  float old_speed=fminf(desired,before_speed+acceleration*dt);
  float v=before_speed,a0=f->accel_plan;
  float s=progress+v*PATH_JERK_LOOK_S;
  float look=PreviewEnvelope(speed,arc,chosen,s)*f->speed_scale;
  /* Envelope trend at the preview point, so the reference merges onto a
     falling envelope instead of overshooting it; rises are left to the ramp. */
  float trend=Clamp(v*(PreviewEnvelope(speed,arc,chosen,s+4)*f->speed_scale-look)/4,-brake_rate,0);
  float floor_speed=goal>2.5f&&remaining<60?PATH_FINAL_MIN_MM_S:3; /* same crawl floor as desired */
  float target=fminf(desired,fmaxf(floor_speed,look));
  if(target!=look)trend=0; /* cruise, floor or an immediate cap sets the target: it is not moving */
  /* Closing a gap from below ends with the acceleration falling, from above rising. */
  float gap=target-v,reach=sqrtf(2*PATH_JERK_REACH*(gap>=0?PATH_JERK_DOWN_MM_S3:PATH_JERK_MM_S3)*fabsf(gap));
  /* gap/T never asks to cross the target within one (long) tick. */
  float goal_accel=Clamp(trend+fminf(reach,fabsf(gap)/fmaxf(PATH_JERK_T,dt))*(gap>=0?1:-1),-brake_rate,acceleration);
  float a=Clamp(goal_accel,a0-PATH_JERK_DOWN_MM_S3*dt,a0+PATH_JERK_MM_S3*dt);
  float next=v+a*dt;
  if(next<=0){next=0;a=fmaxf(a,0);}
  /* Never undershoot the crawl floor FW104 would hold (a loaded wheel can
     stall below it short of the goal); still at most the old command. */
  float low=fminf(old_speed,floor_speed);
  if(next<low){next=low;a=(low-v)/dt;}
  if(next>old_speed){
   /* A cap cut the reference: restart the plan from no more than the
      envelope trend, never from the one-tick cut rate. */
   next=old_speed;a=fminf(a,fmaxf(trend,(old_speed-v)/dt));
  }
  f->accel_plan=a;f->speed_mm_s=next;
 }
 /* Do not race the reference hundreds of mm/s ahead of a loaded wheel. */
 if(f->wheel_feedback_valid){
  float lead_cap=f->measured_speed_mm_s+PATH_SPEED_LEAD_MM_S;
  if(f->speed_mm_s>lead_cap+.01f)f->limit_flags|=PATH_LIMIT_SPEED_LEAD;
  if(f->speed_mm_s>lead_cap){
   /* The cut stays immediate; the plan stops pushing (no negative carry). */
   f->accel_plan=fminf(f->accel_plan,fmaxf(0,(lead_cap-before_speed)/dt));
   f->speed_mm_s=lead_cap;
  }
 }
 /* Feed-forward gets the acceleration the reference really had this tick:
    equal to the plan unless a cap cut it, then the cut (as FW104). */
 f->accel_state=(f->speed_mm_s-before_speed)/dt;
 float limit=f->speed_mm_s/(ROBOT_TRACK_WIDTH_MM*.5f+5);
 if(!CruiseCorners())limit=fminf(limit,PATH_YAW_MAX_RAD_S*YawScale());
 float preview=PreviewCurvature(q,arc,progress,f->speed_mm_s);
 float heading_gain=CruiseCorners()?PATH_CRUISE_HEADING_GAIN:PATH_HEADING_GAIN;
 float correction=fminf(PATH_CROSS_GAIN,PATH_CROSS_STIFFNESS/fmaxf(1,f->speed_mm_s))*cross;
 if(f->warning_only){
  float lookahead=PATH_RECOVERY_LOOKAHEAD_MM+PATH_RECOVERY_PREVIEW_S*f->speed_mm_s;
  correction=heading_gain*atan2f(cross,lookahead);
  limit=fminf(limit,(1-PATH_RECOVERY_WHEEL_MIN_RATIO)*f->speed_mm_s/(ROBOT_TRACK_WIDTH_MM*.5f));
 }
 float w=Clamp(f->speed_mm_s*preview+heading_gain*error-correction,-limit,limit);
 /* Outward error has the opposite sign to curvature. */
 if(CruiseCorners()&&f->yaw_feedback_valid&&
    k*cross < -fabsf(k)*PATH_TURN_LAG_CROSS_MM){
  float lag=w-f->measured_yaw_rate_rad_s;
  if(k*lag>0){
   f->yaw_compensation_rad_s=Clamp(PATH_TURN_LAG_GAIN*lag,-PATH_TURN_LAG_MAX_RAD_S,PATH_TURN_LAG_MAX_RAD_S);
   w=Clamp(w+f->yaw_compensation_rad_s,-limit,limit);
  }
 }

 float yaw_slew=CruiseCorners()?PATH_CRUISE_YAW_SLEW_RAD_S2:PATH_YAW_SLEW_RAD_S2;
 f->omega=Clamp(Clamp(w,f->omega-yaw_slew*dt,f->omega+yaw_slew*dt),-limit,limit);
 f->left_mm_s=f->speed_mm_s-f->omega*ROBOT_TRACK_WIDTH_MM*.5f;
 f->right_mm_s=f->speed_mm_s+f->omega*ROBOT_TRACK_WIDTH_MM*.5f;
}
void PathFollow_StepSpeed(PathFollower *f,const NavCell *p,unsigned n,FollowPose pose,float speed){PathFollow_StepTimed(f,p,n,pose,speed,.02f);}
void PathFollow_Step(PathFollower *f,const NavCell *p,unsigned n,FollowPose pose){PathFollow_StepTimed(f,p,n,pose,20,.02f);}
