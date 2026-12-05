#pragma once
#include "park_field.hpp"
#include "world/map_data.hpp"
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>
#include <map>
#include <array>

namespace parkgen {
struct Rng {uint32_t seed; double operator()(){seed=1664525u*seed+1013904223u;return seed/4294967296.;}};
using M=glm::dmat4;
inline M translate(V p){return glm::translate(M(1),p);}
inline M scale(V p){return glm::scale(M(1),p);}
inline M rx(double a){return glm::rotate(M(1),a,V(1,0,0));}
inline M ry(double a){return glm::rotate(M(1),a,V(0,1,0));}
inline M rz(double a){return glm::rotate(M(1),a,V(0,0,1));}
struct Face {V a,b,c;};
using Faces=std::vector<Face>;
inline Faces cylinder(double bottom,double top,int sides){
  Faces fs;
  for(int i=0;i<sides;i++){
    auto ring=[&](int j,double r,double y){double a=2*pi*j/sides;return V(r*sin(a),y,r*cos(a));};
    V a=ring(i,bottom,-.5),b=ring(i+1,bottom,-.5),c=ring(i+1,top,.5),d=ring(i,top,.5);
    fs.push_back({a,b,d});fs.push_back({V(0,-.5,0),b,a});
    if(top>0){fs.push_back({b,c,d});fs.push_back({V(0,.5,0),d,c});}
  }return fs;
}
inline Faces cube(){
  Faces fs;for(int axis=0;axis<3;axis++)for(int side:{-1,1}){
    V p(0),u(0),v(0);p[axis]=side*.5;u[(axis+1)%3]=.5;v[(axis+2)%3]=side*.5;
    fs.push_back({p-u-v,p+u-v,p+u+v});fs.push_back({p-u-v,p+u+v,p-u+v});
  }return fs;
}
inline Faces ico(double r,double jitter,uint32_t seed){
  const double t=(1+sqrt(5.))*.5;
  const V v[]={{-1,t,0},{1,t,0},{-1,-t,0},{1,-t,0},{0,-1,t},{0,1,t},{0,-1,-t},{0,1,-t},{t,0,-1},{t,0,1},{-t,0,-1},{-t,0,1}};
  const int idx[][3]={{0,11,5},{0,5,1},{0,1,7},{0,7,10},{0,10,11},{1,5,9},{5,11,4},{11,10,2},{10,7,6},{7,1,8},{3,9,4},{3,4,2},{3,2,6},{3,6,8},{3,8,9},{4,9,5},{2,4,11},{6,2,10},{8,6,7},{9,8,1}};
  Rng rng{seed};std::map<std::array<int,3>,V> cache;Faces fs;
  auto vertex=[&](V p){p=r*glm::normalize(p);std::array<int,3> key{int(lround(p.x*1000)),int(lround(p.y*1000)),int(lround(p.z*1000))};
    auto [it,fresh]=cache.emplace(key,p);if(fresh){V d{rng()-.5,rng()-.5,rng()-.5};it->second+=jitter*d;}return it->second;};
  for(auto& f:idx){
    V a=v[f[0]],b=v[f[1]],c=v[f[2]],ab=(a+b)*.5,bc=(b+c)*.5,ca=(c+a)*.5;
    for(auto tri:{Face{ab,ca,a},Face{ab,bc,ca},Face{b,bc,ab},Face{bc,c,ca}})
      fs.push_back({vertex(tri.a),vertex(tri.b),vertex(tri.c)});
  }return fs;
}
struct Props {
  Field& f;std::vector<float> ground;
  std::vector<trails::mapfmt::DecorationVertex> vertices;
  M frame{1};Rng woodTint{1234};
  explicit Props(Field& field):f(field),ground(f.h){}
  void emit(const Faces& fs,M m,V color,double jitter=0,uint32_t seed=1){
    Rng rand{seed};
    for(auto tri:fs){V col=color*(1+(rand()-.5)*jitter);
      uint8_t r=srgb(col.r),g=srgb(col.g),b=srgb(col.b);
      for(auto p:{tri.a,tri.b,tri.c}){V q=m*glm::dvec4(p,1);vertices.push_back({int16_t(lround(q.x*64)),int16_t(lround(q.y*64)),int16_t(lround(q.z*64)),r,g,b});}
    }
  }
  // Fill complete deck spans for the wheel rays; gaps between individual planks are visual only.
  void rideQuad(M m,V col){
    V c=m*glm::dvec4(0,.5,0,1),u=m*glm::dvec4(.5,0,0,0),v=m*glm::dvec4(0,0,.5,0);
    double det=u.x*v.z-u.z*v.x;if(abs(det)<1e-8)return;
    int i0=f.nearest(c.x-abs(u.x)-abs(v.x),0)%nx,i1=f.nearest(c.x+abs(u.x)+abs(v.x),0)%nx;
    int j0=f.nearest(0,c.z-abs(u.z)-abs(v.z))/nx,j1=f.nearest(0,c.z+abs(u.z)+abs(v.z))/nx;
    for(int j=j0;j<=j1;j++)for(int i=i0;i<=i1;i++){
      double x=-80+i*dx-c.x,z=-105+j*dz-c.z,a=(x*v.z-z*v.x)/det,b=(u.x*z-u.z*x)/det;
      int k=j*nx+i;float y=float(c.y+a*u.y+b*v.y);
      if(abs(a)<=1&&abs(b)<=1&&y>ground[k]){
        ground[k]=y;for(int ch=0;ch<3;ch++)f.color[k*3+ch]=srgb(col[ch]);
      }
    }
  }
  void box(V p,V size,double yaw=0,double pitch=0,double roll=0,bool fence=false){
    static const Faces mesh=cube();emit(mesh,frame*translate(p)*ry(yaw)*rx(pitch)*rz(roll)*scale(size),
      fence?linear(0xdfe4e7)*.95:linear(0xe3c28d)*(.82+woodTint()*.2));
  }
  void beam(V a,V b,double w,bool cyl=false,bool fence=false,bool ride=false){
    static const Faces boxes=cube(),round=cylinder(.5,.5,9);
    V d=b-a;double len=glm::length(d);auto q=glm::dquat(cyl?V(0,1,0):V(0,0,1),d/len);
    M m=frame*translate((a+b)*.5)*glm::mat4_cast(q)*scale(cyl?V(w,len,w):V(w,w,len));
    V col=fence?linear(0xdfe4e7)*.95:linear(0xe3c28d)*(.8+woodTint()*.2);
    emit(cyl?round:boxes,m,col);
    if(ride)rideQuad(frame*translate((a+b)*.5)*ry(atan2(d.x,d.z))*rx(-atan2(d.y,hypot(d.x,d.z)))*scale(V(w,w,len)),col);
  }
  void deck(V a,V b,double width,double plank=.27){
    V d=b-a;double len=glm::length(d),yaw=atan2(d.x,d.z),pitch=-atan2(d.y,hypot(d.x,d.z));
    int n=std::max(1,int(lround(len/(plank+.03))));
    for(int i=0;i<n;i++)box(a+d*((i+.5)/n),{width,.08,plank},yaw,pitch);
    rideQuad(frame*translate((a+b)*.5)*ry(yaw)*rx(pitch)*scale(V(width,.08,len)),linear(0xe3c28d)*.88);
  }
  void walkway(std::vector<glm::dvec2> path,double w,double y0,double y1){
    double len=0,acc=0;for(size_t i=1;i<path.size();i++)len+=glm::length(path[i]-path[i-1]);
    for(size_t i=1;i<path.size();i++){
      auto d=path[i]-path[i-1];double l=glm::length(d);
      V a(path[i-1].x,glm::mix(y0,y1,acc/len),path[i-1].y);acc+=l;
      V b(path[i].x,glm::mix(y0,y1,acc/len),path[i].y),right(d.y/l,0,-d.x/l);
      deck(a,b,w,.25);
      for(int side:{-1,1}){
        V support=right*(side*w*.36)-V(0,.17,0),off=right*(side*w*.42);
        beam(a+support,b+support,.13);
        int n=std::max(1,int(lround(l/2.4)));
        for(int j=(i==1?0:1);j<=n;j++){V p=glm::mix(a,b,double(j)/n)+off;
          box(p-V(0,.9,0),{.16,2,.16});box(p+V(0,.5,0),{.1,1,.1});}
        for(double y:{.5,.95})beam(a+off+V(0,y,0),b+off+V(0,y,0),y>.5?.08:.06);
      }
    }
  }
  void timber(){
    for(auto p:f.poses){auto w=p.f.wood;if(w==none)continue;
      double ax=w==wall?4.6:0,x=p.x+ax*p.c,z=p.f.z-ax*p.s,sc=p.f.scale;
      double pitch=atan((f.height(x-3*p.s,z-3*p.c)-f.height(x+3*p.s,z+3*p.c))/6.);
      frame=translate({x,f.height(x,z)+.02-(p.f.type==mound?p.f.h*.95:0),z})*ry(p.rot)*rx(pitch*(w==wall?.8:1))*scale(V(w==wall||w==walk?1.:sc));
      if(w==bridge||w==road){
        bool roadGap=w==road;double y=roadGap?1.7:1.25,a=roadGap?-4.6:-3.6,b=roadGap?4:3.6,width=roadGap?3:2.6;
        deck({0,y,a},{0,y,b},width);deck({0,.05,roadGap?-10.:-8.},{0,y,a},width);deck({0,y,b},{0,roadGap?.05:.6,roadGap?8.5:5.6},width);
        for(double s:{-1.,0.,1.}){double xx=s*(roadGap?1.2:1.);beam({xx,y-.17,a},{xx,y-.17,b},.16);}
        for(int j=0;j<4;j++)for(int s:{-1,1})box({s*(width*.5-.1),y-.95,glm::mix(a,b,j/3.)},{.18,2.7,.18});
        for(int s:{-1,1}){double xx=s*(roadGap?1.4:1.4);beam({xx,y+.5,a},{xx,y+.5,b},.1);
          if(!roadGap)for(double zz:{-3.5,0.,3.5})box({xx,y+.5,zz},{.1,1,.1});}
      }else if(w==wall){
        double len=9*sc;auto old=frame;frame*=rz(-.36);
        for(int r=0;r<14;r++)box({0,.16+r*4.4/14,r*.14},{.1,4.4/14-.03,len-r*.28});
        for(int i=-3;i<=3;i++){double zz=i*len/6.2+.5;box({.2,2.2,zz},{.16,4.4,.16});
          beam({.2,4.048,zz},{2.9,-.4,zz},.14);if(i%2==0)beam({.2,1.98,zz},{2,-.4,zz+.8},.1);}
        for(double yy:{.9,2.2,3.5})box({.3,yy,.4},{.12,.14,len+.4});frame=old;
        for(int i=0;i<6;i++){V pt(-2+i*.38,.06+pow(i/5.,2.2)*.75,.2),sz(.42,.07,len);
          double roll=-(.02+i*.1);box(pt,sz,0,0,roll);rideQuad(frame*translate(pt)*rz(roll)*scale(sz),linear(0xe3c28d));}
        box({-1,-.35,.2},{2.4,.1,len+.4});
      }else if(w==kicker){
        auto point=[](int i){double t=i/9.;return V(0,.05+pow(t,2.1)*2.5,-5+t*7.5);};
        for(int i=0;i<9;i++){V a=point(i),b=point(i+1);deck(a,b,2.9);
          for(double xx:{-1.5,1.5})box((a+b)*.5+V(xx,-.3,0),{.1,.6,glm::length(b-a)},0,-atan2(b.y-a.y,b.z-a.z));}
        for(int i=1;i<9;i+=2)for(double xx:{-1.3,0.,1.3}){V a=point(i);box({xx,a.y/2-.2,a.z},{.15,a.y+.5,.15});}
        box({0,2.9,2.3},{3,1,.12});
      }else if(w==walk)walkway({{0,-8*sc},{0,-2},{2.5,4},{2.5,10*sc}},1.7,.8,1.4);
      else if(w==boardwalk){
        walkway({{0,-12},{0,-4},{7,2},{7,10},{1,17},{-5,19}},2,1.5,.45);
        walkway({{0,-4},{-9,-6},{-16,-4.5}},1.6,1.4,.95);walkway({{7,6},{14,8},{20,14}},1.4,1.1,.7);
      }else if(w==skinny){
        double y=.75*sc;V pts[]={{0,y,-7},{0,y,0},{3,y+.15,3},{3,y+.2,8}};
        for(int i=1;i<4;i++)beam(pts[i-1],pts[i],.38,false,false,true);
        for(V a:pts)box({a.x,a.y/2-.4,a.z},{.22,a.y+.8,.22});
        for(int s:{-1,1}){beam({s*4.,.7,-4},{-s*4.,1.05,4},.34,false,false,true);
          for(double zz:{-4.,4.})box({s*4.,.2,zz},{.2,1.6,.2});}
        V pt(-3.5,.9,7),sz(2.6,.12,2.6);box(pt,sz);rideQuad(frame*translate(pt)*scale(sz),linear(0xe3c28d));
        for(double xx:{-4.6,-2.4})for(double zz:{6.,8.})box({xx,.2,zz},{.16,2,.16});
      }else{
        V pts[]={{-5,.55,-8},{-5,.6,0},{-5,.6,.3},{-1.5,.75,5},{-1.2,.8,5.2},{3.5,.9,6},{2,.5,-7},{2.4,.5,2},{3.3,.5,-6},{3.7,.5,4},{4.6,.5,-5},{4.9,.5,5},{2.2,1.05,-6.5},{3.9,1.05,-2}};
        for(int i=0;i<14;i+=2)beam(pts[i],pts[i+1],.5,true,false,true);
        for(int i:{0,1,3,5})box({pts[i].x,.2,pts[i].z},{.4,1.2,.4});
      }
    }
    frame=M(1);glm::dvec2 path[]={{-78.8,36},{-78.8,103.5},{-56,103.8},{-8,103.8}};V prev;
    for(int i=0;i<3;i++){
      int n=int(lround(glm::length(path[i+1]-path[i])/2.6));
      for(int j=(i?1:0);j<=n;j++){auto q=glm::mix(path[i],path[i+1],double(j)/n);V p(q.x,f.height(q.x,q.y),q.y);
        box(p+V(0,.55,0),{.09,1.3,.09},0,0,0,true);
        if(i||j)for(double y:{.45,.85})beam(prev+V(0,y,0),p+V(0,y,0),.035,false,true);prev=p;}
    }
  }
  void scatter(){
    Rng rand{777};struct Spot{double x,z,s,r,sy;int kind;};std::vector<Spot> trees,rocks;
    for(int guard=0;guard<60000&&trees.size()<340;guard++){
      double x=(rand()-.5)*154,z=(rand()-.5)*204,d=std::min(80-abs(x),105-abs(z));
      if(rand()>(d<12?.95:d<22?.18:.025)||f.b[f.nearest(x,z)]>3||(x<-75&&z>30))continue;
      bool near=false;for(size_t i=0;i<f.poses.size();i++){auto& p=f.poses[i];if(i>=21&&i<27)continue;
        if(hypot(x-p.x,z-p.f.z)<p.f.len*.5+9){near=true;break;}}
      for(auto t:trees)if(abs(t.x-x)<3&&abs(t.z-z)<3)near=true;
      if(!near)trees.push_back({x,z,.8+rand()*.7,rand()*6.28,1,rand()<.4?0:1});
    }
    const Faces crowns[]={ico(2.7,.5,7),ico(1.8,.4,11),ico(1.5,.4,15)};
    const Faces cone=cylinder(1,0,7),pineTrunk=cylinder(.32,.22,6),roundTrunk=cylinder(.4,.28,6);
    for(int kind:{0,1})for(auto t:trees)if(t.kind==kind){
      M m=translate({t.x,f.height(t.x,t.z)-.15,t.z})*ry(t.r)*scale(V(t.s));double k=.9+rand()*.2;
      if(!kind){
        emit(pineTrunk,m*translate({0,.9,0})*scale({1,1.8,1}),linear(0x7a5b45)*k);
        const double layers[][3]={{2.5,3,2.2},{2,2.9,3.9},{1.45,2.8,5.5},{.9,2.4,7}};
        for(int i=0;i<4;i++){auto l=layers[i];emit(cone,m*translate({0,l[2],0})*scale({l[0],l[1],l[0]}),linear(i%2?0x86a982:0x7aa077)*k,.1,i+3);}
      }else{
        emit(roundTrunk,m*translate({0,1.6,0})*scale({1,3.2,1}),linear(0x7d5e47)*k);
        V offsets[]={{0,5.2,0},{1.3,6.6,.6},{-1.4,4.4,-.8}};unsigned cols[]={0x9bbd8c,0xa7c697,0x8fb283};
        for(int i=0;i<3;i++)emit(crowns[i],m*translate(offsets[i]),linear(cols[i])*k,.14,9+i*4);
      }
    }
    for(int guard=0;guard<20000&&rocks.size()<110;guard++){
      double x=(rand()-.5)*152,z=(rand()-.5)*202;int k=f.nearest(x,z);
      if(!((f.b[k]>10&&f.g[k]<160)||rand()<.07)||rand()<.5)continue;
      rocks.push_back({x,z,.35+pow(rand(),2)*1.2,rand()*6,.55+rand()*.35,0});
    }
    for(int i:{0,1,28}){auto p=f.poses[i];bool island=p.f.type==pad;for(int j=0;j<(island?16:11);j++){
      double a=rand()*6.28,d=island?1.3+rand()*4.8:5+rand()*6.5;
      rocks.push_back({p.x+cos(a)*d,p.f.z+sin(a)*d*.9,.5+rand()*(island?1.5:1.1),rand()*6,.6+rand()*.4,0});}}
    Faces rock=ico(1,.35,5);for(auto r:rocks){double ax=rand()*.6,az=rand()*.6,sz=.8+rand()*.4,k=.9+rand()*.1;
      emit(rock,translate({r.x,f.height(r.x,r.z)+r.s*r.sy*.25,r.z})*rx(ax)*ry(r.r)*rz(az)*scale({r.s,r.s*r.sy,r.s*sz}),linear(0xe9e8e4)*k);}
  }
};
}
