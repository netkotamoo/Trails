#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>
#include <glm/glm.hpp>

namespace parkgen {
using V = glm::dvec3;
constexpr int nx=1100, nz=1400;
constexpr double dx=160./(nx-1), dz=210./(nz-1), pi=3.14159265358979323846;
inline double sat(double v) { return std::clamp(v,0.,1.); }
inline double step(double a,double b,double v) { double t=sat((v-a)/(b-a)); return t*t*(3-2*t); }
inline double window(double a,double b,double c,double d,double u) {return step(a,b,u)*(1-step(c,d,u));}
inline double hash(int x,int z) {
  uint32_t h=uint32_t(x)*374761393u+uint32_t(z)*668265263u;
  h=(h^(h>>13))*1274126177u; return (h^(h>>16))/4294967296.;
}
inline double noise(double x,double z) {
  int i=int(floor(x)),j=int(floor(z)); double u=step(0,1,x-i),v=step(0,1,z-j);
  double a=hash(i,j),b=hash(i+1,j),c=hash(i,j+1),d=hash(i+1,j+1);
  return a+(b-a)*u+(c-a)*v+(a-b-c+d)*u*v;
}
inline V linear(unsigned rgb) {
  auto component=[](unsigned b){double v=(b&255)/255.;return v<=.04045?v/12.92:pow((v+.055)/1.055,2.4);};
  return {component(rgb>>16),component(rgb>>8),component(rgb)};
}
inline uint8_t byte(double v){return uint8_t(lround(255*sat(v)));}
inline uint8_t srgb(double v){return byte(v<=.0031308?12.92*v:1.055*pow(v,1./2.4)-.055);}
struct Line {
  double cx,amp,freq,phase,w,start,end;
  double x(double z)const{return cx+amp*sin(z*freq+phase);}
  double slope(double z)const{return amp*freq*cos(z*freq+phase);}
};
constexpr Line lines[]={{-50,9,.052,.4,3.4,-100,52},{-12,7,.047,2.2,3.8,-104,100},
                        {28,6.5,.043,4.1,4.2,-104,100},{62,5,.04,1.3,2.6,-64,100}};
enum Shape {table,gap,roller,berm,hip,bowl,stepup,mound,pad};
enum Wood {none,bridge,road,wall,kicker,walk,boardwalk,skinny,logs};
struct Feature {int line; double z; Shape type; double len,w,h; int side=1; Wood wood=none;
  double scale=1,x=0,rot=0;};
constexpr Feature features[]={
 {1,-98,table,8,5,2.8},{1,-86,table,6,4.2,2},{2,-88,table,12,3.6,2.7},
 {1,-72,mound,9,3.2,.35,1,bridge},{1,-60,table,9,3.6,2.4},{0,-70,berm,22,3.4,3.4},
 {2,-58,gap,14,3.4,2.8},{0,-45,roller,32,3.6,1.15},{1,-38,table,5,3.4,1.5,1,wall,.85},
 {2,-33,table,11,3.6,2.5},{0,-22,hip,8,3.2,3.6},{1,-20,mound,9,3.2,.25,1,road},
 {1,-4,table,6,3.6,1.8,1,wall,1.15},{0,-2,berm,24,3.4,3,-1},{2,8,gap,18,3.8,3.4},
 {1,14,mound,8,3.2,.25,1,kicker},{0,18,table,8,3.4,2.4},{1,30,hip,8,3.4,3},
 {2,36,stepup,6,3.8,3},{0,40,roller,28,3.6,1},{2,66,bowl,28,3,3.6},
 {3,-30,roller,24,2.6,.8},{3,10,table,7,2.6,1.8},{3,45,berm,18,2.8,2.4,-1},
 {1,56,table,8,3.4,2.4},{1,80,roller,20,3.2,.9},{2,88,table,10,3.6,2.2},
 {-1,58,mound,4,2,.4,1,walk,1,-55,.3},{-1,64,pad,12,6,.3,1,none,1,-42},
 {-1,63,mound,4,2,.4,1,walk,1,-28,-.5},{-1,74,mound,4,2,.4,1,boardwalk,1,-40,.1},
 {-1,83,mound,4,2,.4,1,skinny,1,-50,.2},{-1,90,mound,4,2,.4,1,logs,1,-62,-.3},
 {-1,92,mound,4,2,.4,1,skinny,.8,-33,.5}};
struct Pose {
  Feature f; double x,rot,s,c,reach;
  explicit Pose(Feature a):f(a),x(a.x+(a.line<0?0:lines[a.line].x(a.z))),
    rot(a.rot+(a.line<0?0:atan(lines[a.line].slope(a.z)))),s(sin(rot)),c(cos(rot)),
    reach(a.len+a.h*4.5+a.w*2.6+14+(a.type==bowl?a.len:0)){}
};
struct Sample {double h=0,cut=0,g=0,b=0;
  void add(double lift,double gravel,double bank){h=std::max(h,lift);g=std::max(g,gravel);b=std::max(b,bank);}
};
inline void evaluate(const Pose& p,double x,double z,Sample& out) {
  auto f=p.f; double X=x-p.x,Z=z-f.z;
  if(X*X+Z*Z>=p.reach*p.reach)return;
  double u=X*p.s+Z*p.c,v=X*p.c-Z*p.s,av=abs(v),R=f.len*.5,w=f.w,H=f.h;
  if(f.type==bowl){
    double r=hypot(X,Z),e=(r-1.18*R)/(.3*R);
    out.cut-=2.1*(1-step(.45*R,.95*R,r));
    out.add(H*(.7-.3*cos(atan2(Z,X)+1.2))*exp(-e*e),1-step(R,1.22*R,r),1-step(1.35*R,1.9*R,r));
  }else if(f.type==mound){
    double g=exp(-1.1*(u*u/(R*R)+v*v/(w*w)));out.add(H*g,.8*step(.45,.8,g),step(.03,.3,g));
  }else if(f.type==pad){
    double r=hypot(X,Z*1.15),g=1-step(.8*R,R,r);out.add(.25*g,.9*g,1-step(1.1*R,1.6*R,r));
  }else if(f.type==roller){
    if(abs(u)>=R+1.5)return;
    double e=window(-R-1,-R+1.5,R-1.5,R+1,u);
    out.add(H*.5*(1-cos(2*pi*(u+R)/5.2))*e*(1-step(.85*w,1.45*w,av)),
            e*(1-step(.95*w,1.15*w,av)),e*(1-step(1.35*w,2.4*w,av)));
  }else if(f.type==berm){
    if(abs(u)>=R+2)return;
    double s=(v-f.side*(w*.2+2.6*(1-u*u/(R*R))))*f.side,t=(s+w)/w;
    double e=window(-R-1.5,-R+2,R-2,R+1.5,u);
    out.add(H*pow(std::max(0.,sin(pi*sat((u+R)/(2*R)))),.7)*(t<=0?0:t<1?pow(t,1.8):1-step(.2,1.7,s)),
            e*window(-w-.4,-w+.8,.9,2.1,s),e*window(-w-1.8,-w,1.6,3.4,s));
  }else{
    if(f.type==hip)u+=.55*v;
    double a=-R-(f.type==stepup?H*2.2+1:H*2.7+1.2);
    double b=R+(f.type==stepup?1+H*.35:H*(f.type==gap?3.7:3.6)+2);
    double pr=window(a,-R,R,b,u),mask=1;
    if(f.type==gap){
      pr=std::max(window(a,-R,-R,-R+.8,u),.92*window(R-.5,R+.5,R+1,b,u));
      mask-=.55*window(-R+.8,-R+2,R-2,R-.5,u);
    }
    out.add(H*pr*(1-step(.75*w,1.35*w,av)),window(a-.4,a+1.6,b-1.6,b+.4,u)*mask*(1-step(.92*w,1.12*w,av)),
            window(a-1.8,a+.2,b-.4,b+1.8,u)*(1-step(1.3*w,2.3*w,av)));
  }
}
struct Field {
  std::vector<float> h=std::vector<float>(nx*nz);
  std::vector<uint8_t> g,b,grain,color;
  std::vector<Pose> poses;
  Field():g(nx*nz),b(nx*nz),grain(nx*nz),color(nx*nz*3){
    for(auto f:features)poses.emplace_back(f);
    for(int j=0;j<nz;j++){
      double z=-105+j*dz,t=(z+105)/210,s=t*5,fl=floor(s);
      double base=22*(1-.5*t-.1*(fl+step(.72,1,s-fl))),cx[4],inv[4],ef[4];
      for(int l=0;l<4;l++){auto L=lines[l];cx[l]=L.x(z);inv[l]=1/hypot(1.,L.slope(z));ef[l]=window(L.start-2,L.start+3,L.end-3,L.end+2,z);}
      for(int i=0;i<nx;i++){
        int k=j*nx+i;double x=-80+i*dx,n=noise(x*2.3,z*2.3),lift=0;Sample q;
        for(int l=0;l<4;l++){
          double d=abs(x-cx[l])*inv[l]+(n-.5)*.9,w=lines[l].w,e=(d-w-.9)/1.1;
          q.add(0,(1-step(.78*w,w,d))*ef[l],(1-step(w+3.2*.45,w+3.2,d))*ef[l]);
          if(e*e<9)lift+=.3*exp(-e*e)*ef[l];
        }
        for(const auto& p:poses)evaluate(p,x,z,q);
        double mx=x/34,mz=(z+96)/11;
        h[k]=float(base+.9*sin(x*.045+z*.03)+1.4*(noise(x*.022+40,z*.022+9)-.5)+4.2*exp(-mx*mx-mz*mz)+lift+q.h+q.cut
             +(noise(x*4.1+11,z*4.1+3)-.5)*(.07*(1-q.g)+.022*q.g)+(noise(x*1.1+5,z*1.1+17)-.5)*.14*(1-q.g));
        g[k]=byte(q.g);b[k]=byte(std::max(q.b,q.g));grain[k]=byte(noise(x*9.5+3,z*9.5+7));
      }
    }
    V grass=linear(0xa9cf9d),earth=linear(0xa98066),agg=linear(0xeceae6);
    int R=int(lround(.9/dx));
    for(int j=0;j<nz;j++)for(int i=0;i<nx;i++){
      int k=j*nx+i;auto at=[&](int a,int b0){return double(h[std::clamp(b0,0,nz-1)*nx+std::clamp(a,0,nx-1)]);};
      double sx=(at(i+1,j)-at(i-1,j))/((i==0||i==nx-1?1:2)*dx);
      double sz=(at(i,j+1)-at(i,j-1))/((j==0||j==nz-1?1:2)*dz);
      double cav=(at(i-R,j)+at(i+R,j)+at(i,j-R)+at(i,j+R))*.25-h[k];
      double ao=1-std::clamp(cav*.72,0.,.5)+std::clamp(-cav*.12,0.,.05);
      double n=grain[k]/255.,m=g[k]/255.,e=std::max(sat(b[k]*1.15/255),sat(hypot(sx,sz)*1.1-.28)*.5*(1-m));
      V col=glm::mix(glm::mix(grass*(.93+.14*n),earth*(.9+.2*n),e),agg*(.94+.08*n),m)*ao;
      for(int ch=0;ch<3;ch++)color[3*k+ch]=srgb(col[ch]);
    }
  }
  int nearest(double x,double z)const{return std::clamp(int(lround((z+105)/dz)),0,nz-1)*nx+std::clamp(int(lround((x+80)/dx)),0,nx-1);}
  double height(double x,double z)const{
    double a=std::clamp((x+80)/dx,0.,double(nx-1)),b0=std::clamp((z+105)/dz,0.,double(nz-1));
    int i=std::min(int(a),nx-2),j=std::min(int(b0),nz-2),k=j*nx+i;
    return glm::mix(glm::mix(double(h[k]),double(h[k+1]),a-i),glm::mix(double(h[k+nx]),double(h[k+nx+1]),a-i),b0-j);
  }
};
}
