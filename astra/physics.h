#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <ctime>
#include <deque>
#include <limits>
#include <memory>
#include <queue>
#include <random>
#include <utility>
#include <vector>
using namespace std;
constexpr double pi=3.141592653589793;
struct V{
    double x=0,y=0;
    V operator+(V b)const{return {x+b.x,y+b.y};}
    V operator-(V b)const{return {x-b.x,y-b.y};}
    V operator-()const{return {-x,-y};}
    V operator*(double k)const{return {x*k,y*k};}
    V operator/(double k)const{return {x/k,y/k};}
    double dot(V b)const{return x*b.x+y*b.y;}
    double cross(V b)const{return x*b.y-y*b.x;}
    double sq()const{return dot(*this);}
    double len()const{return sqrt(sq());}
    V unit()const{return *this/max(len(),1.e-12);}
    V cap(double r=1.)const{return *this*(r/max(r,len()));}
    V perp()const{return {-y,x};}
    V rot(V z)const{return {x*z.x-y*z.y,y*z.x+x*z.y};}
    V inv()const{return {x,-y};}
};
V polar(double a){return {cos(a),sin(a)};}
using Poly=vector<V>;
using Path=vector<V>;
double sq(double x){return x*x;}
double dist(V p,V a,V b){
    V t=b-a;
    return (p-a-t*clamp((p-a).dot(t)/max(1.e-15,t.sq()),0.,1.)).len();
}
double clearance(V p,const Poly &poly){
    double d=1e6;
    V a=poly.back();
    bool l=false,r=false;
    for(V b:poly){
        d=min(d,dist(p,a,b));
        double k=(b-a).cross(p-a);
        l|=k<0;
        r|=k>0;
        a=b;
    }
    return (l&&r)?d:-d;
}

struct cpSpace;
struct cpBody;
struct cpShape;
struct Transform{double a,b,c,d,tx,ty;};
extern "C" {
cpSpace* cpSpaceNew();
void cpSpaceFree(cpSpace*);
void cpSpaceSetDamping(cpSpace*,double);
void cpSpaceSetIterations(cpSpace*,int);
void cpSpaceSetCollisionSlop(cpSpace*,double);
cpBody* cpSpaceGetStaticBody(cpSpace*);
void cpSpaceStep(cpSpace*,double);
cpBody* cpSpaceAddBody(cpSpace*,cpBody*);
cpShape* cpSpaceAddShape(cpSpace*,cpShape*);
cpBody* cpBodyNew(double,double);
void cpBodyFree(cpBody*);
void cpBodySetVelocity(cpBody*,V);
void cpBodySetPosition(cpBody*,V);
void cpBodySetForce(cpBody*,V);
void cpBodySetAngle(cpBody*,double);
void cpBodySetAngularVelocity(cpBody*,double);
V cpBodyGetVelocity(cpBody*);
V cpBodyGetPosition(cpBody*);
double cpBodyGetAngle(cpBody*);
double cpBodyGetAngularVelocity(cpBody*);
cpShape* cpPolyShapeNew(cpBody*,int,const V*,Transform,double);
cpShape* cpSegmentShapeNew(cpBody*,V,V,double);
cpShape* cpCircleShapeNew(cpBody*,double,V);
void cpShapeSetFriction(cpShape*,double);
void cpShapeFree(cpShape*);
double cpMomentForPoly(double,int,const V*,V,double);
double cpAreaForPoly(int,const V*,double);
}

struct Body{
    V p; double a; V v; double w;
    Body stopped()const{return {p+v*.25843,a+.25843*w,{},0};}
    Body()=default;
    Body(V x,double angle,V y,double omega):p(x),a(angle),v(y),w(omega){}
    Body(cpBody*b):Body(cpBodyGetPosition(b),cpBodyGetAngle(b),cpBodyGetVelocity(b),cpBodyGetAngularVelocity(b)){}
};
struct State{
    V p,v;
    vector<Body> b;
};
struct Object{
    double m,I=0,r=0;
    vector<Poly> parts;
    Poly vertices;
    int kind;
    V goal,half;
    double miss(Body b)const{
        V d=b.p-goal,z=polar(b.a); double f=-10;
        for(auto v:vertices){
            V e=d+v.rot(z);
            f=max(f,kind==1?e.sq():max(abs(e.x)-half.x,abs(e.y)-half.y));
        }
        return kind==1?sqrt(f)-half.x:f;
    }
    double gap(V p,Body b)const{
        V u=(p-b.p).rot(polar(-b.a));
        double d=1e6;
        for(auto& poly:parts)d=min(d,clearance(u,poly));
        return d;
    }
};
struct Reader {
    const double *p;
    double get(){return *p++;}
    V point(){return {get(),get()};}
    vector<Poly> polys(){
        vector<Poly> v((int)get());
        for(auto& poly:v){
            int n=get();
            while(n-->0)poly.push_back(point());
        }
        return v;
    }
};
struct Scene {
    V size;
    vector<Poly> walls;
    vector<Object> obj;
    vector<int> goals;
    int n;
    Scene(Reader rd){
        size=rd.point(); walls=rd.polys(); n=rd.get(); obj.resize(n);
        for(auto& o:obj){
            o.m=rd.get(); o.parts=rd.polys();
            double A=0;
            for(auto&p:o.parts)A+=abs(cpAreaForPoly(p.size(),p.data(),0));
            for(auto&p:o.parts){
                double a=abs(cpAreaForPoly(p.size(),p.data(),0));
                o.I+=cpMomentForPoly(o.m*a/A,p.size(),p.data(),{},0);
                for(auto v:p){
                    o.r=max(o.r,v.len());
                    o.vertices.push_back(v);
                }
            }
            o.kind=rd.get(); o.goal=rd.point();o.half=rd.point();
            if(o.kind)goals.push_back(&o-obj.data());
        }
    }
    State read(Reader rd)const{
        State s;
        s.p=rd.point(); s.v=rd.point();
        for(int i=0;i<n;i++)s.b.push_back({rd.point(),rd.get(),rd.point(),rd.get()});
        return s;
    }
    double fixed(V p)const{
        double d=min(min(p.x,size.x-p.x),min(p.y,size.y-p.y));
        for(auto& w:walls)d=min(d,clearance(p,w));
        return d;
    }
    bool ok(const State&s)const{
        for(int i:goals)if(obj[i].miss(s.b[i])>0||abs(s.b[i].w)>.2||s.b[i].v.len()>.08)return false;
        return true;
    }
};
struct World{
    cpSpace* sp;
    vector<cpBody*> bs;
    vector<cpShape*> sh;
    cpBody* bot;
    World(const Scene&scene,const State&s){
        sp=cpSpaceNew();
        cpSpaceSetIterations(sp,16);cpSpaceSetCollisionSlop(sp,.0005);cpSpaceSetDamping(sp,exp(-4.));
        auto fixed=cpSpaceGetStaticBody(sp);
        auto add=[&](cpShape* h,double f){
            cpShapeSetFriction(h,f);cpSpaceAddShape(sp,h);sh.push_back(h);
        };
        auto poly=[&](cpBody* b,const Poly& p,double f){
            add(cpPolyShapeNew(b,p.size(),p.data(),{1,0,0,1,0,0},0),f);
        };
        for(auto& p:scene.walls)poly(fixed,p,.5);
        auto d=scene.size; V a{0,d.y};
        for(V b:Poly{{0,0},{d.x,0},d,{0,d.y}}){
            add(cpSegmentShapeNew(fixed,a,b,0),.5);a=b;
        }
        for(int i=0;i<scene.n;i++){
            auto& o=scene.obj[i]; auto u=s.b[i];
            auto b=cpBodyNew(o.m,o.I);
            cpBodySetPosition(b,u.p);cpBodySetAngle(b,u.a);
            cpBodySetVelocity(b,u.v);cpBodySetAngularVelocity(b,u.w);
            bs.push_back(cpSpaceAddBody(sp,b));
            for(auto& p:o.parts)poly(b,p,.67);
        }
        bot=cpBodyNew(1,INFINITY);
        cpBodySetPosition(bot,s.p);cpBodySetVelocity(bot,s.v);
        cpSpaceAddBody(sp,bot);
        add(cpCircleShapeNew(bot,.14,{}),.71);
    }
    ~World(){
        cpSpaceFree(sp);
        for(auto h:sh)cpShapeFree(h);
        for(auto b:bs)cpBodyFree(b);
        cpBodyFree(bot);
    }
    State read()const{
        State s;
        s.p=cpBodyGetPosition(bot);s.v=cpBodyGetVelocity(bot);
        s.b.reserve(bs.size());
        for(auto b:bs)s.b.emplace_back(b);
        return s;
    }
    void step(V a){
        a=a.cap();
        for(int k=0;k<12;k++){
            V f=(a-cpBodyGetVelocity(bot))*26;
            cpBodySetForce(bot,f.cap(18.));
            cpSpaceStep(sp,1./60);
        }
    }
};
