#include "planner.h"
extern "C" {
Policy* make(const double*d){return new Policy(Reader{d});}
void drop(Policy* p){delete p;}
void advance(Policy* p,const double*s,int n,const V*a,double*out){
    World w(*p,p->read({s}));
    for(int i=0;i<n;i++)w.step(a[i]);
    auto u=w.read();
    *out++=u.p.x;*out++=u.p.y;*out++=u.v.x;*out++=u.v.y;
    for(auto b:u.b){*out++=b.p.x;*out++=b.p.y;*out++=b.a;*out++=b.v.x;*out++=b.v.y;*out++=b.w;}
}
int plan(Policy* p,const double*s,int step,int limit,V*a){
    auto path=p->plan(p->read({s}),step,limit);
    int n=min<int>(path.size(),limit-step);
    copy_n(path.begin(),n,a);
    return n;
}
}
