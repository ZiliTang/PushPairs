#pragma once
#include "grid.h"

// When the object's circumscribed disk cannot pass between two wall
// faces, estimate the least-width orientation before reaching the mouth.
struct Aperture{
    V mid,axis,local;
    double width,depth;
    double along(V p)const{return (p-mid).dot(axis);}
    double across(V p)const{return (p-mid).cross(axis);}
    double penalty(const Object&o,Body b)const{
        double t=along(b.p),x=t+depth,y=abs(across(b.p));
        double a=abs(axis.cross(local.rot(polar(b.a))));
        double activation=clamp(1.+min(0.,x+o.r)/1.65,0.,1.);
        double release=clamp((depth+o.r-t)/.48,0.,1.);
        double region=clamp((2.5-y)/1.2,0.,1.);
        double progress=max(0.,min(1.,x+o.r+.26));
        return activation*release*region*((1.35+1.4*progress)*o.r*a
                +(.87+.6*progress)*min(1.5,y));
    }
};
struct Profile{
    vector<Aperture> throats,lanes;
    static constexpr int K=720;
    array<double,K> angleCost{};
    double angle(double a)const{
        double k=remainder(a,2*pi)*(K/(2*pi))+K;
        int i=int(k);
        return angleCost[i%K]*(1-(k-i))+angleCost[(i+1)%K]*(k-i);
    }
    void dock(const Object&o){
        if(o.kind!=2)return;
        bool any=false;
        for(int i=0;i<K;i++){
            V z=polar(2*pi*i/K);
            V lo{20,20},hi{-20,-20};
            for(V v:o.vertices){
                auto r=v.rot(z);
                lo={min(lo.x,r.x),min(lo.y,r.y)};
                hi={max(hi.x,r.x),max(hi.y,r.y)};
            }
            V size=(hi-lo)*.5;
            if(size.x<=o.half.x&&size.y<=o.half.y)any=true;
            else angleCost[i]=10;
        }
        if(!any){angleCost.fill(0);return;}
        for(int i=0;i<2*K;i++){
            int a=i%K,b=K-1-a;
            double step=2*pi*o.r/K;
            angleCost[a]=min(angleCost[a],angleCost[(a+K-1)%K]+step);
            angleCost[b]=min(angleCost[b],angleCost[(b+1)%K]+step);
        }
    }
    V local{};
    double thickness=100.;
    void build(const Scene&m,const Object&o,const Field&f,V start){
        dock(o);
        for(auto a:o.vertices)for(auto b:o.vertices){
            if((a-b).len()<.01)continue;
            V d=(a-b).unit();
            double lo=10,hi=-10;
            for(V v:o.vertices){
                lo=min(lo,v.cross(d));hi=max(hi,v.cross(d));
            }
            if(hi-lo<thickness){
                thickness=hi-lo;
                local=d;
            }
        }
        struct Edge{V a,b;};
        vector<Edge> edges;
        for(auto& wall:m.walls){
            V a=wall.back();
            for(V b:wall){
                if((a-b).len()>1.e-8)edges.push_back({a,b});
                a=b;
            }
        }
        auto sz=m.size;
        V a{0,sz.y};
        for(V b:Poly{{0,0},{sz.x,0},sz,{0,sz.y}}){
            edges.push_back({a,b});
            a=b;
        }
        // A continuous wall face may use several edges or convex parts.
        for(int i=0;i<int(edges.size());++i){
            auto& [a,b]=edges[i];
            V u=(b-a).unit();
            for(int j=i+1;j<int(edges.size());++j){
                auto [c,d]=edges[j];
                if(max(abs((c-a).cross(u)),abs((d-a).cross(u)))>.004)continue;
                if((d-c).dot(u)<0)swap(c,d);
                if((c-b).dot(u)>.004||(d-a).dot(u)<-.004)continue;
                if((c-a).dot(u)<0)a=c;
                if((d-b).dot(u)>0)b=d;
                edges.erase(edges.begin()+j);j=i;
            }
        }
        for(int i=0;i<int(edges.size());i++)for(int k=0;k<i;k++){
            auto [a,b]=edges[i];auto [c,d]=edges[k];
            V u=(b-a).unit(),v=(d-c).unit();
            if(abs(v.cross(u))>.16)continue;
            if(v.dot(u)<0){swap(c,d);v=-v;}
            // At a taper the two ends have different widths. Evaluate
            // both faces at the same station on the bisector.
            u=(u+v).unit();
            double low=max(0.,(c-a).dot(u)),high=min((b-a).dot(u),(d-a).dot(u));
            if(high-low<.075)continue;
            double t=(low+high)*.5;
            V p=a+(b-a)*(t/(b-a).dot(u));
            V q=c+(d-c)*((t-(c-a).dot(u))/(d-c).dot(u));
            V center=(p+q)*.5;
            double gap=(q-p).len()-(high-low)*abs(v.cross(u))/v.dot(u);
            if(gap>max(2*o.r+.02,2*thickness+.02)||gap<thickness-.01)continue;
            if(m.fixed(center)<abs(gap)/2-.011)continue;
            if(f.cost(center+u*.18)>f.cost(center-u*.18))u=-u;
            Aperture ap{center,u,local,abs(gap),.5*(high-low)};
            if(abs(gap)<=2*thickness+.02)lanes.push_back(ap);
            if(abs(gap)>2*o.r+.02)continue;
            for(int id=f.G.index(start);id>=0;id=f.pred[id]){
                auto p=f.G.point(id);
                if(abs(ap.along(p))<.06&&abs(ap.across(p))<ap.width*.5){
                    throats.push_back(ap);break;
                }
            }
        }
    }
};
