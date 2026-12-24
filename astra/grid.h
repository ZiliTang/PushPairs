#pragma once
#include "physics.h"

struct Grid{
    static constexpr double h=.05;
    int nx,ny,N;
    vector<double> gap;
    Grid(const Scene&c):nx(ceil(c.size.x/h)),ny(ceil(c.size.y/h)),N(nx*ny),gap(N){
        for(int i=0;i<N;i++)gap[i]=c.fixed(point(i));
    }
    int index(V p)const{return clamp(int(p.x/h),0,nx-1)+nx*clamp(int(p.y/h),0,ny-1);}
    V point(int i)const{return {h*(.5+i%nx),h*(.5+i/nx)};}
};

struct Field{
    const Grid&G;
    static constexpr double h=Grid::h;
    vector<double> c,d;
    vector<int> pred;
    explicit Field(const Grid& g):G(g),c(G.N),d(G.N),pred(G.N){}
    void fill(V start){
        fill_n(d.begin(),G.N,1e6);
        fill_n(pred.begin(),G.N,-1);
        using Pair=pair<double,int>;
        priority_queue<Pair,vector<Pair>,greater<Pair>> pq;
        int src=G.index(start);
        pq.push({d[src]=0,src});
        while(!pq.empty()){
            auto [val,i]=pq.top(); pq.pop();
            if(d[i]<val)continue;
            int x=i%G.nx;
            for(int dy=-1;dy<=1;dy++)for(int dx=-1;dx<=1;dx++){
                int j=i+dx+dy*G.nx;
                if(j<0||j>=G.N||x+dx<0||x+dx>=G.nx||!c[j])continue;
                double w=h*(dx&&dy?1.41421356:1.)*(c[i]+c[j])*.5;
                if(d[j]>val+w){
                    d[j]=val+w;
                    pred[j]=i;
                    pq.push({d[j],j});
                }
            }
        }
    }
    V next(V p,double r=.7)const{
        int i=G.index(p);
        while(pred[i]>=0&&(G.point(i)-p).len()<r)i=pred[i];
        return G.point(i);
    }
    double cost(V p)const{
        double x=clamp(p.x/h-.5,0.,G.nx-1.00001);
        double y=clamp(p.y/h-.5,0.,G.ny-1.00001);
        int i=int(x)+int(y)*G.nx;
        x-=int(x); y-=int(y);
        auto f=[&](int k){return (1-x)*d[k]+x*d[k+1];};
        return (1-y)*f(i)+y*f(i+G.nx);
    }
    void object(const Object&o,double fit=1e6){
        double r=min(o.r,fit);
        for(int i=0;i<G.N;i++){
            double g=G.gap[i];
            c[i]=g<=.05?0:1.+1.15*sq(max(0.,r+.24-g)/.32)+6*sq(max(0.,.8*r-g)/.3);
        }
        fill(o.goal);
    }
    bool narrow(V p,double radius)const{
        for(int i=G.index(p);i>=0;i=pred[i])
            if(G.gap[i]<radius)return true;
        return false;
    }
    void detour(V p,const Object&o,double radius){
        // Prefer a path with verified radial clearance if the soft
        // clearance penalty would send us into a tight diagonal gap.
        if(!narrow(p,radius))return;
        Field safe(G);
        safe.c=c;
        for(int i=0;i<G.N;i++){
            if(G.gap[i]<radius)safe.c[i]+=50;
        }
        safe.fill(o.goal);
        if(safe.narrow(p,radius))return;
        // Keep the feasible centerline and extrapolate costs gently
        // into regions a rotating object may still occupy.
        swap(safe.pred,pred);swap(safe.d,d);
        using Pair=pair<double,int>;
        priority_queue<Pair,vector<Pair>,greater<Pair>> pq;
        // First prefer the nearest feasible side. Initializing this
        // queue with unscaled costs can propagate the goal's value
        // backward through an impossible gap and attract the body.
        vector<double> key(G.N,1.e6);
        for(int i=0;i<G.N;i++)if(G.gap[i]<radius)d[i]=1.e6;
        for(int i=0;i<G.N;i++)if(G.gap[i]>=radius&&G.gap[i]<radius+.08&&d[i]<1.e6)
            pq.push({key[i]=d[i]*.025,i});
        while(!pq.empty()){
            auto [val,i]=pq.top();pq.pop();
            if(key[i]<val)continue;
            for(int dy=-1;dy<=1;dy++)for(int dx=-1;dx<=1;dx++){
                int j=i+G.nx*dy+dx;
                if(j<0||j>=G.N||!c[j]||G.gap[j]>=radius||abs(i%G.nx-j%G.nx)>1)continue;
                double step=h*(dx&&dy?1.414:1.);
                if(key[j]>val+step){
                    key[j]=val+step;
                    d[j]=d[i]+3.0*step;pred[j]=i;pq.push({key[j],j});
                }
            }
        }
    }
    void robot(const Scene&m, const State&s){
        for(int i=0;i<G.N;i++)c[i]=G.gap[i]>.153?1.:0.;
        for(int j=0;j<m.n;j++){
            auto& o=m.obj[j];
            auto b=s.b[j];
            int k=G.index(b.p);
            int r=int((o.r+.24)/h)+1;
            for(int y=max(0,k/G.nx-r);y<=min(G.ny-1,k/G.nx+r);y++)
            for(int x=max(0,k%G.nx-r);x<=min(G.nx-1,k%G.nx+r);x++){
                int i=x+y*G.nx;
                if(!c[i])continue;
                double g=o.gap(G.point(i),b);
                c[i]=g<.156?0.:1.+max(0.,.21-g)*2.;
            }
        }
        int src=G.index(s.p);
        if(!c[src])c[src]=1;
        fill(s.p);
    }
    bool line(V a,V b)const{
        int n=int((b-a).len()/.022)+1;
        for(int i=1;i<n;i++)if(!c[G.index(a+(b-a)*(double(i)/n))])return false;
        return true;
    }
    Path route(V p,V end)const{
        Path nodes{end},out;
        int k=G.index(end);
        if(d[k]>=1e6)return {};
        for(;pred[k]>=0;k=pred[k])nodes.push_back(G.point(k));
        int i=nodes.size();
        while(i>0){
            int j=0;
            while(j<i-1&&!line(p,nodes[j]))j++;
            p=nodes[j];out.push_back(p);i=j;
        }
        return out;
    }
};
