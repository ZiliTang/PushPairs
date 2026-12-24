#pragma once
#include "aperture.h"

// Centerline from the moving body toward its goal, sparsified for
// repeated nearest-point and tangent queries.
struct Route{
    Path p;
    struct Point{V center,heading;double dist;};
    Route(const Field& field,V start){
        for(int i=field.G.index(start);i>=0;i=field.pred[i]){
            auto v=field.G.point(i);
            if(p.empty()||(p.back()-v).len()>.13||field.pred[i]<0)p.push_back(v);
        }
    }
    Point nearest(V q)const{
        int k=0;
        double r=1.e6;
        for(int i=0;i<int(p.size());i++)if((q-p[i]).sq()<r){
            k=i;r=(q-p[i]).sq();
        }
        V f=(p[min(k+3,int(p.size())-1)]-p[max(k-3,0)]).unit();
        return {p[k],f,sqrt(r)};
    }
};
struct Blocker{
    int index=-1;
    V side{};
    double score=0;
};
