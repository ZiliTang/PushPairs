#pragma once
#include "transit.h"

// A passage that cannot fit two objects abreast imposes a partial
// ordering on deliveries. Opposite ordering needs temporary use of
// another free region. The local x axis points toward this region.
struct Maneuver {
    vector<int> order;
    V mouth,axis;
    double width=0,depth=0;
    bool flushing=false;
    vector<int> docks;
    bool shared=false;
    int active=-1,parking=-1;
    V spot{};
    double x(V p)const{return (p-mouth).dot(axis);}
    double y(V p)const{return (p-mouth).dot(axis.perp());}
    V point(double u,double v)const{return mouth+axis*u+axis.perp()*v;}
    void detect(const Scene&m,const State&s,const vector<Profile>&profiles){
        if(m.goals.size()<2)return;
        for(int j:m.goals)for(auto a:profiles[j].lanes){
            if((s.p-a.mid).dot(a.axis)>0)a.axis=-a.axis;
            axis=a.axis;
            mouth=a.mid+axis*a.depth;
            width=a.width;depth=a.depth*2;
            vector<int> ids,reserved;
            int occupied=0;
            bool allDocked=true,canBlock=false;
            for(int i:m.goals){
                V g=m.obj[i].goal, p=s.b[i].p;
                bool dock=x(g)<.08&&x(g)>-depth-.08&&abs(y(g))<width*.5;
                if(dock){
                    reserved.push_back(i);
                    if(width<profiles[i].thickness+.285)canBlock=true;
                }else allDocked=false;
                if(width>3.7*m.obj[i].r||width<profiles[i].thickness)continue;
                bool inside=x(p)<.1&&x(p)>-depth-.1&&abs(y(p))<=width*.5;
                if(!inside&&x(p)>=-depth)continue;
                if(dock&&inside)occupied++;
                if(dock||x(g)>.4)ids.push_back(i);
            }
            if(m.fixed(point(.95,0.))<.55)continue;
            // If items have to be permuted, include upstream items that
            // still need to traverse the occupied passage.
            if(ids.size()>1&&occupied&&reserved.size()>=2){
                auto rank=[&](int i){
                    return x(m.obj[i].goal)>.4?-1.e4:x(m.obj[i].goal);
                };
                sort(ids.begin(),ids.end(),[&](int i,int j){return rank(i)<rank(j);});
                bool inverted=false;
                for(int k=1;k<(int)ids.size();++k){
                    if(x(s.b[ids[k-1]].p)>x(s.b[ids[k]].p))inverted=true;
                }
                if(inverted||!allDocked){
                    order=ids;flushing=true;return;
                }
            }
            if(!allDocked&&canBlock){
                shared=true;
                docks=reserved;
                return;
            }
        }
    }
    // Before closing a shared passage, complete all remaining deliveries
    // outside it. Start on the robot's side so no closed transit is needed.
    int transfer(const Scene&m,const State&s){
        active=-1;
        int best=-1;double score=1e6;
        auto side=[&](V p){return x(p)<-depth/2?-1.:1.;};
        double room=side(s.p);
        for(int i:m.goals){
            if(find(docks.begin(),docks.end(),i)!=docks.end())continue;
            if(m.obj[i].miss(s.b[i].stopped())<=-.003)continue;
            V q=s.b[i].p;
            double v=(s.p-q).len();
            if(x(q)>-depth-.1&&x(q)<.1&&abs(y(q))<width*.5)v-=10.;
            else if(side(q)!=room)v+=12.;
            if(i==previous)v-=3;
            if(v<score){best=i;score=v;}
        }
        previous=best;
        if(best<0){parking=-1;return -1;}
        // A body initially at its destination may be the only movable
        // obstruction to a route. Move it out before the next delivery.
        if(parking>=0){
            V p=s.b[parking].stopped().p;
            if((spot-p).len()>.3&&abs(y(p))<1.0){active=best;return parking;}
            parking=-1;
        }
        for(int id:docks){
            V p=s.b[id].stopped().p;
            if(x(p)>-depth-.14&&x(p)<.14&&abs(y(p))<width*.5){
                double h=room<0?1.1:-depth-1.1;
                if(m.fixed(point(h,0.))<.56)continue;
                V target=point(h,0.);
                double minRisk=1e6;
                for(double t:{-1.36,1.36}){
                    V q=point(h,t);
                    double risk=3.*max(0.,.78-m.fixed(q));
                    for(int i:m.goals)if(i!=id){
                        risk+=max(0.,1.45-(m.obj[i].goal-q).len());
                        risk+=max(0.,1.45-(s.b[i].p-q).len());
                    }
                    if(risk<minRisk){minRisk=risk;target=q;}
                }
                spot=target;parking=id;active=best;
                return id;
            }
        }
        return best;
    }
    int previous=-1;
    // active identifies the item being delivered, parking identifies
    // an item first being moved out of its way.
    int choose(const Scene&m,const State&s){
        if(shared)return transfer(m,s);
        if(order.empty())return -1;
        active=-1;
        for(int i:order)if(m.obj[i].miss(s.b[i].stopped())>-.002){active=i;break;}
        if(active<0)return -1;
        auto p=[&](int i){return s.b[i].stopped().p;};
        if(flushing){
            int tail=*min_element(order.begin(),order.end(),[&](int i,int j){return x(p(i))<x(p(j));});
            if(x(p(tail))<.69){
                spot=point(.85,0);
                parking=tail;
                return tail;
            }
            parking=-1;
            flushing=false;
        }
        if(parking>=0){
            V q=p(parking);
            if((spot-q).len()>.34&&abs(y(q))<1.02)return parking;
            parking=-1;
        }
        if(x(p(active))<.14)return active;
        double best=1e6;
        for(int i:order)if(i!=active&&m.obj[i].miss(s.b[i].stopped())>-.002&&x(p(i))>-.12&&abs(y(p(i)))<.87){
            V q=p(i);
            for(double side:{-1.,1.}){
                V goal=point(clamp(x(q),.95,1.65),1.28*side);
                if(m.fixed(goal)<.63)continue;
                double cost=(q-goal).len()-.05*x(q);
                for(int k:order)if(k!=i&&x(p(k))>-.1){
                    cost+=3*max(0.,.78-dist(p(k),q,goal));
                    cost+=max(0.,1.-(goal-p(k)).len());
                }
                if(cost<best){best=cost;parking=i;spot=goal;}
            }
        }
        return parking>=0?parking:active;
    }
};
