#pragma once
#include "maneuver.h"

struct Approach{
    State s;
    Path path;
    double cost;
};
struct Choice{
    State s;
    Path path;
    double cost=1.e9;
};

struct Policy: Scene{
    mt19937 rng{912142};
    Grid grid;
    Field walk;
    vector<Field> fields;
    vector<Profile> profiles;
    Maneuver lane;
    int selected=-1;
    double used=0.;
    double best=1e6;
    int stall=0;
    long samples=0;
    Policy(Reader rd):Scene(rd),grid(*this),walk(grid){
        for(int i=0;i<n;i++){
            fields.emplace_back(grid);
            if(obj[i].kind)fields.back().object(obj[i]);
        }
    }
    double rand(double l=0,double h=1){return l+(h-l)*rng()/double(rng.max());}
    double precedence(const State&s,int j)const{
        // A parked body can close another object's only route. Defer it.
        double cost=0;
        for(int i:goals)if(i!=j&&obj[i].miss(s.b[i].stopped())>0){
            auto q=Route(fields[i],s.b[i].p).nearest(obj[j].goal);
            double r=obj[i].r+obj[j].r;
            if(q.dist<r+.08&&fixed(q.center)<r+.07)cost+=12;
        }
        return cost;
    }
    int choose(const State&s){
        double low=1e6; int target=-1;
        for(int i:goals){
            if(obj[i].miss(s.b[i].stopped())<=-.002)continue;
            double v=(s.b[i].p-s.p).len()-(i==selected?20:0)+precedence(s,i);
            if(v<low){low=v;target=i;}
        }
        int next=lane.choose(*this,s);
        if(next>=0)target=next;
        if(target!=selected){
            selected=target;stall=0;best=1e6;
        }
        return target;
    }
    V forward(int j,V p)const{
        V q=obj[j].goal;
        if((q-p).len()>.85)q=fields[j].next(p,.9);
        return (q-p).unit();
    }
    double value(int j,Body b)const{
        auto& o=obj[j];
        double delta=(o.goal-b.p).len();
        double val=delta<.65?.52*delta+.48*(o.miss(b)+.18):fields[j].cost(b.p);
        for(auto& ap:profiles[j].throats)val+=ap.penalty(o,b);
        val+=.82*profiles[j].angle(b.a)*clamp((2.1-delta)/1.2,0.,1.);
        return val;
    }
    vector<Approach> approach(const State&s,int j,V hint={}){
        auto& o=obj[j];
        auto b=s.b[j].stopped();
        V f=hint.sq()>.1?hint:forward(j,b.p);
        walk.robot(*this,s);
        vector<pair<double,V>> points;
        double start=rand(-pi/24,pi/24);
        for(int k=0;k<(hint.sq()>.1?26:24);k++){
            V dir=f.rot(polar(pi*k/12+start));
            if(k==24)dir=f;
            if(k==25)dir=-f;
            double a=0,h=o.r+.21;
            for(int r=0;r<13;r++){
                double m=(a+h)*.5;
                if(o.gap(b.p-dir*m,b)>.194)h=m;else a=m;
            }
            V goal=b.p-dir*h;
            double d=walk.d[grid.index(goal)];
            if(d>=1e6)continue;
            points.push_back({d*.13-dir.dot(f)+.12*rand(),goal});
        }
        sort(points.begin(),points.end(),[](auto& a,auto& b){return a.first<b.first;});
        vector<Approach> out;
        out.push_back({s,{},0});
        int allow=hint.sq()>.1||stall>=2||!profiles[j].throats.empty()?25:10;
        for(auto [cost,g]:points){
            auto route=walk.route(s.p,g);
            if(route.empty())continue;
            World w(*this,s);
            Path path;
            V p=s.p,v=s.v;
            int budget=walk.d[grid.index(g)]*7+8;
            for(auto q:route){
                while((p-q).len()>.022&&int(path.size())<budget){
                    V a=((q-p-v*.033)/.148).cap();
                    w.step(a);path.push_back(a);
                    p=cpBodyGetPosition(w.bot);v=cpBodyGetVelocity(w.bot);
                }
            }
            if((p-g).len()>.12)continue;
            out.push_back({w.read(),path,cost});
            if(int(out.size())>=allow)break;
        }
        return out;
    }
    Blocker findBlocker(const State&s,int j,const Route&r){
        Blocker best;
        auto& target=obj[j];
        for(int i=0;i<n;i++)if(!obj[i].kind){
            auto b=s.b[i].stopped();
            auto q=r.nearest(b.p);
            if(q.dist>obj[i].r+target.r+.11||q.heading.sq()<.1)continue;
            V side=q.heading.perp();
            double lo=10,hi=-10;
            for(V v:obj[i].vertices){
                double d=(b.p-q.center+v.rot(polar(b.a))).dot(side);
                lo=min(lo,d);hi=max(hi,d);
            }
            if(min(-lo,hi)<-target.r-.06)continue;
            // Prefer moving broad barriers away from the route. A smaller
            // blocker usually yields to a direct push through the gap.
            bool broad=(hi-lo)>1.55*fixed(q.center)+.18;
            if(!broad&&stall<3)continue;
            double priority=(broad?5.:1.)+min(-lo,hi)-.4*(b.p-s.b[j].p).len();
            if(priority>best.score)best={i,lo+hi>0?side:-side,priority};
        }
        return best;
    }
    Choice clear(const State&s,int j,Blocker blk,const Route&route){
        int i=blk.index;
        auto b=s.b[i].stopped();
        auto q=route.nearest(b.p);
        auto apps=approach(s,i,blk.side);
        Choice best;
        double init=value(j,s.b[j].stopped());
        double margin=-10;
        if(blk.score>2.){
            double lo=10,hi=-10;
            for(auto v:obj[i].vertices){
                double d=(b.p+v.rot(polar(b.a))-q.center).dot(blk.side);
                lo=min(lo,d);hi=max(hi,d);
            }
            margin=max(lo,-hi);
        }
        for(int k=0;k<100;k++){
            auto& app=apps[k%apps.size()];
            auto z=app.s.b[i];
            V d=(z.p-app.s.p).unit();
            V a=k%3?d:blk.side;
            if(k>=int(apps.size()))a=a.rot(polar(rand(-.72,.72)));
            World w(*this,app.s);
            Path path=app.path;
            for(int t=0;t<13;t++){
                w.step(a);path.push_back(a);
                Body end=Body(w.bs[i]).stopped();
                V motion=end.p-b.p;
                double lateral=blk.side.dot(motion);
                double gain=max(lateral,-.5*lateral)+.55*motion.dot(q.heading);
                if(blk.score>2.){
                    if(motion.len()<.13)continue;
                    // Compare the space left on both sides after relocation.
                    double lo=10,hi=-10,crash=0;
                    for(auto v:obj[i].vertices){
                        V point=end.p+v.rot(polar(end.a));
                        double g=(point-q.center).dot(blk.side);
                        lo=min(lo,g);hi=max(hi,g);
                        crash=max(crash,-fixed(point));
                    }
                    double distance=max(lo,-hi);
                    gain=1.45+min(distance,obj[j].r+.20)+.1*min(distance,.9)-2*crash;
                    if(distance<margin+.075)continue;
                    // Estimate lateral room in the chosen direction. A
                    // panel pushed into a short corner can become stuck.
                    V axis=(lo+hi>0?blk.side:-blk.side);
                    auto reach=[](double x,double dx,double w){
                        return dx>0?(w-x)/dx:dx<0?-x/dx:1.e6;
                    };
                    double room=min(reach(q.center.x,axis.x,size.x),
                                    reach(q.center.y,axis.y,size.y));
                    gain-=5.*max(0.,hi-lo+obj[j].r+.18-room);
                    if(distance>obj[j].r+.04)gain+=.35;
                    gain-=.02*path.size();
                }
                gain-=.15*obj[i].r*abs(end.a-b.a);
                gain-=max(0.,value(j,Body(w.bs[j]).stopped())-init);
                gain-=.005*path.size();
                if(gain>.11&&-gain<best.cost)best={w.read(),path,-gain};
            }
        }
        return best;
    }
    // If a body separates the robot from all pushing contacts on its
    // rear half, first create room around it or push through in reverse.
    bool inaccessible(const State&s,int j,const vector<Approach>& apps){
        auto b=s.b[j].stopped();
        V f=forward(j,b.p);
        if((obj[j].goal-b.p).len()<.57)return false;
        for(const auto& app:apps){
            V d=app.s.b[j].p-app.s.p;
            if(d.unit().dot(f)>.28)return false;
        }
        for(double a:{-.55,0.,.55}){
            V behind=b.p-f.rot(polar(a))*(obj[j].r+.31);
            int i=grid.index(behind);
            if(walk.c[i]&&walk.d[i]>=1e6)return true;
        }
        return false;
    }
    Choice search(const State&s,int j,int trials){
        Choice best;
        auto& o=obj[j];
        bool stage=lane.active>=0&&lane.parking==j;
        V aimPoint=stage?lane.spot:o.goal;
        V hint=stage?(aimPoint-s.b[j].p).unit():V{};
        auto apps=approach(s,j,hint);
        bool back=!stage&&inaccessible(s,j,apps);
        V retreat=-forward(j,s.b[j].p);
        double delta=(aimPoint-s.b[j].p).len();
        auto start=s.b[j].stopped();
        double base=fields[j].cost(start.p);
        V waypoint=fields[j].next(start.p,1.2);
        for(int t=0;t<trials;t++){
            int k=(t%3==0||apps.size()==1)?0:1+(t-t/3-1)%int(apps.size()-1);
            auto& app=apps[k];
            World world(*this,app.s);
            auto b=app.s.b[j];
            V p=app.s.p;
            V f=stage?hint:back?retreat:forward(j,b.p);
            double dis=(b.p-p).len();
            if(dis>1.5&&apps.size()>1)continue;
            V dir=(b.p-p).unit();
            double focus=rand(-.1,1.3);
            V aim=(dir*(1-focus)+f*focus).unit();
            double angle=rand(-.54,.54);
            double bend=rand(-.65,.65);
            double speed=delta<.55||stall>0||t%4==1?rand(.24,1.):rand(.86,1.);
            int horizon=delta<.55?7:10;
            if(stall>=2&&t%5==1)speed=rand(.08,.41);
            double adjust=rand(0.,.8);
            Path push;
            for(int i=0;i<horizon;i++){
                double u=double(i)/(horizon-1);
                V a=aim.rot(polar(angle+bend*u));
                if(i==0&&dis>o.r+.25)a=dir.rot(polar(angle*.25));
                else if(i&&adjust>0)a=(a*(1-adjust)+(b.p-p).unit()*adjust).unit();
                a=a*speed;
                world.step(a);
                push.push_back(a);
                ++samples;
                b=Body(world.bs[j]); p=cpBodyGetPosition(world.bot);
                Body end=b.stopped();
                auto clearanceLoss=[&](V q){
                    double d=grid.gap[grid.index(q)];
                    return sq(max(0.,o.r+.09-d));
                };
                V motion=end.p-s.b[j].stopped().p;
                if(motion.len()<.01&&i+1<horizon)continue;
                double dist=(o.goal-end.p).len();
                double penalty=(app.path.size()+push.size())*.007;
                if(!stage&&dist<.57&&o.miss(end)<.003){
                    World test(*this,world.read());
                    Path rest;
                    for(int l=0;l<7;l++){
                        V brake{};
                        test.step(brake);rest.push_back(brake);
                        Body z(test.bs[j]);
                        if(z.v.len()<=.08&&abs(z.w)<=.2&&o.miss(z)<-.002&&o.miss(z.stopped())<-.004){
                            Path path=app.path;
                            path.insert(path.end(),push.begin(),push.end());
                            path.insert(path.end(),rest.begin(),rest.end());
                            return {test.read(),path,-10};
                        }
                    }
                }
                double val=value(j,end);
                double align=(end.p-p).unit().dot(forward(j,end.p));
                penalty+=.085*(1-align)*min(1.,dist*2);
                penalty+=.25*max(0.,(end.p-p).len()-o.r-.15);
                penalty+=.01*abs(b.w);
                for(int id:goals)if(id!=j){
                    Body z(world.bs[id]);
                    penalty+=max(0.,value(id,z.stopped())-value(id,s.b[id].stopped()))*.9;
                }
                if(stall>=2){
                    penalty*=.08;
                    if(stall>=4)penalty-=min(.27,motion.len())*1.2;
                }
                double score=val+penalty;
                if(profiles[j].throats.empty()&&stall<2&&delta>1.15){
                    double shortcut=base-fields[j].cost(end.p)-1.28*motion.len();
                    score+=max(0.,shortcut-.06)*1.24+clearanceLoss(end.p)*2.;
                    score+=max(0.,(waypoint-end.p).len()-.5)*.26;
                }
                if(stage){
                    V diff=end.p-aimPoint;
                    score=diff.len()+.005*(push.size()+app.path.size())+.02*abs(b.w);
                    if(lane.shared){
                        double u=lane.x(end.p),d=lane.x(aimPoint)>0?u:-u-lane.depth;
                        double k=clamp((.8-d)/1.0,0.,1.);
                        score+=k*abs(lane.y(end.p));
                    }else if(lane.flushing){
                        score+=.21*abs(lane.y(end.p));
                        score+=5.*max(0.,lane.x(p)-lane.x(end.p)+.29);
                        if(lane.x(end.p)<-lane.depth+.01){
                            score+=.63*abs(lane.y(end.p))+2.*max(0.,o.r+.11-fixed(end.p));
                        }
                    }else{
                        score+=1.7*max(0.,.69-lane.x(end.p));
                        score+=max(0.,.76-fixed(end.p));
                    }
                    for(int id:lane.order)if(id!=j){
                        Body z=Body(world.bs[id]).stopped();
                        score+=2.*max(0.,.72-fixed(z.p))*clamp(lane.x(z.p)-1.,0.,1.);
                        if(!lane.flushing)score+=.38*(z.p-s.b[id].stopped().p).len();
                    }
                }
                if(back){
                    double ahead=motion.dot(retreat);
                    score=-min(ahead,1.12)+.34*abs(motion.cross(retreat))+.006*(push.size()+app.path.size())
                        +.17*max(0.,o.r+.1-fixed(end.p))+.015*abs(b.w);
                }
                if(score<best.cost){
                    best.cost=score;best.s=world.read();best.path=app.path;
                    best.path.insert(best.path.end(),push.begin(),push.end());
                }
                if((p-b.p).len()>o.r+.31&&i>1)break;
            }
        }
        return best;
    }
    Path plan(State s,int step,int limit){
        if(used>7.6)return {{}};
        if(profiles.empty()){
            profiles.resize(n);
            for(int i:goals){
                profiles[i].build(*this,obj[i],fields[i],s.b[i].p);
                if(!profiles[i].throats.empty())fields[i].object(obj[i],.5*profiles[i].thickness+.035);
                else fields[i].detour(s.b[i].p,obj[i],obj[i].r*.96);
            }
            lane.detect(*this,s,profiles);
        }
        int j=choose(s);
        if(j<0)return {{}};
        auto start=clock();
        double val=value(j,s.b[j].stopped());
        if(val<best-.05){best=val;stall=0;}
        else stall++;
        if(stall>=8){best=val;stall=2;}
        double allowance=(7.4-used)/max(1,limit-step);
        int trials=clamp(int(allowance*35000),48,240);
        Choice choice;
        if(n>int(goals.size())){
            Route r(fields[j],s.b[j].p);
            auto blocker=findBlocker(s,j,r);
            if(blocker.index>=0){
                choice=clear(s,j,blocker,r);
                if(!choice.path.empty())stall=0;
            }
        }
        if(choice.path.empty())choice=search(s,j,trials);
        used+=(clock()-start)/double(CLOCKS_PER_SEC);
        if(choice.path.empty())return {polar(rand(-pi,pi))};
        return choice.path;
    }
};
