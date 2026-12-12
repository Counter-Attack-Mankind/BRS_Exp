#include "core.hpp"
namespace mp {
namespace {
double cross2(Pose a,Pose b,Pose c) {
    return (b.x-a.x)*(c.y-a.y)-(b.y-a.y)*(c.x-a.x);
}
bool onSegment(Pose a,Pose b,Pose p) {
    const double eps=1e-10*(1+distance(a,b));
    return std::abs(cross2(a,b,p))<=eps &&
           p.x>=std::min(a.x,b.x)-eps && p.x<=std::max(a.x,b.x)+eps &&
           p.y>=std::min(a.y,b.y)-eps && p.y<=std::max(a.y,b.y)+eps;
}
bool segments(Pose a,Pose b,Pose c,Pose d) {
    double u=cross2(a,b,c),v=cross2(a,b,d),w=cross2(c,d,a),z=cross2(c,d,b);
    if (((u>0&&v<0)||(u<0&&v>0)) && ((w>0&&z<0)||(w<0&&z>0))) return true;
    return onSegment(a,b,c)||onSegment(a,b,d)||onSegment(c,d,a)||onSegment(c,d,b);
}
bool inside(const std::vector<Pose>& poly,Pose p) {
    bool found=false;
    for(size_t i=0,j=poly.size()-1;i<poly.size();j=i++) {
        const auto a=poly[j],b=poly[i];
        if(onSegment(a,b,p))return true;
        if((a.y>p.y)!=(b.y>p.y)) {
            const double x=a.x+(p.y-a.y)*(b.x-a.x)/(b.y-a.y);
            if(p.x<x)found=!found;
        }
    }
    return found;
}
PolygonBounds bounds(const std::vector<Pose>& p) {
    PolygonBounds a{inf,-inf,inf,-inf};
    for(auto q:p){a.xmin=std::min(a.xmin,q.x);a.xmax=std::max(a.xmax,q.x);
                  a.ymin=std::min(a.ymin,q.y);a.ymax=std::max(a.ymax,q.y);}
    return a;
}
bool intersects(const std::vector<Pose>& a,const std::vector<Pose>& b) {
    for(auto p:a)if(inside(b,p))return true;
    for(auto p:b)if(inside(a,p))return true;
    for(size_t i=0;i<a.size();i++)for(size_t j=0;j<b.size();j++)
        if(segments(a[i],a[(i+1)%a.size()],b[j],b[(j+1)%b.size()]))return true;
    return false;
}
}
World::World(const Scene& s,const Params& p):scene(s),params(p) {
    Scope scope("polygon_map");
    hull=s.boundary;points=hull;
    for(size_t i=0;i<hull.size();i++) {
        const auto a=hull[i],b=hull[(i+1)%hull.size()];
        const double dx=b.x-a.x,dy=b.y-a.y,L=std::hypot(dx,dy);
        planes.push_back({dy/L,-dx/L,(dy*a.x-dx*a.y)/L});
    }
    for(const auto& poly:s.obstacles){deadline();obstacleBounds.push_back(bounds(poly));}
}
bool World::collision(Pose q,double extra) {
    const double f=scene.truck.front+params.margin+extra;
    const double b=scene.truck.rear+params.margin+extra;
    const double h=scene.truck.width/2+params.margin+extra;
    const double c=std::cos(q.t),s=std::sin(q.t);
    std::vector<Pose> rect;
    for(auto v:std::array<std::array<double,2>,4>{{{{-b,-h}},{{f,-h}},{{f,h}},{{-b,h}}}})
        rect.push_back({q.x+v[0]*c-v[1]*s,q.y+v[0]*s+v[1]*c,0});
    for(auto p:rect)for(auto plane:planes)
        if(plane[0]*p.x+plane[1]*p.y>plane[2]+1e-10)return true;
    const auto box=bounds(rect);
    for(size_t i=0;i<scene.obstacles.size();i++) {
        if((i&15)==0)deadline();
        const auto ob=obstacleBounds[i];
        if(box.xmax<ob.xmin||ob.xmax<box.xmin||box.ymax<ob.ymin||ob.ymax<box.ymin)continue;
        if(intersects(rect,scene.obstacles[i]))return true;
    }
    return false;
}
bool World::check(Pose q,const Path& p,double step,bool continuous) {
    Scope scope("collision");deadline();
    if(step<=0)step=params.step;
    if(p.empty())return !collision(q);
    std::string key;
    auto add=[&](auto v){key.append(reinterpret_cast<const char*>(&v),sizeof(v));};
    add(q.x);add(q.y);add(q.t);add(step);add(continuous);
    double K=0,spacing=0;
    for(size_t i=0;i<p.size();i++) {
        const auto& v=p[i];add(v.L);add(v.k0);add(v.k1);add(v.gear);
        if(!std::isfinite(v.L)||v.L<=0||!std::isfinite(v.k0)||!std::isfinite(v.k1)||
           (v.gear!=1&&v.gear!=-1))return false;
        K=std::max({K,std::abs(v.k0),std::abs(v.k1)});
        spacing=std::max(spacing,v.L/std::ceil(v.L/step));
        if(continuous&&i&&std::abs(p[i-1].k1-v.k0)>1e-8)return false;
    }
    auto cached=memo.find(key);if(cached!=memo.end())return cached->second;
    if(K>1/scene.truck.R+1e-8)return false;
    const double rho=std::hypot(std::max(scene.truck.front,scene.truck.rear)+params.margin,
                               scene.truck.width/2+params.margin);
    // Disk displacement bound between adjacent arc-length checks; enlarging
    // all four rectangle sides by this amount contains the disk expansion.
    const double extra=spacing*.5*(1+rho*K)+1e-8;
    Pose st=q;std::uint64_t count=0;
    for(const auto& v:p) {
        const double countRequired=std::ceil(v.L/step);
        if(!std::isfinite(countRequired)||countRequired>100000000)throw std::invalid_argument("collision_step requires too many checks for a single piece.");
        const size_t n=std::max<size_t>(1,static_cast<size_t>(countRequired));
        for(size_t i=0;i<=n;i++) {
            if((count++&31)==0)deadline();
            if(collision(advance(st,v,v.L*double(i)/double(n)),extra)) {
                memo[key]=false;return false;
            }
        }
        st=advance(st,v);
    }
    memo[key]=true;return true;
}
bool validate(const Scene& s,World& w,const Path& p,bool continuous,double step) {
    Scope scope("complete_path_validation");deadline();
    if(p.empty())return false;
    const auto e=endpoint(s.start,p);
    if(distance(e,s.goal)>w.params.positionTolerance||
       std::abs(wrap(e.t-s.goal.t))>w.params.headingTolerance)return false;
    double tail=0;
    for(int i=int(p.size())-1;i>=0;i--) {
        if(p[i].gear==-1&&std::max(std::abs(p[i].k0),std::abs(p[i].k1))<1e-9)tail+=p[i].L;
        else break;
    }
    return tail>=s.tail-w.params.positionTolerance&&w.check(s.start,p,step,continuous);
}
bool accept(const Scene& s,World& w,const Path& p,Result& r,const std::string& branch,bool continuous) {
    const Path full=ctx&&!ctx->retainedPrefix.empty()?cat(ctx->retainedPrefix,p):p;
    const Scene& task=ctx&&!ctx->retainedPrefix.empty()?*ctx->original:s;
    if(!validate(task,w,full,continuous))return false;
    const double reverse=w.params.robot.value("selection_reverse_weight",1.35);
    const double cusp=w.params.robot.value("selection_gear_penalty",5.0);
    const double steering=w.params.robot.value("selection_steering_weight",2.0);
    double score=0,lastK=0;int lastGear=0,nc=0,ns=0;
    for(const auto& v:full) {
        score+=v.L*(v.gear<0?reverse:1.0);
        if(lastGear&&lastGear!=v.gear){score+=cusp;nc++;}
        if(lastGear&&(lastGear!=v.gear||std::abs(v.k0-lastK)>1e-9))ns++;
        score+=steering*task.truck.R*std::abs(v.k0-lastK);
        lastK=v.k1;lastGear=v.gear;
    }
    if(branch.rfind("I",0)==0 && nc>w.params.robot.value("maximum_cusps",3))return false;
    ++r.candidates;
    if(r.first<0)r.first=ctx?ctx->elapsed():0;
    if(!r.success||score<r.timing.J-1e-9) {
        r.success=true;r.pieces=p;r.timing.J=score;r.timing.L=length(full);
        r.timing.cusps=nc;r.timing.stops=ns;r.branch=branch;r.reason="success";
    }
    return true;
}
Grid::Grid(World& w,Pose goal) {
    Scope scope("grid_heuristic");
    const auto b=bounds(w.scene.boundary);
    res=w.params.robot.value("grid_resolution",1.0);
    ox=std::floor(b.xmin/res)*res;oy=std::floor(b.ymin/res)*res;
    const double cols=std::ceil((b.xmax-ox)/res)+1,rows=std::ceil((b.ymax-oy)/res)+1;
    const double maxCells=w.params.robot.value("max_grid_cells",1000000);
    if(!std::isfinite(cols)||!std::isfinite(rows)||cols<1||rows<1||cols*rows>maxCells)throw std::runtime_error("Heuristic grid exceeds max_grid_cells.");
    nx=int(cols);ny=int(rows);
    const long long cells=static_cast<long long>(nx)*ny;
    if(cells<=0||cells>w.params.robot.value("max_grid_cells",1000000))
        throw std::runtime_error("Heuristic grid exceeds max_grid_cells; increase heuristic_resolution.");
    std::vector<bool> blocked(static_cast<size_t>(cells),false);
    for(int y=0;y<ny;y++) {
        deadline();
        for(int x=0;x<nx;x++) {
            Pose p{ox+x*res,oy+y*res,0};bool occ=false;
            for(auto plane:w.planes)if(p.x*plane[0]+p.y*plane[1]>plane[2]+1e-10){occ=true;break;}
            if(!occ)for(const auto& poly:w.scene.obstacles)if(inside(poly,p)){occ=true;break;}
            blocked[x+nx*y]=occ;
        }
    }
    int gx=std::clamp(int(std::llround((goal.x-ox)/res)),0,nx-1);
    int gy=std::clamp(int(std::llround((goal.y-oy)/res)),0,ny-1),id=gx+nx*gy;
    d.assign(static_cast<size_t>(cells),inf);d[id]=0;blocked[id]=false;
    using Entry=std::pair<double,int>;
    std::priority_queue<Entry,std::vector<Entry>,std::greater<Entry>> queue;queue.push({0,id});
    std::uint64_t count=0;
    while(!queue.empty()) {
        if((count++&255)==0)deadline();
        auto [cost,i]=queue.top();queue.pop();if(cost>d[i])continue;
        int x=i%nx,y=i/nx;
        for(int dy=-1;dy<=1;dy++)for(int dx=-1;dx<=1;dx++) {
            if(!dx&&!dy)continue;
            int xx=x+dx,yy=y+dy;if(xx<0||yy<0||xx>=nx||yy>=ny)continue;
            int j=xx+nx*yy;if(blocked[j])continue;
            double v=cost+res*std::hypot(double(dx),double(dy));
            if(v<d[j]){d[j]=v;queue.push({v,j});}
        }
    }
}
double Grid::at(Pose q,Pose goal) const {
    int x=int(std::llround((q.x-ox)/res)),y=int(std::llround((q.y-oy)/res));
    if(x<0||y<0||x>=nx||y>=ny)return distance(q,goal);
    double v=d[x+nx*y];return std::isfinite(v)?v:distance(q,goal);
}
} // namespace mp
