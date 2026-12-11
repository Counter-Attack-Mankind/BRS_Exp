#include "path_output.hpp"
namespace mp {
json pathOutput(Pose start,Pose goal,const Path& pieces,double spacing,
                double curvatureTolerance,size_t maxSamples) {
    const double L=length(pieces);
    if(pieces.empty()||L<=0||spacing<=0)throw std::invalid_argument("Nonempty positive-length path required.");
    const double intervals=std::ceil(L/spacing);
    if(!std::isfinite(intervals)||intervals<1||intervals>=double(maxSamples))throw std::runtime_error("Output exceeds max_output_samples.");
    const size_t N=static_cast<size_t>(intervals);
    if(N+1>maxSamples)throw std::runtime_error("Output exceeds max_output_samples.");
    const double ds=L/double(N);
    json points=json::array(),events=json::array(),parts=json::array();
    std::vector<double> bounds{0};std::vector<Pose> poses{start};
    Pose q=start;double traversed=0;
    auto event=[&](Pose p,double s,int before,int after,double kb,double ka,const std::string& type) {
        events.push_back({{"s",s},{"x",p.x},{"y",p.y},{"yaw",wrap(p.t)},
            {"gear_before",before},{"gear_after",after},{"kappa_before",kb},{"kappa_after",ka},{"type",type}});
    };
    if(std::abs(pieces.front().k0)>curvatureTolerance)
        event(start,0,pieces.front().gear,pieces.front().gear,0,pieces.front().k0,"initial_steering");
    for(size_t j=0;j<pieces.size();j++) {
        deadline();const auto& p=pieces[j];
        parts.push_back({{"length",p.L},{"kappa_start",p.k0},{"kappa_end",p.k1},{"direction",p.gear}});
        if(j) {
            const auto& b=pieces[j-1];bool gear=b.gear!=p.gear;
            bool turn=std::abs(b.k1-p.k0)>curvatureTolerance;
            if(gear||turn)event(q,traversed,b.gear,p.gear,b.k1,p.k0,
                               gear?(turn?"gear_and_curvature_jump":"gear_change"):"curvature_jump");
        }
        q=advance(q,p);traversed+=p.L;bounds.push_back(traversed);poses.push_back(q);
    }
    if(std::abs(pieces.back().k1)>curvatureTolerance)
        event(q,L,pieces.back().gear,pieces.back().gear,pieces.back().k1,0,"terminal_steering");
    size_t j=0;
    for(size_t i=0;i<=N;i++) {
        if((i&63)==0)deadline();
        const double s=i==N?L:double(i)*ds;
        if(i==N)j=pieces.size()-1;
        else while(j+1<pieces.size()&&s>=bounds[j+1]-1e-12*(1+L))++j;
        const double local=std::clamp(s-bounds[j],0.0,pieces[j].L);
        auto pose=advance(poses[j],pieces[j],local);
        if(i==0)pose=start;
        if(i==N)pose=goal;
        const double k=pieces[j].k0+(pieces[j].k1-pieces[j].k0)*local/pieces[j].L;
        points.push_back({{"s",s},{"x",pose.x},{"y",pose.y},{"yaw",wrap(pose.t)},
                          {"kappa",k},{"direction",pieces[j].gear}});
    }
    return {{"length",L},{"sample_spacing_actual",ds},{"samples",points},{"events",events},{"pieces",parts}};
}
}
