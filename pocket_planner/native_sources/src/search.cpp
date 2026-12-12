#include "core.hpp"
namespace mp {
struct Node {
    Pose q;
    int parent = -1;
    Path move;
    double g = 0, h = 0;
    int gear = 0, cusps = 0;
    std::array<double, 2> priority{0, 0};
    std::array<bool, 2> untried{true, true};
};
struct Entry {
    double f;
    int id;
    std::uint64_t seq;
};
struct Greater {
    bool operator()(const Entry &a, const Entry &b) const {
        return a.f > b.f || (a.f == b.f && a.seq > b.seq);
    }
};
using Heap = std::priority_queue<Entry, std::vector<Entry>, Greater>;
static std::string key(Pose q, int gear, int cusps = -1) {
    int ang = int(std::llround(q.t / (5 * pi / 180))) % 72;
    if (ang < 0)
        ang += 72;
    return std::to_string(std::llround(q.x)) + "," + std::to_string(std::llround(q.y)) + "," +
           std::to_string(ang) + "," + std::to_string(gear) + "," + std::to_string(cusps);
}
static Path trace(const std::vector<Node> &n, int id) {
    std::vector<int> ids;
    while (n[id].parent >= 0) {
        if((ids.size()&63)==0)deadline();
        ids.push_back(id);
        id = n[id].parent;
    }
    Path p;
    for (auto it = ids.rbegin(); it != ids.rend(); it++)
        p = cat(std::move(p), n[*it].move);
    return p;
}
static Pose anchor(const Scene &s) {
    return advance(s.goal, {s.tail, 0, 0, 1});
}
static bool shot(Pose a, Pose b, World &w, Path &answer, int lastGear = 0, double lastK = 0,
                 const std::function<double(const Path&,int,double)>& scoring = {}) {
    Scope scope("analytic_shot");
    auto words = rsWords(a, b, w.scene.truck.R);
    std::stable_sort(words.begin(), words.end(), [&](const Path &p, const Path &q) {
        return scoring ? scoring(p,lastGear,lastK)<scoring(q,lastGear,lastK) :
                         geoCost(p, lastGear, lastK) < geoCost(q, lastGear, lastK);
    });
    for (auto &p : words) {
        deadline();
        if (w.check(a, p)) {
            answer = p;
            return true;
        }
    }
    return false;
}
Result search(const Scene &s, World &w, const std::string &method, const Options &o) {
    Result r;
    const json cfg=o.external.value("common_ha",json::object());
    const double xy=cfg.value("xy_resolution_m",1.0), yaw=cfg.value("yaw_resolution_deg",5.0)*pi/180;
    const double step=cfg.value("primitive_length_m",3.0);
    const int shotEvery=cfg.value("shot_interval",10);
    const auto steering=cfg.value("steering_fractions",std::vector<double>{-1,-.5,0,.5,1});
    const json gha=o.external.value("methods",json::object()).value("C-MINLP",json::object());
    const int ghaLimit=gha.value("search_candidate_limit",30);
    const double ghaImprove=gha.value("search_improve_seconds",.5);
    auto stateKey=[&](Pose q,int gear) {
        int bins=int(std::llround(2*pi/yaw));
        int angle=int(std::llround(q.t/yaw))%bins; if(angle<0)angle+=bins;
        return std::to_string(std::llround(q.x/xy))+","+std::to_string(std::llround(q.y/xy))+","+std::to_string(angle)+","+std::to_string(gear);
    };
    auto cost=[&](const Path& path,int gear=0,double lastK=0.) {
        double total=0;
        for(auto v:path) {
            total+=v.L*(v.gear<0?cfg.value("reverse_weight",1.35):1.0);
            if(gear)total+=cfg.value("gear_penalty_m",5.0)*(v.gear!=gear);
            total+=cfg.value("steering_change_weight_m",2.0)*std::abs(v.k0-lastK)*s.truck.R;
            gear=v.gear;lastK=v.k1;
        }
        return total;
    };
    r.diagnostics={{"shared_ha_settings",cfg}};
    try {
        Scope scope("search_expansion");
        bool reverse = method == "GHA";
        Pose A = anchor(s), start = reverse ? A : s.start, goal = reverse ? s.start : A;
        Path tail = {{s.tail, 0, 0, -1}};
        if (!w.check(A, tail))
            return r;
        std::unique_ptr<Grid> grid;
        if (!reverse)
            grid = std::make_unique<Grid>(w, goal);
        std::vector<Node> nodes(1);
        nodes[0].q = start;
        nodes[0].gear = reverse ? 1 : 0;
        nodes[0].h =
            reverse ? 0 : std::max(rsDistance(start, goal, s.truck.R), grid->at(start, goal));
        Heap heap;
        std::uint64_t seq = 0;
        heap.push({nodes[0].h, 0, seq++});
        std::unordered_map<std::string, double> seen;
        seen[stateKey(start, nodes[0].gear)] = 0;
        while (!heap.empty() && nodes.size() < size_t(o.maxNodes)) {
            deadline();
            if(reverse && r.success && ctx && ctx->elapsed()-r.first>=ghaImprove) return r;
            auto entry = heap.top();
            heap.pop();
            int id = entry.id;
            Node n = nodes[id];
            auto ky = stateKey(n.q, n.gear);
            if (seen[ky] < n.g - 1e-8)
                continue;
            r.expanded++;
            if (r.expanded == 1 || r.expanded % shotEvery == 0) {
                std::vector<Path> pool;
                if (reverse) {
                    auto all = dubinsWords(n.q, goal, s.truck.R);
                    for (int gear : {1, -1}) {
                        int best = -1;
                        double L = inf;
                        for (int j = 0; j < int(all.size()); j++)
                            if (!all[j].empty() && all[j][0].gear == gear && length(all[j]) < L) {
                                L = length(all[j]);
                                best = j;
                            }
                        if (best >= 0 && w.check(n.q, all[best]))
                            pool.push_back(all[best]);
                    }
                } else {
                    Path p;
                    auto scoreWithTail=[&](const Path& v,int gear,double k){return cost(cat(v,tail),gear,k);};
                    if (shot(n.q, goal, w, p, n.gear, n.move.empty() ? 0 : n.move.back().k1,scoreWithTail))
                        pool.push_back(p);
                }
                for (auto &p : pool) {
                    Path q = cat(trace(nodes, id), p);
                    if (reverse)
                        q = invert(q);
                    q = cat(std::move(q), tail);
                    if (accept(s, w, q, r, method) &&
                        (!reverse || o.diagnosticFirstOnly || r.candidates >= ghaLimit))
                        return r;
                }
            }
            for (int gear : {1, -1})
                for (double steer : steering) {
                    deadline();
                    Path move = {{step, steer / s.truck.R, steer / s.truck.R, gear}};
                    Pose q = endpoint(n.q, move);
                    Path phys = move;
                    if (reverse)
                        phys[0].gear = -gear;
                    double g = n.g + cost(phys, reverse ? -n.gear : n.gear,
                                             n.move.empty() ? 0 : n.move.back().k1);
                    std::string k = stateKey(q, gear);
                    auto it = seen.find(k);
                    if (it != seen.end() && it->second <= g + 1e-8)
                        continue;
                    if (!w.check(n.q, move))
                        continue;
                    double h =
                        reverse ? 0 : std::max(rsDistance(q, goal, s.truck.R), grid->at(q, goal));
                    if (nodes.size() >= size_t(o.maxNodes))
                        break;
                    int idx = int(nodes.size());
                    nodes.push_back({q, id, move, g, h, gear, 0});
                    seen[k] = g;
                    heap.push({g + h, idx, seq++});
                }
        }
    } catch (Timeout &) {
        r.reason = r.success ? "budget_with_incumbent" : "timeout";
    }
    return r;
}

} // namespace mp
