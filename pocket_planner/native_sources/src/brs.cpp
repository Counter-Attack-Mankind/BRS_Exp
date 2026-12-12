#include "core.hpp"
namespace mp {
struct SelectionBudget {
    double saved;
    SelectionBudget() : saved(ctx->stopAt) {}
    ~SelectionBudget() {
        ctx->stopAt = saved;
    }
    void start(double seconds) {
        ctx->stopAt = std::min(saved, ctx->elapsed() + seconds);
    }
};
struct PrefixContext {
    Path saved;
    PrefixContext(const Path &p) : saved(std::move(ctx->retainedPrefix)) {
        ctx->retainedPrefix = p;
    }
    ~PrefixContext() {
        ctx->retainedPrefix = std::move(saved);
    }
};
static Pose anchor(const Scene &s) {
    return advance(s.goal, {s.tail, 0, 0, 1});
}
static Path tail(const Scene &s) {
    return {{s.tail, 0, 0, -1}};
}
static std::vector<double> scales(double R, const std::vector<double> &f) {
    std::vector<double> v;
    for (double x : f)
        v.push_back(R * x);
    return v;
}
static bool direct(const Scene &s, World &w, int gear, Result &r, const Options &o) {
    Scope scope("direct_connection");
    SelectionBudget budget;
    try {
        Pose A = anchor(s);
        auto candidates = gear < 0 ? connect(A, s.start, scales(s.truck.R, w.params.robot.value("direct_radius_factors",std::vector<double>{1,1.3,1.7})), w.params.robot.value("direct_ramps",std::vector<double>{4,8}))
                                   : connect(s.start, A, scales(s.truck.R, w.params.robot.value("direct_radius_factors",std::vector<double>{1,1.3,1.7})), w.params.robot.value("direct_ramps",std::vector<double>{4,8}));
        for (auto &p : candidates) {
            deadline();
            Path exec = gear < 0 ? invert(p) : p;
            if (!w.check(s.start, exec, 0, true))
                continue;
            Path all = cat(exec, tail(s));
            if (accept(s, w, all, r, gear < 0 ? "I-direct" : "II-direct", true)) {
                if (gear < 0 || r.candidates >= o.candidateLimit || o.selectionSeconds <= 0)
                    return true;
                if (r.candidates == 1)
                    budget.start(o.selectionSeconds);
            }
        }
    } catch (Timeout &) {
        if (!r.success)
            throw;
    }
    return r.success;
}
static bool one(const Scene &s, World &w, int kind, int level, Result &r, const Options &o) {
    Scope scope(kind == 2 ? "goal_side_candidates" : "start_side_candidates");
    Pose A = anchor(s), root = kind == 2 ? s.goal : s.start;
    struct Fan {
        Path p;
        Pose cusp;
    };
    std::vector<Fan> fans;
    struct Item {
        double cost;
        int fan;
        Path connection;
        bool full;
        std::uint64_t seq;
    };
    struct More {
        bool operator()(const Item &a, const Item &b) const {
            return a.cost > b.cost || (a.cost == b.cost && a.seq > b.seq);
        }
    };
    std::priority_queue<Item, std::vector<Item>, More> heap;
    std::uint64_t seq = 0;
    std::vector<double> rad = level >= 2 ? std::vector<double>{1, 1.4, 1.8, 2.4}
                                         : std::vector<double>{1, 1.4},
                        ramp = level == 3 ? std::vector<double>{1} : std::vector<double>{4, 8},
                        stems = kind == 2 ? std::vector<double>{s.tail, s.tail + 8, s.tail + 16}
                                          : std::vector<double>{0, 8};
    int da = level == 3 ? 1 : 15;
    {
        Scope generation("fan_generation");
        for (double L : stems)
            for (double R : scales(s.truck.R, rad))
                for (double rr : ramp)
                    for (int side : {-1, 1})
                        for (int angle = 0; angle <= 150; angle += da) {
                            deadline();
                            if (angle == 0 && side < 0)
                                continue;
                            Path p;
                            if (L > 0)
                                p.push_back({L, 0, 0, 1});
                            p = cat(std::move(p), turn(side * angle * pi / 180., R, rr));
                            if (p.empty() || !w.check(root, p, 0, true))
                                continue;
                            Pose q = endpoint(root, p);
                            double lower = kind == 2 ? distance(s.start, q) + w.params.robot.value("reverse_weight",1.35) * length(p)
                                                     : length(p) + w.params.robot.value("reverse_weight",1.35) * (distance(A, q) + s.tail);
                            int id = int(fans.size());
                            fans.push_back({std::move(p), q});
                            heap.push({lower, id, {}, false, seq++});
                        }
    }
    SelectionBudget budget;
    try {
        auto connR = scales(s.truck.R, level == 3 ? std::vector<double>{1, 1.4} : rad);
        std::vector<double> connRamp = level == 3 ? std::vector<double>{1} : std::vector<double>{4};
        while (!heap.empty()) {
            deadline();
            auto item = heap.top();
            heap.pop();
            auto &f = fans[item.fan];
            if (!item.full) {
                auto ps = connect(kind == 2 ? s.start : A, f.cusp, connR, connRamp);
                for (auto &p : ps) {
                    double cost = kind == 2 ? length(p) + w.params.robot.value("reverse_weight",1.35) * length(f.p)
                                            : length(f.p) + w.params.robot.value("reverse_weight",1.35) * (length(p) + s.tail);
                    heap.push({cost, item.fan, std::move(p), true, seq++});
                }
            } else {
                if (!w.check(kind == 2 ? s.start : A, item.connection, 0, true))
                    continue;
                Path p = kind == 2 ? cat(item.connection, invert(f.p))
                                   : cat(f.p, cat(invert(item.connection), tail(s)));
                if (accept(s, w, p, r, kind == 2 ? "II-fan" : "III-fan", true)) {
                    if (r.candidates >= o.candidateLimit || o.selectionSeconds <= 0)
                        return true;
                    if (r.candidates == 1)
                        budget.start(o.selectionSeconds);
                }
            }
        }
    } catch (Timeout &) {
        if (!r.success)
            throw;
    }
    return r.success;
}
static Result local(const Scene &s, World &w, const Options &o, int levels) {
    Scope scope("local_scheduler");
    Result r;
    Pose A = anchor(s);
    if (!w.check(A, tail(s), 0, true))
        return r;
    const double angle = std::abs(wrap(s.start.t - s.goal.t)) * 180 / pi;
    double seconds = o.smallSearchSeconds;
    if (o.entranceClasses != 0 && angle > o.smallAngle)
        seconds = o.entranceClasses == 3 && angle <= o.mediumAngle ? o.mediumSearchSeconds : 0;
    if (reverseOnly(s,w,o,seconds,r)) return r;
    int a = o.reverseOrder ? 3 : 2, b = 5 - a;
    for (int level = 1; level <= levels; level++)
        for (int kind : {a, b}) {
            deadline();
            if (!(o.branchMask & (1 << (kind - 1))))
                continue;
            if (o.brsPolicy == 2 && kind == 3)
                continue;
            if (o.brsPolicy == 3 && kind == 2)
                continue;
            if (kind == 2 && level == 1 && direct(s, w, 1, r, o))
                return r;
            if (one(s, w, kind, level, r, o))
                return r;
        }
    return r;
}
Result brs(const Scene &s, World &w, const Options &o) {
    Result r = local(s, w, o, o.levels);
    if (r.success)
        return r;
    Scope scope("prefix_expansion");
    struct Node {
        Pose q;
        Path p;
        int depth;
    };
    std::vector<Node> queue = {{s.start, {}, 0}};
    std::set<std::array<long long, 6>> seen;
    size_t head = 0;
    int tested = 0;
    while (head < queue.size() && tested < o.maxPrefix) {
        deadline();
        Node parent = queue[head++];
        if (parent.depth >= o.depth)
            continue;
        for (double L : w.params.robot.value("prefix_lengths",std::vector<double>{4,8,12}))
            for (int gear : {-1, 1})
                for (double side : {-1., 1.}) {
                    deadline();
                    Path ext = prefix(gear, side, L, s.truck.R,w.params.robot.value("primitive_ramp",1.0));
                    if (!w.check(parent.q, ext, 0, true))
                        continue;
                    Path pre = cat(parent.p, ext);
                    int nc = 0;
                    for (size_t i = 1; i < pre.size(); i++)
                        nc += pre[i].gear != pre[i - 1].gear;
                    if (nc > o.maxCusps)
                        continue;
                    Pose q = endpoint(parent.q, ext);
                    std::array<long long, 6> key = {std::llround(q.x / 1e-6),
                                                    std::llround(q.y / 1e-6),
                                                    std::llround(wrap(q.t) / 1e-8),
                                                    gear,
                                                    nc,
                                                    parent.depth + 1};
                    if (!seen.insert(key).second)
                        continue;
                    if (tested++ >= o.maxPrefix)
                        break;
                    Scene child = s;
                    child.start = q;
                    Result sub;
                    {
                        PrefixContext retained(pre);
                        sub = local(child, w, o, o.childLevels);
                    }
                    if (sub.success) {
                        Path all = cat(pre, sub.pieces);
                        int total = 0;
                        for (size_t i = 1; i < all.size(); i++)
                            total += all[i].gear != all[i - 1].gear;
                        if (total <= o.maxCusps) {
                            // accept() has already checked and geometrically evaluated prefix + suffix from
                            // the original start. Transfer that complete path incumbent without
                            // restarting validation after the shared deadline is reached.
                            r = std::move(sub);
                            r.pieces = std::move(all);
                            r.branch = "prefix+" + r.branch;
                            r.prefixDepth = parent.depth + 1;
                            r.expanded = tested;
                            return r;
                        }
                    }
                    if (parent.depth + 1 < o.depth)
                        queue.push_back({q, std::move(pre), parent.depth + 1});
                }
    }
    r.expanded = tested;
    return r;
}
} // namespace mp
