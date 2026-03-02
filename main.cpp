#include <iostream>
#include <vector>
#include <string>
#include <fstream>
#include <cmath>
#include <queue>
#include <unordered_set>
#include <unordered_map>
#include <algorithm>
#include <iomanip>

#include <nlohmann/json.hpp>

using json = nlohmann::json;

// --- 基础数据结构 ---

struct Point3D {
    int x, y, z;
    bool operator==(const Point3D& o) const { return x == o.x && y == o.y && z == o.z; }
};

struct Point3DHash {
    size_t operator()(const Point3D& p) const {
        return ((size_t)p.x * 73856093) ^ ((size_t)p.y * 19349663) ^ ((size_t)p.z * 83492791);
    }
};

struct State {
    int x, y, z, dx, dy;
    bool operator==(const State& o) const {
        return x == o.x && y == o.y && z == o.z && dx == o.dx && dy == o.dy;
    }
};

struct StateHash {
    size_t operator()(const State& s) const {
        size_t h = ((size_t)s.x * 73856093) ^ ((size_t)s.y * 19349663) ^ ((size_t)s.z * 83492791);
        h ^= (size_t)(s.dx + 1) << 10;
        h ^= (size_t)(s.dy + 1) << 20;
        return h;
    }
};

struct PairHash {
    size_t operator()(const std::pair<int, int>& p) const {
        return ((size_t)p.first * 73856093) ^ ((size_t)p.second * 19349663);
    }
};

struct Node {
    double f, g;
    State s;
    bool operator>(const Node& o) const { return f > o.f; }
};

struct NetBump {
    std::string name;
    int type;
};

struct Net {
    std::string name;
    std::vector<NetBump> bumps;
};

// --- 布线器类 ---

class GridRouter {
public:
    int max_x, max_y;
    std::unordered_map<std::string, std::pair<int, int>> c4_bumps;
    std::unordered_map<std::string, std::pair<int, int>> micro_bumps;
    std::unordered_set<std::pair<int, int>, PairHash> all_bump_xys;
    std::vector<Net> nets;

    std::unordered_set<Point3D, Point3DHash> global_occupied;
    std::unordered_map<std::string, std::vector<Point3D>> global_paths;
    
    std::unordered_map<std::pair<int, int>, std::vector<std::pair<int, int>>, PairHash> allowed_moves;

    GridRouter(const json& grid_info, const json& net_data) {
        max_x = grid_info["grid_info"]["grid_max_width"];
        max_y = grid_info["grid_info"]["grid_max_height"];

        for (auto& b : grid_info["bottom_layer"]) {
            std::string name = b["c4_name"];
            int x = b["grid_coord_x"], y = b["grid_coord_y"];
            c4_bumps[name] = {x, y};
            all_bump_xys.insert({x, y});
        }
        for (auto& b : grid_info["top_layer"]) {
            std::string name = b["bump_name"];
            int x = b["grid_coord_x"], y = b["grid_coord_y"];
            micro_bumps[name] = {x, y};
            all_bump_xys.insert({x, y});
        }

        for (auto& n : net_data["nets"]) {
            Net net;
            net.name = n["net_name"];
            for (auto& b : n["bumps"]) {
                net.bumps.push_back({b["bump_name"], b["bump_type"]});
            }
            nets.push_back(net);
        }

        _init_turn_constraints();
        std::cout << "[Init] Map: " << max_x << "x" << max_y << ", Nets: " << nets.size() << std::endl;
    }

    void _init_turn_constraints() {
        std::vector<std::pair<int, int>> all_dirs = {
            {1,0}, {1,1}, {0,1}, {-1,1}, {-1,0}, {-1,-1}, {0,-1}, {1,-1}
        };
        allowed_moves[{0,0}] = all_dirs;

        for (auto& d1 : all_dirs) {
            std::vector<std::pair<int, int>> allowed;
            double angle1 = atan2(d1.second, d1.first);
            for (auto& d2 : all_dirs) {
                double angle2 = atan2(d2.second, d2.first);
                double diff = std::abs(angle1 - angle2);
                if (diff > M_PI) diff = 2 * M_PI - diff;
                if (diff * 180.0 / M_PI <= 90.1) {
                    allowed.push_back(d2);
                }
            }
            allowed_moves[d1] = allowed;
        }
    }

    Point3D get_bump_coord(const std::string& name, int type, int top_z) {
        if (type == 2 && c4_bumps.count(name)) return {c4_bumps[name].first, c4_bumps[name].second, 0};
        if (type == 1 && micro_bumps.count(name)) return {micro_bumps[name].first, micro_bumps[name].second, top_z};
        return {-1, -1, -1};
    }

    double heuristic(Point3D p, Point3D end) {
        int dx = std::abs(p.x - end.x);
        int dy = std::abs(p.y - end.y);
        int dz = std::abs(p.z - end.z);
        return ((dx + dy) + (1.414 - 2.0) * std::min(dx, dy) + dz) * 1.5;
    }

    double get_net_distance(const Net& net, int top_z) {
        if (net.bumps.size() != 2) return 999999;
        Point3D p1 = get_bump_coord(net.bumps[0].name, net.bumps[0].type, top_z);
        Point3D p2 = get_bump_coord(net.bumps[1].name, net.bumps[1].type, top_z);
        return std::abs(p1.x - p2.x) + std::abs(p1.y - p2.y) + std::abs(p1.z - p2.z);
    }

    void solve(const std::string& output_path) {
        int num_routing_layers = 4;
        std::vector<Net> nets_to_route = nets;
        auto start_time = std::chrono::steady_clock::now();

        while (true) {
            int top_z = num_routing_layers + 1;
            std::cout << "\n" << std::string(40, '=') << std::endl;
            std::cout << "[System] Layers: 0-" << top_z << " Remaining: " << nets_to_route.size() << std::endl;

            std::vector<Net> failed = route_subset(nets_to_route, num_routing_layers, top_z);

            if (failed.empty()) {
                auto end_time = std::chrono::steady_clock::now();
                double elapsed = std::chrono::duration<double>(end_time - start_time).count();
                std::cout << "\n[System] Routing COMPLETED. Time: " << elapsed << "s" << std::endl;
                save_output(output_path, num_routing_layers);
                return;
            }

            if (num_routing_layers > 60) {
                std::cout << "Error: Max layers reached." << std::endl;
                return;
            }

            std::cout << "[System] " << failed.size() << " nets failed. Increasing layers..." << std::endl;
            int old_top_z = top_z;
            num_routing_layers += 2;
            int new_top_z = num_routing_layers + 1;

            extend_existing_routes(old_top_z, new_top_z);
            nets_to_route = failed;
        }
    }

    void extend_existing_routes(int old_z, int new_z) {
        int count = 0;
        for (auto& pair : global_paths) {
            auto& path = pair.second;
            if (path.empty()) continue;

            if (path.front().z == old_z) {
                for (int z = old_z + 1; z <= new_z; ++z) {
                    Point3D p = {path.front().x, path.front().y, z};
                    path.insert(path.begin(), p);
                    global_occupied.insert(p);
                }
                count++;
            }
            if (path.back().z == old_z) {
                for (int z = old_z + 1; z <= new_z; ++z) {
                    Point3D p = {path.back().x, path.back().y, z};
                    path.push_back(p);
                    global_occupied.insert(p);
                }
                count++;
            }
        }
        if (count > 0) std::cout << "  [Maintenance] Extended " << count << " paths to Z=" << new_z << std::endl;
    }

    std::vector<Net> route_subset(std::vector<Net>& subset, int num_layers, int top_z) {
        std::sort(subset.begin(), subset.end(), [&](const Net& a, const Net& b) {
            return get_net_distance(a, top_z) < get_net_distance(b, top_z);
        });

        std::vector<Net> failed;
        int success = 0;

        for (size_t i = 0; i < subset.size(); ++i) {
            Net& net = subset[i];
            Point3D start = get_bump_coord(net.bumps[0].name, net.bumps[0].type, top_z);
            Point3D end = get_bump_coord(net.bumps[1].name, net.bumps[1].type, top_z);

            std::vector<Point3D> path = find_path(start, end, num_layers, top_z, 100, 50000);
            if (path.empty()) {
                path = find_path(start, end, num_layers, top_z, 500, 100000);
            }

            if (!path.empty()) {
                global_paths[net.name] = path;
                for (auto& p : path) global_occupied.insert(p);
                success++;
            } else {
                failed.push_back(net);
            }

            if ((i + 1) % 50 == 0) std::cout << "    - Processed " << (i + 1) << "/" << subset.size() << " Failures: " << failed.size() << std::endl;
        }
        std::cout << "  [Result] Success: " << success << ", Failed: " << failed.size() << std::endl;
        return failed;
    }

    std::vector<Point3D> find_path(Point3D start, Point3D end, int num_layers, int top_z, int margin, int max_steps) {
        int min_x = std::max(0, std::min(start.x, end.x) - margin);
        int max_x_b = std::min(max_x, std::max(start.x, end.x) + margin);
        int min_y = std::max(0, std::min(start.y, end.y) - margin);
        int max_y_b = std::min(max_y, std::max(start.y, end.y) + margin);

        std::priority_queue<Node, std::vector<Node>, std::greater<Node>> pq;
        std::unordered_map<State, double, StateHash> visited;
        std::unordered_map<State, State, StateHash> came_from;

        State start_state = {start.x, start.y, start.z, 0, 0};
        pq.push({heuristic(start, end), 0, start_state});
        visited[start_state] = 0;

        int steps = 0;
        while (!pq.empty()) {
            Node curr = pq.top(); pq.pop();
            if (++steps > max_steps) break;

            if (curr.g > visited[curr.s]) continue;

            if (curr.s.x == end.x && curr.s.y == end.y && curr.s.z == end.z) {
                std::vector<Point3D> path;
                State s = curr.s;
                while (true) {
                    path.push_back({s.x, s.y, s.z});
                    if (s.x == start.x && s.y == start.y && s.z == start.z && s.dx == 0 && s.dy == 0) break;
                    s = came_from[s];
                }
                std::reverse(path.begin(), path.end());
                return path;
            }

            // 平面移动
            auto& allowed = allowed_moves[{curr.s.dx, curr.s.dy}];
            for (auto& d : allowed) {
                int nx = curr.s.x + d.first, ny = curr.s.y + d.second, nz = curr.s.z;
                if (nx < min_x || nx > max_x_b || ny < min_y || ny > max_y_b) continue;

                if ((nz == 0 || nz == top_z) && !(nx == end.x && ny == end.y && nz == end.z) && !(nx == start.x && ny == start.y && nz == start.z)) continue;
                if (all_bump_xys.count({nx, ny}) && !(nx == start.x && ny == start.y) && !(nx == end.x && ny == end.y)) continue;
                if (global_occupied.count({nx, ny, nz})) continue;

                double move_cost = (d.first != 0 && d.second != 0) ? 1.414 : 1.0;
                if (d.first != curr.s.dx || d.second != curr.s.dy) move_cost += 0.2;
                if (nz > 0 && nz < top_z) move_cost += (num_layers - nz) * 0.1;

                double next_g = curr.g + move_cost;
                State next_s = {nx, ny, nz, d.first, d.second};
                if (visited.find(next_s) == visited.end() || next_g < visited[next_s]) {
                    visited[next_s] = next_g;
                    pq.push({next_g + heuristic({nx, ny, nz}, end), next_g, next_s});
                    came_from[next_s] = curr.s;
                }
            }

            // 垂直移动
            for (int dz : {-1, 1}) {
                int nz = curr.s.z + dz;
                if (nz < 0 || nz > top_z) continue;
                if (global_occupied.count({curr.s.x, curr.s.y, nz})) continue;

                double next_g = curr.g + 3.0;
                State next_s = {curr.s.x, curr.s.y, nz, 0, 0};
                if (visited.find(next_s) == visited.end() || next_g < visited[next_s]) {
                    visited[next_s] = next_g;
                    pq.push({next_g + heuristic({curr.s.x, curr.s.y, nz}, end), next_g, next_s});
                    came_from[next_s] = curr.s;
                }
            }
        }
        return {};
    }

    void save_output(const std::string& path, int num_layers) {
        json out;
        for (auto const& [name, path_pts] : global_paths) {
            json segments = json::array();
            if (path_pts.size() < 2) continue;

            Point3D seg_start = path_pts[0];
            std::vector<int> cur_vec = {path_pts[1].x - path_pts[0].x, path_pts[1].y - path_pts[0].y, path_pts[1].z - path_pts[0].z};

            for (size_t i = 1; i < path_pts.size() - 1; ++i) {
                std::vector<int> next_vec = {path_pts[i+1].x - path_pts[i].x, path_pts[i+1].y - path_pts[i].y, path_pts[i+1].z - path_pts[i].z};
                if (next_vec != cur_vec) {
                    segments.push_back(create_seg(seg_start, path_pts[i]));
                    seg_start = path_pts[i];
                    cur_vec = next_vec;
                }
            }
            segments.push_back(create_seg(seg_start, path_pts.back()));
            out[name] = segments;
        }
        std::ofstream o(path);
        o << out.dump(4);
    }

    json create_seg(Point3D p1, Point3D p2) {
        return {
            {"start_grid_coordinate", {p1.x, p1.y, "layer" + std::to_string(p1.z)}},
            {"end_grid_coordinate", {p2.x, p2.y, "layer" + std::to_string(p2.z)}}
        };
    }
};

int main(int argc, char** argv) {
    if (argc < 4) return 1;
    try {
        std::ifstream f1(argv[1]), f2(argv[2]);
        json g, n; f1 >> g; f2 >> n;
        GridRouter router(g, n);
        router.solve(argv[3]);
    } catch (std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
    }
    return 0;
}