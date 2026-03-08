#include <iostream>
#include <vector>
#include <cmath>
#include <cstdlib>
#include <queue>
#include <omp.h>
#include <mutex>
#include <algorithm>
#include <unordered_map>
#include <map>
#include <atomic>
#include <memory>
#include <iomanip>
#include <thread>
#include <fstream>
#include <limits>
#include <tuple> // For std::tuple if needed, though structs are used

#include <osmium/io/any_input.hpp>
#include <osmium/handler.hpp>
#include <osmium/visitor.hpp>
#include <osmium/geom/haversine.hpp>

// Constants
const double MAXDOUBLE = std::numeric_limits<double>::max();

// --- Struct Definitions ---
struct Edge {
    int to;
    double distance; // Geometric distance
    double angle;    // Bearing/angle of the edge
};

struct Node {
    int index;
    double cost;            // Cost for A* (currently angle-based)
    double estimated_total; // cost + heuristic
    double angle;           // Angle of arrival at this node
};

struct CompareNode {
    bool operator()(const Node& a, const Node& b) const {
        return a.estimated_total > b.estimated_total;
    }
};

// Result for a single path segment computation
struct SegmentResult {
    std::vector<int> path;
    double angle_cost;
    double distance; // Geometric distance of this segment
};

// Result for a full route computation
struct RouteResult {
    std::vector<int> full_path;
    double total_angle_cost;
    std::vector<double> cumulative_distances; // Cumulative geometric distance at each waypoint
    double total_route_distance;             // Total geometric distance of the entire route
};


// --- Global Variables ---
static std::vector<std::vector<Edge>> adjListCurvature;
static std::vector<std::pair<double,double>> coordinates;
static std::unordered_map<osmium::object_id_type, int> node_id_to_index;
static std::mutex global_mutex;


// --- Osmium Handlers ---
class NodeHandler : public osmium::handler::Handler {
public:
    NodeHandler() : node_count(0) {}

    void node(const osmium::Node& node) {
        std::lock_guard<std::mutex> lock(global_mutex);
        node_id_to_index[node.id()] = (int)coordinates.size();
        coordinates.emplace_back(node.location().lat(), node.location().lon());
        node_count++;
    }

    void printStats() const {
        std::cout << "Total nodes read: " << node_count << std::endl;
    }

private:
    size_t node_count;
};

class WayHandler : public osmium::handler::Handler {
public:
    WayHandler() : way_count(0), edge_count(0) {}

    void way(const osmium::Way& way) {
        const char* highway = way.tags()["highway"];
        if (!highway) return;
        const osmium::NodeRefList& nodes = way.nodes();
        if (nodes.size() < 2) return;

        bool added_any_edge = false;
        std::vector<osmium::object_id_type> node_refs;
        node_refs.reserve(nodes.size());
        for (const auto& node_ref : nodes) {
            node_refs.push_back(node_ref.ref());
        }

        for (size_t i = 1; i < node_refs.size(); ++i) {
            osmium::object_id_type from_id = node_refs[i - 1];
            osmium::object_id_type to_id   = node_refs[i];

            int from_index = getNodeIndex(from_id);
            int to_index   = getNodeIndex(to_id);
            if (from_index == -1 || to_index == -1) {
                continue;
            }

            if (from_index >= (int)adjListCurvature.size() || to_index >= (int)adjListCurvature.size()) {
                continue;
            }

            double from_lat = coordinates[from_index].first;
            double from_lon = coordinates[from_index].second;
            double to_lat   = coordinates[to_index].first;
            double to_lon   = coordinates[to_index].second;

            double distance = osmium::geom::haversine::distance(
                    osmium::Location(from_lon, from_lat),
                    osmium::Location(to_lon, to_lat)
            );

            double dx = to_lon - from_lon;
            double dy = to_lat - from_lat;
            double angle = atan2(dy, dx);
            if (angle < 0) {
                angle += 2 * M_PI;
            }

            addEdge(from_index, to_index, distance, angle);
            addEdge(to_index, from_index, distance, angle); // Assuming bidirectional for now
            added_any_edge = true;
            edge_count += 2;
        }

        if (added_any_edge) {
            way_count++;
            if (way_count % 10000 == 0) {
                std::cout << "Processed " << way_count << " ways, "
                          << edge_count << " edges so far..." << std::endl;
            }
        }
    }

    void printStats() const {
        std::cout << "Total ways processed: " << way_count << std::endl;
        std::cout << "Total edges added: " << edge_count << std::endl;

        size_t non_empty_nodes = 0;
        size_t max_edges = 0;
        for (const auto& edges : adjListCurvature) {
            if (!edges.empty()) {
                non_empty_nodes++;
                max_edges = std::max(max_edges, edges.size());
            }
        }
        std::cout << "Nodes with edges: " << non_empty_nodes << " out of " << adjListCurvature.size() << std::endl;
        std::cout << "Maximum edges for a single node: " << max_edges << std::endl;
    }

private:
    size_t way_count;
    size_t edge_count;

    int getNodeIndex(osmium::object_id_type node_id) const {
        std::lock_guard<std::mutex> lock(global_mutex); // Lock needed if called concurrently, though typically not for WayHandler itself
        auto it = node_id_to_index.find(node_id);
        return (it != node_id_to_index.end()) ? it->second : -1;
    }

    void addEdge(int from_index, int to_index, double distance, double angle) {
        std::lock_guard<std::mutex> lock(global_mutex); // Lock needed if called concurrently
        if (from_index >= 0 && to_index >= 0 &&
            from_index < (int)adjListCurvature.size() && to_index < (int)adjListCurvature.size()) {
            adjListCurvature[from_index].push_back({to_index, distance, angle});
        }
    }
};

// --- Helper Functions ---
static double heuristic(int current, int destination) {
    // Heuristic for A* (currently angle-based, so heuristic might be distance or 0)
    // For angle cost, a simple distance heuristic might not be directly compatible.
    // Using Haversine distance as a general heuristic, but its effect on angle-cost A* needs care.
    // If the primary cost is turning angle, a distance heuristic might mislead.
    // For simplicity, let's use 0 or a scaled distance. Here, using Haversine for estimation.
    double current_lat = coordinates[current].first;
    double current_lon = coordinates[current].second;
    double dest_lat = coordinates[destination].first;
    double dest_lon = coordinates[destination].second;

    return osmium::geom::haversine::distance(
            osmium::Location(current_lon, current_lat),
            osmium::Location(dest_lon, dest_lat)
    );
}

static int findClosestNode(double lat, double lon) {
    double min_distance = MAXDOUBLE;
    int closest_node = -1;

    for (size_t i = 0; i < coordinates.size(); ++i) {
        if (adjListCurvature[i].empty() && i > 0) continue; // Allow node 0 even if no edges yet

        double node_lat = coordinates[i].first;
        double node_lon = coordinates[i].second;
        double distance = osmium::geom::haversine::distance(
                osmium::Location(lon, lat),
                osmium::Location(node_lon, node_lat)
        );

        if (distance < min_distance) {
            min_distance = distance;
            closest_node = (int)i;
        }
    }

    if (closest_node != -1 && min_distance < 10000) { // 10km threshold
        std::cout << "Found connected node " << closest_node
                  << " at distance " << min_distance
                  << "m with " << adjListCurvature[closest_node].size()
                  << " connections" << std::endl;
        return closest_node;
    }

    std::cout << "Warning: Could not find a connected node near coordinates ("
              << lat << ", " << lon << ")" << std::endl;
    return -1;
}

static void writePathToGeoJSON(const std::vector<int>& path, const std::string& filename) {
    if (path.empty()) {
        std::cerr << "Warning: Attempting to write empty path to GeoJSON: " << filename << std::endl;
        return;
    }
    std::string fullPath = "C:\\Users\\Bread\\ClionProjects\\untitled6\\" + filename; // Consider making path configurable
    std::ofstream ofs(fullPath);
    if (!ofs.is_open()) {
        std::cerr << "Error: Could not open file " << filename << " for writing.\n";
        return;
    }
    ofs << std::fixed << std::setprecision(6);
    ofs << "{ \"type\": \"FeatureCollection\", \"features\": [ { \"type\": \"Feature\", \"properties\": {}, \"geometry\": { \"type\": \"LineString\", \"coordinates\": [";
    for (size_t i = 0; i < path.size(); ++i) {
        int node_idx = path[i];
        if (node_idx < 0 || node_idx >= (int)coordinates.size()) {
            std::cerr << "Error: Invalid node index " << node_idx << " in path for GeoJSON." << std::endl;
            continue;
        }
        double lat = coordinates[node_idx].first;
        double lon = coordinates[node_idx].second;
        ofs << "[" << lon << ", " << lat << "]";
        if (i != path.size() - 1) {
            ofs << ",";
        }
    }
    ofs << "] } } ] }";
    ofs.close();
}

// --- Pathfinding Logic ---
static SegmentResult computeSingleSegmentPath(int source, int destination) {
    int N = (int)adjListCurvature.size();
    if (source < 0 || source >= N || destination < 0 || destination >= N) {
        std::cerr << "Error: Invalid source or destination node index in computeSingleSegmentPath." << std::endl;
        return {{}, MAXDOUBLE, MAXDOUBLE};
    }

    std::priority_queue<Node, std::vector<Node>, CompareNode> open_set;
    std::vector<double> cost_g(N, MAXDOUBLE);      // Angle cost from source
    std::vector<double> angle_at_node(N, 0.0); // Angle of arrival
    std::vector<int> previous_node(N, -1);
    std::vector<bool> closed_set(N, false);

    cost_g[source] = 0.0;
    open_set.push({source, 0.0, heuristic(source, destination), 0.0}); // Initial angle can be 0

    int meet_node = -1;

    while (!open_set.empty()) {
        Node current = open_set.top();
        open_set.pop();

        if (closed_set[current.index]) continue;
        closed_set[current.index] = true;

        if (current.index == destination) {
            meet_node = destination;
            break;
        }

        for (const auto& edge : adjListCurvature[current.index]) {
            int neighbor = edge.to;
            if (closed_set[neighbor]) continue;

            double turning_angle_cost = 0.0;
            if (current.index != source) { // No turning cost at the very first node
                turning_angle_cost = std::fabs(edge.angle - angle_at_node[current.index]);
                if (turning_angle_cost > M_PI) {
                    turning_angle_cost = 2 * M_PI - turning_angle_cost;
                }
            }


            double new_angle_cost = cost_g[current.index] + turning_angle_cost; // Add heuristic for A*? No, g-cost is just path cost.

            if (new_angle_cost < cost_g[neighbor]) {
                cost_g[neighbor] = new_angle_cost;
                angle_at_node[neighbor] = edge.angle;
                previous_node[neighbor] = current.index;
                double estimated_total = new_angle_cost + heuristic(neighbor, destination);
                open_set.push({neighbor, new_angle_cost, estimated_total, edge.angle});
            }
        }
    }

    std::vector<int> path_nodes;
    double segment_angle_cost_val = MAXDOUBLE;
    double segment_distance_val = 0.0;

    if (meet_node != -1 && cost_g[meet_node] != MAXDOUBLE) {
        segment_angle_cost_val = cost_g[meet_node];
        int current_node_in_reconstruction = meet_node;
        while (current_node_in_reconstruction != source && previous_node[current_node_in_reconstruction] != -1) {
            path_nodes.push_back(current_node_in_reconstruction);
            int prev_node_in_reconstruction = previous_node[current_node_in_reconstruction];

            bool edge_found = false;
            for (const auto& e : adjListCurvature[prev_node_in_reconstruction]) {
                if (e.to == current_node_in_reconstruction) {
                    segment_distance_val += e.distance;
                    edge_found = true;
                    break;
                }
            }
            if (!edge_found) {
                std::cerr << "Error: Edge not found during path reconstruction for distance calculation between "
                          << prev_node_in_reconstruction << " and " << current_node_in_reconstruction << std::endl;
            }
            current_node_in_reconstruction = prev_node_in_reconstruction;
        }
        path_nodes.push_back(source);
        std::reverse(path_nodes.begin(), path_nodes.end());
    } else if (source == destination) {
        path_nodes.push_back(source);
        segment_angle_cost_val = 0.0;
        segment_distance_val = 0.0;
    }

    return {path_nodes, segment_angle_cost_val, segment_distance_val};
}


static RouteResult computeFullRouteSequentially(const std::vector<int>& waypoints) {
    std::vector<int> full_path_nodes;
    double total_accumulated_angle_cost = 0.0;
    double current_total_route_distance = 0.0;
    std::vector<double> cumulative_distances_at_waypoints;

    if (waypoints.empty()) {
        return {full_path_nodes, 0.0, cumulative_distances_at_waypoints, 0.0};
    }
    cumulative_distances_at_waypoints.push_back(0.0); // Distance at the first waypoint is 0

    for (size_t i = 0; i < waypoints.size() - 1; ++i) {
        int src = waypoints[i];
        int dst = waypoints[i+1];
        SegmentResult segment = computeSingleSegmentPath(src, dst);

        if (segment.path.empty()) {
            std::cout << "Sequential: No path found from waypoint " << i << " (Node " << src
                      << ") to waypoint " << i + 1 << " (Node " << dst << ")." << std::endl;
            if (i + 1 < waypoints.size()) { // If there's a next waypoint
                cumulative_distances_at_waypoints.push_back(current_total_route_distance); // Distance remains same
            }
            continue;
        }

        total_accumulated_angle_cost += segment.angle_cost;
        current_total_route_distance += segment.distance;
        if (i + 1 < waypoints.size()) {
            cumulative_distances_at_waypoints.push_back(current_total_route_distance);
        }

        if (full_path_nodes.empty()) {
            full_path_nodes = segment.path;
        } else {
            // Avoid duplicating the connection node
            full_path_nodes.insert(full_path_nodes.end(), segment.path.begin() + 1, segment.path.end());
        }
        std::cout << "Sequential: Path " << i << "->" << i+1
                  << " angle cost: " << segment.angle_cost << " radians, "
                  << "distance: " << segment.distance / 1000.0 << " km." << std::endl;
    }
    return {full_path_nodes, total_accumulated_angle_cost, cumulative_distances_at_waypoints, current_total_route_distance};
}

static RouteResult computeFullRouteInParallel(const std::vector<int>& waypoints) {
    if (waypoints.empty()) {
        return {{}, 0.0, {}, 0.0};
    }
    size_t num_segments = waypoints.size() - 1;
    if (num_segments == 0) { // Only one waypoint
        return {{waypoints[0]}, 0.0, {0.0}, 0.0};
    }

    std::vector<SegmentResult> segment_results_parallel(num_segments);
    std::vector<double> segment_computation_times(num_segments, 0.0);

    omp_set_dynamic(0); // Explicitly disable dynamic teams
    omp_set_num_threads(std::max(1, (int)num_segments)); // Ensure at least 1 thread

#pragma omp parallel for
    for (int i = 0; i < (int)num_segments; ++i) {
        double local_start_time = omp_get_wtime();
        int source_node = waypoints[i];
        int destination_node = waypoints[i + 1];
        segment_results_parallel[i] = computeSingleSegmentPath(source_node, destination_node);
        double local_end_time = omp_get_wtime();
        segment_computation_times[i] = local_end_time - local_start_time;
    }

    std::vector<int> combined_full_path;
    double total_accumulated_angle_cost_parallel = 0.0;
    double current_total_route_distance_parallel = 0.0;
    std::vector<double> cumulative_distances_at_waypoints_parallel;
    cumulative_distances_at_waypoints_parallel.push_back(0.0); // Distance at the first waypoint

    for (size_t i = 0; i < num_segments; ++i) {
        const auto& current_segment = segment_results_parallel[i];
        if (current_segment.path.empty()) {
            std::cout << "Parallel: No path found for segment " << i << " (" << waypoints[i]
                      << "->" << waypoints[i+1] << ")." << std::endl;
            if (i + 1 < waypoints.size()) {
                cumulative_distances_at_waypoints_parallel.push_back(current_total_route_distance_parallel);
            }
            continue;
        }

        total_accumulated_angle_cost_parallel += current_segment.angle_cost;
        current_total_route_distance_parallel += current_segment.distance;
        if (i + 1 < waypoints.size()) {
            cumulative_distances_at_waypoints_parallel.push_back(current_total_route_distance_parallel);
        }

        if (combined_full_path.empty()) {
            combined_full_path = current_segment.path;
        } else {
            combined_full_path.insert(combined_full_path.end(), current_segment.path.begin() + 1, current_segment.path.end());
        }
        std::cout << "Parallel: Path " << i << "->" << i+1
                  << " angle cost: " << current_segment.angle_cost << " radians, "
                  << "distance: " << current_segment.distance / 1000.0 << " km. "
                  << "Time taken by this thread: " << segment_computation_times[i] << " seconds." << std::endl;
    }
    return {combined_full_path, total_accumulated_angle_cost_parallel, cumulative_distances_at_waypoints_parallel, current_total_route_distance_parallel};
}


static std::vector<int> computeDistanceShortestPath(int source, int destination) {
    int N = (int)adjListCurvature.size();
    std::vector<double> dist(N, MAXDOUBLE);
    std::vector<int> prev(N, -1);
    dist[source] = 0.0;

    using PQItem = std::pair<double,int>; // {distance, node_index}
    std::priority_queue<PQItem, std::vector<PQItem>, std::greater<PQItem>> pq;
    pq.push({0.0, source});

    while (!pq.empty()) {
        auto [current_distance, u_node] = pq.top();
        pq.pop();

        if (current_distance > dist[u_node]) continue; // Already found shorter path
        if (u_node == destination) break; // Reached destination

        for (auto &edge_item : adjListCurvature[u_node]) {
            double new_dist_val = dist[u_node] + edge_item.distance;
            if (new_dist_val < dist[edge_item.to]) {
                dist[edge_item.to] = new_dist_val;
                prev[edge_item.to] = u_node;
                pq.push({new_dist_val, edge_item.to});
            }
        }
    }

    if (dist[destination] == MAXDOUBLE) {
        return {}; // No path found
    }

    std::vector<int> path_result;
    for (int at_node = destination; at_node != -1; at_node = prev[at_node]) {
        path_result.push_back(at_node);
    }
    std::reverse(path_result.begin(), path_result.end());
    return path_result;
}


int main() {
    std::string osm_filename = "C:\\Users\\Bread\\ClionProjects\\untitled6\\serbia-latest.osm.pbf";

    {
        osmium::io::File input_file(osm_filename);
        osmium::io::Reader reader(input_file, osmium::osm_entity_bits::node);
        NodeHandler handler_nodes;
        osmium::apply(reader, handler_nodes);
        reader.close();
        handler_nodes.printStats();
    }

    int N_nodes = (int)coordinates.size();
    adjListCurvature.resize(N_nodes);
    std::cout << "Initialized adjacency list with size: " << N_nodes << std::endl;
    if (N_nodes == 0) {
        std::cerr << "Error: No nodes loaded!" << std::endl;
        return 1;
    }

    {
        osmium::io::File input_file(osm_filename);
        // Read ways after all nodes are loaded and adjListCurvature is resized
        osmium::io::Reader reader(input_file, osmium::osm_entity_bits::way);
        WayHandler handler_ways;
        osmium::apply(reader, handler_ways);
        reader.close();
        handler_ways.printStats();
    }

    std::cout << std::fixed << std::setprecision(3); // For printing costs and times

    std::vector<std::pair<double,double>> waypoint_coords = {
            {42.36558, 22.08032}, {46.09682, 19.65747}, {44.23746, 22.51978},
            {45.77479, 19.10386}, {43.12165, 20.43607}, {46.15226, 19.59073},
    };

    std::vector<int> user_waypoints_indices;
    for (auto &coord_pair : waypoint_coords) {
        int node_idx = findClosestNode(coord_pair.first, coord_pair.second);
        if (node_idx == -1) {
            std::cerr << "Could not find node near (" << coord_pair.first << ", " << coord_pair.second << ")" << std::endl;
            return 1;
        }
        user_waypoints_indices.push_back(node_idx);
    }

    if (user_waypoints_indices.size() < 2) {
        std::cerr << "Not enough waypoints provided or found. Need at least two.\n";
        return 1;
    }


    if (user_waypoints_indices.size() == 2) {
        std::cout << "\n--- Only start and end provided ---\n";
        int start_node_idx = user_waypoints_indices[0];
        int end_node_idx   = user_waypoints_indices[1];

        auto shortest_dist_path = computeDistanceShortestPath(start_node_idx, end_node_idx);
        if (shortest_dist_path.empty()) {
            std::cerr << "No shortest path (by distance) found from start to end." << std::endl;
        } else {
            std::cout << "Shortest path (distance-based) length: " << shortest_dist_path.size() << " nodes." << std::endl;
            // You could calculate total distance of this path too if needed
        }

        int num_segments_for_parallel = 6;
        std::vector<int> derived_segment_waypoints;
        if (!shortest_dist_path.empty() && shortest_dist_path.size() >= (size_t)num_segments_for_parallel +1) {
            derived_segment_waypoints.push_back(shortest_dist_path[0]);
            for (int i = 1; i < num_segments_for_parallel; ++i) {
                int idx = (int)((double)i / num_segments_for_parallel * (shortest_dist_path.size() - 1));
                derived_segment_waypoints.push_back(shortest_dist_path[idx]);
            }
            derived_segment_waypoints.push_back(shortest_dist_path.back());
        } else {
            std::cout << "Shortest path too short or not found, using original 2 waypoints for parallel test too." << std::endl;
            derived_segment_waypoints = user_waypoints_indices; // Fallback
        }


        std::cout << "\n--- Running Sequential Computation (Original 2 Waypoints) ---\n";
        double start_time_seq_two = omp_get_wtime();
        RouteResult seq_two_res = computeFullRouteSequentially(user_waypoints_indices);
        double end_time_seq_two = omp_get_wtime();
        writePathToGeoJSON(seq_two_res.full_path, "sequential_two_waypoints_path.geojson");
        std::cout << "Sequential (2-waypoints) total angle cost: " << seq_two_res.total_angle_cost << " radians.\n";
        std::cout << "Sequential (2-waypoints) total route distance: " << seq_two_res.total_route_distance / 1000.0 << " km.\n";
        std::cout << "Sequential (2-waypoints) computation time: " << (end_time_seq_two - start_time_seq_two) << " seconds.\n";
        std::cout << "Sequential (2-waypoints) cumulative distances (km):\n";
        for (size_t i = 0; i < seq_two_res.cumulative_distances.size(); ++i) {
            std::cout << "  Waypoint " << i << " (Node ID: " << user_waypoints_indices[i] << "): "
                      << seq_two_res.cumulative_distances[i] / 1000.0 << " km\n";
        }


        std::cout << "\n--- Running Parallel Computation with Derived Segments ---\n";
        double start_time_par_derived = omp_get_wtime();
        RouteResult par_derived_res = computeFullRouteInParallel(derived_segment_waypoints);
        double end_time_par_derived = omp_get_wtime();
        writePathToGeoJSON(par_derived_res.full_path, "parallel_derived_segments_path.geojson");
        std::cout << "Parallel (derived segments) total angle cost: " << par_derived_res.total_angle_cost << " radians.\n";
        std::cout << "Parallel (derived segments) total route distance: " << par_derived_res.total_route_distance / 1000.0 << " km.\n";
        std::cout << "Parallel (derived segments) computation time: " << (end_time_par_derived - start_time_par_derived) << " seconds.\n";
        std::cout << "Parallel (derived segments) cumulative distances (km):\n";
        for (size_t i = 0; i < par_derived_res.cumulative_distances.size(); ++i) {
            std::cout << "  Segment Waypoint " << i << " (Node ID: " << derived_segment_waypoints[i] << "): "
                      << par_derived_res.cumulative_distances[i] / 1000.0 << " km\n";
        }

    } else { // More than 2 waypoints directly
        std::cout << "\n--- Multiple waypoints provided. Using them directly. ---\n";

        std::cout << "\n--- Running Sequential Computation ---\n";
        double start_time_seq_multi = omp_get_wtime();
        RouteResult seq_multi_res = computeFullRouteSequentially(user_waypoints_indices);
        double end_time_seq_multi = omp_get_wtime();
        writePathToGeoJSON(seq_multi_res.full_path, "sequential_multi_waypoints_path.geojson");
        std::cout << "Sequential (multi-wp) total angle cost: " << seq_multi_res.total_angle_cost << " radians.\n";
        std::cout << "Sequential (multi-wp) total route distance: " << seq_multi_res.total_route_distance / 1000.0 << " km.\n";
        std::cout << "Sequential (multi-wp) computation time: " << (end_time_seq_multi - start_time_seq_multi) << " seconds.\n";
        std::cout << "Sequential (multi-wp) cumulative distances (km):\n";
        for (size_t i = 0; i < seq_multi_res.cumulative_distances.size(); ++i) {
            std::cout << "  Waypoint " << i << " (Node ID: " << user_waypoints_indices[i] << "): "
                      << seq_multi_res.cumulative_distances[i] / 1000.0 << " km\n";
        }

        std::cout << "\n--- Running Parallel Computation ---\n";
        double start_time_par_multi = omp_get_wtime();
        RouteResult par_multi_res = computeFullRouteInParallel(user_waypoints_indices);
        double end_time_par_multi = omp_get_wtime();
        writePathToGeoJSON(par_multi_res.full_path, "parallel_multi_waypoints_path.geojson");
        std::cout << "Parallel (multi-wp) total angle cost: " << par_multi_res.total_angle_cost << " radians.\n";
        std::cout << "Parallel (multi-wp) total route distance: " << par_multi_res.total_route_distance / 1000.0 << " km.\n";
        std::cout << "Parallel (multi-wp) computation time: " << (end_time_par_multi - start_time_par_multi) << " seconds.\n";
        std::cout << "Parallel (multi-wp) cumulative distances (km):\n";
        for (size_t i = 0; i < par_multi_res.cumulative_distances.size(); ++i) {
            std::cout << "  Waypoint " << i << " (Node ID: " << user_waypoints_indices[i] << "): "
                      << par_multi_res.cumulative_distances[i] / 1000.0 << " km\n";
        }
    }

    return 0;
}

