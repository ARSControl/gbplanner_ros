#include "graph_merging/merging.h"

#include <iostream>
#include <fstream>
#include <limits>



#include "graph_merging/connected_components.h"


merge::GraphMerger::GraphMerger(const ros::NodeHandle& nh,
                    const ros::NodeHandle& nh_private)
    : nh_(nh), nh_private_(nh_private) {

    initializeAttributes();
}

void merge::GraphMerger::initializeAttributes(){
    global_graph_manager_.reset(new GraphManager());
    new_graph_.reset(new GraphManager());
    kd_tree_centroids_ = NULL;

    nh_private_.param<int>("gmm_components", gmm_components_, 6);
    // [MERGE FIX] Before: nh_private_.param("bridge_radius", 2.0); -> the returned value was
    // thrown away, so bridge_radius_ stayed uninitialised. The run log showed
    // "Bridging: 0 sources, 0 bridges, 0 vertices kept" / "808 kept vertices ... dropped".
    nh_private_.param<double>("bridge_radius", bridge_radius_, merge_threshold);     // = planner nearest_range_max
    nh_private_.param<double>("max_bridge_dist", max_bridge_dist_, 2.0); // fallback bridges are NOT collision-checked, keep small
    nh_private_.param<double>("merge_threshold", merge_threshold, 1.0);

    // Publishers
    merged_graph_pub_ = nh_.advertise<planner_msgs::Graph>("merging_node/merged_graph", 10);
    // gmm_pub_ = nh_.advertise<planner_msgs::Merge>("gmm_node/evaluate_gmm", 10);
    // kl_div_pub_ = nh_.advertise<planner_msgs::Graph>("gmm_node/pdf_similarity", 10);

    // Subscribers
    // global_graph_subscriber_ = nh_.subscribe("merging_node/fusion", 10, &GraphMerger::GraphCallback, this);
    gmm_sub_ = nh_.subscribe("gmm_node/vertices_to_keep", 10, &GraphMerger::filteredSubgraphCallback, this);
    self_global_graph_sub_ = nh_.subscribe("gbplanner_node/global_graph", 10, &GraphMerger::selfGraphMergeCallback, this);

    // Parameters loading
    loadParams();

    int num_robots;
    nh_.getParam("/num_robots", num_robots);

    // Take the robot id from the namespace
    std::string ns = ros::this_node::getNamespace();
    if (!ns.empty() && ns[0] == '/'){
        ns = ns.substr(1);
    }
    size_t slash = ns.find('/');
    std::string robot_ns = ns.substr(0, slash);
    size_t underscore = robot_ns.find_last_of('_');
    robot_id_ = std::stoi(robot_ns.substr(underscore + 1));

    // [ALTITUDE FIX] Needs robot_id_ and robot_params_, so it must run after both are set.
    flight_height_ = computeFlightHeight();
    ROS_INFO("[merging %d] flight height %.2f m, bridge_radius %.2f m, max_bridge_dist %.2f m, merge_threshold %.2f m",
             robot_id_, flight_height_, bridge_radius_, max_bridge_dist_, merge_threshold);
}

// [ALTITUDE FIX] Single source of truth for this robot's altitude.
// Before, three different definitions existed:
//   - gbplanner sampler (what the robot REALLY flies): Z kConst -> absolute z = const_val
//     (0.5 / 1.0 / 1.5 m for robots 1/2/3 in gbplanner_config_rmf_obelix_<id>.yaml)
//   - Rrg::flightHeight():  nominal + delta * (robot_id - 1)  -> 0.3 / 0.6 / 0.9
//   - this merger (old):    nominal + delta *  robot_id       -> 0.6 / 0.9 / 1.2
// So received vertices were placed 0.1-0.3 m away from the own graph's altitude.
// Now we use, in order of priority:
//   1) ~flight_height                       (explicit override)
//   2) ~RandomSamplerParams/SamplerForExploration/Z/const_val when pdf_type is kConst
//      (same config file gbplanner loads -> same altitude as the local/global graphs)
//   3) nominal_flight_height + delta_factor * (robot_id - 1)   (same as Rrg::flightHeight())
double merge::GraphMerger::computeFlightHeight() {
    double z;
    if (nh_private_.getParam("flight_height", z)) return z;

    const double formula_z = robot_params_.nominal_flight_height +
                             robot_params_.delta_factor * (robot_id_ - 1);

    std::string pdf_type;
    if (nh_private_.getParam("RandomSamplerParams/SamplerForExploration/Z/pdf_type", pdf_type) &&
        pdf_type == "kConst" &&
        nh_private_.getParam("RandomSamplerParams/SamplerForExploration/Z/const_val", z)) {
        if (std::fabs(z - formula_z) > 1e-3) {
            ROS_WARN("[merging %d] Sampler Z const_val (%.2f) != nominal_flight_height + delta_factor*(id-1) (%.2f). "
                     "Using the sampler value, since that is the altitude the planner builds its graphs at.",
                     robot_id_, z, formula_z);
        }
        return z;
    }
    return formula_z;
}

void merge::GraphMerger::reset(){
    global_graph_manager_->reset();
    new_graph_->reset();
    global_graph_manager_->group_vertices_.clear();
    final_groups_.clear();
    vertex_to_group_.clear();

    // Fix error merge
    vertex_to_candidate_groups_.clear();
    // Fix error merge
    
    this->cleanCentroids();

    centroid_id_count_ = -1;
    group_id = -1;

    //Create the kdtree for centroid search
    if (kd_tree_centroids_) kd_free(kd_tree_centroids_);
    kd_tree_centroids_ = kd_create(3);
}

// Melo
bool merge::GraphMerger::loadParams() {
    std::string ns = ros::this_node::getName();
    if (!robot_params_.loadParams(ns + "/RobotParams")) return false;
    return true;
}
// Melo

void merge::GraphMerger::cleanCentroids(){
    for(const auto& [id, centroid] : group_centroids_list_){
        delete centroid;
    }

    group_centroids_list_.clear();

    //Create the kdtree for centroid search
    if (kd_tree_centroids_) kd_free(kd_tree_centroids_);
    kd_tree_centroids_ = kd_create(3);
}

int merge::GraphMerger::generateCentroidID() { return ++centroid_id_count_; }
int merge::GraphMerger::generateGroupID() { return ++group_id; }

int merge::GraphMerger::getNumCentroids(){
    return group_centroids_list_.size();
}

bool merge::GraphMerger::getNearestCentroid(const StateVec* state, Centroid** c_res) {
    if (this->getNumCentroids() <= 0) return false;
    kdres* nearest = kd_nearest3(kd_tree_centroids_, state->x(), state->y(), state->z());
    if (kd_res_size(nearest) <= 0) {
        kd_res_free(nearest);
        return false;
    }
    *c_res = (Centroid*)kd_res_item_data(nearest);
    kd_res_free(nearest);
    return true;
}

double merge::GraphMerger::distance(const Vertex* v, const Centroid* centroid){
    double dx = v->state.x() - centroid->centroid_x;
    double dy = v->state.y() - centroid->centroid_y;
    double dz = v->state.z() - centroid->centroid_z;

    return std::sqrt(dx*dx + dy*dy + dz*dz);
}

void merge::GraphMerger::saveGraphInFile(const std::string& filename, const std::shared_ptr<GraphManager>& graph){
    // Create and open the file in append mode
    std::ofstream file(filename, std::ios::app);

    if (!file.is_open()) {
        std::cerr << "Failed to open file!" << std::endl;
        return;
    }

    int num_vertices = graph->getNumVertices();
    for(int id=0; id < num_vertices; ++id){
        Vertex* vertex = graph->getVertex(id);
        if(vertex->type == VertexType::kFrontier){
            file << "ID: " << id << " State: " << vertex->state.x() << " " << vertex->state.y() << " " << vertex->state.z() << " True" << "\n";
        }
        else{
        file << "ID: " << id << " State: " << vertex->state.x() << " " << vertex->state.y() << " " << vertex->state.z() << " False" << "\n";
        }
        for(const auto& pair : graph->edge_map_[id]){
            file << "ID connected: " << pair.first << " Cost: " << pair.second << " \n";
        }
    }
    file.close();
}

void merge::GraphMerger::loadGraphsCallback(const std_msgs::Bool::ConstPtr& msg){
    this->reset();

    planner_msgs::Graph graph_msg1;
    planner_msgs::Graph graph_msg2;

    std::string path_1 = "./graph_1.txt";
    std::string path_2 = "./graph_2.txt";

    // Load and publish the first graph
    global_graph_manager_->loadGraph("./graph_1.bin");
    global_graph_manager_->convertGraphToMsg(graph_msg1);
    // this->saveGraphInFile(path_1, global_graph_manager_);
    // gmm_pub_.publish(graph_msg1);
    // kl_div_pub_.publish(graph_msg1);

    // Load and publish the second graph
    new_graph_->loadGraph("./graph_2.bin");
    new_graph_->convertGraphToMsg(graph_msg2);
    // this->saveGraphInFile(path_2, new_graph_);
    // gmm_pub_.publish(graph_msg2);
    // kl_div_pub_.publish(graph_msg2);

    std::unordered_set<int> vertex_ids;
    std::unordered_map<int,int> mapping_old_new_id;

    // Add all the vertices filtered to the owned graph
    for (const auto& v : graph_msg2.vertices){
        vertex_ids.insert(v.id);

        Vertex* vertex_ptr = new_graph_->getVertex(v.id);
        StateVec state = vertex_ptr->state;

        int new_id = global_graph_manager_->generateVertexID();
        Vertex* new_vertex = new Vertex(new_id, state);

        // Copy all properties
        new_vertex->vol_gain.num_unknown_voxels = vertex_ptr->vol_gain.num_unknown_voxels;
        new_vertex->vol_gain.num_occupied_voxels = vertex_ptr->vol_gain.num_occupied_voxels;
        new_vertex->vol_gain.num_free_voxels = vertex_ptr->vol_gain.num_free_voxels;
        new_vertex->vol_gain.is_frontier = vertex_ptr->vol_gain.is_frontier;
        new_vertex->type = vertex_ptr->type;

        global_graph_manager_->addVertex(new_vertex);
        mapping_old_new_id[v.id] = new_id;
    }

    // Re-build all edges using the new IDs
    for (const auto& e : graph_msg2.edges) {
        if (vertex_ids.count(e.source_id) && vertex_ids.count(e.target_id)) {
            Vertex* source_vertex = global_graph_manager_->getVertex(mapping_old_new_id[e.source_id]);
            Vertex* target_vertex = global_graph_manager_->getVertex(mapping_old_new_id[e.target_id]);
            global_graph_manager_->addEdgeMerging(source_vertex, target_vertex, e.weight);
        }
    }

    // this->saveGraphInFile("./sum_g1g2.txt", global_graph_manager_);
}

void merge::GraphMerger::graphMergeFromFile(){
    ROS_INFO(("Starting graph merging process. Initial number of vertices: %d"), global_graph_manager_->getNumVertices());
    // Clear the necessary data and data structure

    ROS_INFO("Start finding overlapping groups...");
    // Iteration over all the graph vertices for building initial groups with possible overlap
    for(auto& [vertex_id, vertex_properties] : global_graph_manager_->vertices_map_){
        // Find all the nearest vertices within the specified range
        StateVec state;
        state.x() = vertex_properties->state.x();
        state.y() = vertex_properties->state.y();
        state.z() = vertex_properties->state.z();
        std::vector<Vertex*> vertices;
        // This function has been modified to avoid duplicate vertices in the same group
        global_graph_manager_->getNearestVertices_modified(&state, 0.5, &vertices);

        int group_id = generateGroupID();

        if(vertices.size() > 1){
            // Assign the vertices to a group, possible overlaps may exist
            global_graph_manager_->group_vertices_[group_id] = vertices;
        }
        else {
            // If the group contains only the vertex itself, add it to the final groups list as a single group
            Vertex* vertex = global_graph_manager_->getVertex(vertex_id);
            final_groups_[group_id] = {vertex};

            // Keep track to which groups vertices are assigned definitely
            vertex_to_group_[vertex_id] = group_id;
        }

        for (auto& v : vertices){
            vertex_to_candidate_groups_[v->id].push_back(group_id);
        }
    }

    // Compute centroids and find the closes centroid for each vertex of the graph
    this->computeCentroids(global_graph_manager_->group_vertices_, group_centroids_list_);
    this->findClosestGroup(global_graph_manager_->group_vertices_, group_centroids_list_);

    // Kdtree is not cleaned because it is not needed at this step, but may be done inside the function
    this->computeCentroids(final_groups_, group_centroids_list_);

    // // Core merging process
    this->mergeWithRepresentativeNodes(final_groups_);
}

void merge::GraphMerger::computeCentroids(std::unordered_map<int, std::vector<Vertex*>>& group_vertices_, 
                                            std::unordered_map<int, Centroid*>& group_centroids_list_){
    this->cleanCentroids();

    // Iterate over groups with more than one vertex
    for (const auto& [group_id, vertices] : group_vertices_){
        double cx = 0, cy = 0, cz= 0;
        for (auto* v : vertices){
            cx += v->state.x();
            cy += v->state.y();
            cz += v->state.z();
        }

        if (vertices.size() > 1) {
            // Define centroid properties
            double centroid_x = cx/vertices.size();
            double centroid_y = cy/vertices.size();
            double centroid_z = cz/vertices.size();
            int centroid_id = group_id;

            // Create the centroid and add it to the list of centroids
            Centroid* centroid = new Centroid(centroid_id, centroid_x, centroid_y, centroid_z);
            group_centroids_list_[centroid_id] = centroid;

            // Add the centroid to the kdtree for centroid search
            kd_insert3(kd_tree_centroids_, centroid->centroid_x, centroid->centroid_y, centroid->centroid_z, centroid);
        }
    }
}

void merge::GraphMerger::findClosestGroup(std::unordered_map<int, std::vector<Vertex*>>& group_vertices_,
                                            std::unordered_map<int, Centroid*>& group_centroids_list_){
    // Iterate over the graph vertices
    for (const auto& [vertex_id, vertex_properties] : global_graph_manager_->vertices_map_){
        // Skip the vertex if it is already assigned to a group (assigned to itself as a single group)
        if (vertex_to_group_.find(vertex_id) != vertex_to_group_.end()) continue;

        Vertex* v = global_graph_manager_->getVertex(vertex_id);
        StateVec state;
        state.x() = v->state.x();
        state.y() = v->state.y();
        state.z() = v->state.z();
        Centroid* closest_centroid = nullptr;

        int closest_group_id = -1;

        // Search the closest centroid, if found take the centroid id
        if (this->getNearestCentroid(&state, &closest_centroid)){
            closest_group_id = closest_centroid->centroid_id;     
        } else{
            ROS_WARN("Nearest centroid not found, node not assigned! Left in the old group!");
        }
        // Assign each vertex to a group in order to have disjoint sets of vertices
        if (closest_group_id != -1){
            final_groups_[closest_group_id].push_back(v);
            vertex_to_group_[v->id] = closest_group_id;
        }

        // Check if the assigned group is one of the original candidates (Debug)
        if(std::find(vertex_to_candidate_groups_[vertex_id].begin(),
                    vertex_to_candidate_groups_[vertex_id].end(),
                    closest_group_id) == vertex_to_candidate_groups_[vertex_id].end()){
            ROS_ERROR("Group assigned is not an original canididate!");
        }
    }
}

void merge::GraphMerger::selfGraphMergeCallback(const planner_msgs::Graph& msg){
    this->reset();

    // Own graph
    global_graph_manager_->convertMsgToGraph(msg);

    // Perform the merging process
    // this->mergingProcess();
    this->mergingProcessReview("self_merge");

}

void merge::GraphMerger::filteredSubgraphCallback(const planner_msgs::Merge& msg){
    this->reset();

    // Own graph
    global_graph_manager_->convertMsgToGraph(msg.input_graph);

    // Received graph
    new_graph_->convertMsgToGraph(msg.neighbour_graph);

    // Fix connectivity
    // [MERGE FIX] Must run BEFORE the received vertices are inserted into global_graph_manager_,
    // because it searches the own graph only.
    const std::vector<int> keep_ids = computeBridgedKeepSet(msg);
    // Fix connectivity

    std::unordered_set<int> vertex_ids;
    std::unordered_map<int,int> mapping_old_new_id;

    // Add all the vertices filtered to the owned graph
    // for (const auto& v : msg.vertices_to_keep){
    // Fix connectivity
    for (int id : keep_ids){
    // Fix connectivity
        vertex_ids.insert(id);

        // Vertex* vertex_ptr = new_graph_->getVertex(v.id);

        // Fix error merge
        Vertex* vertex_ptr = new_graph_->getVertex(id);
        if (!vertex_ptr) {
            ROS_WARN("vertices_to_keep id %d not found in neighbour graph, skipped", id);
            continue;
        }
        // Fix error merge
        StateVec state = vertex_ptr->state;

        // Melo
        // [ALTITUDE FIX] Before: nominal + delta*robot_id (one delta step above the real altitude).
        // Now the received vertex is projected to exactly the altitude of the own graph.
        state[2] = flight_height_;
        // Melo

        int new_id = global_graph_manager_->generateVertexID();
        Vertex* new_vertex = new Vertex(new_id, state);

        // Copy all properties
        new_vertex->vol_gain.gain = vertex_ptr->vol_gain.gain;
        new_vertex->vol_gain.num_unknown_voxels = vertex_ptr->vol_gain.num_unknown_voxels;
        new_vertex->vol_gain.num_occupied_voxels = vertex_ptr->vol_gain.num_occupied_voxels;
        new_vertex->vol_gain.num_free_voxels = vertex_ptr->vol_gain.num_free_voxels;
        new_vertex->vol_gain.is_frontier = vertex_ptr->vol_gain.is_frontier;
        new_vertex->type = vertex_ptr->type;

        global_graph_manager_->addVertex(new_vertex);
        mapping_old_new_id[id] = new_id;
    }
    // Preserve the tree structure built by the planner
    // for(const auto& [vertex_id, vertex] : global_graph_manager_->vertices_map_){
    //     std::unordered_set<int> seen;
    //     std::vector<Vertex*> new_children_list;

    //     if(vertex->parent){
    //         int old_parent_id = vertex->parent->id;
    //         vertex->parent = global_graph_manager_->getVertex(mapping_old_new_id[old_parent_id]);

    //         for(const auto& children : vertex->children){
    //             int old_children_id = children->id;
    //             if(seen.insert(old_children_id).second){
    //                 new_children_list.push_back(global_graph_manager_->getVertex(mapping_old_new_id[old_children_id]));
    //             }
    //         }
    //         vertex->children = std::move(new_children_list);
    //     }
        
    // }

    // Re-build all edges using the new IDs
    for (const auto& e : msg.neighbour_graph.edges) {
        if (vertex_ids.count(e.source_id) && vertex_ids.count(e.target_id)) {
            // [MERGE FIX] A kept id may have been skipped above (not found) -> no mapping.
            // operator[] would silently map it to id 0 (the root) and create a wrong edge.
            auto it_s = mapping_old_new_id.find(e.source_id);
            auto it_t = mapping_old_new_id.find(e.target_id);
            if (it_s == mapping_old_new_id.end() || it_t == mapping_old_new_id.end()) continue;
            Vertex* source_vertex = global_graph_manager_->getVertex(it_s->second);
            Vertex* target_vertex = global_graph_manager_->getVertex(it_t->second);
            if (!source_vertex || !target_vertex) continue;
            // [ALTITUDE FIX] e.weight was computed at the neighbour's altitude (3D). After projecting
            // both ends to flight_height_ the true length is the flattened one: recompute it.
            const double w = (source_vertex->state.head(3) - target_vertex->state.head(3)).norm();
            global_graph_manager_->addEdgeMerging(source_vertex, target_vertex, w);
        }
    }

    // Fix connectivity
    // [MERGE FIX] Bridge edges: one per shortest-path-forest root, linking a received vertex
    // to the closest own vertex found by computeBridgedKeepSet().
    for (const auto& [nid, oid] : pending_bridges_) {
        auto it = mapping_old_new_id.find(nid);
        if (it == mapping_old_new_id.end()) continue;
        Vertex* a = global_graph_manager_->getVertex(it->second);
        Vertex* b = global_graph_manager_->getVertex(oid);
        if (!a || !b) continue;
        double w = std::sqrt(std::pow(a->state.x()-b->state.x(),2) +
                            std::pow(a->state.y()-b->state.y(),2) +
                            std::pow(a->state.z()-b->state.z(),2));
        global_graph_manager_->addEdgeMerging(a, b, w);
    }
    // Fix connectivity
    // Perform the merging process
    // this->mergingProcess();
    this->mergingProcessReview("two_robot_merge");
}

// void merge::GraphMerger::mergingProcess(){
//     ROS_INFO(("Starting graph merging process. Initial number of vertices: %d"), global_graph_manager_->getNumVertices());

//     // Iteration over all the graph vertices for building initial groups with possible overlap
//     for(auto& [vertex_id, vertex_properties] : global_graph_manager_->vertices_map_){
//         // Find all the nearest vertices within the specified range
//         StateVec state;
//         state.x() = vertex_properties->state.x();
//         state.y() = vertex_properties->state.y();
//         state.z() = vertex_properties->state.z();
//         std::vector<Vertex*> vertices;
//         // This function has been modified to avoid duplicate vertices in the same group
//         global_graph_manager_->getNearestVertices_modified(&state, merge_threshold, &vertices);

//         int group_id = generateGroupID();
//         if(vertices.size() > 1){
//             // Assign the vertices to a group, possible overlaps may exist
//             global_graph_manager_->group_vertices_[group_id] = vertices;
//         }
//         else {
//             // If the group contains only the vertex itself, add it to the final groups list as a single group
//             Vertex* vertex = global_graph_manager_->getVertex(vertex_id);
//             final_groups_[group_id] = {vertex};

//             // Keep track to which groups vertices are assigned definitely
//             vertex_to_group_[vertex_id] = group_id;
//         }

//         // For debug purposes
//         for (auto& v : vertices){
//             vertex_to_candidate_groups_[v->id].push_back(group_id);
//         }
//     }

//     // Compute centroids and find the closes centroid for each vertex of the graph
//     this->computeCentroids(global_graph_manager_->group_vertices_, group_centroids_list_);
//     this->findClosestGroup(global_graph_manager_->group_vertices_, group_centroids_list_);

//     // Re-compute centroids
//     this->computeCentroids(final_groups_, group_centroids_list_);

//     // Core merging process
//     this->mergeWithRepresentativeNodes(final_groups_);
// }

void merge::GraphMerger::mergingProcessReview(const std::string& merge_type){
    ROS_INFO(("Starting graph merging process. Initial number of vertices: %d"), global_graph_manager_->getNumVertices());

    // Connected components BEFORE the merge:
    // global_graph_manager_ contains the own graph (+ the received vertices in the two-robot case)
    const merge::ComponentsInfo components_before = merge::countConnectedComponents(global_graph_manager_);

    // Iteration over all the graph vertices for building initial groups with possible overlap
    for(auto& [vertex_id, vertex_properties] : global_graph_manager_->vertices_map_){
        // Find all the nearest vertices within the specified range
        StateVec state;
        state.x() = vertex_properties->state.x();
        state.y() = vertex_properties->state.y();
        state.z() = vertex_properties->state.z();
        std::vector<Vertex*> vertices;
        // This function has been modified to avoid duplicate vertices in the same group
        global_graph_manager_->getNearestVertices_modified(&state, merge_threshold, &vertices);

        int group_id = generateGroupID();
        if(vertices.size() > 1){
            // Assign the vertices to a group, possible overlaps may exist
            global_graph_manager_->group_vertices_[group_id] = vertices;
        }
        else {
            // If the group contains only the vertex itself, add it to the final groups list as a single group
            Vertex* vertex = global_graph_manager_->getVertex(vertex_id);
            final_groups_[group_id] = {vertex};

            // Keep track to which groups vertices are assigned definitely
            vertex_to_group_[vertex_id] = group_id;
        }

        // For debug purposes
        for (auto& v : vertices){
            vertex_to_candidate_groups_[v->id].push_back(group_id);
        }
    }

    // Compute centroids and find the closes centroid for each vertex of the graph
    this->computeCentroids(global_graph_manager_->group_vertices_, group_centroids_list_);
    this->findClosestGroup(global_graph_manager_->group_vertices_, group_centroids_list_);

    // Re-compute centroids
    this->computeCentroids(final_groups_, group_centroids_list_);

    // Core merging process (builds and publishes new_graph_)
    this->mergeWithRepresentativeNodes(final_groups_);

    // Connected components AFTER the merge: new_graph_ is the merged graph
    const merge::ComponentsInfo components_after = merge::countConnectedComponents(new_graph_);

    merge::logMergeComponents("/root/gbplanner2_ws/src/exploration/gbplanner_ros/graph_merging/log_connected_components/1mbridgeconnectivitybaylands3robot_merge_components_robot_" + std::to_string(robot_id_) + "k" + std::to_string(gmm_components_) + "_run_3.csv",
                              merge_type, robot_id_, components_before, components_after);
    // ROS_INFO("Connected components: %d -> %d (%s)",
    //          components_before.num_components, components_after.num_components, merge_type.c_str());
}

void merge::GraphMerger::mergeWithRepresentativeNodes(std::unordered_map<int, std::vector<Vertex*>>& final_groups_){

    new_graph_->reset();
    new_graph_->generateVertexID(); // To start the count from 0 avoiding root to be assigned to another group

    int init_num = global_graph_manager_->getNumVertices();

    std::unordered_map<int, Vertex*> old_to_new_vertex;

    //Iterating over disjoint final groups
    for (const auto& [group_id, vertices] : final_groups_){

        Vertex* representative_vertex = nullptr;
        Vertex* merged_vertex = nullptr;
        bool root_involved = false;
        bool all_frontiers = true;

        // Set the intial distance between vertices and centroid to infinite
        double min_distance = std::numeric_limits<double>::infinity();
        if (vertices.size() > 1){
            // Find the closest vertex to the centroid for the current group
            for (auto v: vertices){
                if (v->id == 0){
                    root_involved = true;
                }
                // Further investigate to understand if may be okay
                if(!(v->type == VertexType::kFrontier)){
                    all_frontiers = false;
                }
                double current_distance = this->distance(v, group_centroids_list_[group_id]);
                if (current_distance < min_distance){
                    min_distance = current_distance;
                    representative_vertex = v;
                }
            }
            // Manage the group containing the root vertex, to preserve the existence of the root
            if(root_involved){
                merged_vertex = new Vertex(0, representative_vertex->state);
            } else{
                merged_vertex = new Vertex(new_graph_->generateVertexID(), representative_vertex->state);
            }
            // Copy all properties
            merged_vertex->vol_gain.gain = representative_vertex->vol_gain.gain;
            merged_vertex->vol_gain.num_unknown_voxels = representative_vertex->vol_gain.num_unknown_voxels;
            merged_vertex->vol_gain.num_occupied_voxels = representative_vertex->vol_gain.num_occupied_voxels;
            merged_vertex->vol_gain.num_free_voxels = representative_vertex->vol_gain.num_free_voxels;
            // merged_vertex->vol_gain.is_frontier = representative_vertex->vol_gain.is_frontier;
            merged_vertex->vol_gain.is_frontier = all_frontiers;
            merged_vertex->type = representative_vertex->type;
            new_graph_->addVertex(merged_vertex);

            // Keep track of which nodes are representd by vertex v
            for (auto v: vertices){
                old_to_new_vertex[v->id] = merged_vertex;
            }
        } else {
            // Check if the vertex is the root vertex, to preserve the existence of the root
            if(vertices[0]->id == 0){
                merged_vertex = new Vertex(0, vertices[0]->state);
            } else{
                merged_vertex = new Vertex(new_graph_->generateVertexID(), vertices[0]->state);
            }
            // Copy all properties
            merged_vertex->vol_gain.gain = vertices[0]->vol_gain.gain;
            merged_vertex->vol_gain.num_unknown_voxels = vertices[0]->vol_gain.num_unknown_voxels;
            merged_vertex->vol_gain.num_occupied_voxels = vertices[0]->vol_gain.num_occupied_voxels;
            merged_vertex->vol_gain.num_free_voxels = vertices[0]->vol_gain.num_free_voxels;
            merged_vertex->vol_gain.is_frontier = vertices[0]->vol_gain.is_frontier;
            merged_vertex->type = vertices[0]->type;

            old_to_new_vertex[vertices[0]->id] = merged_vertex;
            new_graph_->addVertex(merged_vertex);
        }
    }

    // Preserve the tree structure built by the planner
    // for(const auto& [vertex_id, vertex] : new_graph_->vertices_map_){
    //     std::unordered_set<int> seen;
    //     std::vector<Vertex*> new_children_list;

    //     if(vertex->parent){
    //         int old_parent_id = vertex->parent->id;
    //         vertex->parent = old_to_new_vertex[old_parent_id];

    //         for(const auto& children : vertex->children){
    //             int old_children_id = children->id;
    //             if(seen.insert(old_children_id).second){
    //                 new_children_list.push_back(old_to_new_vertex[old_children_id]);
    //             }
    //         }

    //         vertex->children = std::move(new_children_list);
    //     }
    // }

    // Iterate over all the old vertices and get the old neighbours they are connected with 
    // to maintain connectivity in the new graph
    // for (const auto& [old_id, old_vertex] : global_graph_manager_->vertices_map_) {
    //     std::vector<int> neighbours;
    //     global_graph_manager_->getAdjacentVertices(old_vertex, neighbours);
    //     for (int neigh_id : neighbours) {
    //         Vertex* new_from = old_to_new_vertex[old_id];
    //         Vertex* new_to   = old_to_new_vertex[neigh_id];

    //         // Avoid self-loops (same merged group)
    //         if (new_from->id == new_to->id){
    //             continue;
    //         }

    //         StateVec new_to_state = new_to->state;
    //         Eigen::Vector3d origin(new_from->state[0], new_from->state[1],
    //                     new_from->state[2]);
    //         Eigen::Vector3d direction(new_to_state[0] - origin[0], new_to_state[1] - origin[1],
    //                                     new_to_state[2] - origin[2]);
    //         double direction_norm = direction.norm();

    //         // Duplicate edges are avoided within the function
    //         new_graph_->addEdgeMerging(new_from, new_to, direction_norm);
    //     }
    // }

    // Fix error merge
    for (const auto& [old_id, old_vertex] : global_graph_manager_->vertices_map_) {
        auto it_from = old_to_new_vertex.find(old_id);
        if (it_from == old_to_new_vertex.end()) {
            ROS_WARN("Old vertex %d has no merged representative, skipping its edges", old_id);
            continue;
        }
        Vertex* new_from = it_from->second;

        std::vector<int> neighbours;
        global_graph_manager_->getAdjacentVertices(old_vertex, neighbours);
        for (int neigh_id : neighbours) {
            auto it_to = old_to_new_vertex.find(neigh_id);
            if (it_to == old_to_new_vertex.end()) {
                ROS_WARN("Neighbour %d of vertex %d has no merged representative, edge skipped",
                        neigh_id, old_id);
                continue;
            }
            Vertex* new_to = it_to->second;

            // Avoid self-loops (same merged group)
            if (new_from->id == new_to->id) continue;

            Eigen::Vector3d origin(new_from->state[0], new_from->state[1], new_from->state[2]);
            Eigen::Vector3d direction(new_to->state[0] - origin[0],
                                    new_to->state[1] - origin[1],
                                    new_to->state[2] - origin[2]);
            new_graph_->addEdgeMerging(new_from, new_to, direction.norm());
        }
    }

// Fix error merge

    int final_num_vertices = new_graph_->getNumVertices();
    ROS_INFO("Graph merging process completed. Final number of vertices: %d", final_num_vertices);
    ROS_INFO("Removed vertices: %d", init_num - final_num_vertices);

    // Publish the merged graph
    planner_msgs::Graph merged_graph_msg;
    new_graph_->convertGraphToMsg(merged_graph_msg);
    ROS_INFO("Publishing merged graph msg with %zu nodes and %zu edges", merged_graph_msg.vertices.size(), merged_graph_msg.edges.size());
    merged_graph_pub_.publish(merged_graph_msg);
}

// Fix connectivity
// [MERGE FIX] computeBridgedKeepSet() - rewritten.
//
// Goal: return the ids of the received (neighbour) vertices to insert into the own graph, so that
// every GMM-kept vertex ends up CONNECTED to the own graph, plus fill pending_bridges_ with the
// (neighbour id, own id) edges that make that connection.
//
// Why the previous version dropped (almost) everything:
//   a) bridge_radius_ was never initialised -> the radius search found no own vertex -> 0 sources
//      -> Dijkstra reached nothing -> every kept vertex was "not reachable" and dropped
//      (run log: "Bridging: 0 sources, 0 bridges, 0 vertices kept").
//   b) the attach test was done after moving the neighbour vertex to the WRONG altitude
//      (nominal + delta*robot_id instead of the real one), adding a 0.1-0.3 m vertical offset.
//   c) the fallback (added later, not compiled) only created ONE bridge for the whole graph:
//      if the neighbour graph has several connected components (it can: it is itself the result
//      of previous merges), every component not containing that pair was still dropped.
//
// New algorithm:
//   0. adjacency of the FULL neighbour graph (GMM-removed vertices are still usable as "path" vertices)
//   1. connected components of the neighbour graph
//   2. attach vertices: neighbour vertices (projected to flight_height_) within bridge_radius_ of an own vertex
//   3. [NEW] per-component fallback: each component that holds GMM-kept vertices but no attach vertex
//      gets ONE bridge through its closest (XY) pair to the own graph, if shorter than max_bridge_dist_
//   4. multi-source Dijkstra from the attach vertices -> shortest-path forest
//   5. keep set = kept vertices + their forest path back to an attach vertex; one bridge per used root
std::vector<int> merge::GraphMerger::computeBridgedKeepSet(const planner_msgs::Merge& msg) {
    pending_bridges_.clear();

    // 0. Undirected adjacency of the FULL neighbour graph (skip edges with unknown endpoints)
    std::unordered_map<int, std::vector<std::pair<int, double>>> adj;
    for (const auto& e : msg.neighbour_graph.edges) {
        if (!new_graph_->getVertex(e.source_id) || !new_graph_->getVertex(e.target_id)) continue;
        adj[e.source_id].push_back({e.target_id, e.weight});
        adj[e.target_id].push_back({e.source_id, e.weight});
    }

    // 1. [NEW] Connected components of the neighbour graph (iterative DFS)
    std::unordered_map<int, int> comp_of;            // neighbour id -> component index
    std::vector<std::vector<int>> comp_members;      // component index -> neighbour ids
    for (const auto& v : msg.neighbour_graph.vertices) {
        if (comp_of.count(v.id) || !new_graph_->getVertex(v.id)) continue;
        const int c = static_cast<int>(comp_members.size());
        comp_members.emplace_back();
        std::vector<int> stack{v.id};
        comp_of[v.id] = c;
        while (!stack.empty()) {
            const int u = stack.back(); stack.pop_back();
            comp_members[c].push_back(u);
            auto it = adj.find(u);
            if (it == adj.end()) continue;
            for (const auto& [w, cost] : it->second) {
                if (comp_of.emplace(w, c).second) stack.push_back(w);
            }
        }
    }

    // Components that actually contain at least one GMM-kept vertex (the others are irrelevant)
    std::unordered_set<int> comps_with_kept;
    for (const auto& v : msg.vertices_to_keep) {
        auto it = comp_of.find(v.id);
        if (it != comp_of.end()) comps_with_kept.insert(it->second);
    }

    // 2. Attach vertices: neighbour vertices near the OWN graph (global_graph_manager_ must still
    //    contain only the own graph here).
    std::unordered_map<int, int> attach_own;   // neighbour id -> nearest own id
    std::vector<int> sources;
    std::unordered_set<int> comps_attached;
    for (const auto& v : msg.neighbour_graph.vertices) {
        Vertex* nv = new_graph_->getVertex(v.id);
        if (!nv) continue;
        StateVec s = nv->state;
        s[2] = flight_height_;   // [ALTITUDE FIX] same altitude the vertex will get when inserted

        std::vector<Vertex*> own;
        if (!global_graph_manager_->getNearestVertices_modified(&s, bridge_radius_, &own) || own.empty())
            continue;

        Vertex* best = nullptr;
        double best_d = std::numeric_limits<double>::infinity();
        for (Vertex* o : own) {
            const double d = (o->state.head(3) - s.head(3)).norm();
            if (d < best_d) { best_d = d; best = o; }
        }
        sources.push_back(v.id);
        attach_own[v.id] = best->id;
        comps_attached.insert(comp_of[v.id]);
    }
    const size_t num_radius_sources = sources.size();

    // 3. [NEW] Per-component fallback (replaces the single "closest pair" fallback).
    //    Uses the own kd-tree (nearest vertex) instead of an O(N*M) double loop.
    int comps_fallback = 0, comps_dropped = 0, vertices_in_dropped_comps = 0;
    for (int c : comps_with_kept) {
        if (comps_attached.count(c)) continue;
        int best_n = -1, best_o = -1;
        double best_xy = std::numeric_limits<double>::infinity();
        for (int nid : comp_members[c]) {
            Vertex* nv = new_graph_->getVertex(nid);
            StateVec s = nv->state;
            s[2] = flight_height_;
            Vertex* o = nullptr;
            if (!global_graph_manager_->getNearestVertex(&s, &o) || !o) continue;
            const double d_xy = (o->state.head(2) - s.head(2)).norm();   // 2D planning: XY distance
            if (d_xy < best_xy) { best_xy = d_xy; best_n = nid; best_o = o->id; }
        }
        if (best_n >= 0 && best_xy <= max_bridge_dist_) {
            sources.push_back(best_n);
            attach_own[best_n] = best_o;
            ++comps_fallback;
            ROS_WARN("[merging %d] Component of %zu vertices has no vertex within %.2f m: "
                     "fallback bridge of %.2f m (XY)", robot_id_, comp_members[c].size(),
                     bridge_radius_, best_xy);
        } else {
            ++comps_dropped;
            vertices_in_dropped_comps += comp_members[c].size();
            ROS_WARN("[merging %d] Component of %zu vertices dropped: closest pair %.2f m > max_bridge_dist %.2f m",
                     robot_id_, comp_members[c].size(), best_xy, max_bridge_dist_);
        }
    }

    // 4. Multi-source Dijkstra -> shortest-path forest rooted at the attach vertices
    std::unordered_map<int, double> dist;
    std::unordered_map<int, int> parent;
    using QItem = std::pair<double, int>;
    std::priority_queue<QItem, std::vector<QItem>, std::greater<QItem>> pq;
    for (int s : sources) { dist[s] = 0.0; parent[s] = -1; pq.push({0.0, s}); }

    while (!pq.empty()) {
        auto [d, u] = pq.top(); pq.pop();
        if (d > dist[u]) continue;
        auto adj_it = adj.find(u);
        if (adj_it == adj.end()) continue;
        for (const auto& [w, cost] : adj_it->second) {
            double nd = d + cost;
            auto it = dist.find(w);
            if (it == dist.end() || nd < it->second) {
                dist[w] = nd; parent[w] = u; pq.push({nd, w});
            }
        }
    }

    // 5. Keep set = kept vertices + their path to the own graph
    std::unordered_set<int> keep, walked, roots;
    int unreachable = 0;
    for (const auto& v : msg.vertices_to_keep) {
        if (!dist.count(v.id)) { ++unreachable; continue; }
        int cur = v.id;
        while (cur != -1 && walked.insert(cur).second) {
            keep.insert(cur);
            if (parent[cur] == -1) roots.insert(cur);
            cur = parent[cur];
        }
    }
    for (int r : roots) pending_bridges_.push_back({r, attach_own[r]});

    if (unreachable > 0)
        ROS_WARN("[merging %d] %d kept vertices not reachable from the own graph, dropped", robot_id_, unreachable);
    // [MERGE FIX] More detailed summary, to see at a glance where vertices are lost.
    ROS_INFO("[merging %d] Bridging: neighbour %zu vertices / %zu components (%zu with kept vertices), "
             "GMM kept %zu, sources %zu (radius) + %d (fallback), %d components dropped (%d vertices), "
             "%zu bridges, %zu vertices inserted (%zu kept + path vertices)",
             robot_id_, msg.neighbour_graph.vertices.size(), comp_members.size(), comps_with_kept.size(),
             msg.vertices_to_keep.size(), num_radius_sources, comps_fallback, comps_dropped,
             vertices_in_dropped_comps, pending_bridges_.size(), keep.size(),
             msg.vertices_to_keep.size() - unreachable);

    return std::vector<int>(keep.begin(), keep.end());
}
// Fix connectivity
