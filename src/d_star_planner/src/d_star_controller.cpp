#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/LaserScan.h>
#include <tf/transform_datatypes.h>
#include <vector>
#include <cmath>
#include <queue>
#include <algorithm>

class DStarLiteController {
private:
    ros::NodeHandle nh;
    ros::Publisher cmd_pub;
    ros::Subscriber odom_sub;
    ros::Subscriber scan_sub;

    double current_x, current_y, current_yaw;
    double cell_size;
    std::pair<int, int> goal_node;

    int dx[4] = {1, -1, 0, 0};
    int dy[4] = {0, 0, 1, -1};

    // Dynamic Map Memory
    std::vector<std::vector<int>> obstacle_grid;
    bool replan_needed;

    void odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
        current_x = msg->pose.pose.position.x;
        current_y = msg->pose.pose.position.y;

        tf::Quaternion q(
            msg->pose.pose.orientation.x,
            msg->pose.pose.orientation.y,
            msg->pose.pose.orientation.z,
            msg->pose.pose.orientation.w);
        tf::Matrix3x3 m(q);
        double roll, pitch, yaw;
        m.getRPY(roll, pitch, yaw);
        current_yaw = yaw;
    }

    void scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg) {
        // Read 360-degree LiDAR
        for (int i = 0; i < msg->ranges.size(); i++) {
            double r = msg->ranges[i];
            
            // Look for objects between 0.12m and 0.40m away
            if (std::isfinite(r) && r > 0.12 && r < 0.40) {
                double angle = msg->angle_min + i * msg->angle_increment;
                double global_angle = current_yaw + angle;
                
                // Convert LiDAR hit to global X,Y coordinates
                double obs_x = current_x + r * cos(global_angle);
                double obs_y = current_y + r * sin(global_angle);
                
                // Wall filter: Ignore hits on the absolute boundary walls
                if (obs_x < 0.15 || obs_x > 2.85 || obs_y < 0.15 || obs_y > 2.85) {
                    continue; 
                }
                
                // Convert to Grid Index
                int cx = std::floor(obs_x / cell_size);
                int cy = std::floor(obs_y / cell_size);

                // --- NEW MARGIN FILTER ---
                // Calculate where the hit landed strictly relative to the current cell's boundaries
                double local_x = obs_x - (cx * cell_size);
                double local_y = obs_y - (cy * cell_size);

                // The 0.2m cube occupies local coordinates 0.05m to 0.25m.
                // If a hit is within 0.03m of the grid line, ignore it as noise/odometry drift.
                if (local_x < 0.03 || local_x > 0.27 || local_y < 0.03 || local_y > 0.27) {
                    continue; 
                }
                
                if (cx >= 0 && cx < 10 && cy >= 0 && cy < 10) {
                    // SELF-FILTER: Do not mark the cell the robot is currently in
                    std::pair<int, int> current_cell = getCurrentCell();
                    if (cx == current_cell.first && cy == current_cell.second) {
                        continue;
                    }

                    // Register the obstacle and trigger D* Lite replan
                    if (obstacle_grid[cx][cy] == 0) {
                        obstacle_grid[cx][cy] = 1; 
                        replan_needed = true;      
                        ROS_WARN("LiDAR detected obstacle clearly inside cell [%d, %d]! Hitting brakes...", cx, cy);
                    }
                }
            }
        }
    }

    double heuristic(std::pair<int, int> a, std::pair<int, int> b) {
        return std::abs(a.first - b.first) + std::abs(a.second - b.second);
    }

public:
    DStarLiteController() {
        cmd_pub = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
        odom_sub = nh.subscribe("/odom", 10, &DStarLiteController::odomCallback, this);
        scan_sub = nh.subscribe("/scan", 10, &DStarLiteController::scanCallback, this);

        current_x = 0.0;
        current_y = 0.0;
        current_yaw = 0.0;
        
        cell_size = 0.3;
        goal_node = {9, 9};
        
        // Initialize 10x10 empty map
        obstacle_grid = std::vector<std::vector<int>>(10, std::vector<int>(10, 0));
        replan_needed = true; 
    }

    std::pair<int, int> getCurrentCell() {
        int cx = std::floor(current_x / cell_size);
        int cy = std::floor(current_y / cell_size);
        cx = std::max(0, std::min(cx, 9));
        cy = std::max(0, std::min(cy, 9));
        return {cx, cy};
    }

    // Now accepts current location to dynamically plan
    std::vector<std::pair<int, int>> dStarLiteAlgorithm(std::pair<int, int> start_node) {
        std::vector<std::pair<int, int>> planned_path;
        int grid_size = 10;
        std::vector<std::vector<int>> g(grid_size, std::vector<int>(grid_size, 9999));
        std::vector<std::vector<std::pair<int, int>>> parent(grid_size, std::vector<std::pair<int, int>>(grid_size, {-1, -1}));
        
        auto cmp = [](std::pair<int, std::pair<int, int>> left, std::pair<int, std::pair<int, int>> right) {
            return left.first > right.first;
        };
        std::priority_queue<std::pair<int, std::pair<int, int>>, std::vector<std::pair<int, std::pair<int, int>>>, decltype(cmp)> pq(cmp);

        g[start_node.first][start_node.second] = 0;
        pq.push({0, start_node});

        while (!pq.empty()) {
            auto current = pq.top().second;
            pq.pop();

            if (current == goal_node) break;

            for (int i = 0; i < 4; i++) {
                int nx = current.first + dx[i];
                int ny = current.second + dy[i];

                if (nx >= 0 && nx < grid_size && ny >= 0 && ny < grid_size) {
                    // CRITICAL D* LITE CHANGE: Do not plan through mapped obstacles
                    if (obstacle_grid[nx][ny] == 1) continue; 

                    int new_cost = g[current.first][current.second] + 1; 

                    if (new_cost < g[nx][ny]) {
                        g[nx][ny] = new_cost;
                        int priority = new_cost + heuristic({nx, ny}, goal_node);
                        pq.push({priority, {nx, ny}});
                        parent[nx][ny] = current;
                    }
                }
            }
        }

        if (parent[goal_node.first][goal_node.second] == std::pair<int, int>{-1, -1}) {
            return {}; // No path found
        }

        std::pair<int, int> curr = goal_node;
        while (curr != start_node && curr != std::pair<int, int>{-1, -1}) {
            planned_path.push_back(curr);
            curr = parent[curr.first][curr.second];
        }
        planned_path.push_back(start_node);
        std::reverse(planned_path.begin(), planned_path.end());

        return planned_path;
    }

    std::vector<std::pair<int, int>> extractWaypoints(const std::vector<std::pair<int, int>>& path) {
        if (path.size() <= 2) return path;
        std::vector<std::pair<int, int>> waypoints;
        waypoints.push_back(path[0]); 
        for (size_t i = 1; i < path.size() - 1; ++i) {
            int dx1 = path[i].first - path[i-1].first;
            int dy1 = path[i].second - path[i-1].second;
            int dx2 = path[i+1].first - path[i].first;
            int dy2 = path[i+1].second - path[i].second;
            if (dx1 != dx2 || dy1 != dy2) waypoints.push_back(path[i]);
        }
        waypoints.push_back(path.back()); 
        return waypoints;
    }

    // Returns false if interrupted by a newly mapped obstacle
    bool moveToCell(std::pair<int, int> current_cell, std::pair<int, int> target_cell) {
        double target_x_world = (target_cell.first * cell_size) + (cell_size / 2.0);
        double target_y_world = (target_cell.second * cell_size) + (cell_size / 2.0);

        double target_yaw = 0.0;
        int direction = 0; 
        if (target_cell.first > current_cell.first) { target_yaw = 0.0; direction = 0; }
        else if (target_cell.first < current_cell.first) { target_yaw = M_PI; direction = 1; }
        else if (target_cell.second > current_cell.second) { target_yaw = M_PI / 2.0; direction = 2; }
        else if (target_cell.second < current_cell.second) { target_yaw = -M_PI / 2.0; direction = 3; }

        ros::Rate rate(50);
        geometry_msgs::Twist vel_msg;

        // PHASE 1: Rotate to exact axis
        while (ros::ok()) {
            if (replan_needed) return false; 
            ros::spinOnce(); 
            
            double angle_error = target_yaw - current_yaw;
            while (angle_error > M_PI) angle_error -= 2.0 * M_PI;
            while (angle_error < -M_PI) angle_error += 2.0 * M_PI;

            if (std::abs(angle_error) < 0.015) { 
                vel_msg.angular.z = 0.0;
                cmd_pub.publish(vel_msg);
                break; 
            }

            vel_msg.linear.x = 0.0; 
            vel_msg.angular.z = 1.0 * angle_error; 
            if (vel_msg.angular.z > 0.4) vel_msg.angular.z = 0.4;
            if (vel_msg.angular.z < -0.4) vel_msg.angular.z = -0.4;
            cmd_pub.publish(vel_msg);
            rate.sleep();
        }

        // PHASE 2: Drive strictly along the center line (Cross-Track Error Correction)
        while (ros::ok()) {
            if (replan_needed) { 
                vel_msg.linear.x = 0.0;
                vel_msg.angular.z = 0.0;
                cmd_pub.publish(vel_msg);
                return false; 
            }
            
            ros::spinOnce(); 
            double distance = sqrt(pow(target_x_world - current_x, 2) + pow(target_y_world - current_y, 2));

            // 1. Calculate Heading Error
            double angle_error = target_yaw - current_yaw;
            while (angle_error > M_PI) angle_error -= 2.0 * M_PI;
            while (angle_error < -M_PI) angle_error += 2.0 * M_PI;

            // 2. Calculate Lateral Drift (Cross-Track Error) from the center line
            double cross_track_error = 0.0;
            if (direction == 0) cross_track_error = target_y_world - current_y;      // Moving East (+X)
            else if (direction == 1) cross_track_error = current_y - target_y_world; // Moving West (-X)
            else if (direction == 2) cross_track_error = current_x - target_x_world; // Moving North (+Y)
            else if (direction == 3) cross_track_error = target_x_world - current_x; // Moving South (-Y)

            bool reached_target = false;
            if (direction == 0 && current_x >= target_x_world) reached_target = true;
            else if (direction == 1 && current_x <= target_x_world) reached_target = true;
            else if (direction == 2 && current_y >= target_y_world) reached_target = true;
            else if (direction == 3 && current_y <= target_y_world) reached_target = true;

            if (reached_target || distance < 0.015) { 
                vel_msg.linear.x = 0.0;
                vel_msg.angular.z = 0.0;
                cmd_pub.publish(vel_msg);
                break; 
            }

            // Combine Heading correction + Lane Centering correction
            vel_msg.angular.z = (1.5 * angle_error) + (3.0 * cross_track_error); 
            
            // Cap turning speed to prevent violent swerving
            if (vel_msg.angular.z > 0.4) vel_msg.angular.z = 0.4;
            if (vel_msg.angular.z < -0.4) vel_msg.angular.z = -0.4;

            vel_msg.linear.x = 0.5 * distance; 
            if (vel_msg.linear.x > 0.15) vel_msg.linear.x = 0.15; 
            if (vel_msg.linear.x < 0.04) vel_msg.linear.x = 0.04; 
            
            cmd_pub.publish(vel_msg);
            rate.sleep();
        }
        return true;
    }

    void run() {
        ros::Rate rate(10);
        ros::Duration(2.0).sleep(); 
        
        std::vector<std::pair<int, int>> waypoints;
        int waypoint_index = 1; 

        while (ros::ok()) {
            std::pair<int, int> current_cell = getCurrentCell();

            // D* LITE DYNAMIC UPDATE TRIGGER
            if (replan_needed) {
                ROS_INFO("Planning path from current cell [%d, %d]...", current_cell.first, current_cell.second);
                std::vector<std::pair<int, int>> raw_path = dStarLiteAlgorithm(current_cell);
                
                if (raw_path.empty()) {
                    ROS_ERROR("No path to goal! The robot is trapped.");
                    break;
                }
                
                waypoints = extractWaypoints(raw_path);
                waypoint_index = 1;
                replan_needed = false;
            }

            // Drive to the next waypoint
            if (waypoint_index < waypoints.size()) {
                std::pair<int, int> next_waypoint = waypoints[waypoint_index];
                
                ROS_INFO("Moving toward corner: [%d, %d]", next_waypoint.first, next_waypoint.second);
                
                // Drive. If false is returned, the loop skips ahead and recalculates.
                bool reached = moveToCell(current_cell, next_waypoint);
                
                if (reached) {
                    waypoint_index++;
                    ros::Duration(0.1).sleep();
                }
            } else {
                // We have successfully completed the final moveToCell command for [9,9].
                // The robot is now sitting at exactly X = 2.85, Y = 2.85.
                ROS_INFO("Arrived at goal securely.");
                break;
            }
            
            rate.sleep();
        }
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "d_star_planner_node");
    DStarLiteController controller;
    controller.run(); 
    ros::spin();
    return 0;
}