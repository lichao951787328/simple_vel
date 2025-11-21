#include <iostream>
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <grid_map_core/GridMap.hpp>
#include <grid_map_ros/grid_map_ros.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <nav_msgs/msg/path.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/exceptions.h>
#include <tf2/utils.h>
#include <mutex>
#include <vector>
#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <tf2_eigen/tf2_eigen.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <algorithm> 

using namespace std;

class simple_vel : public rclcpp::Node
{
private:
    // 声明 Callback Group，用于多线程回调管理
    rclcpp::CallbackGroup::SharedPtr callback_group_subscriber_;
    rclcpp::CallbackGroup::SharedPtr callback_group_timer_;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr grid_map_sub_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr local_map_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;

    rclcpp::TimerBase::SharedPtr control_timer_; // 新增定时器

    nav_msgs::msg::Path path_msg_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    std::mutex mtx; // 保护共享数据的锁
    std::mutex odom_mtx; // 专门保护 pose 的锁（减少锁竞争）

    // 共享数据
    grid_map::GridMap submap;
    vector<Eigen::Vector3d> path_points; 
    geometry_msgs::msg::PoseStamped current_pose_; // 存储最新的位姿
    bool has_odom_ = false;

    string odom_topic;
    string grid_map_topic;
    string path_topic;
    string cmd_vel_topic;
    string golbal_elevation_map_frame;
    string local_elevation_map_frame;
    
    double max_linear_speed;
    double front_foot, rear_foot, left_foot, right_foot; 
    double kPlanarThresh;
    double last_error = 0.0;
    double Kp = 2.0;
    double Kd = 0.8;
    double max_rot_speed = 0.5;

    geometry_msgs::msg::Twist last_cmd_vel_;
    int lost_goal_count_ = 0; 
    const int MAX_LOST_GOAL_TOLERANCE = 10;

    // Odom 回调：只负责更新位姿，极快，不阻塞
    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(odom_mtx);
        current_pose_.header = msg->header;
        current_pose_.pose = msg->pose.pose;
        has_odom_ = true;

        // 可以在这里顺便发一下 path_pub，或者移到 timer 里
        path_msg_.header = msg->header;
        path_msg_.poses.push_back(current_pose_);
        if (path_msg_.poses.size() > 5000) {
            path_msg_.poses.erase(path_msg_.poses.begin());
        }
        path_pub_->publish(path_msg_);
    }

    // 定时器回调：负责核心计算逻辑 (20Hz)
    void controlLoop()
    {
        // 1. 准备数据 (Snapshot)
        grid_map::GridMap submap_copy;
        vector<Eigen::Vector3d> path_points_copy;
        geometry_msgs::msg::PoseStamped current_pose_copy;
        
        // --- 临界区开始 (尽可能短) ---
        {
            std::lock_guard<std::mutex> lock(mtx); // 锁住地图和路径
            std::lock_guard<std::mutex> lock_odom(odom_mtx); // 锁住位姿
            
            if (!has_odom_ || path_points.empty() || submap.getLayers().empty()) {
                // cout<<"Data incomplete, skipping control loop."<<endl;
                // cout<<"Has odom: "<<has_odom_<<", Path size: "<<path_points.size()<<", Submap layers: "<<submap.getLayers().size()<<endl;
                return; // 数据不全，跳过本次循环
            }
            
            // 深拷贝数据
            // 拷贝 path 很便宜
            path_points_copy = path_points; 
            // 拷贝位姿很便宜
            current_pose_copy = current_pose_;
            // 拷贝 GridMap 比较贵，但在多线程下为了不阻塞 submapCallback，这是必须的代价
            // 也可以优化为只拷贝需要的 Layer，或者使用 GridMap 的子区域拷贝
            submap_copy = submap; 
        }
        // --- 临界区结束 (解锁) ---
        // 此刻起，submapCallback 可以自由写入 submap，pathCallback 可以自由写入 path_points
        // odomCallback 也可以自由更新 current_pose_
        // cout<<"Control loop executing..."<<endl;
        // 2. 执行耗时计算 (完全在锁外进行)
        
        computeAndPublishVelocity(submap_copy, path_points_copy, current_pose_copy);
        // cout<<"Velocity computed and published."<<endl;
    }

    void computeAndPublishVelocity(grid_map::GridMap& map_process, 
                                   const vector<Eigen::Vector3d>& path_process, 
                                   const geometry_msgs::msg::PoseStamped& current_pose)
    {
        // TF 查找
        geometry_msgs::msg::TransformStamped transform_stamped;
        try {
            transform_stamped = tf_buffer_->lookupTransform(local_elevation_map_frame, golbal_elevation_map_frame, tf2::TimePointZero);
        } catch (const tf2::TransformException &ex) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Transform error: %s", ex.what());
            return;
        }

        Eigen::Quaterniond qd(transform_stamped.transform.rotation.w, 
                            transform_stamped.transform.rotation.x, 
                            transform_stamped.transform.rotation.y, 
                            transform_stamped.transform.rotation.z);
        Eigen::Matrix4d eigen_matrix_4d = Eigen::Matrix4d::Identity();
        eigen_matrix_4d.block<3,3>(0,0) = qd.toRotationMatrix();
        eigen_matrix_4d(0, 3) = transform_stamped.transform.translation.x;
        eigen_matrix_4d(1, 3) = transform_stamped.transform.translation.y;
        eigen_matrix_4d(2, 3) = transform_stamped.transform.translation.z;

        Eigen::Vector3d local_goal = Eigen::Vector3d::Zero();
        double local_goal_z = 0.0;
        bool found_valid_goal = false;

        // 检查是否到达全局终点
        Eigen::Vector3d goal_in_global = path_process.front();
        Eigen::Vector3d goal_in_local_3d = transformPointToLocal(goal_in_global, eigen_matrix_4d);
        
        // 修复阈值缝隙：到达判定 0.35m
        if (goal_in_local_3d.head(2).norm() < 0.2)
        {
            geometry_msgs::msg::Twist stop_cmd;
            cmd_vel_pub_->publish(stop_cmd);
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Reached the goal!");
            return;
        }

        // 寻找局部目标
        for (auto & path_point : path_process)
        {
            Eigen::Vector3d local_point = transformPointToLocal(path_point, eigen_matrix_4d);
            
            if (!map_process.isInside(local_point.head(2))) continue;

            // 忽略太近的点 (0.2m)
            if (local_point.head(2).norm() < 0.1) continue; 

            // 这里的 isTraversable 用的是 map_process (副本)，完全安全且不阻塞
            if (isTraversable(map_process, local_point))
            {
                local_goal = local_point;
                if (map_process.isInside(local_point.head(2))) {
                    try {
                        local_goal_z = map_process.atPosition("elevation", grid_map::Position(local_goal.x(), local_goal.y()));
                    } catch (...) {
                        local_goal_z = 0.0;
                    }
                }
                found_valid_goal = true;
                break; 
            }
        }

        // 丢失目标处理逻辑
        if (!found_valid_goal)
        {
            lost_goal_count_++;
            if (lost_goal_count_ <= MAX_LOST_GOAL_TOLERANCE)
            {
                last_cmd_vel_.linear.x *= 0.95; 
                last_cmd_vel_.angular.z *= 0.95;
                if(std::abs(last_cmd_vel_.linear.x) < 0.01) last_cmd_vel_.linear.x = 0.0;
                if(std::abs(last_cmd_vel_.angular.z) < 0.01) last_cmd_vel_.angular.z = 0.0;
                cmd_vel_pub_->publish(last_cmd_vel_);
                return; 
            }
            else
            {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "No local goal found. Stopping.");
                geometry_msgs::msg::Twist stop_cmd;
                cmd_vel_pub_->publish(stop_cmd);
                last_cmd_vel_ = stop_cmd; 
                return;
            }
        }

        // 找到目标，计算 PID
        lost_goal_count_ = 0;
        geometry_msgs::msg::Twist cmd_vel;
        double error = atan2(local_goal.y(), local_goal.x());
        double derivative = error - last_error;
        double raw_angular_z = (Kp * error) + (Kd * derivative);
        cmd_vel.angular.z = std::clamp(raw_angular_z, -max_rot_speed, max_rot_speed);
        last_error = error;

        double distance = local_goal.head(2).norm();
        cmd_vel.linear.x = std::min(max_linear_speed, distance);
        if (distance < 0.1) cmd_vel.linear.x = 0.0; // 防止最后一点抖动

        cmd_vel_pub_->publish(cmd_vel);
        last_cmd_vel_ = cmd_vel; 

        // 发布可视化 Marker
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = local_elevation_map_frame;
        marker.header.stamp = this->now();
        marker.ns = "local_goal";
        marker.id = 0;
        marker.type = visualization_msgs::msg::Marker::SPHERE;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.position.x = local_goal.x();
        marker.pose.position.y = local_goal.y();
        marker.pose.position.z = local_goal_z;
        marker.pose.orientation.w = 1.0;
        marker.scale.x = 0.2; marker.scale.y = 0.2; marker.scale.z = 0.2;
        marker.color.a = 1.0; marker.color.r = 0.0; marker.color.g = 1.0; marker.color.b = 0.0;
        marker_pub_->publish(marker);

        // 发布用于调试的局部地图 (可选，因为 map_process 是副本，这里发布的是刚才计算用的快照)
        // 如果不需要调试，可以注释掉，节省带宽
        grid_map_msgs::msg::GridMap local_map_msg;
        auto local_map_msg_ptr = grid_map::GridMapRosConverter::toMessage(map_process);
        local_map_msg = *local_map_msg_ptr;
        local_map_msg.header.stamp = this->now();
        local_map_msg.header.frame_id = local_elevation_map_frame;
        local_map_pub_->publish(local_map_msg);
    }

    void submapCallback(const grid_map_msgs::msg::GridMap::SharedPtr msg)
    {
        // 获取锁，迅速更新，迅速释放
        std::lock_guard<std::mutex> lock(mtx);
        grid_map::GridMapRosConverter::fromMessage(*msg, submap);
        // cout<<"Map updated."<<endl; 
    }

    void pathCallback(const nav_msgs::msg::Path::SharedPtr msg) 
    {
        std::lock_guard<std::mutex> lock(mtx);
        path_points.clear();
        nav_msgs::msg::Path current_path = *msg;
        for (auto & pose_stamped : current_path.poses)
        {
            Eigen::Vector3d point(pose_stamped.pose.position.x, pose_stamped.pose.position.y, pose_stamped.pose.position.z);
            path_points.push_back(point);
        }
        // cout<<"Path size: "<<path_points.size()<<endl;
        std::reverse(path_points.begin(), path_points.end());
        // cout<<"Path updated."<<endl;
    }

    // 辅助函数保持不变
    Eigen::Vector3d transformPointToLocal(const Eigen::Vector3d & global_point, const Eigen::Matrix4d & transform_stamped)
    {
        return transform_stamped.block<3,3>(0, 0) * global_point + transform_stamped.block<3,1>(0, 3);
    }

    // SquarePoints 和 isTraversable 保持不变，但它们现在操作的是 map_process 副本
    // 请将之前的 vector<Eigen::Vector3d> SquarePoints(...) 和 bool isTraversable(...) 复制到这里
    // ... (为了节省篇幅，这里省略函数体，直接用你之前的实现即可) ...
    vector<Eigen::Vector3d> SquarePoints(const grid_map::GridMap & map, Eigen::Vector2d TL, Eigen::Vector2d TR, Eigen::Vector2d BL, Eigen::Vector2d BR)
    {
        // ... 这里的代码和你之前的一样 ...
        // 注意：因为 OpenCV 操作比较慢，现在它在 Timer 线程里跑，不会阻塞 submapCallback
        vector<Eigen::Vector3d> points;
        if(map.isInside(TL) && map.isInside(TR) && map.isInside(BL) && map.isInside(BR))
        {
            grid_map::Index top_left_index, top_right_index, down_right_index, down_left_index;
            map.getIndex(TL, top_left_index);
            map.getIndex(TR, top_right_index);
            map.getIndex(BL, down_left_index);
            map.getIndex(BR, down_right_index);
            vector<cv::Point> rectPoints;
            rectPoints.emplace_back(cv::Point(top_left_index.y(), top_left_index.x()));
            rectPoints.emplace_back(cv::Point(top_right_index.y(), top_right_index.x()));
            rectPoints.emplace_back(cv::Point(down_right_index.y(), down_right_index.x()));
            rectPoints.emplace_back(cv::Point(down_left_index.y(), down_left_index.x()));
            cv::Mat simage = cv::Mat::zeros(map.getSize().x(), map.getSize().y(), CV_8UC1);
            const cv::Point* pts = rectPoints.data(); 
            int numPoints = rectPoints.size();
            cv::polylines(simage, &pts, &numPoints, 1, true, 255, 2);
            cv::fillPoly(simage, std::vector<std::vector<cv::Point>>{rectPoints}, 255);
            std::vector<cv::Point> whitePixels;
            cv::findNonZero(simage, whitePixels);
            for (auto & p : whitePixels)
            {
                grid_map::Index index(p.y, p.x);
                grid_map::Position3 position;
                if (map.getPosition3("elevation", index, position))
                {
                    points.emplace_back(position);
                }
            }
            return points;
        }
        return {};
    }

    bool isTraversable(const grid_map::GridMap & map, const Eigen::Vector3d & point)
    {
        // ... 这里的代码和你之前的一样 ...
        if (!map.isInside(point.head(2))) return false;
        Eigen::AngleAxisd ax(point.z(), Eigen::Vector3d::UnitZ());
        Eigen::Vector3d mid(point.x(), point.y(), 0);
        Eigen::Vector3d fore_top_full = ax.toRotationMatrix() * Eigen::Vector3d(front_foot, 0, 0) + mid;
        Eigen::Vector3d hind_button_full = ax.toRotationMatrix() * Eigen::Vector3d(- rear_foot, 0, 0) + mid;
        Eigen::Vector3d fore_top_left_full = ax.toRotationMatrix() * Eigen::Vector3d(0, left_foot, 0) + fore_top_full;
        Eigen::Vector3d fore_top_right_full = ax.toRotationMatrix() * Eigen::Vector3d(0, - right_foot, 0) + fore_top_full;
        Eigen::Vector3d hind_button_left_full = ax.toRotationMatrix() * Eigen::Vector3d(0, left_foot, 0) + hind_button_full;
        Eigen::Vector3d hind_button_right_full = ax.toRotationMatrix() * Eigen::Vector3d(0, - right_foot, 0) + hind_button_full;

        if (!(map.isInside(fore_top_left_full.head(2)) && map.isInside(fore_top_right_full.head(2)) && map.isInside(hind_button_left_full.head(2)) && map.isInside(hind_button_right_full.head(2))))
            return false;
        vector<Eigen::Vector3d> inner_points = SquarePoints(map, fore_top_left_full.head(2), fore_top_right_full.head(2), hind_button_left_full.head(2), hind_button_right_full.head(2));
        if (inner_points.empty()) return false;
        Eigen::Vector3d sum = Eigen::Vector3d::Zero();
        for (const auto & point : inner_points) sum += point;
        Eigen::Vector3d center = sum / inner_points.size();
        Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
        for (const auto & point : inner_points) {
            Eigen::Vector3d diff = point - center;
            covariance += diff * diff.transpose();  
        }
        covariance /= static_cast<double>(inner_points.size());
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
        if (solver.info() != Eigen::Success) return false;
        const auto &eigvals = solver.eigenvalues();
        double lambda_sum = eigvals(0) + eigvals(1) + eigvals(2);
        if (lambda_sum <= 1e-9) return false;
        return (eigvals(0) / lambda_sum) <= kPlanarThresh;
    }

public:
    simple_vel():Node("simple_vel")
    {
        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        // 参数声明 (保持不变)
        this->declare_parameter("odom_topic", "/odom");
        this->declare_parameter("grid_map_topic", "/elevation_map_highfreq");
        this->declare_parameter("path_topic", "/planned_path");
        this->declare_parameter("cmd_vel_topic", "/cmd_vel");
        this->declare_parameter("global_elevation_map_frame", "globalmap");
        this->declare_parameter("local_elevation_map_frame", "localmap");
        this->declare_parameter("max_linear_speed", 0.5);
        this->declare_parameter("front_foot", 0.15);
        this->declare_parameter("rear_foot", 0.1);
        this->declare_parameter("left_foot", 0.165);
        this->declare_parameter("right_foot", 0.165);
        this->declare_parameter("kPlanarThresh", 0.1);

        // 获取参数 (保持不变)
        odom_topic = this->get_parameter("odom_topic").as_string();
        grid_map_topic = this->get_parameter("grid_map_topic").as_string();
        path_topic = this->get_parameter("path_topic").as_string();
        cmd_vel_topic = this->get_parameter("cmd_vel_topic").as_string();
        golbal_elevation_map_frame = this->get_parameter("global_elevation_map_frame").as_string();
        local_elevation_map_frame = this->get_parameter("local_elevation_map_frame").as_string();
        max_linear_speed = this->get_parameter("max_linear_speed").as_double();
        front_foot = this->get_parameter("front_foot").as_double();
        rear_foot = this->get_parameter("rear_foot").as_double();
        left_foot = this->get_parameter("left_foot").as_double();
        right_foot = this->get_parameter("right_foot").as_double();
        kPlanarThresh = this->get_parameter("kPlanarThresh").as_double();

        // 【关键修改 1】创建多线程回调组
        // Reentrant: 允许同一组内的回调并行 (不建议用于 sub/pub，可能导致混乱)
        // MutuallyExclusive: 组内回调互斥，但不同组之间并行
        
        // 组1: 处理外部数据输入 (Map, Path, Odom) - 让他快速响应
        callback_group_subscriber_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        auto sub_opt = rclcpp::SubscriptionOptions();
        sub_opt.callback_group = callback_group_subscriber_;

        // 组2: 定时器处理繁重计算 - 独立运行
        callback_group_timer_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            odom_topic, 10, std::bind(&simple_vel::odomCallback, this, std::placeholders::_1), sub_opt);
        
        grid_map_sub_ = this->create_subscription<grid_map_msgs::msg::GridMap>(
            grid_map_topic, 10, std::bind(&simple_vel::submapCallback, this, std::placeholders::_1), sub_opt);
        
        path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
            path_topic, 10, std::bind(&simple_vel::pathCallback, this, std::placeholders::_1), sub_opt);

        // 发布者不需要 Callback Group
        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic, 10);
        local_map_pub_ = this->create_publisher<grid_map_msgs::msg::GridMap>("localmap", 10);
        marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("visualization_marker", 10);
        path_pub_ = this->create_publisher<nav_msgs::msg::Path>("location_path", 10);

        // 【关键修改 2】创建定时器，运行频率 20Hz (50ms)
        // 这里的逻辑如果超过 50ms 也没关系，因为是在独立线程跑，不会卡住 submap 更新
        control_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(50), 
            std::bind(&simple_vel::controlLoop, this), 
            callback_group_timer_);
    }
    ~simple_vel() {}
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<simple_vel>();
    
    // 【关键修改 3】使用多线程执行器
    // 至少需要2个线程：1个处理数据接收，1个处理Timer计算
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
    executor.add_node(node);
    executor.spin();
    
    rclcpp::shutdown();
    return 0;
}