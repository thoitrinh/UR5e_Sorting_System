#include <random>
#include <rclcpp/rclcpp.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <std_msgs/msg/string.hpp>

#include <gz/transport/Node.hh>
#include <gz/msgs/pose_v.pb.h>
#include <gz/msgs/double.pb.h>

#include <chrono>
#include <cstdlib>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <algorithm>
#include <cmath>
#include <regex>

using namespace std::chrono_literals;

class ConveyorManager : public rclcpp::Node
{
public:
    ConveyorManager() : Node("conveyor_manager")
    {
        // ===== PARAMETERS =====
        this->declare_parameter<double>("conveyor_speed", 0.14);
        this->declare_parameter<double>("spawn_x", -0.35);
        this->declare_parameter<double>("spawn_y", -0.35);
        this->declare_parameter<double>("spawn_z", 0.4875);

        this->declare_parameter<double>("pick_position_x", 1.53);
        this->declare_parameter<double>("zone1_buffer_limit_x", 0.45);

        this->declare_parameter<double>("spawn_interval", 4.0);
        this->declare_parameter<bool>("serial_feed", false);
        this->declare_parameter<int>("max_total_products", 0);
        this->declare_parameter<double>("minimum_spawn_gap", 0.45);

        this->declare_parameter<int>("max_active_products", 4);

        speed_ = this->get_parameter("conveyor_speed").as_double();
        spawn_x_ = this->get_parameter("spawn_x").as_double();
        spawn_y_ = this->get_parameter("spawn_y").as_double();
        spawn_z_ = this->get_parameter("spawn_z").as_double();

        pick_x_ = this->get_parameter("pick_position_x").as_double();
        buffer_limit_x_ =
            this->get_parameter("zone1_buffer_limit_x").as_double();

        spawn_interval_ =
            this->get_parameter("spawn_interval").as_double();
        serial_feed_ =
            this->get_parameter("serial_feed").as_bool();
        max_total_products_ =
            this->get_parameter("max_total_products").as_int();

        minimum_spawn_gap_ =
            this->get_parameter("minimum_spawn_gap").as_double();

        max_active_products_ =
            this->get_parameter("max_active_products").as_int();

        const std::string default_model_directory =
            ament_index_cpp::get_package_share_directory("ur5e_simulation") +
            "/models/workpiece";
        this->declare_parameter<std::string>(
            "model_directory", default_model_directory);
        model_directory_ = this->get_parameter("model_directory").as_string();

        const std::filesystem::path red_model =
            std::filesystem::path(model_directory_) / "model_red.sdf";
        const std::filesystem::path green_model =
            std::filesystem::path(model_directory_) / "model_green.sdf";
        const std::filesystem::path blue_model =
            std::filesystem::path(model_directory_) / "model_blue.sdf";
        if (!std::filesystem::exists(red_model) ||
            !std::filesystem::exists(green_model) ||
            !std::filesystem::exists(blue_model))
            throw std::runtime_error(
                "One or more colored workpiece SDF files are missing from " +
                model_directory_);

        // ===== GAZEBO TRANSPORT PUBLISHERS =====
        // Publish directly to Gazebo, no ROS bridge dependency.

        zone1_pub_ =
            gz_node_.Advertise<gz::msgs::Double>(
                "/conveyor/zone1/cmd_vel");

        zone2_pub_ =
            gz_node_.Advertise<gz::msgs::Double>(
                "/conveyor/zone2/cmd_vel");

        // ===== GAZEBO POSE SUBSCRIBER =====
        const std::string pose_topic =
            "/world/two_conveyor_test/dynamic_pose/info";

        if (!gz_node_.Subscribe(
                pose_topic,
                &ConveyorManager::OnPose,
                this))
        {
            throw std::runtime_error(
                "Cannot subscribe to Gazebo dynamic pose");
        }

        // ===== ROS INTERFACE =====
        ready_pub_ = this->create_publisher<std_msgs::msg::String>(
            "/conveyor/product_ready", 10);

        state_pub_ = this->create_publisher<std_msgs::msg::String>(
            "/conveyor/state", 10);

        classification_counts_pub_ = this->create_publisher<std_msgs::msg::String>(
            "/conveyor/classification_counts", 10);
        PublishClassificationCounts();

        robot_command_pub_ =
            this->create_publisher<std_msgs::msg::String>(
                "/robot/pick_place_command", 10);

        camera_sub_ =
            this->create_subscription<std_msgs::msg::String>(
                "/camera/detections",
                10,
                std::bind(
                    &ConveyorManager::OnCameraDetections,
                    this,
                    std::placeholders::_1));

        done_sub_ = this->create_subscription<std_msgs::msg::String>(
            "/robot/pick_place_done",
            10,
            std::bind(
                &ConveyorManager::OnPickPlaceDone,
                this,
                std::placeholders::_1));

        // The robot announces this only after the workpiece has been lifted
        // clear of the pick station. Zone 2 may then feed exactly one next item.
        lifted_sub_ = this->create_subscription<std_msgs::msg::String>(
            "/robot/pick_lifted",
            10,
            std::bind(
                &ConveyorManager::OnRobotLifted,
                this,
                std::placeholders::_1));

        failed_sub_ = this->create_subscription<std_msgs::msg::String>(
            "/robot/pick_place_failed",
            10,
            std::bind(
                &ConveyorManager::OnPickPlaceFailed,
                this,
                std::placeholders::_1));

        command_sub_ = this->create_subscription<std_msgs::msg::String>(
            "/conveyor/system_command",
            10,
            std::bind(
                &ConveyorManager::OnSystemCommand,
                this,
                std::placeholders::_1));

        last_spawn_time_ = std::chrono::steady_clock::now()
                           - std::chrono::seconds(10);

        timer_ = this->create_wall_timer(
            100ms,
            std::bind(&ConveyorManager::ControlLoop, this));

        RCLCPP_INFO(
            this->get_logger(),
            "CONTINUOUS CONVEYOR MANAGER STARTED");

        RCLCPP_INFO(
            this->get_logger(),
            "Zone1 and Zone2 use independent Gazebo velocity topics.");

        RCLCPP_INFO(
            this->get_logger(),
            "Pick position X = %.3f m", pick_x_);
    }

private:
    gz::transport::Node gz_node_;

    gz::transport::Node::Publisher zone1_pub_;
    gz::transport::Node::Publisher zone2_pub_;

    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr ready_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr classification_counts_pub_;
    unsigned int classified_red_ = 0;
    unsigned int classified_green_ = 0;
    unsigned int classified_blue_ = 0;
    std::chrono::steady_clock::time_point counts_last_publish_{};
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr robot_command_pub_;

    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr camera_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr done_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr lifted_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr failed_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr command_sub_;

    rclcpp::TimerBase::SharedPtr timer_;

    std::mutex pose_mutex_;

    // Each product keeps its ID, color and latest world position.
    struct ProductInfo
    {
        double x;
        double y;
        std::string color;

        std::string camera_color;
        std::chrono::steady_clock::time_point camera_seen{};
    };

    std::unordered_map<std::string, ProductInfo> products_;

    // Products already deposited into sorting bins.
    // They remain in Gazebo and are no longer conveyor-managed.
    std::unordered_set<std::string> completed_products_;

    std::string model_directory_;
    // held_product_: item currently being processed by the robot.
    // queued_product_: one next item staged at the pick station while the
    // robot is carrying the current item to a sorting bin.
    std::string held_product_;
    std::string queued_product_;
    // Snapshot the color with the selected ID so completion counting does not
    // depend on the live Gazebo-pose map still containing that product.
    std::string held_product_color_;
    std::string queued_product_color_;

    double speed_ = 0.14;
    double spawn_x_ = -0.35;
    double spawn_y_ = -0.35;
    double spawn_z_ = 0.4875;

    double pick_x_ = 1.53;
    double buffer_limit_x_ = 0.45;
    // Zone 1 conveyor is centered at x=0.0 and has a 1.20 m belt;
    // its transfer edge is therefore approximately x=0.60 m.
    double zone1_end_x_ = 0.60;

    double spawn_interval_ = 5.0;
    double minimum_spawn_gap_ = 0.45;
    // Allow a short multi-product queue on the conveyor, while Zone 1 buffer
    // control prevents the queue from advancing into an occupied pick station.
    bool serial_feed_ = false;
    // Default finite test batch: four products, processed one-by-one.
    int max_total_products_ = 0;

    int max_active_products_ = 4;
    unsigned int product_counter_ = 0;

    bool system_running_ = false;
    bool manual_mode_ = false;
    bool stopping_ = false;
    bool robot_faulted_ = false;

    bool ready_announced_ = false;
    bool pick_command_sent_ = false;
    bool robot_lifted_ = false;

    std::chrono::steady_clock::time_point held_selected_time_{};
    std::chrono::steady_clock::time_point queued_selected_time_{};
    std::chrono::steady_clock::time_point last_spawn_time_;
    std::chrono::steady_clock::time_point last_ready_publish_;

    // =====================================================
    // CAMERA DETECTION CALLBACK
    // =====================================================

    void OnCameraDetections(
        const std_msgs::msg::String::SharedPtr msg)
    {
        // Detector JSON format:
        // {"color":"RED","center_px":[320,38], ...}

        static const std::regex pattern(
            R"REGEX("color"\s*:\s*"(RED|GREEN|BLUE)"\s*,\s*"center_px"\s*:\s*\[\s*(\d+)\s*,\s*(\d+)\s*\])REGEX"
        );

        const double camera_x = 1.20;
        const double camera_z = 1.455;
        const double product_z = 0.4875;
        const double fy = 554.3827;
        const double cy = 240.0;

        const double depth = camera_z - product_z;
        const auto now = std::chrono::steady_clock::now();

        std::unordered_set<std::string> assigned;

        std::lock_guard<std::mutex> lock(pose_mutex_);

        for (std::sregex_iterator it(
                 msg->data.begin(), msg->data.end(), pattern),
             end;
             it != end; ++it)
        {
            const std::string color = (*it)[1].str();
            const double pixel_v = std::stod((*it)[3].str());

            // Convert image vertical coordinate to world X.
            const double detected_x =
                camera_x - (pixel_v - cy) * depth / fy;

            auto best = products_.end();
            double best_distance = 0.12;

            for (auto product = products_.begin();
                 product != products_.end(); ++product)
            {
                if (assigned.count(product->first) != 0)
                    continue;

                const double distance =
                    std::abs(product->second.x - detected_x);

                if (distance < best_distance)
                {
                    best_distance = distance;
                    best = product;
                }
            }

            if (best == products_.end())
                continue;

            best->second.camera_color = color;
            best->second.camera_seen = now;
            assigned.insert(best->first);
        }
    }

    bool IsProductCameraVerified(const std::string &product_name)
    {
        if (product_name.empty())
            return false;

        std::lock_guard<std::mutex> lock(pose_mutex_);

        const auto it = products_.find(product_name);
        if (it == products_.end())
            return false;

        const auto now = std::chrono::steady_clock::now();
        const bool camera_fresh =
            it->second.camera_seen.time_since_epoch().count() != 0 &&
            now - it->second.camera_seen < 500ms;

        return camera_fresh &&
               it->second.camera_color == it->second.color;
    }

    bool IsHeldProductCameraVerified()
    {
        return IsProductCameraVerified(held_product_);
    }

    // =====================================================
    // GAZEBO POSE CALLBACK
    // =====================================================

    void OnPose(const gz::msgs::Pose_V &_msg)
    {
        std::lock_guard<std::mutex> lock(pose_mutex_);

        for (int i = 0; i < _msg.pose_size(); ++i)
        {
            const auto &pose = _msg.pose(i);
            const std::string &name = pose.name();

            if (name.rfind("product_", 0) == 0 &&
                completed_products_.count(name) == 0)
            {
                if (products_.count(name) > 0)
                {
                    products_[name].x = pose.position().x();
                    products_[name].y = pose.position().y();
                }
            }
        }
    }

    // =====================================================
    // GAZEBO VELOCITY COMMAND
    // =====================================================

    void PublishZoneSpeed(
        gz::transport::Node::Publisher &publisher,
        double velocity)
    {
        gz::msgs::Double msg;
        msg.set_data(velocity);
        publisher.Publish(msg);
    }

    void PublishConveyorSpeeds(
        double zone1_speed,
        double zone2_speed)
    {
        PublishZoneSpeed(zone1_pub_, zone1_speed);
        PublishZoneSpeed(zone2_pub_, zone2_speed);
    }

    // =====================================================
    // PRODUCT SPAWNING
    // =====================================================

    std::string GenerateProductName()
    {
        ++product_counter_;

        std::ostringstream name;
        name << "product_";

        if (product_counter_ < 10)
            name << "00";
        else if (product_counter_ < 100)
            name << "0";

        name << product_counter_;

        return name.str();
    }

    bool IsSpawnPositionClear()
    {
        std::lock_guard<std::mutex> lock(pose_mutex_);

        for (const auto &item : products_)
        {
            const double gap = item.second.x - spawn_x_;

            if (gap >= 0.0 && gap < minimum_spawn_gap_)
                return false;
        }

        return true;
    }

    bool SpawnProduct()
    {
        const std::string name = GenerateProductName();

        // Random color selection: RED / GREEN / BLUE
        static std::mt19937 rng(std::random_device{}());
        static std::uniform_int_distribution<int> dist(0, 2);

        const std::string colors[] = {
            "red", "green", "blue"
        };

        const std::string selected_color = colors[dist(rng)];

        const std::string selected_model_file =
            (std::filesystem::path(model_directory_) /
             ("model_" + selected_color + ".sdf")).string();

        std::ostringstream command;

        command
            << "ros2 run ros_gz_sim create"
            << " -world two_conveyor_test"
            << " -file \"" << selected_model_file << "\""
            << " -name \"" << name << "\""
            << " -x " << spawn_x_
            << " -y " << spawn_y_
            << " -z " << spawn_z_
            << " -R 0 -P 0 -Y 0";

        RCLCPP_INFO(
            this->get_logger(),
            "SPAWNING %s | COLOR: %s", name.c_str(), selected_color.c_str());

        const int result = std::system(command.str().c_str());

        if (result != 0)
        {
            RCLCPP_ERROR(
                this->get_logger(),
                "Failed to spawn %s", name.c_str());

            return false;
        }

        {
            std::lock_guard<std::mutex> lock(pose_mutex_);
            const std::string color_upper =
                selected_color == "red" ? "RED" :
                selected_color == "green" ? "GREEN" : "BLUE";

            products_[name] = ProductInfo{
                spawn_x_, spawn_y_, color_upper, "",
                std::chrono::steady_clock::time_point{}
            };
        }

        last_spawn_time_ = std::chrono::steady_clock::now();

        RCLCPP_INFO(
            this->get_logger(),
            "PRODUCT CREATED: %s", name.c_str());

        return true;
    }

    void TrySpawnProduct()
    {
        if (!system_running_ || stopping_)
            return;

        const auto now = std::chrono::steady_clock::now();

        const double elapsed =
            std::chrono::duration<double>(
                now - last_spawn_time_).count();

        if (elapsed < spawn_interval_)
            return;

        std::size_t active_count;

        {
            std::lock_guard<std::mutex> lock(pose_mutex_);
            active_count = products_.size();
        }

        // Optional strict serial mode. The normal sorting run disables this
        // gate so up to max_active_products_ can queue on the conveyor.
        if (serial_feed_ && active_count > 0)
            return;

        if (max_total_products_ > 0 &&
            product_counter_ >= static_cast<unsigned int>(max_total_products_))
            return;

        if (active_count >=
            static_cast<std::size_t>(max_active_products_))
        {
            return;
        }

        if (!IsSpawnPositionClear())
            return;

        SpawnProduct();
    }

    // =====================================================
    // ROBOT ACKNOWLEDGEMENT
    // =====================================================

    void OnRobotLifted(
        const std_msgs::msg::String::SharedPtr msg)
    {
        if (held_product_.empty() || msg->data != held_product_)
        {
            RCLCPP_WARN(
                this->get_logger(),
                "Ignoring lift acknowledgement for unexpected product '%s' (current='%s').",
                msg->data.c_str(), held_product_.c_str());
            return;
        }

        if (!robot_lifted_)
        {
            robot_lifted_ = true;
            RCLCPP_INFO(
                this->get_logger(),
                "ROBOT LIFT CONFIRMED: %s. Zone 2 may feed the next product.",
                held_product_.c_str());
        }
    }

    void OnPickPlaceDone(
        const std_msgs::msg::String::SharedPtr msg)
    {
        const std::string product_name = msg->data;

        if (held_product_.empty())
        {
            RCLCPP_WARN(
                this->get_logger(),
                "Received completion but no product is held.");

            return;
        }

        if (product_name != held_product_)
        {
            RCLCPP_WARN(
                this->get_logger(),
                "Unexpected completion ID: %s",
                product_name.c_str());

            return;
        }

        // Count exactly once from the color snapshot captured when this ID
        // became the held product. Do not make counting conditional on a live
        // Gazebo pose-map lookup: pose updates and completion are independent
        // callbacks, so the map entry may be absent by acknowledgement time.
        if (completed_products_.count(product_name) != 0)
        {
            RCLCPP_WARN(this->get_logger(),
                "Ignoring duplicate completion for %s.", product_name.c_str());
            return;
        }

        if (held_product_color_ == "RED") ++classified_red_;
        else if (held_product_color_ == "GREEN") ++classified_green_;
        else if (held_product_color_ == "BLUE") ++classified_blue_;
        else
        {
            RCLCPP_ERROR(this->get_logger(),
                "Cannot count %s: held color snapshot is '%s'.",
                product_name.c_str(), held_product_color_.c_str());
        }

        {
            std::lock_guard<std::mutex> lock(pose_mutex_);
            products_.erase(product_name);
            completed_products_.insert(product_name);
        }
        PublishClassificationCounts();

        RCLCPP_INFO(
            this->get_logger(),
            "PICK AND PLACE COMPLETED: %s",
            product_name.c_str());

        RCLCPP_INFO(
            this->get_logger(),
            "Product remains in Gazebo sorting bin. No deletion.");

        // Promote the staged next item immediately after the current item is
        // released. Its belt has already been stopped at the pick station.
        if (!queued_product_.empty())
        {
            held_product_ = queued_product_;
            held_product_color_ = queued_product_color_;
            queued_product_.clear();
            queued_product_color_.clear();
            held_selected_time_ = queued_selected_time_;
            queued_selected_time_ = std::chrono::steady_clock::time_point{};
            RCLCPP_INFO(
                this->get_logger(),
                "NEXT PRODUCT PROMOTED: %s. Robot can receive the next pick command.",
                held_product_.c_str());
        }
        else
        {
            held_product_.clear();
            held_product_color_.clear();
            held_selected_time_ = std::chrono::steady_clock::time_point{};
        }

        ready_announced_ = !held_product_.empty();
        pick_command_sent_ = false;
        robot_lifted_ = false;
    }

    // =====================================================
    // ROBOT FAILURE INTERLOCK
    // =====================================================

    void OnPickPlaceFailed(const std_msgs::msg::String::SharedPtr msg)
    {
        if (held_product_.empty() || msg->data != held_product_)
        {
            RCLCPP_ERROR(
                this->get_logger(),
                "Robot failure reported for unexpected product '%s' (held='%s').",
                msg->data.c_str(), held_product_.c_str());
        }
        else
        {
            RCLCPP_ERROR(
                this->get_logger(),
                "ROBOT CYCLE FAILED for %s. Product remains unacknowledged; latching conveyor FAULT.",
                held_product_.c_str());
        }

        // Fail safe: stop spawning and both belts. Do not clear held_product_,
        // erase product state, or send another pick command automatically.
        robot_faulted_ = true;
        system_running_ = false;
        stopping_ = true;
        PublishConveyorSpeeds(0.0, 0.0);
        PublishState("FAULT");
    }

    // =====================================================
    // SYSTEM START / STOP
    // =====================================================

    void OnSystemCommand(
        const std_msgs::msg::String::SharedPtr msg)
    {
        const std::string command = msg->data;

        if (command == "START")
        {
            if (robot_faulted_)
            {
                RCLCPP_ERROR(this->get_logger(),
                    "START rejected: reset is required after a robot fault.");
                return;
            }
            manual_mode_ = false;
            system_running_ = true;
            stopping_ = false;
            RCLCPP_INFO(this->get_logger(), "SYSTEM STARTED (AUTO).");
        }
        else if (command == "AUTO")
        {
            if (!held_product_.empty() || pick_command_sent_)
            {
                RCLCPP_WARN(this->get_logger(),
                    "AUTO mode rejected while a product cycle is active.");
                return;
            }
            manual_mode_ = false;
            system_running_ = false;  // Wait for the operator to press START.
            stopping_ = false;
            PublishConveyorSpeeds(0.0, 0.0);
            PublishState("AUTO_READY");
            RCLCPP_INFO(this->get_logger(),
                "AUTO selected. Press START to begin feeding.");
        }
        else if (command == "MANUAL")
        {
            if (!held_product_.empty() || pick_command_sent_)
            {
                RCLCPP_WARN(this->get_logger(),
                    "MANUAL mode rejected: finish/reset the active pick cycle first.");
                PublishState("MODE_CHANGE_REJECTED");
                return;
            }
            manual_mode_ = true;
            system_running_ = false;
            stopping_ = false;
            PublishConveyorSpeeds(0.0, 0.0);
            PublishState("MANUAL");
            RCLCPP_INFO(this->get_logger(),
                "MANUAL mode selected. Conveyors and auto-feed are disabled.");
        }
        else if (command == "STOP")
        {
            // Preserve the legacy graceful-drain STOP command for existing
            // external clients. The dashboard PAUSE button freezes Gazebo
            // physics instead, so an in-flight MoveIt action can resume.
            system_running_ = false;
            stopping_ = true;
            RCLCPP_WARN(
                this->get_logger(),
                "STOP REQUESTED: no new products will be spawned.");
        }
    }

    // =====================================================
    // FIND PRODUCT AT PICK POSITION
    // =====================================================

    void DetectPickProduct()
    {
        if (!held_product_.empty())
            return;

        std::lock_guard<std::mutex> lock(pose_mutex_);

        // Conveyor moves in the positive X direction.
        // If several products have reached the pick station,
        // the one with the largest X arrived there first.
        auto selected = products_.end();

        for (auto it = products_.begin(); it != products_.end(); ++it)
        {
            if (it->second.x >= pick_x_)
            {
                if (selected == products_.end() ||
                    it->second.x > selected->second.x)
                {
                    selected = it;
                }
            }
        }

        if (selected != products_.end())
        {
            held_product_ = selected->first;
            held_product_color_ = selected->second.color;
            ready_announced_ = true;
            pick_command_sent_ = false;
            last_ready_publish_ = std::chrono::steady_clock::time_point{};
            held_selected_time_ = std::chrono::steady_clock::now();
            last_ready_publish_ =
                std::chrono::steady_clock::time_point{};

            RCLCPP_WARN(
                this->get_logger(),
                "PICK STATION OCCUPIED: %s | COLOR: %s | X = %.3f",
                held_product_.c_str(),
                selected->second.color.c_str(),
                selected->second.x);
        }
    }

    // While the robot is carrying the current workpiece to a bin, let Zone 2
    // advance one additional workpiece to the pick station. Do not overwrite
    // held_product_: the robot is still processing that ID.
    void DetectQueuedPickProduct()
    {
        if (held_product_.empty() || !robot_lifted_ || !queued_product_.empty())
            return;

        std::lock_guard<std::mutex> lock(pose_mutex_);

        auto selected = products_.end();
        for (auto it = products_.begin(); it != products_.end(); ++it)
        {
            if (it->first == held_product_ || it->second.x < pick_x_)
                continue;

            // Preserve the existing station-selection rule.
            if (selected == products_.end() ||
                it->second.x > selected->second.x)
            {
                selected = it;
            }
        }

        if (selected == products_.end())
            return;

        queued_product_ = selected->first;
        queued_product_color_ = selected->second.color;
        queued_selected_time_ = std::chrono::steady_clock::now();

        RCLCPP_INFO(
            this->get_logger(),
            "NEXT PRODUCT STAGED: %s | COLOR: %s | X=%.3f. Zone 2 stopping.",
            queued_product_.c_str(),
            selected->second.color.c_str(),
            selected->second.x);
    }

    void PublishProductReady()
    {
        if (held_product_.empty())
            return;

        const auto now = std::chrono::steady_clock::now();

        // Stop the zone-2 belt first and let its physical deceleration finish.
        // At 0.10 m/s and 0.30 m/s^2, the ideal stopping distance is ~17 mm;
        // waiting 600 ms prevents sending a stale pre-stop pick coordinate.
        if (held_selected_time_.time_since_epoch().count() == 0 ||
            now - held_selected_time_ < 600ms)
            return;

        if (!IsHeldProductCameraVerified())
            return;

        // A pick command is a state transition, not a periodic heartbeat.
        // Re-sending it after a failed lift can invoke OPEN-BEFORE-PICK again
        // and release a product that is still held by the gripper.
        if (pick_command_sent_)
            return;

        ProductInfo info;

        {
            std::lock_guard<std::mutex> lock(pose_mutex_);

            const auto it = products_.find(held_product_);
            if (it == products_.end())
                return;

            info = it->second;
        }

        // Existing ID-only interface is preserved.
        std_msgs::msg::String ready_msg;
        ready_msg.data = held_product_;
        ready_pub_->publish(ready_msg);

        // New command includes product ID, verified color and
        // latest Gazebo world position.
        std::ostringstream json;
        // Keep x/y/z at the top level: moveit_connection.cpp parses these
        // keys directly (product_id, color, x, y, z).
        json << "{"
             << "\"product_id\":\"" << held_product_ << "\"," 
             << "\"color\":\"" << info.camera_color << "\"," 
             << "\"x\":" << info.x << ","
             << "\"y\":" << info.y << ","
             << "\"z\":" << spawn_z_
             << "}";

        std_msgs::msg::String command_msg;
        command_msg.data = json.str();
        robot_command_pub_->publish(command_msg);
        pick_command_sent_ = true;

        RCLCPP_INFO(
            this->get_logger(),
            "ROBOT COMMAND: ID=%s COLOR=%s X=%.3f Y=%.3f",
            held_product_.c_str(),
            info.camera_color.c_str(),
            info.x,
            info.y);

        last_ready_publish_ = now;
    }

    // =====================================================
    // ZONE 1 BUFFER CONTROL
    // =====================================================

    bool IsZone1BufferFull()
    {
        std::lock_guard<std::mutex> lock(pose_mutex_);

        for (const auto &item : products_)
        {
            // The active workpiece follows the robot in Gazebo pose updates;
            // it is no longer occupying the physical Zone 1 buffer.
            // Likewise, the queued pick-station item belongs to Zone 2.
            if (item.first == held_product_ || item.first == queued_product_)
                continue;

            // Only guard the short Zone 1 transfer lip. Products already
            // on Zone 2 must not block Zone 1 from feeding more workpieces.
            if (item.second.x >= buffer_limit_x_ &&
                item.second.x < zone1_end_x_)
            {
                return true;
            }
        }

        return false;
    }

    // =====================================================
    // SYSTEM STATUS
    // =====================================================

    void PublishState(const std::string &state)
    {
        std_msgs::msg::String msg;
        msg.data = state;
        state_pub_->publish(msg);
    }

    void PublishClassificationCounts()
    {
        if (!classification_counts_pub_) return;
        std_msgs::msg::String msg;
        std::ostringstream out;
        out << "{\"RED\":" << classified_red_
            << ",\"GREEN\":" << classified_green_
            << ",\"BLUE\":" << classified_blue_
            << ",\"TOTAL\":"
            << (classified_red_ + classified_green_ + classified_blue_) << "}";
        msg.data = out.str();
        classification_counts_pub_->publish(msg);
    }

    // =====================================================
    // MAIN CONTROL LOOP
    // =====================================================

    void ControlLoop()
    {
        // Repeat the current counters so a Dashboard that starts after the
        // manager still receives the latest totals (no transient-local QoS
        // change and no effect on conveyor/robot control).
        const auto counts_now = std::chrono::steady_clock::now();
        if (counts_last_publish_.time_since_epoch().count() == 0 ||
            counts_now - counts_last_publish_ >= 1s)
        {
            PublishClassificationCounts();
            counts_last_publish_ = counts_now;
        }
        if (robot_faulted_)
        {
            PublishConveyorSpeeds(0.0, 0.0);
            PublishState("FAULT");
            return;
        }

        if (manual_mode_)
        {
            PublishConveyorSpeeds(0.0, 0.0);
            PublishState("MANUAL");
            return;
        }

        if (!system_running_ && !stopping_)
        {
            PublishConveyorSpeeds(0.0, 0.0);
            PublishState("IDLE");
            return;
        }

        DetectPickProduct();
        DetectQueuedPickProduct();

        TrySpawnProduct();

        // After the configured batch has been spawned, stop accepting new
        // products and drain the final in-flight item before publishing STOPPED.
        if (max_total_products_ > 0 &&
            product_counter_ >= static_cast<unsigned int>(max_total_products_))
        {
            stopping_ = true;
        }

        // Overlap the conveyor feed with the robot's bin-transfer motion:
        // after a confirmed lift, Zone 2 advances one next product and stops
        // as soon as that product reaches the pick station. While the robot is
        // descending/grasping (or once the next item is staged), Zone 2 stays
        // stopped to protect the active pick.
        double zone2_speed = speed_;
        if (!held_product_.empty() &&
            (!robot_lifted_ || !queued_product_.empty()))
        {
            zone2_speed = 0.0;
        }
        double zone1_speed = speed_;

        // Zone 1 should run together with Zone 2 whenever Zone 2 can accept
        // products. Only pause Zone 1 when Zone 2 is stopped AND a product is
        // already waiting at the physical end of Zone 1. This prevents a
        // pile-up at the transfer seam without making Zone 1 wait for products
        // that are already travelling on Zone 2.
        const bool zone2_stopped = zone2_speed <= 1e-6;
        if (zone2_stopped && IsZone1BufferFull())
        {
            zone1_speed = 0.0;
        }

        // Graceful STOP:
        // stop spawning immediately, but let existing
        // conveyor products finish their processing.
        bool no_active_products;

        {
            std::lock_guard<std::mutex> lock(pose_mutex_);
            no_active_products = products_.empty();
        }

        if (stopping_ &&
            no_active_products &&
            held_product_.empty())
        {
            PublishConveyorSpeeds(0.0, 0.0);
            PublishState("STOPPED");

            return;
        }

        PublishConveyorSpeeds(
            zone1_speed,
            zone2_speed);

        if (!held_product_.empty())
        {
            if (IsHeldProductCameraVerified())
            {
                PublishProductReady();
                PublishState("WAITING_FOR_ROBOT");
            }
            else
            {
                PublishState("WAITING_FOR_CAMERA");
            }
        }
        else if (stopping_)
        {
            PublishState("DRAINING");
        }
        else
        {
            PublishState("RUNNING");
        }
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    try
    {
        auto node = std::make_shared<ConveyorManager>();
        rclcpp::spin(node);
    }
    catch (const std::exception &e)
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("conveyor_manager"),
            "FATAL: %s", e.what());
    }

    rclcpp::shutdown();
    return 0;
}
