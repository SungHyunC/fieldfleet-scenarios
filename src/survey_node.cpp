#include <fieldfleet_scenarios/survey.hpp>

#include <cstdint>
#include <exception>
#include <memory>
#include <stdexcept>

#include <rclcpp/rclcpp.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <std_msgs/msg/string.hpp>

namespace {

constexpr char topic[] = "/fieldfleet/frames";

int survey() {
    const auto node = std::make_shared<rclcpp::Node>("fieldfleet_survey");
    const auto config = node->declare_parameter<std::string>("scenario_file", "");
    const auto bag = node->declare_parameter<std::string>("bag_dir", "survey-bag");
    const auto seed = node->declare_parameter<std::int64_t>("seed", 42);
    if (config.empty() || bag.empty()) {
        throw std::invalid_argument("scenario_file and bag_dir must be nonempty");
    }
    rosbag2_storage::StorageOptions storage;
    storage.uri = bag;
    storage.storage_id = "sqlite3";
    rosbag2_cpp::Writer writer;
    writer.open(storage);

    const auto publisher = node->create_publisher<std_msgs::msg::String>(topic, 10);
    nlohmann::json final;
    const bool completed = fieldfleet::scenarios::run(config, seed, [&](const nlohmann::json& frame) {
        std_msgs::msg::String message;
        message.data = frame.dump();
        const auto tick = frame.at("tick").get<std::int64_t>();
        const rclcpp::Time stamp(1'000'000'000 + tick * fieldfleet::scenarios::step_ns);
        writer.write(message, topic, stamp);
        publisher->publish(message);
        if (frame.at("status") != "running") {
            final = frame;
        }
    });
    writer.close();
    const auto line = nlohmann::json{{"scenario", final.at("scenario")}, {"seed", seed},
        {"tick", final.at("tick")}, {"time_s", final.at("time_s")}, {"status", final.at("status")},
        {"completed_tasks", final.at("completed_tasks")}, {"total_tasks", final.at("total_tasks")}}.dump();
    RCLCPP_INFO(node->get_logger(), "Survey result %s", line.c_str());
    return completed ? 0 : 2;
}

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    int status = 1;
    try {
        status = survey();
    } catch (const std::exception& error) {
        RCLCPP_ERROR(rclcpp::get_logger("fieldfleet_survey"), "%s", error.what());
    }
    rclcpp::shutdown();
    return status;
}
