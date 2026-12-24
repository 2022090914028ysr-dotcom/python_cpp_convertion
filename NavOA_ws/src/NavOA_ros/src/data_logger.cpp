// Behavior matches scripts/data_logger.py.
// CSV uses Python csv.writer defaults: comma, minimal quotes, CRLF.
// Log directory is <directory of this executable>/../logs, the same relative
// place as dirname(__file__)/../logs when the Python script sits beside it.
// cmd_vel has no header, so its timestamp is the callback time.

#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/JointState.h>

#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <ctime>
#include <fstream>
#include <sstream>
#include <string>
#include <sys/stat.h>
#include <unistd.h>
#include <vector>

namespace {

std::string executable_directory() {
    char buf[4096];
    const ssize_t n = ::readlink("/proc/self/exe", buf, sizeof(buf) - 1);
    if (n <= 0) {
        return ".";
    }
    buf[n] = '\0';
    const std::string path(buf);
    const std::string::size_type slash = path.find_last_of('/');
    if (slash == std::string::npos) {
        return ".";
    }
    return path.substr(0, slash);
}

std::string format_py_float(double value) {
    if (std::isnan(value)) {
        return "nan";
    }
    if (std::isinf(value)) {
        return std::signbit(value) ? "-inf" : "inf";
    }
    if (value == 0.0) {
        return std::signbit(value) ? "-0.0" : "0.0";
    }
    char buf[128];
    std::snprintf(buf, sizeof(buf), "%.16g", value);
    std::string text(buf);
    const std::string::size_type exp = text.find('e');
    if (exp == std::string::npos) {
        if (text.find('.') == std::string::npos) {
            text += ".0";
        }
        return text;
    }
    std::string mantissa = text.substr(0, exp);
    std::string exponent = text.substr(exp + 1);
    char sign = '+';
    if (!exponent.empty() && (exponent[0] == '+' || exponent[0] == '-')) {
        sign = exponent[0];
        exponent.erase(0, 1);
    }
    while (exponent.size() < 2) {
        exponent.insert(exponent.begin(), '0');
    }
    return mantissa + "e" + sign + exponent;
}

std::string csv_field(const std::string& raw) {
    if (raw.find_first_of(",\"\r\n") == std::string::npos) {
        return raw;
    }
    std::string out = "\"";
    for (char ch : raw) {
        if (ch == '"') {
            out += "\"\"";
        } else {
            out += ch;
        }
    }
    out += '"';
    return out;
}

void write_row(std::ofstream& file, const std::vector<std::string>& fields) {
    for (std::size_t i = 0; i < fields.size(); ++i) {
        if (i != 0) {
            file << ',';
        }
        file << csv_field(fields[i]);
    }
    file << "\r\n";
    file.flush();
}

class DataLogger {
public:
    DataLogger() : nh_() {
        const std::string log_dir = executable_directory() + "/../logs";
        if (::mkdir(log_dir.c_str(), 0755) != 0 && errno != EEXIST) {
            ROS_ERROR("Data logger could not create %s", log_dir.c_str());
        }
        char stamp[32];
        const std::time_t now = std::time(nullptr);
        std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", std::localtime(&now));
        const std::string suffix(stamp);
        odom_.open(log_dir + "/odometry_" + suffix + ".csv");
        cmd_.open(log_dir + "/cmd_velocity_" + suffix + ".csv");
        joint_.open(log_dir + "/joint_states_" + suffix + ".csv");
        write_row(odom_, {"timestamp", "position_x", "position_y", "position_z",
                          "orientation_x", "orientation_y", "orientation_z", "orientation_w",
                          "linear_velocity_x", "linear_velocity_y", "angular_velocity_z"});
        write_row(cmd_, {"timestamp", "linear_velocity_x", "linear_velocity_y",
                         "linear_velocity_z", "angular_velocity_x", "angular_velocity_y",
                         "angular_velocity_z"});
        write_row(joint_, {"timestamp", "joint_name", "position", "velocity", "effort"});
        odom_sub_ = nh_.subscribe("/limo/odom", 1000, &DataLogger::on_odom, this);
        cmd_sub_ = nh_.subscribe("/cmd_vel", 1000, &DataLogger::on_cmd, this);
        joint_sub_ = nh_.subscribe("/joint_states", 1000, &DataLogger::on_joint, this);
        ROS_INFO("Data logger started. Logging to: %s", log_dir.c_str());
    }

    void close_files() {
        if (!closed_) {
            ROS_INFO("Shutting down data logger...");
            odom_.close();
            cmd_.close();
            joint_.close();
            closed_ = true;
        }
    }

private:
    void on_odom(const nav_msgs::Odometry::ConstPtr& msg) {
        const auto& pos = msg->pose.pose.position;
        const auto& ori = msg->pose.pose.orientation;
        const auto& lin = msg->twist.twist.linear;
        const auto& ang = msg->twist.twist.angular;
        write_row(odom_, {
            format_py_float(msg->header.stamp.toSec()),
            format_py_float(pos.x), format_py_float(pos.y), format_py_float(pos.z),
            format_py_float(ori.x), format_py_float(ori.y), format_py_float(ori.z),
            format_py_float(ori.w),
            format_py_float(lin.x), format_py_float(lin.y), format_py_float(ang.z)});
    }

    void on_cmd(const geometry_msgs::Twist::ConstPtr& msg) {
        write_row(cmd_, {
            format_py_float(ros::Time::now().toSec()),
            format_py_float(msg->linear.x), format_py_float(msg->linear.y),
            format_py_float(msg->linear.z),
            format_py_float(msg->angular.x), format_py_float(msg->angular.y),
            format_py_float(msg->angular.z)});
    }

    void on_joint(const sensor_msgs::JointState::ConstPtr& msg) {
        const std::string stamp = format_py_float(msg->header.stamp.toSec());
        for (std::size_t i = 0; i < msg->name.size(); ++i) {
            write_row(joint_, {
                stamp,
                msg->name[i],
                i < msg->position.size() ? format_py_float(msg->position[i]) : "0",
                i < msg->velocity.size() ? format_py_float(msg->velocity[i]) : "0",
                i < msg->effort.size() ? format_py_float(msg->effort[i]) : "0"});
        }
    }

    ros::NodeHandle nh_;
    ros::Subscriber odom_sub_;
    ros::Subscriber cmd_sub_;
    ros::Subscriber joint_sub_;
    std::ofstream odom_;
    std::ofstream cmd_;
    std::ofstream joint_;
    bool closed_ = false;
};

volatile std::sig_atomic_t g_stop = 0;

void on_stop(int) {
    g_stop = 1;
}

}  // namespace

int main(int argc, char** argv) {
    // NoSigintHandler plus our own SIGINT/SIGTERM flag lets close_files() log
    // while rosconsole is still up. rospy.on_shutdown runs at the same point.
    // The default roscpp handler shuts the console down before main resumes.
    ros::init(argc, argv, "robot_data_logger", ros::init_options::NoSigintHandler);
    std::signal(SIGINT, on_stop);
    std::signal(SIGTERM, on_stop);
    DataLogger logger;
    while (ros::ok() && !g_stop) {
        ros::spinOnce();
        ros::WallDuration(0.05).sleep();
    }
    logger.close_files();
    return 0;
}
