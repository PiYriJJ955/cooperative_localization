#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <std_msgs/Float32.h>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <cctype>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include <boost/bind.hpp>

namespace
{
inline double wrapAngle(double a)
{
    return std::atan2(std::sin(a), std::cos(a));
}

inline double getYawFromQuat(const geometry_msgs::Quaternion& q)
{
    tf2::Quaternion tf_q(q.x, q.y, q.z, q.w);
    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    tf2::Matrix3x3(tf_q).getRPY(roll, pitch, yaw);
    return yaw;
}

inline geometry_msgs::Quaternion quatFromYaw(double yaw)
{
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    q.normalize();

    geometry_msgs::Quaternion msg;
    msg.x = q.x();
    msg.y = q.y();
    msg.z = q.z();
    msg.w = q.w();
    return msg;
}

std::vector<std::string> splitCSV(const std::string& input)
{
    std::vector<std::string> out;
    std::stringstream ss(input);
    std::string item;
    while (std::getline(ss, item, ','))
    {
        item.erase(item.begin(), std::find_if(item.begin(), item.end(), [](int ch) {
            return !std::isspace(ch);
        }));
        item.erase(std::find_if(item.rbegin(), item.rend(), [](int ch) {
            return !std::isspace(ch);
        }).base(), item.end());

        if (!item.empty())
        {
            out.push_back(item);
        }
    }
    return out;
}

struct RobotVRPNState
{
    geometry_msgs::PoseStamped  pose_msg;
    geometry_msgs::TwistStamped twist_msg;

    bool has_pose  = false;
    bool has_twist = false;

    double vx = 0.0;   // assumed in world/map frame
    double vy = 0.0;   // assumed in world/map frame
    double v  = 0.0;
    double w  = 0.0;

    double x() const { return pose_msg.pose.position.x; }
    double y() const { return pose_msg.pose.position.y; }
    double yaw() const { return getYawFromQuat(pose_msg.pose.orientation); }
};

}  // namespace

class DistributedDKFNode
{
public:
    DistributedDKFNode()
        : nh_(), pnh_("~")
    {
        loadParams();
        setupRobotList();
        setupSubscribers();
        setupPublishers();
        setupCSV();

        x_hat_.setZero();
        P_ = init_cov_ * Eigen::Matrix3d::Identity();

        last_filter_time_ = ros::Time::now();

        ROS_INFO_STREAM("distributed_dkf_node started for self_name=" << self_name_
                        << ", robot_number=" << robot_number_
                        << ", neighbors=" << neighbor_names_raw_);
    }

    ~DistributedDKFNode()
    {
        if (csv_file_.is_open())
        {
            csv_file_.close();
        }
    }

    void spin()
    {
        ros::Rate rate(loop_rate_);
        while (ros::ok())
        {
            ros::spinOnce();

            if (ready())
            {
                const ros::Time now = ros::Time::now();
                double dt = (now - last_filter_time_).toSec();
                last_filter_time_ = now;

                if (dt < min_valid_dt_ || dt > max_valid_dt_)
                {
                    dt = default_dt_;
                }

                if (!initialized_)
                {
                    initializeFromFirstVRPN();
                }
                else
                {
                    predict(dt);
                    int used_neighbors = correctWithNeighbors();
                    publishEstimate(now);
                    writeCSV(now, dt, used_neighbors);
                    printDebug(dt, used_neighbors);
                }
            }
            else
            {
                ROS_WARN_THROTTLE(2.0,
                                  "[%s] waiting for VRPN. Need self pose/twist and neighbor poses.",
                                  self_name_.c_str());
            }

            rate.sleep();
        }
    }

private:
    void loadParams()
    {
        pnh_.param<std::string>("self_name", self_name_, std::string("Follower1"));
        pnh_.param<int>("robot_number", robot_number_, 2);
        pnh_.param<std::string>("neighbor_names", neighbor_names_raw_, std::string("Leader"));
        pnh_.param<std::string>("vrpn_ns", vrpn_ns_, std::string("/vrpn_client_node"));
        pnh_.param<std::string>("world_frame", world_frame_, std::string("map"));

        pnh_.param<double>("loop_rate", loop_rate_, 10.0);
        pnh_.param<double>("default_dt", default_dt_, 0.1);
        pnh_.param<double>("min_valid_dt", min_valid_dt_, 1.0e-4);
        pnh_.param<double>("max_valid_dt", max_valid_dt_, 0.5);

        pnh_.param<double>("var_q_xy", var_q_xy_, 0.01);
        pnh_.param<double>("var_q_yaw", var_q_yaw_, 0.01);
        pnh_.param<double>("var_r_xy", var_r_xy_, 0.10);
        pnh_.param<double>("var_r_yaw", var_r_yaw_, 0.10);
        pnh_.param<double>("init_cov", init_cov_, 0.01);

        pnh_.param<bool>("publish_legacy_topics", publish_legacy_topics_, true);
        pnh_.param<bool>("enable_csv", enable_csv_, true);
        pnh_.param<std::string>("csv_path", csv_path_, std::string(""));

        pnh_.param<bool>("debug_print", debug_print_, true);
        pnh_.param<double>("debug_period", debug_period_, 1.0);

        if (!vrpn_ns_.empty() && vrpn_ns_.back() == '/')
        {
            vrpn_ns_.pop_back();
        }
    }

    void setupRobotList()
    {
        neighbor_names_ = splitCSV(neighbor_names_raw_);

        std::set<std::string> unique;
        unique.insert(self_name_);
        for (const auto& n : neighbor_names_)
        {
            if (n != self_name_)
            {
                unique.insert(n);
            }
        }

        observed_robot_names_.assign(unique.begin(), unique.end());
        for (const auto& name : observed_robot_names_)
        {
            robot_states_[name] = RobotVRPNState();
        }
    }

    std::string vrpnTopic(const std::string& robot_name, const std::string& suffix) const
    {
        return vrpn_ns_ + "/" + robot_name + "/" + suffix;
    }

    void setupSubscribers()
    {
        for (const auto& name : observed_robot_names_)
        {
            pose_subs_.push_back(nh_.subscribe<geometry_msgs::PoseStamped>(
                vrpnTopic(name, "pose"), 10,
                boost::bind(&DistributedDKFNode::poseCallback, this, _1, name)));

            twist_subs_.push_back(nh_.subscribe<geometry_msgs::TwistStamped>(
                vrpnTopic(name, "twist"), 10,
                boost::bind(&DistributedDKFNode::twistCallback, this, _1, name)));
        }
    }

    void setupPublishers()
    {
        pose_pub_ = nh_.advertise<geometry_msgs::PoseStamped>("pose_hat", 10);
        x_pub_    = nh_.advertise<std_msgs::Float32>("x_hat", 10);
        y_pub_    = nh_.advertise<std_msgs::Float32>("y_hat", 10);
        yaw_pub_  = nh_.advertise<std_msgs::Float32>("f_hat", 10);

        if (publish_legacy_topics_)
        {
            ros::NodeHandle root_nh;
            x_legacy_pub_   = root_nh.advertise<std_msgs::Float32>("/x_" + std::to_string(robot_number_) + "_hat", 10);
            y_legacy_pub_   = root_nh.advertise<std_msgs::Float32>("/y_" + std::to_string(robot_number_) + "_hat", 10);
            yaw_legacy_pub_ = root_nh.advertise<std_msgs::Float32>("/f_" + std::to_string(robot_number_) + "_hat", 10);
        }
    }

    void setupCSV()
    {
        if (!enable_csv_)
        {
            return;
        }

        if (csv_path_.empty())
        {
            csv_path_ = "/home/wheeltec/wheeltec_robot/data_dkf_" + self_name_ + ".csv";
        }

        csv_file_.open(csv_path_.c_str());
        if (!csv_file_.is_open())
        {
            ROS_ERROR_STREAM("[" << self_name_ << "] failed to open csv_path=" << csv_path_);
            return;
        }

        csv_file_ << "stamp,dt,self_name,x_hat,y_hat,yaw_hat,"
                  << "x_vrpn,y_vrpn,yaw_vrpn,vx,vy,v,w,used_neighbors,"
                  << "Pxx,Pyy,Ptt\n";
    }

    void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg, const std::string& name)
    {
        robot_states_[name].pose_msg = *msg;
        robot_states_[name].has_pose = true;
    }

    void twistCallback(const geometry_msgs::TwistStamped::ConstPtr& msg, const std::string& name)
    {
        RobotVRPNState& s = robot_states_[name];
        s.twist_msg = *msg;
        s.vx = msg->twist.linear.x;
        s.vy = msg->twist.linear.y;
        s.v  = std::sqrt(s.vx * s.vx + s.vy * s.vy);
        s.w  = msg->twist.angular.z;
        s.has_twist = true;
    }

    bool ready() const
    {
        auto it_self = robot_states_.find(self_name_);
        if (it_self == robot_states_.end())
        {
            return false;
        }

        if (!it_self->second.has_pose || !it_self->second.has_twist)
        {
            return false;
        }

        for (const auto& n : neighbor_names_)
        {
            auto it = robot_states_.find(n);
            if (it == robot_states_.end() || !it->second.has_pose)
            {
                return false;
            }
        }

        return true;
    }

    void initializeFromFirstVRPN()
    {
        const RobotVRPNState& self = robot_states_[self_name_];
        x_hat_ << self.x(), self.y(), self.yaw();
        P_ = init_cov_ * Eigen::Matrix3d::Identity();
        initialized_ = true;

        publishEstimate(ros::Time::now());

        ROS_INFO_STREAM("[" << self_name_ << "] initialized from first VRPN frame: "
                        << "x=" << x_hat_(0)
                        << ", y=" << x_hat_(1)
                        << ", yaw=" << x_hat_(2));
    }

    void predict(double dt)
    {
        const RobotVRPNState& self = robot_states_[self_name_];

        x_hat_(0) += dt * self.vx;
        x_hat_(1) += dt * self.vy;
        x_hat_(2) = wrapAngle(x_hat_(2) + dt * self.w);

        Eigen::Matrix3d A = Eigen::Matrix3d::Identity();
        Eigen::Matrix3d Q = Eigen::Matrix3d::Zero();
        Q(0, 0) = var_q_xy_;
        Q(1, 1) = var_q_xy_;
        Q(2, 2) = var_q_yaw_;

        P_ = A * P_ * A.transpose() + Q;
    }

    Eigen::Vector3d relativeMeasurementFromVRPN(const RobotVRPNState& self,
                                                const RobotVRPNState& neighbor) const
    {
        const double xi = self.x();
        const double yi = self.y();
        const double ti = self.yaw();

        const double xj = neighbor.x();
        const double yj = neighbor.y();
        const double tj = neighbor.yaw();

        const double dx = xj - xi;
        const double dy = yj - yi;
        const double c  = std::cos(ti);
        const double s  = std::sin(ti);

        // Same local relative-coordinate convention as the original centralized code.
        const double xij = c * dx - s * dy;
        const double yij = s * dx + c * dy;
        const double fij = wrapAngle(tj - ti);

        return Eigen::Vector3d(xij, yij, fij);
    }

    Eigen::Vector3d expectedRelativeMeasurement(const Eigen::Vector3d& self_state,
                                                const RobotVRPNState& neighbor) const
    {
        const double xi = self_state(0);
        const double yi = self_state(1);
        const double ti = self_state(2);

        const double xj = neighbor.x();
        const double yj = neighbor.y();
        const double tj = neighbor.yaw();

        const double dx = xj - xi;
        const double dy = yj - yi;
        const double c  = std::cos(ti);
        const double s  = std::sin(ti);

        const double xij = c * dx - s * dy;
        const double yij = s * dx + c * dy;
        const double fij = wrapAngle(tj - ti);

        return Eigen::Vector3d(xij, yij, fij);
    }

    Eigen::Matrix3d relativeJacobianWrtSelf(const Eigen::Vector3d& self_state,
                                            const RobotVRPNState& neighbor) const
    {
        const double xi = self_state(0);
        const double yi = self_state(1);
        const double ti = self_state(2);

        const double dx = neighbor.x() - xi;
        const double dy = neighbor.y() - yi;
        const double c  = std::cos(ti);
        const double s  = std::sin(ti);

        Eigen::Matrix3d H;
        H << -c,  s,  -s * dx - c * dy,
             -s, -c,   c * dx - s * dy,
              0,  0,  -1;
        return H;
    }

    int correctWithNeighbors()
    {
        int used = 0;
        const RobotVRPNState& self_vrpn = robot_states_[self_name_];

        Eigen::Matrix3d R = Eigen::Matrix3d::Zero();
        R(0, 0) = var_r_xy_;
        R(1, 1) = var_r_xy_;
        R(2, 2) = var_r_yaw_;

        for (const auto& neighbor_name : neighbor_names_)
        {
            if (neighbor_name == self_name_)
            {
                continue;
            }

            auto it = robot_states_.find(neighbor_name);
            if (it == robot_states_.end() || !it->second.has_pose)
            {
                continue;
            }

            const RobotVRPNState& nb = it->second;

            const Eigen::Vector3d z     = relativeMeasurementFromVRPN(self_vrpn, nb);
            const Eigen::Vector3d z_hat = expectedRelativeMeasurement(x_hat_, nb);

            Eigen::Vector3d innovation = z - z_hat;
            innovation(2) = wrapAngle(innovation(2));

            const Eigen::Matrix3d H = relativeJacobianWrtSelf(x_hat_, nb);
            const Eigen::Matrix3d S = H * P_ * H.transpose() + R;
            const Eigen::Matrix3d K = P_ * H.transpose() * S.inverse();

            x_hat_ = x_hat_ + K * innovation;
            x_hat_(2) = wrapAngle(x_hat_(2));

            const Eigen::Matrix3d I = Eigen::Matrix3d::Identity();
            P_ = (I - K * H) * P_ * (I - K * H).transpose() + K * R * K.transpose();
            P_ = 0.5 * (P_ + P_.transpose());

            ++used;
        }

        return used;
    }

    void publishEstimate(const ros::Time& stamp)
    {
        geometry_msgs::PoseStamped pose;
        pose.header.stamp = stamp;
        pose.header.frame_id = world_frame_;
        pose.pose.position.x = x_hat_(0);
        pose.pose.position.y = x_hat_(1);
        pose.pose.position.z = 0.0;
        pose.pose.orientation = quatFromYaw(x_hat_(2));
        pose_pub_.publish(pose);

        std_msgs::Float32 x_msg;
        std_msgs::Float32 y_msg;
        std_msgs::Float32 yaw_msg;
        x_msg.data = static_cast<float>(x_hat_(0));
        y_msg.data = static_cast<float>(x_hat_(1));
        yaw_msg.data = static_cast<float>(x_hat_(2));

        x_pub_.publish(x_msg);
        y_pub_.publish(y_msg);
        yaw_pub_.publish(yaw_msg);

        if (publish_legacy_topics_)
        {
            x_legacy_pub_.publish(x_msg);
            y_legacy_pub_.publish(y_msg);
            yaw_legacy_pub_.publish(yaw_msg);
        }
    }

    void writeCSV(const ros::Time& stamp, double dt, int used_neighbors)
    {
        if (!csv_file_.is_open())
        {
            return;
        }

        const RobotVRPNState& self = robot_states_[self_name_];
        csv_file_ << std::fixed
                  << stamp.toSec() << "," << dt << "," << self_name_ << ","
                  << x_hat_(0) << "," << x_hat_(1) << "," << x_hat_(2) << ","
                  << self.x() << "," << self.y() << "," << self.yaw() << ","
                  << self.vx << "," << self.vy << "," << self.v << "," << self.w << ","
                  << used_neighbors << ","
                  << P_(0, 0) << "," << P_(1, 1) << "," << P_(2, 2)
                  << "\n";
    }

    void printDebug(double dt, int used_neighbors)
    {
        if (!debug_print_)
        {
            return;
        }

        const RobotVRPNState& self = robot_states_[self_name_];
        ROS_INFO_STREAM_THROTTLE(debug_period_,
            "[" << self_name_ << "] dt=" << dt
            << " used_neighbors=" << used_neighbors
            << " CL=(" << x_hat_(0) << ", " << x_hat_(1) << ", " << x_hat_(2) << ")"
            << " VRPN=(" << self.x() << ", " << self.y() << ", " << self.yaw() << ")"
            << " twist=(vx=" << self.vx << ", vy=" << self.vy << ", w=" << self.w << ")");
    }

private:
    ros::NodeHandle nh_;
    ros::NodeHandle pnh_;

    std::string self_name_;
    int robot_number_ = 2;
    std::string neighbor_names_raw_;
    std::vector<std::string> neighbor_names_;
    std::vector<std::string> observed_robot_names_;
    std::map<std::string, RobotVRPNState> robot_states_;

    std::string vrpn_ns_;
    std::string world_frame_;

    double loop_rate_ = 10.0;
    double default_dt_ = 0.1;
    double min_valid_dt_ = 1.0e-4;
    double max_valid_dt_ = 0.5;

    double var_q_xy_ = 0.01;
    double var_q_yaw_ = 0.01;
    double var_r_xy_ = 0.10;
    double var_r_yaw_ = 0.10;
    double init_cov_ = 0.01;

    bool publish_legacy_topics_ = true;
    bool enable_csv_ = true;
    std::string csv_path_;

    bool debug_print_ = true;
    double debug_period_ = 1.0;

    bool initialized_ = false;
    ros::Time last_filter_time_;

    Eigen::Vector3d x_hat_;
    Eigen::Matrix3d P_;

    std::vector<ros::Subscriber> pose_subs_;
    std::vector<ros::Subscriber> twist_subs_;

    ros::Publisher pose_pub_;
    ros::Publisher x_pub_;
    ros::Publisher y_pub_;
    ros::Publisher yaw_pub_;

    ros::Publisher x_legacy_pub_;
    ros::Publisher y_legacy_pub_;
    ros::Publisher yaw_legacy_pub_;

    std::ofstream csv_file_;
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "distributed_dkf_node");
    DistributedDKFNode node;
    node.spin();
    return 0;
}
