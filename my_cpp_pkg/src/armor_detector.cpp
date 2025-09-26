#define DEBUG_MODE
#include "rclcpp/rclcpp.hpp"                  // ROS 2 节点核心头文件
#include "sensor_msgs/msg/image.hpp"          // ROS 2 图像消息
#include "geometry_msgs/msg/pose_stamped.hpp" // 位姿消息
#include "tf2_ros/transform_broadcaster.h"    // TF广播
#include "cv_bridge/cv_bridge.h"              // 图像格式转换
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"

// 自定义头文件
#include "AngleSolver.h"
#include "Armor.h"
#include "General.h"

// 避免全局命名空间冲突
using namespace std::chrono_literals;

class ArmorDetectorNode : public rclcpp::Node
{
public:
    // 构造函数
    ArmorDetectorNode() : Node("armor_detection_node")
    {
        // 初始化参数
        enemy_color_ = BLUE;
        target_num_ = 2;
        image_readable_ = false;
        src_ = cv::Mat::zeros(480, 640, CV_8UC3);

        // 创建订阅者
        image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            "camera/image_raw",
            10,
            std::bind(&ArmorDetectorNode::image_callback, this, std::placeholders::_1)
        );

        // 创建位姿发布者
        pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
            "/armor/pose", 10
        );

        // 初始化TF广播器
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        // 加载模型和参数
        load_parameters();

        // 启动检测线程
        detect_thread_ = std::thread(&ArmorDetectorNode::armor_detecting_thread, this);

        RCLCPP_INFO(this->get_logger(), "装甲板检测节点启动成功！");
    }

    // 析构函数
    ~ArmorDetectorNode()
    {
        // 通知线程退出
        {
            std::unique_lock<std::mutex> lock(mutex_);
            rclcpp::shutdown();
            cond_var_.notify_one();
        }
        
        // 等待线程结束
        if (detect_thread_.joinable()) {
            detect_thread_.join();
        }
        
        RCLCPP_INFO(this->get_logger(), "装甲板检测节点退出");
    }

private:
    // 成员变量
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    
    std::thread detect_thread_;
    std::mutex mutex_;
    std::condition_variable cond_var_;
    bool image_readable_;
    cv::Mat src_;
    
    ArmorDetector detector_;
    AngleSolver angle_solver_;
    Color enemy_color_;
    int target_num_;

    // 加载参数和模型
    void load_parameters()
    {
        std::string svm_path = "/mnt/d/workplace/src/my_cpp_pkg/src/General/123svm.xml";
        std::string camera_param_path = "/mnt/d/workplace/src/my_cpp_pkg/src/General/camera_params.xml";
        
        // 加载SVM模型
        detector_.loadSVM( "/mnt/d/workplace/src/my_cpp_pkg/src/General/123svm.xml");
        
        // 加载相机参数
        angle_solver_.setCameraParam(camera_param_path.c_str(), 1);
        
        // 初始化角度解算器
        angle_solver_.setArmorSize(SMALL_ARMOR, 135, 125);
        angle_solver_.setArmorSize(BIG_ARMOR, 230, 127);
        angle_solver_.setBulletSpeed(15000);
    }

    // 图像回调函数
    void image_callback(const sensor_msgs::msg::Image::SharedPtr msg)
    {
        try {
            // 转换ROS图像到OpenCV格式
            cv::Mat frame = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8)->image;
            
            // 调整图像尺寸
            if (frame.size() != cv::Size(640, 480)) {
                cv::resize(frame, frame, cv::Size(640, 480));
            }

            // 保护共享数据
            std::unique_lock<std::mutex> lock(mutex_);
            frame.copyTo(src_);
            image_readable_ = true;
            cond_var_.notify_one();
        } catch (cv_bridge::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "图像转换失败: %s", e.what());
        }
    }

    // 装甲板检测线程
    void armor_detecting_thread()
    {
        // 等待节点就绪
        while (rclcpp::ok() && !image_readable_) {
            std::this_thread::sleep_for(100ms);
        }

        bool b_run = true;
        double t, t1;

        while (b_run && rclcpp::ok()) {
            // 等待图像可用
            std::unique_lock<std::mutex> lock(mutex_);
            cond_var_.wait(lock, [this]{ return image_readable_ || !rclcpp::ok(); });
            
            if (!rclcpp::ok()) break;

            // 克隆图像进行处理
            cv::Mat detect_img = src_.clone();
            image_readable_ = false;
            lock.unlock();

            // 装甲板检测
            t = cv::getTickCount();
            detector_.setEnemyColor(enemy_color_);
            detector_.setImg(detect_img);
            detector_.run(detect_img);

            // 角度解算与结果发布
            double yaw = 0, pitch = 0, distance = 0;
            cv::Point2f center_point;
            
            if (detector_.isFoundArmor()) {
                std::vector<cv::Point2f> contour_points;
                ArmorType type;
                detector_.getTargetInfo(contour_points, center_point, type);
                angle_solver_.getAngle(contour_points, center_point, type, yaw, pitch, distance);
                
                // 发布位姿信息
                publish_pose(center_point, yaw, pitch, distance);
                
                RCLCPP_INFO(this->get_logger(), 
                    "找到目标！中心坐标(%.2f, %.2f) | 偏航: %.2f | 俯仰: %.2f | 距离: %.2f",
                    center_point.x, center_point.y, yaw, pitch, distance);
            }

            // 计算FPS
            t1 = (cv::getTickCount() - t) / cv::getTickFrequency();
            RCLCPP_INFO(this->get_logger(), "装甲板检测 FPS: %.2f", 1.0 / t1);

            // 调试模式
#ifdef DEBUG_MODE
            detector_.showDebugInfo(0, 0, 0, 1, 0, 0, 0);
            if (detector_.isFoundArmor()) {
                angle_solver_.showDebugInfo(1, 0, 0, 0, 0, 0);
            }

            // 键盘控制
            char ch_key = cv::waitKey(1);
            switch (ch_key) {
                case '1': target_num_ = 1; break;
                case '2': target_num_ = 2; break;
                case '3': target_num_ = 3; break;
                case 'b': case 'B': enemy_color_ = BLUE; break;
                case 'r': case 'R': enemy_color_ = RED; break;
                case 'q': case 'Q': case 27: b_run = false; break;
                default: break;
            }
#endif
        }
    }

    // 发布位姿到RViz
    void publish_pose(const cv::Point2f& center, double yaw, double pitch, double distance)
    {
        // 1. 发布PoseStamped消息
        auto pose_msg = geometry_msgs::msg::PoseStamped();
        pose_msg.header.frame_id = "camera_link";
        pose_msg.header.stamp = this->now();
        
        // 位置信息 (假设distance单位为毫米，转换为米)
        pose_msg.pose.position.x = distance * cos(yaw * M_PI / 180.0) * cos(pitch * M_PI / 180.0) / 1000.0;
        pose_msg.pose.position.y = distance * sin(yaw * M_PI / 180.0) * cos(pitch * M_PI / 180.0) / 1000.0;
        pose_msg.pose.position.z = distance * sin(pitch * M_PI / 180.0) / 1000.0;
        
        // 姿态信息 (简化示例，实际应根据解算结果转换)
        tf2::Quaternion quat;
        quat.setRPY(0, pitch * M_PI / 180.0, yaw * M_PI / 180.0);  // 滚转、俯仰、偏航
        pose_msg.pose.orientation.x = quat.x();
        pose_msg.pose.orientation.y = quat.y();
        pose_msg.pose.orientation.z = quat.z();
        pose_msg.pose.orientation.w = quat.w();
        
        pose_pub_->publish(pose_msg);

        // 2. 发布TF变换
        geometry_msgs::msg::TransformStamped transform;
        transform.header = pose_msg.header;
        transform.child_frame_id = "armor_target";
        
        transform.transform.translation.x = pose_msg.pose.position.x;
        transform.transform.translation.y = pose_msg.pose.position.y;
        transform.transform.translation.z = pose_msg.pose.position.z;
        transform.transform.rotation = pose_msg.pose.orientation;
        
        tf_broadcaster_->sendTransform(transform);
    }
};

// 主函数
int main(int argc, char**argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ArmorDetectorNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}

    