#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "cv_bridge/cv_bridge.h"
#include "image_transport/image_transport.hpp"
#include "opencv2/opencv.hpp"
#include <string>
#include <chrono>

class VideoPublisherNode : public rclcpp::Node
{
public:
    // 构造函数，初始化节点
    VideoPublisherNode() : Node("video_publisher")
    {
        // 声明配置参数及其默认值
        this->declare_parameter<std::string>("input_source", "/home/wanghao/videos/test.avi");       // 输入源：相机ID或视频路径
        this->declare_parameter<int>("frame_width", 640);                // 图像宽度
        this->declare_parameter<int>("frame_height", 480);               // 图像高度
        this->declare_parameter<int>("frame_rate", 30);                   // 发布帧率
        this->declare_parameter<std::string>("frame_id", "camera_link");  // 坐标系ID
        
        // 获取参数值
        get_parameters();
        
        // 初始化图像发布器
        image_pub_ = image_transport::create_publisher(this, "/camera/image_raw");
        
        // 尝试打开视频源
        if (!open_video_source()) {
            RCLCPP_FATAL(this->get_logger(), "无法打开视频源，节点退出");
            rclcpp::shutdown();
            return;
        }
        
        // 设置相机分辨率
        set_camera_resolution();
        
        // 创建定时器，控制发布频率
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(timer_period_ms_),
            std::bind(&VideoPublisherNode::publish_frame, this)
        );
        
        RCLCPP_INFO(this->get_logger(), "视频发布节点初始化完成");
        RCLCPP_INFO(this->get_logger(), "输入源: %s, 分辨率: %dx%d, 帧率: %dHz",
                   input_source_.c_str(), frame_width_, frame_height_, frame_rate_);
    }

private:
    // 获取参数值
    void get_parameters()
    {
        input_source_ = this->get_parameter("input_source").as_string();
        frame_width_ = this->get_parameter("frame_width").as_int();
        frame_height_ = this->get_parameter("frame_height").as_int();
        frame_rate_ = this->get_parameter("frame_rate").as_int();
        frame_id_ = this->get_parameter("frame_id").as_string();
        
        // 计算定时器周期(毫秒)
        timer_period_ms_ = static_cast<int>(1000.0 / frame_rate_);
    }
    
    // 打开视频源(相机或视频文件)
    bool open_video_source()
    {
        // 尝试作为相机ID打开
        try {
            int camera_id = std::stoi(input_source_);
            if (cap_.open(camera_id, cv::CAP_V4L2)) {  // 使用V4L2驱动，支持更多相机
                is_camera_ = true;
                return true;
            }
        } catch (const std::invalid_argument&) {
            // 不是数字，尝试作为视频文件打开
        } catch (const std::out_of_range&) {
            // 数字超出范围，尝试作为视频文件打开
        }
        
        // 尝试作为视频文件打开
        if (cap_.open(input_source_)) {
            is_camera_ = false;
            return true;
        }
        
        RCLCPP_ERROR(this->get_logger(), "无法打开视频源: %s", input_source_.c_str());
        return false;
    }
    
    // 设置相机分辨率
    void set_camera_resolution()
    {
        if (is_camera_) {
            cap_.set(cv::CAP_PROP_FRAME_WIDTH, frame_width_);
            cap_.set(cv::CAP_PROP_FRAME_HEIGHT, frame_height_);
            
            // 验证实际设置的分辨率
            int actual_width = static_cast<int>(cap_.get(cv::CAP_PROP_FRAME_WIDTH));
            int actual_height = static_cast<int>(cap_.get(cv::CAP_PROP_FRAME_HEIGHT));
            
            if (actual_width != frame_width_ || actual_height != frame_height_) {
                RCLCPP_WARN(this->get_logger(), "无法设置分辨率为 %dx%d，实际分辨率: %dx%d",
                           frame_width_, frame_height_, actual_width, actual_height);
                frame_width_ = actual_width;
                frame_height_ = actual_height;
            }
        }
    }
    
    // 发布图像帧
    void publish_frame()
    {
        cv::Mat frame;
        auto start_time = this->now();
        
        // 检查视频文件是否打开
        if (!cap_.isOpened()) {
            RCLCPP_ERROR(this->get_logger(), "无法打开视频文件");
            return;
        }
        
        // 读取一帧图像
        if (!cap_.read(frame)) {
            RCLCPP_WARN(this->get_logger(), "无法获取图像帧");
            // 视频文件结束时尝试循环播放
            if (!is_camera_) {
                cap_.set(cv::CAP_PROP_POS_FRAMES, 0);  // 回到视频开头
                if (!cap_.isOpened()) {
                    RCLCPP_ERROR(this->get_logger(), "视频文件无法重置");
                } else {
                    RCLCPP_INFO(this->get_logger(), "视频文件已重置到开头");
                }
            }
            return;
        }
        
        // 转换为ROS图像消息并发布
        try {
            auto ros_image = cv_bridge::CvImage(
                std_msgs::msg::Header(),
                "bgr8",  // OpenCV默认格式为BGR
                frame
            ).toImageMsg();
            
            // 设置消息头信息
            ros_image->header.stamp = this->now();
            ros_image->header.frame_id = frame_id_;
            
            // 发布图像 (使用正确的成员变量名)
            image_pub_.publish(ros_image);
            
            // 计算处理耗时
            auto duration = this->now() - start_time;
            RCLCPP_DEBUG(this->get_logger(), "帧处理耗时: %.2fms", 
                       duration.seconds() * 1000);
        } catch (cv_bridge::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "图像转换错误: %s", e.what());
        }
    }

    // 成员变量
    image_transport::Publisher image_pub_;  // 图像发布器
    rclcpp::TimerBase::SharedPtr timer_;    // 定时器
    cv::VideoCapture cap_;                  // OpenCV视频捕获对象
    
    // 配置参数
    std::string input_source_;  // 输入源
    int frame_width_;           // 图像宽度
    int frame_height_;          // 图像高度
    int frame_rate_;            // 帧率
    int timer_period_ms_;       // 定时器周期(毫秒)
    std::string frame_id_;      // 坐标系ID
    bool is_camera_;            // 是否为相机输入
};

int main(int argc, char * argv[])
{
    // 初始化ROS 2
    rclcpp::init(argc, argv);
    
    // 运行节点
    rclcpp::spin(std::make_shared<VideoPublisherNode>());
    
    // 关闭ROS 2
    rclcpp::shutdown();
    return 0;
}
