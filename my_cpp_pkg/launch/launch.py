from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # 视频发布节点（固定配置）
    video_publisher = Node(
        package='my_cpp_pkg',
        executable='video_publisher',
        name='video_publisher',
        output='screen',
        parameters=[{
            'input_source': '/home/wanghao/videos/test.avi',  # 固定视频源
            'frame_rate': 30,
            'frame_id': 'camera_link'
        }]
    )

    # 装甲板检测节点（固定配置）
    armor_detector = Node(
        package='my_cpp_pkg',
        executable='armor_detector',
        name='armor_detector',
        output='screen',
        
    )

    # 直接返回节点列表
    return LaunchDescription([
        video_publisher,
        armor_detector
    ])
    