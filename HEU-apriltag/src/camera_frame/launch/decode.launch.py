"""decode_node 单独启动（假设已经有图像源在发布）。

用法：
  ros2 launch camera_frame decode.launch.py
  ros2 launch camera_frame decode.launch.py dictionary:=DICT_4X4_50 blur_ksize:=7
  ros2 launch camera_frame decode.launch.py \\
      image_topic:=/my_cam/image_raw info_topic:=/my_cam/camera_info
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(text):
    return str(text).strip().lower() in ('true', '1', 'yes', 'on')


def launch_setup(context, *args, **kwargs):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    params = {
        # ---- 板子参数（必须与 config/board.yaml 一致）----
        'dictionary': arg('dictionary'),
        'squares_x': int(arg('squares_x')),
        'squares_y': int(arg('squares_y')),
        'square_length': float(arg('square_length')),
        'marker_length': float(arg('marker_length')),
        # ---- 预处理 ----
        'blur_ksize': int(arg('blur_ksize')),
        # ---- 连续性限制 / 平滑 ----
        'max_pos_jump': float(arg('max_pos_jump')),
        'max_angle_jump': float(arg('max_angle_jump')),
        'smooth_alpha': float(arg('smooth_alpha')),
        # ---- 输入 / 输出 ----
        'image_topic': arg('image_topic'),
        'info_topic': arg('info_topic'),
        'board_frame': arg('board_frame'),
    }

    return [Node(
        package='camera_frame',
        executable='decode_node',
        name='decode_node',
        output='screen',
        emulate_tty=True,
        parameters=[params],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('dictionary', default_value='DICT_4X4_50',
                              description='ArUco 字典，必须与板子生成时一致'),
        DeclareLaunchArgument('squares_x', default_value='6',
                              description='水平格子数'),
        DeclareLaunchArgument('squares_y', default_value='6',
                              description='垂直格子数'),
        DeclareLaunchArgument('square_length', default_value='0.15',
                              description='格子边长（米）'),
        DeclareLaunchArgument('marker_length', default_value='0.12',
                              description='marker 边长（米）'),
        DeclareLaunchArgument('blur_ksize', default_value='5',
                              description='高斯模糊核（奇数）。实测 5 比 3 检出率高'),
        DeclareLaunchArgument('max_pos_jump', default_value='0.15',
                              description='相邻帧位置跳变上限（米），超过则保持上一帧；0=关闭'),
        DeclareLaunchArgument('max_angle_jump', default_value='20.0',
                              description='相邻帧姿态跳变上限（度），超过则保持上一帧；0=关闭'),
        DeclareLaunchArgument('smooth_alpha', default_value='0.6',
                              description='EMA 平滑系数（越小越平滑、延迟越大），1.0=不平滑'),
        DeclareLaunchArgument('image_topic', default_value='/camera/front/capture',
                              description='输入图像话题'),
        DeclareLaunchArgument('info_topic', default_value='/camera/front/camera_info',
                              description='输入 CameraInfo 话题'),
        DeclareLaunchArgument('board_frame', default_value='charuco_board',
                              description='发布到 /tf 的子坐标系名'),
        OpaqueFunction(function=launch_setup),
    ])
