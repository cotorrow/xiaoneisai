"""完整启动：图像源 + ChArUco 解码 + （可选）Foxglove 桥接。

两种运行形态：
  1) 组合模式（默认，use_composition:=true）
     所有节点装进一个 component_container 进程 —— 进程内通信，零序列化开销
  2) 独立进程模式（use_composition:=false）
     每个节点一个进程 —— 方便单独重启、单独调参

用法：
  # 回放视频 + 解码（组合模式）
  ros2 launch camera_frame bringup.launch.py \\
      video_path:=/home/cotorrow/videos/board.mp4 \\
      camera_info_url:=file:///home/cotorrow/dazuoye/HEU-apriltag/config/DA3113952.yaml

  # 实时相机（不启动 source_node）
  ros2 launch camera_frame bringup.launch.py source:=live

  # 独立进程 + 同时起 Foxglove 桥接
  ros2 launch camera_frame bringup.launch.py \\
      video_path:=/path/to.mp4 use_composition:=false foxglove:=true
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def _as_bool(text):
    return str(text).strip().lower() in ('true', '1', 'yes', 'on')


def _pkg_available(name):
    """检查某个包是否安装（避免 foxglove_bridge 没装时 launch 直接崩）"""
    try:
        from ament_index_python.packages import get_package_prefix
        get_package_prefix(name)
        return True
    except Exception:
        return False


def launch_setup(context, *args, **kwargs):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    use_composition = _as_bool(arg('use_composition'))
    source_mode = arg('source')
    video_path = arg('video_path')
    camera_info_url = arg('camera_info_url')
    loop = _as_bool(arg('loop'))
    start_source = (source_mode != 'live')

    if start_source and not video_path:
        raise RuntimeError(
            "source:=video 时必须指定 video_path，例如：\n"
            "  ros2 launch camera_frame bringup.launch.py video_path:=/path/to.mp4")

    # ---------------- 参数 ----------------
    source_params = {
        'video_path': video_path,
        'camera_info_url': camera_info_url,
        'loop': loop,
    }

    decode_params = {
        'dictionary': arg('dictionary'),
        'squares_x': int(arg('squares_x')),
        'squares_y': int(arg('squares_y')),
        'square_length': float(arg('square_length')),
        'marker_length': float(arg('marker_length')),
        'blur_ksize': int(arg('blur_ksize')),
        # 连续性限制 / 平滑
        'max_pos_jump': float(arg('max_pos_jump')),
        'max_angle_jump': float(arg('max_angle_jump')),
        'smooth_alpha': float(arg('smooth_alpha')),
        'image_topic': arg('image_topic'),
        'info_topic': arg('info_topic'),
        'board_frame': arg('board_frame'),
    }

    actions = []

    # ---------------- 1) 组合模式 ----------------
    if use_composition:
        composable = []
        if start_source:
            composable.append(ComposableNode(
                package='camera_frame',
                plugin='camera_frame::SourceNode',
                name='camera_source',
                parameters=[source_params],
                extra_arguments=[{'use_intra_process_comms': True}],
            ))
        composable.append(ComposableNode(
            package='camera_frame',
            plugin='decode_node::DecodeNode',       # 注意：C++ 命名空间是 decode_node
            name='decode_node',
            parameters=[decode_params],
            extra_arguments=[{'use_intra_process_comms': True}],
        ))

        actions.append(LogInfo(msg='[bringup] 组合模式：所有节点在同一个容器进程中'))
        actions.append(ComposableNodeContainer(
            name=arg('container_name'),
            namespace='',
            package='rclcpp_components',
            executable='component_container',      # 单线程：回调天然串行，无需加锁
            composable_node_descriptions=composable,
            output='screen',
            emulate_tty=True,
        ))

    # ---------------- 2) 独立进程模式 ----------------
    else:
        actions.append(LogInfo(msg='[bringup] 独立进程模式：每个节点单独一个进程'))
        if start_source:
            actions.append(Node(
                package='camera_frame',
                executable='camera_source_node',
                name='camera_source',
                output='screen',
                emulate_tty=True,
                parameters=[source_params],
            ))
        actions.append(Node(
            package='camera_frame',
            executable='decode_node',
            name='decode_node',
            output='screen',
            emulate_tty=True,
            parameters=[decode_params],
        ))

    # ---------------- 3) 可选：Foxglove 桥接 ----------------
    if _as_bool(arg('foxglove')):
        if _pkg_available('foxglove_bridge'):
            actions.append(Node(
                package='foxglove_bridge',
                executable='foxglove_bridge',
                name='foxglove_bridge',
                output='screen',
                parameters=[{'port': int(arg('foxglove_port'))}],
            ))
            actions.append(LogInfo(
                msg='[bringup] Foxglove 桥接已启动 → ws://localhost:' +
                    arg('foxglove_port')))
        else:
            actions.append(LogInfo(
                msg='[bringup] ⚠ 未安装 foxglove_bridge，跳过。'
                    '安装：sudo apt install ros-humble-foxglove-bridge'))

    return actions


def generate_launch_description():
    return LaunchDescription([
        # ---- 图像源 ----
        DeclareLaunchArgument('source', default_value='video',
                              choices=['video', 'live'],
                              description='video=回放视频；live=用已有的相机发布者'),
        DeclareLaunchArgument('video_path', default_value='',
                              description='视频文件路径（source:=video 时必填）'),
        DeclareLaunchArgument('camera_info_url', default_value='',
                              description='相机标定文件，如 file:///path/DA3113952.yaml'),
        DeclareLaunchArgument('loop', default_value='true', choices=['true', 'false'],
                              description='视频循环播放'),
        # ---- 运行形态 ----
        DeclareLaunchArgument('use_composition', default_value='true',
                              choices=['true', 'false'],
                              description='true=组件容器；false=独立进程'),
        DeclareLaunchArgument('container_name', default_value='camera_container',
                              description='组件容器进程名'),
        # ---- 板子参数（必须与 config/board.yaml 一致）----
        DeclareLaunchArgument('dictionary', default_value='DICT_4X4_50',
                              description='ArUco 字典'),
        DeclareLaunchArgument('squares_x', default_value='6', description='水平格子数'),
        DeclareLaunchArgument('squares_y', default_value='6', description='垂直格子数'),
        DeclareLaunchArgument('square_length', default_value='0.15',
                              description='格子边长（米）'),
        DeclareLaunchArgument('marker_length', default_value='0.12',
                              description='marker 边长（米）'),
        DeclareLaunchArgument('blur_ksize', default_value='5',
                              description='高斯模糊核（奇数）'),
        # ---- 连续性限制 / 平滑 ----
        DeclareLaunchArgument('max_pos_jump', default_value='0.15',
                              description='相邻帧位置跳变上限（米），超过则保持上一帧；0=关闭'),
        DeclareLaunchArgument('max_angle_jump', default_value='20.0',
                              description='相邻帧姿态跳变上限（度），超过则保持上一帧；0=关闭'),
        DeclareLaunchArgument('smooth_alpha', default_value='0.6',
                              description='EMA 平滑系数（越小越平滑，1.0=不平滑）'),
        # ---- 话题 / 坐标系 ----
        DeclareLaunchArgument('image_topic', default_value='/camera/front/capture',
                              description='图像话题'),
        DeclareLaunchArgument('info_topic', default_value='/camera/front/camera_info',
                              description='CameraInfo 话题'),
        DeclareLaunchArgument('board_frame', default_value='charuco_board',
                              description='/tf 子坐标系名'),
        # ---- Foxglove ----
        DeclareLaunchArgument('foxglove', default_value='false', choices=['true', 'false'],
                              description='是否同时启动 foxglove_bridge'),
        DeclareLaunchArgument('foxglove_port', default_value='8765',
                              description='foxglove_bridge 端口'),
        OpaqueFunction(function=launch_setup),
    ])
