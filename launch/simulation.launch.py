"""
Ana simülasyon launch dosyası.
Kullanım:
  ros2 launch following_study simulation.launch.py
  ros2 launch following_study simulation.launch.py target_gap:=0.6 v_person:=1.0 headless:=true
"""

import os
from pathlib import Path
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory, get_package_prefix

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription,
    ExecuteProcess, SetEnvironmentVariable, OpaqueFunction,
    SetLaunchConfiguration, LogInfo
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def prepare_world(context):
    """Resolve the world and avoid spawning models already saved in it."""
    world_path = Path(LaunchConfiguration('world').perform(context)).expanduser()
    if not world_path.is_absolute():
        world_path = Path(get_package_share_directory('following_study')) / 'worlds' / world_path
    if not world_path.is_file():
        raise RuntimeError(f'World dosyası bulunamadı: {world_path}')
    try:
        root = ET.parse(world_path).getroot()
    except ET.ParseError as exc:
        raise RuntimeError(f'World XML dosyası okunamadı: {world_path}: {exc}') from exc
    world = root if root.tag == 'world' else root.find('world')
    if world is None:
        raise RuntimeError(f'Dosyada <world> bulunamadı: {world_path}')
    names = {model.get('name') for model in world.findall('model')}
    names.update(actor.get('name') for actor in world.findall('actor'))
    preview = LaunchConfiguration('preview').perform(context).lower() == 'true'
    hospital = any(p.get('filename') == 'libhospital_actor_plugin.so' for p in world.findall('actor/plugin'))
    names.update(include.findtext('name') for include in world.findall('include'))
    actions = [SetLaunchConfiguration('world', str(world_path)),
               LogInfo(msg=f'World: {world_path}'),
               SetLaunchConfiguration('run_hospital_controller', str(hospital and not preview).lower()),
               SetLaunchConfiguration('run_legacy_controller', str(not hospital and not preview).lower())]
    for argument, entity in [('spawn_robot', 'study_robot'), ('spawn_person', 'person')]:
        setting = LaunchConfiguration(argument).perform(context)
        if setting == 'auto':
            setting = 'false' if preview or entity in names else 'true'
        actions.append(SetLaunchConfiguration(argument, setting))
        actions.append(LogInfo(msg=f'{entity}: spawn={setting}'))
    return actions


def generate_launch_description():
    pkg = get_package_share_directory('following_study')
    gazebo_ros_pkg = get_package_share_directory('gazebo_ros')

    default_world = os.path.join(pkg, 'worlds', 'corridor.world')
    world_file = LaunchConfiguration('world')
    urdf_file  = os.path.join(pkg, 'urdf', 'robot.urdf')   # xacro → urdf build'de oluşur
    person_sdf = os.path.join(pkg, 'models', 'person', 'model.sdf')
    params_file= os.path.join(pkg, 'config', 'follower_params.yaml')

    # Launch argümanları
    preview_arg = DeclareLaunchArgument('preview', default_value='false',
                                       choices=['true', 'false'],
                                       description='Sadece ortamı göster; eski robot/kontrolcüyü başlatma')
    world_arg = DeclareLaunchArgument('world', default_value=default_world,
                                     description='Gazebo world dosyasının yolu')
    spawn_robot_arg = DeclareLaunchArgument('spawn_robot', default_value='auto',
                                           choices=['auto', 'true', 'false'])
    spawn_person_arg = DeclareLaunchArgument('spawn_person', default_value='auto',
                                            choices=['auto', 'true', 'false'])
    target_gap_arg = DeclareLaunchArgument('target_gap', default_value='1.2')
    v_person_arg   = DeclareLaunchArgument('v_person',   default_value='0.0')
    headless_arg   = DeclareLaunchArgument('headless',   default_value='false')
    gui_arg        = DeclareLaunchArgument('gui',        default_value='true')
    follow_mode_arg = DeclareLaunchArgument('follow_mode', default_value='path',
                                            choices=['path', 'direct'],
                                            description='path: kişinin yolu, direct: kişinin o anki konumu')
    yield_arg      = DeclareLaunchArgument('yield_enabled', default_value='true',
                                           choices=['true', 'false'],
                                           description='Robot önünden geçen yayalara yol versin')
    yield_style_arg = DeclareLaunchArgument('yield_style', default_value='smooth',
                                            choices=['smooth', 'late'],
                                            description='smooth: erken ve yumuşak, late: geç ve ani')
    v_max_arg      = DeclareLaunchArgument('v_max', default_value='1.15',
                                           description='Hastane robotunun hız sınırı (m/s); hikâye: 2.0')
    avoid_style_arg = DeclareLaunchArgument('avoid_style', default_value='early',
                                            choices=['early', 'late'],
                                            description='Karşıdan biri gelince early: zamanında, '
                                                        'late: son anda kenara çekil')
    avoid_distance_arg = DeclareLaunchArgument('avoid_distance', default_value='1.8',
                                               description='late: kaç metre kala dönmeye başlasın')
    lidar_brake_arg = DeclareLaunchArgument('lidar_brake', default_value='false',
                                            choices=['true', 'false'],
                                            description='LiDAR önünde engel görünce robot dursun '
                                                        '(world:=hospital_lidar.world)')
    lidar_view_arg = DeclareLaunchArgument('lidar_view', default_value='false',
                                           choices=['true', 'false'],
                                           description='LiDAR görüntüsünü ve haritayı pencerede göster')
    lockstep_arg   = DeclareLaunchArgument('lockstep',   default_value='false',
                                           description='Video kaydı için true: kamera kare atlamaz')

    target_gap = LaunchConfiguration('target_gap')
    v_person   = LaunchConfiguration('v_person')
    headless   = LaunchConfiguration('headless')

    # GAZEBO_MODEL_PATH'e model dizinini ekle
    model_path = SetEnvironmentVariable(
        'GAZEBO_MODEL_PATH',
        str(Path(__file__).resolve().parents[1] / 'models') + ':' +
        os.path.join(pkg, 'models') + ':' +
        os.environ.get('GAZEBO_MODEL_PATH', '')
    )

    # Gazebo başlat
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_pkg, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={
            'world': world_file,
            'verbose': 'false',
            'lockstep': LaunchConfiguration('lockstep'),
        }.items()
    )

    # Robot spawn
    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        condition=IfCondition(LaunchConfiguration('spawn_robot')),
        arguments=[
            '-file', urdf_file,
            '-entity', 'study_robot',
            '-x', '1.0', '-y', '0.0', '-z', '0.225',
        ],
        output='screen',
    )

    # Kişi spawn (x=10, statik başlar)
    spawn_person = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        condition=IfCondition(LaunchConfiguration('spawn_person')),
        arguments=[
            '-file', person_sdf,
            '-entity', 'person',
            '-x', '10.0', '-y', '0.0', '-z', '0.0',
        ],
        output='screen',
    )

    # Robot state publisher
    robot_state_pub = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        condition=IfCondition(LaunchConfiguration('run_legacy_controller')),
        parameters=[{'robot_description': Command(['cat ', urdf_file])}],
        output='screen',
    )

    # Follower node
    follower = Node(
        package='following_study',
        executable='follower_node',
        condition=IfCondition(LaunchConfiguration('run_legacy_controller')),
        parameters=[
            params_file,
            {
                'target_gap': target_gap,
                'v_person':   v_person,
            }
        ],
        output='screen',
    )

    hospital_follower = Node(
        package='following_study', executable='hospital_follower.py',
        condition=IfCondition(LaunchConfiguration('run_hospital_controller')),
        parameters=[{'target_gap': target_gap, 'use_sim_time': True,
                     'follow_mode': LaunchConfiguration('follow_mode'),
                     'yield_style': LaunchConfiguration('yield_style'),
                     'v_max': ParameterValue(LaunchConfiguration('v_max'), value_type=float),
                     'avoid_style': LaunchConfiguration('avoid_style'),
                     'avoid_distance': ParameterValue(LaunchConfiguration('avoid_distance'),
                                                      value_type=float),
                     'lidar_brake': ParameterValue(LaunchConfiguration('lidar_brake'),
                                                   value_type=bool),
                     'yield_enabled': ParameterValue(LaunchConfiguration('yield_enabled'),
                                                     value_type=bool)}], output='screen')
    lidar_view = Node(
        package='following_study', executable='lidar_view.py',
        condition=IfCondition(LaunchConfiguration('lidar_view')),
        arguments=['--window'], output='screen')
    plugin_path = SetEnvironmentVariable(
        'GAZEBO_PLUGIN_PATH', os.path.join(get_package_prefix('following_study'), 'lib') + ':' +
        os.environ.get('GAZEBO_PLUGIN_PATH', ''))
    return LaunchDescription([
        world_arg,
        preview_arg,
        spawn_robot_arg,
        spawn_person_arg,
        target_gap_arg,
        v_person_arg,
        headless_arg,
        gui_arg,
        lockstep_arg,
        follow_mode_arg,
        yield_arg,
        yield_style_arg,
        v_max_arg,
        avoid_style_arg,
        avoid_distance_arg,
        lidar_brake_arg,
        lidar_view_arg,
        model_path,
        plugin_path,
        OpaqueFunction(function=prepare_world),
        gazebo,
        spawn_robot,
        spawn_person,
        robot_state_pub,
        follower,
        hospital_follower,
        lidar_view,
    ])
