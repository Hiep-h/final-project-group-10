"""Giao hàng với TurtleBot 4 trong Gazebo Classic: Gazebo + RViz + Nav2 + Mission Manager
+ web, trên một map trong maps/sim.

    bash chay_robot.sh sim nha                       # gọi file này với map và file trạm
    bash chay_robot.sh sim nha gazebo_gui:=false     # máy yếu: chỉ xem RViz và web

Thứ tự: dựng world từ map -> Gazebo + robot trên dock -> chờ /odom và /scan có số ->
Nav2, Mission Manager, web (demo.launch.py) -> báo vị trí đầu cho AMCL.
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent,
                            IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler,
                            SetEnvironmentVariable, SetLaunchConfiguration)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _launch(package, name, args):
    path = os.path.join(get_package_share_directory(package), 'launch', name)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                    launch_arguments=[(k, str(v)) for k, v in args.items()])


def _setup(context):
    from robot_bringup import map_to_world, nav_params, sim_scenario
    from tb4_sim_classic import house, nav_files, robot, world

    def get(name):
        return os.path.expanduser(context.launch_configurations[name])

    def on(name):
        return get(name).lower() == 'true'

    map_yaml, stations = get('map'), get('stations_file')
    for path in (map_yaml, stations):
        if not os.path.isfile(path):
            raise RuntimeError(f'Không thấy file {path}')
    spawn = map_to_world.dock_spawn(stations)
    if spawn is None:
        raise RuntimeError(f'{stations} chưa có trạm S (chỗ dock)')
    x, y, yaw = spawn
    block = get('block').lower()
    if block not in ('false', 'true', 'stay', 'dock'):
        raise RuntimeError(f'block phải là false, true, stay hoặc dock, không phải {block}')
    choice = get('people')
    people = {'auto': None, 'none': []}.get(choice.lower(), 0)
    if people == 0:
        people = sim_scenario.load(choice)
    boxes = [] if get('boxes').lower() == 'none' else world.load_boxes(get('boxes'))
    world_file = os.path.join(get('world_dir'), Path(map_yaml).stem + '_classic.world')
    world_file, people_file, walls = world.build(
        map_yaml, stations, world_file, people, boxes,
        [],
        house.beside(map_yaml) if on('house') else None, on('customers'), float(get('speed')),
        block != 'false')
    # AMCL and Nav2 get their own copies of the map and of the parameters (why: nav_files.py)
    nav_map = os.path.join(get('world_dir'), Path(map_yaml).stem + '_nav.yaml')
    nav_files.hollow_map(map_yaml, nav_map)
    amcl = os.path.join(get('world_dir'), 'amcl_sim.yaml')
    nav_params.write_amcl(nav_params.tb4_localization_yaml(), amcl)
    nav_files.sim_amcl(amcl, amcl)
    nav2 = nav_files.graded_layers(nav_params.tb4_nav2_yaml(),
                                   os.path.join(get('world_dir'), 'nav2_sim.yaml'))
    nav_files.turn_first(nav2, nav2)
    nav_stations = nav_files.stations_facing_dock(
        stations, os.path.join(get('world_dir'), Path(stations).stem + '_nav.yaml'))
    print(f'[sim_classic] {world_file}: {walls} khối tường, {len(boxes)} thùng lạ; '
          f'robot trên dock tại ({x:.2f}, {y:.2f})')

    tb4 = get_package_share_directory('turtlebot4_description')
    create = get_package_share_directory('irobot_create_description')
    urdf = robot.classic_urdf(
        robot.run_xacro(os.path.join(tb4, 'urdf', 'standard', 'turtlebot4.urdf.xacro')),
        scan_rate=float(get('scan_rate')))
    dx, dy, dyaw = world.dock_pose(x, y, yaw)
    sim_time = {'use_sim_time': True}
    models = os.pathsep.join(filter(None, [
        str(Path(tb4).parent), str(Path(create).parent), os.environ.get('GAZEBO_MODEL_PATH')]))

    def spawn_entity(name, topic, px, py, pyaw):
        return Node(package='gazebo_ros', executable='spawn_entity.py', name=f'spawn_{name}',
                    output='screen',
                    arguments=['-entity', name, '-topic', topic, '-x', f'{px:.4f}',
                               '-y', f'{py:.4f}', '-z', '0.0', '-Y', f'{pyaw:.4f}',
                               '-timeout', '120'])

    # the robot is spawned once the dock stands there, as it starts out docked
    dock = spawn_entity('standard_dock', 'standard_dock_description', dx, dy, dyaw)
    # the Create 3 plugins (bumper, dock status) look the robot up as "create3"
    tb4_robot = spawn_entity('create3', 'robot_description', x, y, yaw)

    simulator = [
        # ~/.bashrc of a laptop set up for the real robot often exports one
        SetEnvironmentVariable('ROBOT_NAMESPACE', ''),
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', models),
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),     # no model downloads
        _launch('irobot_create_gazebo_bringup', 'gazebo.launch.py',
                {'world_path': world_file, 'use_gazebo_gui': get('gazebo_gui').lower()}),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             output='screen', parameters=[sim_time, {
                 'robot_description': ParameterValue(urdf, value_type=str)}]),
        Node(package='joint_state_publisher', executable='joint_state_publisher',
             output='log', parameters=[sim_time]),
        _launch('irobot_create_common_bringup', 'dock_description.launch.py',
                {'gazebo': 'classic'}),
        dock,
        RegisterEventHandler(OnProcessExit(target_action=dock, on_exit=[tb4_robot])),
        _launch('irobot_create_common_bringup', 'create3_nodes.launch.py',
                {'gazebo': 'classic'}),
        Node(package='tb4_sim_classic', executable='sim_actors', output='screen',
             parameters=[sim_time, {
                 'people': people_file, 'stations_file': stations,
                 'customers': world.customers_file(world_file), 'rate_hz': 25.0,
                 'block': ParameterValue(block, value_type=str)}]),
    ]
    if on('rviz'):
        simulator.append(Node(
            package='rviz2', executable='rviz2', output='log', parameters=[sim_time],
            arguments=['-d', os.path.join(get_package_share_directory('tb4_sim_classic'),
                                          'rviz', 'sim.rviz')]))

    proxemics = on('proxemics')
    application = [
        # demo.launch.py has no argument for these, navigation.launch.py below it does
        SetLaunchConfiguration('localization_params', amcl),
        SetLaunchConfiguration('nav2_params', nav2),
        _launch('mission_manager', 'demo.launch.py', {
            # '' and not 'none': navigation.launch.py passes 'none' on to TurtleBot 4's
            # launch files, which then put Nav2 under /none
            'map': nav_map, 'stations_file': nav_stations, 'robot_ns': '',
            'use_sim_time': 'true', 'proxemics': str(proxemics).lower(), 'person': 'false',
            'localize_on_dock': 'false', 'gesture': 'false', 'perception': get('voice').lower(),
            'tts': get('tts').lower(), 'verify': get('verify').lower(), 'rviz': 'false',
            # not 'false': launch turns it into a bool and tts_node/asr_node want a string
            'robot_audio': 'laptop', 'auto_confirm_s': get('auto_confirm_s'),
            'max_speed': get('max_speed'), 'open_browser': get('open_browser').lower()}),
        Node(package='tb4_sim_classic', executable='set_start_pose', output='screen',
             parameters=[sim_time, {'x': x, 'y': y, 'yaw': yaw}]),
    ]
    wait = Node(package='tb4_sim_classic', executable='wait_ready', output='screen')

    def when_ready(event, _):
        if event.returncode == 0:
            return application
        return [EmitEvent(event=Shutdown(reason='robot trong Gazebo không sẵn sàng'))]

    return simulator + [wait, RegisterEventHandler(
        OnProcessExit(target_action=wait, on_exit=when_ready))]


def generate_launch_description():
    share = get_package_share_directory('tb4_sim_classic')
    home = os.path.expanduser('~')

    def arg(name, default, description):
        return DeclareLaunchArgument(name, default_value=default, description=description)

    return LaunchDescription([
        arg('map', None, 'Map 2D; world 3D dựng từ map này'),
        arg('stations_file', None,
            'File trạm của map (cần trạm S)'),
        arg('people', 'auto', 'auto: tự đặt theo trạm; none; hoặc file kịch bản .yaml'),
        arg('customers', 'true', 'Người gửi, người nhận đứng cạnh các trạm'),
        arg('block', 'false', 'true: người đi ngang đứng đợi, robot chở hàng tới thì bước ra '
                              'chắn đường, robot xin đường 2 lần mới tránh; '
                              'stay: đứng mãi, robot phải tự đi vòng; '
                              'dock: như stay nhưng chắn lúc robot về dock'),
        arg('boxes', os.path.join(share, 'config', 'thung_la.yaml'),
            'Thùng không có trong map; none = không đặt'),
        arg('gazebo_gui', 'true', 'false: không mở cửa sổ Gazebo, nhẹ hơn'),
        arg('house', 'true', 'Hiện nhà 3D có đồ đạc nếu map có file <map>_3d.yaml; '
                             'false: tường khối xám, nhẹ hơn'),
        arg('speed', '1.0', 'Tốc độ mô phỏng; 0.75 = chậm hơn, cho máy yếu'),
        arg('rviz', 'true', 'Mở RViz'),
        arg('open_browser', 'true', 'Tự mở web http://localhost:8080'),
        arg('voice', 'false', 'true: nghe lệnh bằng micro laptop'),
        arg('tts', 'true', 'Robot nói qua loa laptop'),
        arg('verify', 'false', 'true: người nhận phải nhập mã PIN'),
        arg('auto_confirm_s', '0.0', '> 0: tự xác nhận ở trạm sau ngần ấy giây'),
        arg('proxemics', 'true', 'false: chỉ dừng khi gặp người, không đi vòng'),
        arg('max_speed', '0.26', 'Tốc độ tối đa (m/s)'),
        arg('scan_rate', '10.0', 'Tần số lidar (Hz)'),
        arg('world_dir', os.path.join(home, '.ros', 'tb4_sim'), 'Nơi ghi world dựng ra'),
        OpaqueFunction(function=_setup),
    ])
