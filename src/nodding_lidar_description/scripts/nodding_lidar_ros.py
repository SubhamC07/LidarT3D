"""Generate ROS 2 description/launch/config from nodding_lidar_cad dimensions."""
from pathlib import Path
from math import pi
from shutil import copyfile
import sys
import nodding_lidar_cad as c


def vec(v, scale=1.0):
    return ' '.join(f'{scale*x:.12g}' for x in v)


def origin(xyz=(0,0,0), pitch=0):
    return f'<origin xyz="{vec(xyz,0.001)}" rpy="0 {pitch:.12g} 0"/>'


def mesh(name, xyz=(0,0,0), rgba='0.38 0.53 0.68 1',
         filename=None, scale='0.001 0.001 0.001'):
    filename = filename or f'{name}.stl'
    return (f'<visual>{origin(xyz)}<geometry><mesh '
            f'filename="$(arg mesh_uri)/{filename}" scale="{scale}"/>'
            f'</geometry><material name="{name}"><color rgba="{rgba}"/></material></visual>')


def collision(dims, xyz=(0,0,0)):
    return f'<collision>{origin(xyz)}<geometry><box size="{vec(dims,0.001)}"/></geometry></collision>'


def cyl_collision(radius, length, xyz=(0,0,0)):
    # Rotate the cylinder from local Z onto the horizontal Y axle.
    return (f'<collision><origin xyz="{vec(xyz,0.001)}" rpy="{-pi/2:.12g} 0 0"/>'
            f'<geometry><cylinder radius="{radius/1000:.12g}" length="{length/1000:.12g}"/>'
            '</geometry></collision>')


def link(name, visual, col, mass, com, inertia_box_mm):
    x,y,z = (d/1000 for d in inertia_box_mm)
    ixx,iyy,izz = (mass*a/12 for a in (y*y+z*z,x*x+z*z,x*x+y*y))
    return (f'<link name="{name}">\n  {visual}\n  {col}\n'
            f'  <inertial>{origin(com)}<mass value="{mass}"/>'
            f'<inertia ixx="{ixx:.10g}" iyy="{iyy:.10g}" izz="{izz:.10g}" ixy="0" ixz="0" iyz="0"/>'
            '</inertial>\n</link>')


def joint(name, kind, parent, child, xyz=(0,0,0), pitch=0, axis=None, lim=None):
    s = (f'<joint name="{name}" type="{kind}">\n  <parent link="{parent}"/>'
         f'<child link="{child}"/>{origin(xyz,pitch)}')
    if axis is not None:
        s += f'<axis xyz="{vec(axis)}"/>'
    if lim is not None:
        low,up,eff,spd = lim
        s += f'<limit lower="{low:.12g}" upper="{up:.12g}" effort="{eff}" velocity="{spd}"/>'
    return s+'\n</joint>'


def description():
    base_dims = (c.base_x1-c.base_x0,c.base_y1-c.base_y0,c.floor_z)
    base_com = ((c.base_x0+c.base_x1)/2,(c.base_y0+c.base_y1)/2,c.floor_z/2)
    motor_com = (c.motor_x,c.motor_face_y+c.motor_l/2,c.motor_z)
    base_meshes = mesh('base_plate')+mesh('stepper_motor',c.motor_axis,'0.19 0.20 0.22 1')
    base_col = collision(base_dims,base_com)+collision((c.motor_w,c.motor_l,c.motor_w),motor_com)
    for y in c.bearing_y:
        base_meshes += mesh('bearing_block',(0,y,c.pinion_z))+mesh('bearing_608_reference',(0,y,c.pinion_z),'0.70 0.72 0.74 1')
        h = c.pinion_z+c.BOD/2+6-c.floor_z
        base_col += collision((c.post_w,c.BW,h),(0,y,c.floor_z+h/2))
    base_col += collision((2*c.slide_half,24,c.rack_bottom_z-c.floor_z),
                          (0,0,(c.rack_bottom_z+c.floor_z)/2))
    radius = c.r_crank+5.5
    lidar_dims = (c.lidar_l,c.lidar_w,c.lidar_h)
    lidar_com = ((2*c.lidar_head_r-c.lidar_l)/2,c.lidar_y,c.lidar_h/2-c.scan_h)
    boxr = (2*c.Rtip,c.face_w,2*c.Rtip)
    rack_dims = (2*(max(8,int((c.r_crank+28)/c.pitch)+1)*c.pitch),2*c.slide_half_width,11)
    rack_com = (-8,0,-6.5)
    out = ['<?xml version="1.0"?>', '<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="nodding_lidar">',
           '<xacro:arg name="mesh_uri" default="package://nodding_lidar_description/meshes"/>',
           '<!-- Generated from the CadQuery dimensions. SI everywhere except STL vertices. -->',
           link('base_link',base_meshes,base_col,0.75,(base_com[0],4,29),(base_dims[0],base_dims[1],68)),
           link('crank_link',mesh('crank_disc',rgba='0.82 0.43 0.17 1')+
                mesh('motor_shaft',(0,c.motor_face_y-c.crank_y,0),'0.70 0.72 0.74 1'),
                cyl_collision(radius,c.crank_w),0.020,(0,0,0),(2*radius,c.crank_w,2*radius)),
           link('rod_link',mesh('connecting_rod',rgba='0.88 0.65 0.20 1'),
                collision((c.L_rod+10,c.rod_w,9),(c.L_rod/2,0,0)),0.012,(c.L_rod/2,0,0),(c.L_rod+10,c.rod_w,9)),
           '<link name="rod_rack_pin_link">'
           '<visual><origin xyz="0 0 0" rpy="1.57079632679 0 0"/>'
           '<geometry><cylinder radius="0.002" length="0.024"/></geometry>'
           '<material name="rod_rack_pin"><color rgba="0.72 0.74 0.76 1"/>'
           '</material></visual><inertial><mass value="0.001"/>'
           '<inertia ixx="1e-8" iyy="1e-8" izz="1e-8" ixy="0" ixz="0" iyz="0"/>'
           '</inertial></link>',
           link('rack_link',mesh('rack',rgba='0.60 0.69 0.25 1'),collision(rack_dims,rack_com),
                0.04,rack_com,rack_dims),
           link('pinion_link',mesh('pinion_gear',rgba='0.84 0.49 0.18 1')+mesh('axle',rgba='0.70 0.72 0.74 1'),
                cyl_collision(c.Rtip,c.face_w)+cyl_collision(c.BID/2,c.shaft_y1-c.shaft_y0,
                (0,(c.shaft_y0+c.shaft_y1)/2,0)),0.062,(0,-9,0),boxr),
           link('lidar_mount_link',mesh('lidar_bracket')+
                mesh('rplidar_a1',(0,c.lidar_y,0),'0.19 0.20 0.23 1',
                     filename='rplidar_a1.STL',scale='1 1 1'),
                collision(lidar_dims,lidar_com)+collision((c.lidar_l+12,c.lidar_w+12,5),
                (lidar_com[0],c.lidar_y,-c.scan_h-10.5)),0.215,(lidar_com[0],c.lidar_y-7,lidar_com[2]-7),
                (c.lidar_l+12,c.lidar_w+12,c.lidar_h+13)),
           '<!-- lidar_mount_link combines the ~0.170 kg sensor and ~0.045 kg carrier. -->',
           '<link name="laser"/> <!-- Massless TF frame; +X is scan zero, +Z is scan normal. -->',
           joint('pinion_joint','revolute','base_link','pinion_link',c.pinion_xyz,axis=c.Y,
                 lim=(-c.theta_max,c.theta_max,2,2)),
           joint('lidar_mount_joint','fixed','pinion_link','lidar_mount_link'),
           joint('laser_joint','fixed','lidar_mount_link','laser',(0,c.lidar_y,0)),
           joint('crank_joint','continuous','base_link','crank_link',c.crank_xyz,c.q_zero,c.Y),
           joint('rack_joint','prismatic','base_link','rack_link',c.rack_xyz,axis=c.X,
                 lim=(-c.r_crank/1000,c.r_crank/1000,60,0.10)),
           '<!-- URDF is a tree: the rod hangs from the crank; its other pivot is not a URDF joint.\n'
           '     The single-crank kinematic publisher enforces rod closure and\n'
           '     q_pinion = -q_rack/R_pitch; URDF alone does not couple these joints. -->',
           joint('rod_visual_joint','continuous','crank_link','rod_link',(c.r_crank,c.rod_y-c.crank_y,0),
                 c.rod_zero-c.q_zero,c.Y),
           joint('rod_rack_pin_fixed_joint','fixed','rod_link','rod_rack_pin_link',
                 (c.L_rod,-5.55,0)),
           '<gazebo><plugin filename="nodding_lidar_linkage_system" '
           'name="nodding_lidar::LinkageSystem"/></gazebo>', '</robot>']
    return '\n'.join(out)+'\n'


LAUNCH = '''from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def setup(context):
    pkg = 'nodding_lidar_description'
    share = Path(get_package_share_directory(pkg))
    mode = LaunchConfiguration('mode').perform(context)
    freq = float(LaunchConfiguration('frequency_hz').perform(context))
    direction = int(LaunchConfiguration('direction').perform(context))
    model = xacro.process_file(str(share/'urdf'/'nodding_lidar.urdf.xacro')).toxml()
    actions = [Node(package='robot_state_publisher', executable='robot_state_publisher',
                    output='screen', parameters=[{'robot_description': model,
                                                  'publish_frequency': 100.0}])]
    if mode in ('gui', 'demo'):
        params = @DIMENSIONS@
        params['frequency_hz'] = freq
        params['direction'] = direction
        params['input_mode'] = 'command' if mode == 'gui' else 'continuous'
        actions.append(Node(package=pkg, executable='nodding_lidar_demo.py',
                            output='screen', parameters=[params]))
        if mode == 'gui':
            actions.append(Node(package=pkg, executable='nodding_lidar_crank_gui.py', output='screen'))
    if LaunchConfiguration('rviz').perform(context) == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', output='screen',
                            arguments=['-d', str(share/'config'/'nodding_lidar.rviz')]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='demo', choices=['gui', 'demo', 'hardware']),
        DeclareLaunchArgument('frequency_hz', default_value='0.03', description='Crank revolutions per second'),
        DeclareLaunchArgument('direction', default_value='1', choices=['1', '-1']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=setup),
    ])
'''

RVIZ = '''Panels:
  - Class: rviz_common/Displays
    Name: Displays
Visualization Manager:
  Class: ""
  Displays:
    - Class: rviz_default_plugins/RobotModel
      Name: Nodding lidar
      Enabled: true
      Visual Enabled: true
      Collision Enabled: false
      Description Source: Topic
      Description Topic:
        Value: /robot_description
        Durability Policy: Transient Local
        Reliability Policy: Reliable
        History Policy: Keep Last
        Depth: 5
    - Class: rviz_default_plugins/TF
      Name: TF
      Enabled: false
      Frame Timeout: 15
      Show Arrows: false
      Show Axes: true
      Show Names: true
      Marker Scale: 0.25
  Enabled: true
  Global Options:
    Fixed Frame: base_link
    Background Color: 36; 38; 45
    Frame Rate: 30
  Tools:
    - Class: rviz_default_plugins/Interact
  Views:
    Current:
      Class: rviz_default_plugins/Orbit
      Distance: 0.58
      Focal Point: {X: -0.035, Y: 0.015, Z: 0.065}
      Pitch: 0.45
      Yaw: 0.9
'''

CMAKE = '''cmake_minimum_required(VERSION 3.8)
project(nodding_lidar_description)
find_package(ament_cmake REQUIRED)
install(DIRECTORY meshes urdf launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/nodding_lidar_demo.py scripts/nodding_lidar_crank_gui.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/nodding_lidar_kinematics.py DESTINATION lib/${PROJECT_NAME})
ament_package()
'''

PACKAGE = '''<?xml version="1.0"?>
<package format="3">
  <name>nodding_lidar_description</name>
  <version>0.1.0</version>
  <description>Crank-rack nodding lidar prototype description.</description>
  <maintainer email="maintainer@example.com">Local maintainer</maintainer>
  <license>MIT</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <exec_depend>ament_index_python</exec_depend>
  <exec_depend>launch</exec_depend>
  <exec_depend>launch_ros</exec_depend>
  <exec_depend>rclpy</exec_depend>
  <exec_depend>sensor_msgs</exec_depend>
  <exec_depend>std_msgs</exec_depend>
  <exec_depend>python3-tk</exec_depend>
  <exec_depend>robot_state_publisher</exec_depend>
  <exec_depend>rviz2</exec_depend>
  <exec_depend>xacro</exec_depend>
  <export><build_type>ament_cmake</build_type></export>
</package>
'''


def write_ros_package(root):
    root = Path(root)
    params = dict(crank_radius_m=c.r_crank/1000,rod_length_m=c.L_rod/1000,
                  pitch_radius_m=c.R_pitch/1000,slider_side=1)
    files = {'urdf/nodding_lidar.urdf.xacro': description(),
             'launch/view.launch.py': LAUNCH.replace('@DIMENSIONS@',repr(params)),
             'config/nodding_lidar.rviz': RVIZ, 'CMakeLists.txt': CMAKE, 'package.xml': PACKAGE}
    for key,text in files.items():
        path = root/key
        path.parent.mkdir(parents=True,exist_ok=True)
        path.write_text(text,encoding='utf-8')
    scripts = root/'scripts'
    scripts.mkdir(exist_ok=True)
    for name in ('nodding_lidar_demo.py','nodding_lidar_crank_gui.py','nodding_lidar_kinematics.py'):
        copyfile(Path(__file__).with_name(name),scripts/name)


if __name__ == '__main__':
    write_ros_package(sys.argv[1] if len(sys.argv)>1 else 'nodding_lidar_description')
