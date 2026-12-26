import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
TAPE_W, LENGTH, START_X = 0.019, 10.0, -0.6
CAM = dict(x=0.262, y=-0.032, z=0.118, pitch=math.radians(1.16), yaw=math.radians(3.53), hfov=math.radians(58.0))
US = dict(x=0.28, z=0.08, half_fov=math.radians(7.5))
WHEEL_R, WHEELBASE = 0.0419, 0.23
TRACK_REAR, TRACK_FRONT, TYRE_W = 0.22, 0.19, 0.04


def box(name, x, y, z, sx, sy, sz, rgb, collide=True, static=True):
    col = (f"<collision name='c'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>"
           if collide else "")
    return f"""
    <model name='{name}'><static>{str(static).lower()}</static><pose>{x} {y} {z} 0 0 0</pose>
      <link name='l'>{col}
        <visual name='v'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
          <material><ambient>{rgb}</ambient><diffuse>{rgb}</diffuse></material></visual>
      </link></model>"""


def car(y0, yaw=0.0, cam_hz=30, x0=0.0, cam_yaw_err=0.0):
    wheels = ""
    for i, (wx, wy) in enumerate([(0, TRACK_REAR / 2), (0, -TRACK_REAR / 2), (WHEELBASE, TRACK_FRONT / 2), (WHEELBASE, -TRACK_FRONT / 2)]):
        wheels += f"""
        <visual name='wheel{i}'><pose>{wx} {wy} {WHEEL_R} 1.5708 0 0</pose>
          <geometry><cylinder><radius>{WHEEL_R}</radius><length>{TYRE_W}</length></cylinder></geometry>
          <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material></visual>"""
    rays = 7
    return f"""
    <model name='amr'><pose>{x0} {y0} 0 0 0 {yaw:.5f}</pose>
      <link name='base_link'>
        <gravity>false</gravity>
        <inertial><mass>1.5</mass><inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia></inertial>
        <collision name='body'><pose>0.115 0 0.09 0 0 0</pose><geometry><box><size>0.33 0.20 0.08</size></box></geometry></collision>
        <visual name='body'><pose>0.115 0 0.09 0 0 0</pose><geometry><box><size>0.33 0.20 0.08</size></box></geometry>
          <material><ambient>0.2 0.5 0.4 1</ambient><diffuse>0.2 0.5 0.4 1</diffuse></material></visual>{wheels}
        <sensor name='camera' type='camera'>
          <pose>{CAM['x']} {CAM['y']} {CAM['z']} 0 {CAM['pitch']:.5f} {CAM['yaw'] + cam_yaw_err:.5f}</pose>
          <topic>/camera/image_raw</topic><update_rate>{cam_hz}</update_rate><always_on>1</always_on>
          <camera><horizontal_fov>{CAM['hfov']:.5f}</horizontal_fov>
            <image><width>640</width><height>480</height><format>R8G8B8</format></image>
            <clip><near>0.02</near><far>20</far></clip></camera>
        </sensor>
        <sensor name='imu' type='imu'><pose>0.1 0 0.05 0 0 0</pose>
          <topic>/imu/data</topic><update_rate>50</update_rate><always_on>1</always_on></sensor>
        <sensor name='ultrasonic' type='gpu_lidar'><pose>{US['x']} 0 {US['z']} 0 0 0</pose>
          <topic>/sim/ultrasonic_scan</topic><update_rate>15</update_rate><always_on>1</always_on>
          <lidar><scan><horizontal><samples>{rays}</samples><resolution>1</resolution>
            <min_angle>{-US['half_fov']:.4f}</min_angle><max_angle>{US['half_fov']:.4f}</max_angle></horizontal></scan>
            <range><min>0.02</min><max>4.0</max><resolution>0.003</resolution></range></lidar>
        </sensor>
      </link>
      <plugin filename='ignition-gazebo-velocity-control-system' name='ignition::gazebo::systems::VelocityControl'/>
      <plugin filename='ignition-gazebo-odometry-publisher-system' name='ignition::gazebo::systems::OdometryPublisher'>
        <odom_frame>track</odom_frame><robot_base_frame>base_link</robot_base_frame>
        <odom_topic>/sim/ground_truth</odom_topic><odom_publish_frequency>50</odom_publish_frequency>
      </plugin>
    </model>"""


DEFAULT_OBSTACLES = {1: [], 2: [(4.0, 0.2), (8.0, 0.6)]}
BOX = 0.25


def world(task, y0=0.2, yaw=0.0, cam_hz=30, x0=0.0, obstacles=None, cam_yaw_err=0.0):
    obstacles = DEFAULT_OBSTACLES[task] if obstacles is None else obstacles
    tapes = [0.0, 0.4] if task == 1 else [0.0, 0.4, 0.8]
    mid = (START_X + LENGTH) / 2
    parts = [box(f"tape{i}", mid, y, 0.0005, LENGTH - START_X, TAPE_W, 0.001, "0 0 0 1", collide=False)
             for i, y in enumerate(tapes)]
    parts += [box(f"obstacle{i + 1}", ox, oy, 0.15, BOX, BOX, 0.30, "0.6 0.45 0.3 1")
              for i, (ox, oy) in enumerate(obstacles)]
    return f"""<?xml version='1.0'?>
<sdf version='1.8'>
  <world name='task{task}'>
    <physics name='1ms' type='ignored'><max_step_size>0.002</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename='ignition-gazebo-physics-system' name='ignition::gazebo::systems::Physics'/>
    <plugin filename='ignition-gazebo-user-commands-system' name='ignition::gazebo::systems::UserCommands'/>
    <plugin filename='ignition-gazebo-scene-broadcaster-system' name='ignition::gazebo::systems::SceneBroadcaster'/>
    <plugin filename='ignition-gazebo-sensors-system' name='ignition::gazebo::systems::Sensors'><render_engine>ogre2</render_engine></plugin>
    <plugin filename='ignition-gazebo-imu-system' name='ignition::gazebo::systems::Imu'/>
    <scene><ambient>0.8 0.8 0.8 1</ambient><background>0.7 0.7 0.7 1</background><shadows>false</shadows></scene>
    <light type='directional' name='sun'><cast_shadows>false</cast_shadows><pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse><specular>0.1 0.1 0.1 1</specular><direction>-0.3 0.2 -1</direction></light>
    <model name='floor'><static>true</static><link name='l'>
      <collision name='c'><geometry><plane><normal>0 0 1</normal><size>40 10</size></plane></geometry></collision>
      <visual name='v'><geometry><plane><normal>0 0 1</normal><size>40 10</size></plane></geometry>
        <material><ambient>0.75 0.75 0.72 1</ambient><diffuse>0.75 0.75 0.72 1</diffuse></material></visual>
    </link></model>
    {''.join(parts)}
    {car(y0, yaw, cam_hz, x0, cam_yaw_err)}
  </world>
</sdf>
"""


def write(path, task, y0=0.2, yaw=0.0, cam_hz=30, x0=0.0, obstacles=None, cam_yaw_err=0.0):
    with open(path, "w") as f:
        f.write(world(task, y0, yaw, cam_hz, x0, obstacles, cam_yaw_err))
    return path


if __name__ == "__main__":
    for t in (1, 2):
        with open(os.path.join(HERE, f"task{t}.sdf"), "w") as f:
            f.write(world(t))
    print("wrote task1.sdf task2.sdf")
