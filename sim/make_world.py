W, L, H, X0 = 0.86, 6.0, 1.92, 1.25      # the UAV starts at the origin
walls = [(X0+L/2, s*(W/2+.05), L, .1) for s in (1, -1)]
for s in (1, -1):
    walls += [(X0+x, s*(W/2-.015), .035, .03) for x in (0.02, 2, 4, 5.98)]
    for cx, face in ((X0-1.25, X0-.05), (X0+L+1.25, X0+L+.05)):
        walls += [(cx, s*1.3, 2.7, .1), (face, s*(W/2+.41), .1, .82)]
walls += [(X0-2.55, 0, .1, 2.7), (X0+L+2.55, 0, .1, 2.7)]

def wall(i, x, y, sx, sy):
    g = f'<geometry><box><size>{sx} {sy} {H}</size></box></geometry>'
    return (f'<link name="w{i}"><pose>{x} {y} {H/2} 0 0 0</pose>'
            f'<collision name="c">{g}</collision><visual name="v">{g}</visual></link>')

def inertial(m, x, y, z):
    return (f'<inertial><mass>{m}</mass><inertia><ixx>{x}</ixx><iyy>{y}</iyy>'
            f'<izz>{z}</izz></inertia></inertial>')

def plug(lib, name, body=''):
    return f'<plugin filename="gz-sim-{lib}-system" name="gz::sim::systems::{name}">{body}</plugin>'

KF, KM = 8.54858e-06, 0.016
rotors = [(.13, -.22, 1), (-.13, .2, 1), (.13, .22, -1), (-.13, -.2, -1)]
links = motors = conf = ''
for i, (x, y, d) in enumerate(rotors):
    links += f'''<link name="rotor_{i}"><pose>{x} {y} 0.03 0 0 0</pose>
      {inertial(.005, 1e-5, 1e-5, 2e-5)}<visual name="v"><geometry><cylinder>
      <radius>.11</radius><length>.005</length></cylinder></geometry></visual></link>
      <joint name="rotor_{i}_joint" type="revolute"><parent>base_link</parent>
      <child>rotor_{i}</child><axis><xyz>0 0 1</xyz>
      <limit><lower>-1e16</lower><upper>1e16</upper></limit></axis></joint>'''
    motors += plug('multicopter-motor-model', 'MulticopterMotorModel', f'''
      <robotNamespace>uav</robotNamespace><jointName>rotor_{i}_joint</jointName>
      <linkName>rotor_{i}</linkName><turningDirection>{"ccw" if d > 0 else "cw"}</turningDirection>
      <timeConstantUp>.0125</timeConstantUp><timeConstantDown>.025</timeConstantDown>
      <maxRotVelocity>800</maxRotVelocity><motorConstant>{KF}</motorConstant>
      <momentConstant>{KM}</momentConstant><commandSubTopic>command/motor_speed</commandSubTopic>
      <actuator_number>{i}</actuator_number><rotorDragCoefficient>8.06e-05</rotorDragCoefficient>
      <rollingMomentCoefficient>1e-06</rollingMomentCoefficient>
      <motorSpeedPubTopic>motor_speed/{i}</motorSpeedPubTopic>
      <rotorVelocitySlowdownSim>10</rotorVelocitySlowdownSim><motorType>velocity</motorType>''')
    conf += f'''<rotor><jointName>rotor_{i}_joint</jointName><forceConstant>{KF}</forceConstant>
      <momentConstant>{KM}</momentConstant><direction>{d}</direction></rotor>'''
control = plug('multicopter-control', 'MulticopterVelocityControl', f'''
  <robotNamespace>uav</robotNamespace><commandSubTopic>cmd_vel</commandSubTopic>
  <enableSubTopic>enable</enableSubTopic><comLinkName>base_link</comLinkName>
  <velocityGain>2.7 2.7 2.7</velocityGain><attitudeGain>2 3 0.15</attitudeGain>
  <angularRateGain>0.4 0.52 0.18</angularRateGain>
  <maximumLinearAcceleration>2 2 2</maximumLinearAcceleration>
  <rotorConfiguration>{conf}</rotorConfiguration>''')
truth = plug('odometry-publisher', 'OdometryPublisher', '''<dimensions>3</dimensions>
  <odom_topic>ground_truth</odom_topic><odom_publish_frequency>100</odom_publish_frequency>
  <odom_frame>world</odom_frame><robot_base_frame>base_link</robot_base_frame>''')

def imu_axes(tag, sd, bias):
    return f'<{tag}>' + ''.join(f'<{a}><noise type="gaussian"><mean>0</mean><stddev>{sd}</stddev>'
        f'<bias_mean>{bias}</bias_mean></noise></{a}>' for a in 'xyz') + f'</{tag}>'

def lidar(name, pose, hz, n, half, lo, hi):
    return f'''<sensor name="{name}" type="gpu_lidar"><pose>{pose}</pose><topic>{name}</topic>
      <gz_frame_id>{name}_link</gz_frame_id><update_rate>{hz}</update_rate>
      <always_on>1</always_on><lidar><scan><horizontal><samples>{n}</samples>
      <resolution>1</resolution><min_angle>{-half}</min_angle><max_angle>{half}</max_angle>
      </horizontal></scan><range><min>{lo}</min><max>{hi}</max></range>
      <noise><type>gaussian</type><mean>0</mean><stddev>0.01</stddev></noise></lidar></sensor>'''

sensors = f'''<sensor name="imu" type="imu"><topic>imu</topic><update_rate>250</update_rate>
  <always_on>1</always_on><imu>{imu_axes("angular_velocity", .003, .002)}
  {imu_axes("linear_acceleration", .05, .03)}</imu></sensor>
  {lidar("scan", "0 0 .1 0 0 0", 10, 500, 3.1353, .05, 12)}
  {lidar("ultrasonic", "0 0 -.06 0 1.5708 0", 20, 5, .05, .05, 4)}'''

open('tunnel.sdf', 'w').write(f'''<?xml version="1.0"?><sdf version="1.9"><world name="tunnel">
<physics name="p" type="ignored"><max_step_size>0.004</max_step_size>
<real_time_factor>1</real_time_factor></physics>
{plug("physics", "Physics")}{plug("scene-broadcaster", "SceneBroadcaster")}
{plug("user-commands", "UserCommands")}{plug("imu", "Imu")}
{plug("sensors", "Sensors", "<render_engine>ogre2</render_engine>")}
<light type="directional" name="sun"><pose>0 0 10 0 0 0</pose><direction>-.3 .1 -1</direction></light>
<model name="ground"><static>true</static><link name="l"><collision name="c"><geometry><plane>
<normal>0 0 1</normal><size>40 40</size></plane></geometry></collision><visual name="v"><geometry>
<plane><normal>0 0 1</normal><size>40 40</size></plane></geometry></visual></link></model>
<model name="walls"><static>true</static>{"".join(wall(i, *w) for i, w in enumerate(walls))}</model>
<model name="uav"><pose>0 0 .2 0 0 0</pose><link name="base_link">{inertial(1.35, .035, .07, .098)}
<collision name="legs"><pose>0 0 -.1 0 0 0</pose><geometry><box><size>.2 .2 .2</size></box></geometry>
</collision><visual name="v"><geometry><box><size>.2 .2 .06</size></box></geometry></visual>
{sensors}</link>{links}{motors}{control}{truth}</model></world></sdf>''')

bridges = [('clock', 'rosgraph_msgs/msg/Clock', 'Clock', 'GZ_TO_ROS'),
           ('imu', 'sensor_msgs/msg/Imu', 'IMU', 'GZ_TO_ROS'),
           ('scan', 'sensor_msgs/msg/LaserScan', 'LaserScan', 'GZ_TO_ROS'),
           ('ultrasonic', 'sensor_msgs/msg/LaserScan', 'LaserScan', 'GZ_TO_ROS'),
           ('ground_truth', 'nav_msgs/msg/Odometry', 'Odometry', 'GZ_TO_ROS'),
           ('uav/cmd_vel', 'geometry_msgs/msg/Twist', 'Twist', 'ROS_TO_GZ')]
open('bridge.yaml', 'w').write(''.join(
    f'- topic_name: "/{t}"\n  ros_type_name: "{r}"\n  gz_type_name: "gz.msgs.{g}"\n  direction: {d}\n'
    for t, r, g, d in bridges))
