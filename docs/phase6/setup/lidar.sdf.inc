    <link name="laser_link">
      <pose>0 0 0.25 0 0 0</pose>  <!-- Mounted on top of the drone -->
      <inertial>
        <mass>0.01</mass>
        <inertia>
          <ixx>0.000001</ixx><iyy>0.000001</iyy><izz>0.000001</izz>
        </inertia>
      </inertial>
      <visual name="lidar_visual">
        <geometry>
          <cylinder>
            <radius>0.02</radius>
            <length>0.03</length>
          </cylinder>
        </geometry>
        <material>
          <ambient>1 0 0 1</ambient>
          <diffuse>1 0 0 1</diffuse>
        </material>
      </visual>
      <sensor name="rplidar" type="ray">
        <always_on>true</always_on>
        <visualize>true</visualize>
        <!-- 20 Hz, NOT 10: mission_avoidance_node's control loop is pinned to
             this rate (control_rate_hz in mission_params.yaml) so it acts on
             every fresh scan and never twice on the same one, and its
             threat_persist_ticks filter is counted in SCANS. Doubling the rate
             therefore halves the time to confirm a dynamic obstacle,
             200 ms -> 100 ms, with no loss of noise rejection: two ticks are
             still two independent scans. Keep the two numbers in step. -->
        <update_rate>20</update_rate>
        <ray>
          <scan>
            <horizontal>
              <samples>360</samples>
              <resolution>1</resolution>
              <min_angle>-3.14159</min_angle>
              <max_angle>3.14159</max_angle>
            </horizontal>
          </scan>
          <range>
            <min>0.30</min>
            <max>30.0</max>
            <resolution>0.01</resolution>
          </range>
          <noise>
            <type>gaussian</type>
            <mean>0.0</mean>
            <stddev>0.01</stddev>
          </noise>
        </ray>
        <plugin name="lidar_ros" filename="libgazebo_ros_ray_sensor.so">
          <ros>
            <namespace>/</namespace>
            <remapping>~/out:=/scan</remapping>
          </ros>
          <output_type>sensor_msgs/LaserScan</output_type>
          <frame_name>laser_link</frame_name>
        </plugin>
      </sensor>
    </link>
    <joint name="lidar_joint" type="fixed">
      <parent>iris::base_link</parent>
      <child>laser_link</child>
    </joint>
