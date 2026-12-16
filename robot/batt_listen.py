import rclpy, time, sys
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState
rclpy.init(); n=rclpy.create_node('batt_listen_'+sys.argv[1]); got=[]
n.create_subscription(BatteryState,'/battery_state',lambda m: got.append(m.percentage),qos_profile_sensor_data)
t=time.time()
while time.time()-t<15: rclpy.spin_once(n,timeout_sec=0.2)
print(f'{sys.argv[1]}: {len(got)} battery messages', f'(last {got[-1]*100:.0f}%)' if got else '')
