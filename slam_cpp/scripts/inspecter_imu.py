
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu

bag = "/home/khady/ProjetSuburVann/Données/rawlidar_2026-10-30-09-20-45_0"

reader = rosbag2_py.SequentialReader()
reader.open(
    rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"),
    rosbag2_py.ConverterOptions("cdr", "cdr")
)

count = 0

while reader.has_next() and count < 5:
    topic, data, timestamp = reader.read_next()

    if topic != "/livox/imu":
        continue

    msg = deserialize_message(data, Imu)

    print(f"\n===== IMU {count + 1} =====")
    print("Timestamp :", timestamp / 1e9)
    print("Angular velocity :", msg.angular_velocity)
    print("Linear acceleration :", msg.linear_acceleration)
    print("Orientation :", msg.orientation)
    print("Orientation covariance :", msg.orientation_covariance[0])

    count += 1
