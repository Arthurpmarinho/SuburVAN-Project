
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import NavSatFix
import math

bag = "/home/khady/ProjetSuburVann/Données/rawlidar_2026-10-30-09-20-45_0"

reader = rosbag2_py.SequentialReader()
reader.open(
    rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"),
    rosbag2_py.ConverterOptions(
        input_serialization_format="cdr",
        output_serialization_format="cdr"
    )
)

count = 0

while reader.has_next() and count < 5:
    topic, data, timestamp = reader.read_next()

    if topic != "/fix":
        continue

    msg = deserialize_message(data, NavSatFix)

    print(f"\n===== MESSAGE GPS {count + 1} =====")
    print("Timestamp rosbag :", timestamp / 1e9)
    print("Latitude :", msg.latitude)
    print("Longitude :", msg.longitude)
    print("Altitude :", msg.altitude)
    print("Statut GPS :", msg.status.status)
    print("Service GPS :", msg.status.service)
    print("Covariance :", msg.position_covariance)
    print("Covariance type :", msg.position_covariance_type)

    count += 1
