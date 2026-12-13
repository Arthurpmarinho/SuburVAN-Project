import rosbag2_py
import numpy as np

from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu

bags = [
    "~/ProjetSuburVann/Données/rawlidar_2026-10-30-09-20-45_0",
    "~/ProjetSuburVann/Données/rawlidar_2026-10-30-09-23-09_1",
    "~/ProjetSuburVann/Données/rawlidar_2026-10-30-09-25-21_2",
    "~/ProjetSuburVann/Recupere/rawlidar_2026-10-30-09-26-59_3",
    "~/ProjetSuburVann/Recupere/rawlidar_2026-10-30-09-28-48_4",
]

import os

for bag in bags:
    bag = os.path.expanduser(bag)

    reader = rosbag2_py.SequentialReader()
    storage = rosbag2_py.StorageOptions(
        uri=bag,
        storage_id="sqlite3"
    )
    converter = rosbag2_py.ConverterOptions("", "")

    reader.open(storage, converter)

    gyro = []
    accel = []
    timestamps = []

    while reader.has_next():
        topic, data, timestamp = reader.read_next()

        if topic != "/livox/imu":
            continue

        msg = deserialize_message(data, Imu)

        gyro.append([
            msg.angular_velocity.x,
            msg.angular_velocity.y,
            msg.angular_velocity.z
        ])

        accel.append([
            msg.linear_acceleration.x,
            msg.linear_acceleration.y,
            msg.linear_acceleration.z
        ])

        timestamps.append(timestamp / 1e9)

    gyro = np.array(gyro)
    accel = np.array(accel)
    timestamps = np.array(timestamps)

    print("\n===================================")
    print("BAG :", os.path.basename(bag))
    print("Nombre de mesures :", len(gyro))

    if len(gyro) == 0:
        print("Aucune mesure IMU")
        continue

    dt = np.diff(timestamps)

    print("Fréquence moyenne :", 1 / np.mean(dt), "Hz")

    print("\nGyroscope (rad/s)")
    print("Moyenne :", np.mean(gyro, axis=0))
    print("Écart-type :", np.std(gyro, axis=0))
    print("Minimum :", np.min(gyro, axis=0))
    print("Maximum :", np.max(gyro, axis=0))

    print("\nAccéléromètre (m/s²)")
    print("Moyenne :", np.mean(accel, axis=0))
    print("Écart-type :", np.std(accel, axis=0))
    print("Minimum :", np.min(accel, axis=0))
    print("Maximum :", np.max(accel, axis=0))
