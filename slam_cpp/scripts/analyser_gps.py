
import rosbag2_py
import math
import numpy as np

from rclpy.serialization import deserialize_message
from sensor_msgs.msg import NavSatFix

bags = [
    "/home/khady/ProjetSuburVann/Données/rawlidar_2026-10-30-09-20-45_0",
    "/home/khady/ProjetSuburVann/Données/rawlidar_2026-10-30-09-23-09_1",
    "/home/khady/ProjetSuburVann/Données/rawlidar_2026-10-30-09-25-21_2",
    "/home/khady/ProjetSuburVann/Recupere/rawlidar_2026-10-30-09-26-59_3",
    "/home/khady/ProjetSuburVann/Recupere/rawlidar_2026-10-30-09-28-48_4",
]

def distance_gps(a, b):
    R = 6371000.0
    lat1, lon1 = math.radians(a[0]), math.radians(a[1])
    lat2, lon2 = math.radians(b[0]), math.radians(b[1])

    dlat = lat2 - lat1
    dlon = lon2 - lon1

    h = math.sin(dlat/2)**2 + math.cos(lat1)*math.cos(lat2)*math.sin(dlon/2)**2
    return 2 * R * math.asin(math.sqrt(h))

for i, bag in enumerate(bags):
    print(f"\n===== SEGMENT {i} =====", flush=True)

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"),
        rosbag2_py.ConverterOptions(
            input_serialization_format="cdr",
            output_serialization_format="cdr"
        )
    )

    fixes = []

    while reader.has_next():
        topic, data, timestamp = reader.read_next()

        if topic != "/fix":
            continue

        msg = deserialize_message(data, NavSatFix)

        if (msg.status.status < 0
            or not math.isfinite(msg.latitude)
            or not math.isfinite(msg.longitude)
            or not math.isfinite(msg.altitude)):
            continue

        fixes.append((
            timestamp / 1e9,
            msg.latitude,
            msg.longitude,
            msg.altitude
        ))

    print("Nombre de positions GPS valides :", len(fixes))

    if not fixes:
        print("Aucune position GPS valide.")
        continue

    first = fixes[0]
    last = fixes[-1]

    print("Première position :", first[1:])
    print("Dernière position :", last[1:])
    print("Durée GPS :", round(last[0] - first[0], 2), "s")

    distance = distance_gps(first[1:3], last[1:3])
    print("Distance GPS début-fin :", round(distance, 2), "m")

    print("Premières positions :")
    for p in fixes[:3]:
        print(p[1:])

    print("Dernières positions :")
    for p in fixes[-3:]:
        print(p[1:])
