
import rosbag2_py

bags = [
    "/home/khady/ProjetSuburVann/Données/rawlidar_2026-10-30-09-20-45_0",
    "/home/khady/ProjetSuburVann/Données/rawlidar_2026-10-30-09-23-09_1",
    "/home/khady/ProjetSuburVann/Données/rawlidar_2026-10-30-09-25-21_2",
    "/home/khady/ProjetSuburVann/Recupere/rawlidar_2026-10-30-09-26-59_3",
    "/home/khady/ProjetSuburVann/Recupere/rawlidar_2026-10-30-09-28-48_4",
]

for bag in bags:
    print(f"\n===== {bag.split('/')[-1]} =====", flush=True)

    storage_options = rosbag2_py.StorageOptions(
        uri=bag,
        storage_id="sqlite3"
    )

    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format="cdr",
        output_serialization_format="cdr"
    )

    reader = rosbag2_py.SequentialReader()
    reader.open(storage_options, converter_options)

    timestamps = []
    count = 0

    while reader.has_next():
        topic, data, timestamp = reader.read_next()

        if topic == "/livox/lidar":
            timestamps.append(timestamp)
            count += 1

            if count % 5000 == 0:
                print(f"{count} messages lus...", flush=True)

    if not timestamps:
        print("Aucun message LiDAR trouvé.")
        continue

    gaps = []

    for i in range(1, len(timestamps)):
        dt = (timestamps[i] - timestamps[i-1]) / 1e9

        if dt > 0.2:
            gaps.append((i, dt))

    print(f"Nombre de messages LiDAR : {count}")
    print(f"Premier timestamp : {timestamps[0] / 1e9:.3f} s")
    print(f"Dernier timestamp : {timestamps[-1] / 1e9:.3f} s")
    print(f"Nombre d'intervalles > 0.2 s : {len(gaps)}")

    for index, dt in gaps[:20]:
        print(f"  Message {index} : interruption de {dt:.3f} s")
