import numpy as np
from pathlib import Path

dossier = Path.home() / "ProjetSuburVann/slam_cpp/resultats_recup/carte_5bags_complete"

for fichier in sorted(dossier.glob("carte_seg*.pcd")):
    with open(fichier, "rb") as f:
        header = {}
        while True:
            ligne = f.readline().decode("ascii").strip()
            if ligne.startswith("DATA"):
                break
            if ligne and not ligne.startswith("#"):
                e = ligne.split()
                header[e[0]] = e[1:]

        n = int(header["POINTS"][0])
        points = np.fromfile(f, dtype=np.float32, count=n*3).reshape(-1, 3)

    print(f"\n===== {fichier.name} =====")
    print("Percentiles X, Y, Z :")
    for p in [0, 1, 5, 25, 50, 75, 95, 99, 100]:
        print(f"{p:3d}% :", np.percentile(points, p, axis=0).round(2))

    distances = np.linalg.norm(points, axis=1)
    print("Distance au centre du repère :")
    print("Médiane :", round(float(np.median(distances)), 2), "m")
    print("95%     :", round(float(np.percentile(distances, 95)), 2), "m")
    print("99%     :", round(float(np.percentile(distances, 99)), 2), "m")
