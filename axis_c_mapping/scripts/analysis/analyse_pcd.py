
import numpy as np
from pathlib import Path

dossier = Path.home() / "ProjetSuburVann/slam_cpp/resultats_recup/carte_5bags_complete"

for i in range(5):
    fichier = dossier / f"carte_seg{i}.pcd"

    with open(fichier, "rb") as f:
        while True:
            ligne = f.readline()
            if ligne.startswith(b"DATA"):
                break

        points = np.fromfile(
            f,
            dtype=np.dtype([
                ("x", "<f4"),
                ("y", "<f4"),
                ("z", "<f4")
            ])
        )

    xyz = np.column_stack((points["x"], points["y"], points["z"]))
    xyz = xyz[np.isfinite(xyz).all(axis=1)]

    minimum = xyz.min(axis=0)
    maximum = xyz.max(axis=0)
    centre = xyz.mean(axis=0)
    etendue = maximum - minimum

    print(f"\n===== SEGMENT {i} =====")
    print(f"Nombre de points : {len(xyz)}")
    print(f"Minimum XYZ : {minimum}")
    print(f"Maximum XYZ : {maximum}")
    print(f"Centre XYZ  : {centre}")
    print(f"Étendue XYZ : {etendue}")
