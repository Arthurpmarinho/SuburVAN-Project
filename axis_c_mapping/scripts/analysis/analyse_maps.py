import numpy as np
from pathlib import Path

dossier = Path.home() / "ProjetSuburVann/slam_cpp/resultats_recup/carte_5bags_complete"

for fichier in sorted(dossier.glob("carte_seg*.pcd")):
    with open(fichier, "rb") as f:
        header = {}
        while True:
            ligne = f.readline().decode("ascii").strip()
            if ligne.startswith("DATA"):
                format_donnees = ligne.split()[1]
                break
            if ligne and not ligne.startswith("#"):
                elements = ligne.split()
                header[elements[0]] = elements[1:]

        if format_donnees != "binary":
            print(f"{fichier.name}: format non pris en charge")
            continue

        nombre = int(header["POINTS"][0])
        points = np.fromfile(f, dtype=np.float32, count=nombre * 3)
        points = points.reshape(-1, 3)

    minimum = points.min(axis=0)
    maximum = points.max(axis=0)
    centre = points.mean(axis=0)
    dimensions = maximum - minimum

    print(f"\n===== {fichier.name} =====")
    print(f"Points       : {nombre}")
    print(f"Minimum XYZ  : {minimum.round(2)}")
    print(f"Maximum XYZ  : {maximum.round(2)}")
    print(f"Centre XYZ   : {centre.round(2)}")
    print(f"Dimensions   : {dimensions.round(2)} m")
