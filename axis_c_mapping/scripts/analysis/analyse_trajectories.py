import pandas as pd
import numpy as np
from pathlib import Path

fichier = Path.home() / "ProjetSuburVann/slam_cpp/resultats_recup/carte_5bags_complete/trajectoire_complete.csv"

df = pd.read_csv(fichier)

for segment, data in df.groupby("segment"):
    data = data.sort_values("t_s")

    xyz = data[["x", "y", "z"]].to_numpy()
    temps = data["t_s"].to_numpy()

    deplacements = np.linalg.norm(np.diff(xyz, axis=0), axis=1)
    durees = np.diff(temps)

    print(f"\n========== SEGMENT {segment} ==========")
    print("Nombre de poses :", len(data))
    print("Durée :", round(temps[-1] - temps[0], 2), "s")
    print("Position initiale :", xyz[0].round(3))
    print("Position finale   :", xyz[-1].round(3))
    print("Déplacement net   :", round(np.linalg.norm(xyz[-1]-xyz[0]), 2), "m")
    print("Longueur trajectoire :", round(deplacements.sum(), 2), "m")

    print("Déplacement par pose :")
    print("  Médiane :", round(np.median(deplacements), 4), "m")
    print("  95 %    :", round(np.percentile(deplacements, 95), 4), "m")
    print("  99 %    :", round(np.percentile(deplacements, 99), 4), "m")
    print("  Maximum :", round(deplacements.max(), 4), "m")

    vitesse = deplacements / np.maximum(durees, 1e-9)
    print("Vitesse estimée :")
    print("  Médiane :", round(np.median(vitesse), 2), "m/s")
    print("  Maximum :", round(vitesse.max(), 2), "m/s")

    indices = np.argsort(deplacements)[-5:][::-1]
    print("5 plus grands déplacements :")
    for i in indices:
        print(
            f"  t={temps[i]:.2f}s -> {temps[i+1]:.2f}s : "
            f"{deplacements[i]:.3f} m"
        )
