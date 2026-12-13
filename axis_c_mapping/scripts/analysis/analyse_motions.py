
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt

df = pd.read_csv("resultats_diag_seg0/diagnostic_gicp.csv")

# Garder les alignements acceptés
df = df[df["accepted"] == 1].copy()
df = df.sort_values("scan")

# Calcul des déplacements entre positions successives
for axe in ["x", "y", "z"]:
    df["d" + axe] = df[axe].diff()

# Norme du déplacement calculé à partir des positions
df["distance_position"] = np.sqrt(
    df["dx"]**2 + df["dy"]**2 + df["dz"]**2
)

# Afficher les déplacements entre 35 et 85 secondes
zone = df[(df["t_s"] >= 35) & (df["t_s"] <= 85)]

print("\n=== DEPLACEMENTS PAR PERIODE DE 5 SECONDES ===")

zone = zone.copy()
zone["periode"] = (zone["t_s"] // 5) * 5

print(zone.groupby("periode").agg(
    dx_moy=("dx", "mean"),
    dy_moy=("dy", "mean"),
    dz_moy=("dz", "mean"),
    dx_std=("dx", "std"),
    dy_std=("dy", "std"),
    distance_mediane=("distance_position", "median")
).round(4))

# Affichage des composantes
fig, axes = plt.subplots(3, 1, figsize=(13, 9), sharex=True)

for ax, axe in zip(axes, ["dx", "dy", "dz"]):
    ax.plot(df["t_s"], df[axe])
    ax.axvline(40, linestyle="--")
    ax.set_ylabel(axe + " (m)")
    ax.grid()

axes[-1].set_xlabel("Temps (s)")
fig.suptitle("Déplacements successifs selon X, Y et Z")

plt.tight_layout()
plt.savefig("resultats_diag_seg0/composantes_deplacement.png", dpi=200)
plt.show()
