
import pandas as pd
import matplotlib.pyplot as plt

# Charger les diagnostics du premier rosbag
df = pd.read_csv("resultats_diag_seg0/diagnostic_gicp.csv")

fig, axes = plt.subplots(4, 1, figsize=(14, 12), sharex=True)

# 1. Translation entre deux scans
axes[0].plot(df["t_s"], df["translation_step"], label="Translation")
axes[0].set_ylabel("Translation (m)")
axes[0].set_title("Déplacement estimé par le GICP")
axes[0].grid()
axes[0].legend()

# 2. Rotation entre deux scans
axes[1].plot(df["t_s"], df["rotation_step"], label="Rotation")
axes[1].set_ylabel("Rotation (rad)")
axes[1].grid()
axes[1].legend()

# 3. Nombre de points correspondants
axes[2].plot(df["t_s"], df["inliers"], label="Inliers")
axes[2].set_ylabel("Nombre d'inliers")
axes[2].grid()
axes[2].legend()

# 4. Erreur GICP
axes[3].plot(df["t_s"], df["error"], label="Erreur GICP")
axes[3].set_ylabel("Erreur")
axes[3].set_xlabel("Temps (s)")
axes[3].grid()
axes[3].legend()

# Repère temporel du début de la dérive observée
for ax in axes:
    ax.axvline(40, linestyle="--", label="40 s")

plt.tight_layout()
plt.savefig("resultats_diag_seg0/analyse_gicp.png", dpi=200)
plt.show()
