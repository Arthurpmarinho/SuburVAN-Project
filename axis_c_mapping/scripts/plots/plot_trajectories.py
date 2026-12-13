import pandas as pd
import matplotlib.pyplot as plt
from pathlib import Path

fichier = Path.home() / "ProjetSuburVann/slam_cpp/resultats_recup/carte_5bags_complete/trajectoire_complete.csv"
df = pd.read_csv(fichier)

# 1. Trajectoires XY
plt.figure(figsize=(12, 8))

for segment, data in df.groupby("segment"):
    plt.plot(data["x"], data["y"], label=f"Segment {segment}")
    plt.scatter(data["x"].iloc[0], data["y"].iloc[0], s=30)

plt.xlabel("X (m)")
plt.ylabel("Y (m)")
plt.title("Trajectoires LiDAR - vue XY")
plt.axis("equal")
plt.grid()
plt.legend()
plt.savefig("trajectoires_xy.png", dpi=150)
plt.show()

# 2. Evolution de Z
plt.figure(figsize=(12, 5))

for segment, data in df.groupby("segment"):
    plt.plot(data["t_s"], data["z"], label=f"Segment {segment}")

plt.xlabel("Temps (s)")
plt.ylabel("Z (m)")
plt.title("Evolution de Z au cours du temps")
plt.grid()
plt.legend()
plt.savefig("trajectoires_z.png", dpi=150)
plt.show()

# 3. Déplacement entre deux poses successives
plt.figure(figsize=(12, 5))

for segment, data in df.groupby("segment"):
    data = data.sort_values("t_s")
    xyz = data[["x", "y", "z"]].to_numpy()
    temps = data["t_s"].to_numpy()

    distances = ((xyz[1:] - xyz[:-1])**2).sum(axis=1)**0.5
    plt.plot(temps[1:], distances / (temps[1:] - temps[:-1]),
             label=f"Segment {segment}")

plt.xlabel("Temps (s)")
plt.ylabel("Vitesse estimée (m/s)")
plt.title("Vitesse estimée entre les poses")
plt.grid()
plt.legend()
plt.savefig("vitesses.png", dpi=150)
plt.show()
