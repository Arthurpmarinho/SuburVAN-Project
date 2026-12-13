import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

dossier = sys.argv[1]
with open(dossier + "/carte_odom.pcd", "rb") as f:
    champs = []
    while True:
        l = f.readline().decode().strip()
        if l.startswith("FIELDS"):
            champs = l.split()[1:]
        if l.startswith("DATA"):
            break
    d = np.frombuffer(f.read(), dtype=np.float32).reshape(-1, len(champs))
traj = np.loadtxt(dossier + "/trajectoire.csv", delimiter=",", skiprows=1)

fig, ax = plt.subplots(figsize=(14, 6))
s = ax.scatter(d[:, 0], d[:, 1], c=d[:, 2], s=0.3, cmap="turbo")
ax.plot(traj[:, 1], traj[:, 2], "k-", lw=2, label="trajectoire")
ax.set_aspect("equal")
ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
ax.set_title("Carte vue de dessus (couleur = hauteur) et trajectoire")
fig.colorbar(s, ax=ax, label="z (m)")
ax.legend()
plt.tight_layout()
plt.savefig(dossier + "/carte2d.png", dpi=150)
print("ecrit :", dossier + "/carte2d.png")
