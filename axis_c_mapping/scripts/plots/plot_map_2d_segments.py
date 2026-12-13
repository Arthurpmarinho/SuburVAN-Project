import sys, glob
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

dossier = sys.argv[1]
traj = np.loadtxt(dossier + "/trajectoire_complete.csv", delimiter=",", skiprows=1)
fichiers = sorted(glob.glob(dossier + "/carte_seg*.pcd"))
fig, axes = plt.subplots(len(fichiers), 1, figsize=(14, 5 * len(fichiers)))
axes = np.atleast_1d(axes)
for ax, nom in zip(axes, fichiers):
    s = int(nom.split("carte_seg")[1].split(".")[0])
    with open(nom, "rb") as f:
        while not f.readline().startswith(b"DATA"):
            pass
        d = np.frombuffer(f.read(), dtype=np.float32).reshape(-1, 3)
    if len(d) > 300000:
        d = d[np.random.default_rng(0).choice(len(d), 300000, replace=False)]
    ax.scatter(d[:, 0], d[:, 1], c=d[:, 2], s=0.2, cmap="turbo",
               vmin=np.percentile(d[:, 2], 2), vmax=np.percentile(d[:, 2], 98))
    m = traj[:, 0] == s
    ax.plot(traj[m, 2], traj[m, 3], "k-", lw=2)
    ax.set_aspect("equal")
    ax.set_title("Segment %d" % s)
plt.tight_layout()
plt.savefig(dossier + "/segments.png", dpi=110)
print("ecrit :", dossier + "/segments.png")
