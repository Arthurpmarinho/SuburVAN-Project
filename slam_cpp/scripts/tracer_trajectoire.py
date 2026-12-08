
import pandas as pd
import matplotlib.pyplot as plt

df = pd.read_csv("resultats_diag_seg0/trajectoire_complete.csv")

plt.figure(figsize=(10, 8))
plt.plot(df["x"], df["y"], label="Trajectoire estimée")
plt.scatter(df["x"].iloc[0], df["y"].iloc[0],
            color="green", label="Départ")
plt.scatter(df["x"].iloc[-1], df["y"].iloc[-1],
            color="red", label="Arrivée")

plt.xlabel("X (m)")
plt.ylabel("Y (m)")
plt.title("Trajectoire estimée par le GICP")
plt.axis("equal")
plt.grid()
plt.legend()

plt.savefig("resultats_diag_seg0/trajectoire.png", dpi=200)
plt.show()
