
import pandas as pd

df = pd.read_csv("resultats_diag_seg0/diagnostic_gicp.csv")

# On conserve les alignements réalisés entre 35 et 85 secondes
zone = df[
    (df["t_s"] >= 35) &
    (df["t_s"] <= 85) &
    (df["has_alignment"] == 1)
].copy()

# Vitesse équivalente, avec une fenêtre de 100 ms
zone["vitesse_m_s"] = zone["translation_step"] / 0.1

print("\n=== LES 20 PLUS GRANDES TRANSLATIONS ===")

colonnes = [
    "scan", "t_s", "converged", "accepted",
    "translation_step", "vitesse_m_s",
    "rotation_step", "inliers", "error",
    "x", "y", "z"
]

print(
    zone.sort_values("translation_step", ascending=False)
    [colonnes]
    .head(20)
    .to_string(index=False)
)

print("\n=== EVOLUTION PAR INTERVALLE DE 5 SECONDES ===")

zone["intervalle"] = (zone["t_s"] // 5) * 5

resume = zone.groupby("intervalle").agg(
    nb_scans=("scan", "count"),
    translation_mediane=("translation_step", "median"),
    translation_max=("translation_step", "max"),
    inliers_median=("inliers", "median"),
    erreur_mediane=("error", "median"),
    convergences=("converged", "sum"),
    acceptations=("accepted", "sum")
)

print(resume.to_string())
