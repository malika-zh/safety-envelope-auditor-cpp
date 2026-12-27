import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

df = pd.read_csv("results/envelope_grid.csv")
delays = sorted(df["delay_s"].unique())
drifts = sorted(df["drift"].unique())

fig, axes = plt.subplots(1, 2, figsize=(11.5, 4.5), sharey=True)

for ax, ctrl, title in [
    (axes[0], "baseline", "Baseline PD (Collisions)"),
    (axes[1], "audited", "Safety Envelope (Collisions)"),
]:
    sub = df[df["controller"] == ctrl]
    pivot = sub.pivot(index="drift", columns="delay_s", values="collided").reindex(index=drifts, columns=delays)
    im = ax.imshow(pivot.values, origin="lower", aspect="auto", cmap="RdYlGn_r", vmin=0, vmax=1)
    ax.set_title(title)
    ax.set_xlabel("Sensor delay (s)")
    ax.set_xticks(range(len(delays)))
    ax.set_xticklabels([f"{d:.2f}" for d in delays])
    ax.set_yticks(range(len(drifts)))
    ax.set_yticklabels([f"{d:.1f}" for d in drifts])
    for i in range(len(drifts)):
        for j in range(len(delays)):
            val = int(pivot.values[i, j])
            ax.text(j, i, "HIT" if val else "OK", ha="center", va="center", fontsize=8, color="black")

axes[0].set_ylabel("IMU drift rate")
fig.suptitle("Safety Envelope Audit — Delay × Drift Failure Map", fontsize=12)
plt.tight_layout()
plt.savefig("results/envelope_heatmap.png", dpi=180)
print("Saved results/envelope_heatmap.png")