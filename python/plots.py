"""plots.py - figures finales SRG-Rehab (a partir de results/data/dashboard_data.csv).

Execution :  python python/plots.py
"""
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import data_interface as di

COL = {"free": "tab:blue", "pd": "tab:orange", "ad": "tab:green"}
plt.rcParams.update({"axes.grid": True, "grid.alpha": 0.3, "font.size": 10})


def _save(fig, name):
    di.FIGS.mkdir(parents=True, exist_ok=True)
    path = di.FIGS / name
    fig.savefig(path, dpi=200, bbox_inches="tight")
    plt.close(fig)
    print("figure :", path)


def fig_tracking(df):
    t = df["t"].to_numpy()
    fig, axs = plt.subplots(2, 2, figsize=(12, 7), sharex=True)
    for c, j in enumerate((1, 2)):
        ax = axs[0, c]
        ax.plot(t, df[f"qref{j}_deg"], "k--", label="consigne")
        for m, label in di.MODES.items():
            ax.plot(t, di.signal(df, "q", m, j), color=COL[m], label=label)
        ax.set_title(f"{di.JOINTS[j]} : suivi de la consigne")
        ax.set_ylabel("angle (deg)")
        ax = axs[1, c]
        for m, label in di.MODES.items():
            ax.plot(t, di.signal(df, "e", m, j), color=COL[m], label=label)
        ax.set_ylabel("erreur de suivi (deg)")
        ax.set_xlabel("t (s)")
    axs[0, 0].legend(loc="upper right")
    fig.suptitle("Utilisateur affaibli (rho = 0,4) : sans assistance, PD fixe, adaptatif")
    _save(fig, "py_tracking.png")


def fig_actuation(df):
    t = df["t"].to_numpy()
    fig, axs = plt.subplots(2, 2, figsize=(12, 7))
    for c, j in enumerate((1, 2)):
        ax = axs[0, c]
        for m in ("pd", "ad"):
            ax.plot(t, di.signal(df, "P", m, j), color=COL[m], label=di.MODES[m])
        ax.axhline(di.P_MAX_KPA, color="k", ls=":", label="borne numerique 60 kPa")
        ax.set_title(f"{di.JOINTS[j]} : pression")
        ax.set_ylabel("P (kPa)")
        ax.legend()
    ax = axs[1, 0]
    ax.plot(t, di.signal(df, "tauh", "free", 1) * 1e3, color="gray", ls="--", label="couple utilisateur")
    for m in ("pd", "ad"):
        ax.plot(t, di.signal(df, "taua", m, 1) * 1e3, color=COL[m], label=f"assistance ({di.MODES[m]})")
    ax.set_title("MCP : couples")
    ax.set_ylabel("mN.m")
    ax.set_xlabel("t (s)")
    ax.legend()
    ax = axs[1, 1]
    ax.plot(t, df["Kp_ad_1"], label="MCP")
    ax.plot(t, df["Kp_ad_2"], label="PIP")
    ax.set_title("Gain adaptatif Kp(t)")
    ax.set_ylabel("Kp (N.m/rad)")
    ax.set_xlabel("t (s)")
    ax.legend()
    _save(fig, "py_actuation.png")


def fig_haptic(df):
    t = df["t"].to_numpy()
    fig, axs = plt.subplots(1, 2, figsize=(12, 4.5))
    ax = axs[0]
    for m, label in di.MODES.items():
        ax.plot(t, di.signal(df, "hap", m, 1) * 1e3, color=COL[m], label=label)
    ax.axhline(di.HAP_MAX_MNM, color="k", ls=":")
    ax.axhline(-di.HAP_MAX_MNM, color="k", ls=":")
    ax.set_title("MCP : signal haptique virtuel (signal logiciel)")
    ax.set_ylabel("tau_hap (mN.m)")
    ax.set_xlabel("t (s)")
    ax.legend()
    ax = axs[1]
    ax.plot(t, di.signal(df, "taua", "pd", 1) * 1e3, color=COL["pd"], label="effort reel (tau_a)")
    ax.plot(t, di.signal(df, "tauint", "pd", 1) * 1e3, "--", color="tab:red", label="effort estime (pression a 50 Hz)")
    ax.set_title("MCP, PD : capteur d'effort virtuel")
    ax.set_ylabel("mN.m")
    ax.set_xlabel("t (s)")
    ax.legend()
    _save(fig, "py_haptic.png")


def fig_summary(df):
    summ = di.summary_table(df)
    fig, ax = plt.subplots(figsize=(7, 4.5))
    w = 0.25
    for i, (m, label) in enumerate(di.MODES.items()):
        vals = [summ[(summ["mode"] == label) & (summ["articulation"] == jn)]["rmse_deg"].iloc[0]
                for jn in di.JOINTS.values()]
        ax.bar(np.arange(2) + (i - 1) * w, vals, w, color=COL[m], label=label)
    ax.set_xticks(range(2))
    ax.set_xticklabels(list(di.JOINTS.values()))
    ax.set_ylabel("RMSE (deg)")
    ax.set_title("Erreur de suivi (utilisateur affaibli)")
    ax.legend()
    _save(fig, "py_summary.png")


def main():
    df = di.load_dashboard_data()
    fig_tracking(df)
    fig_actuation(df)
    fig_haptic(df)
    fig_summary(df)
    summ = di.summary_table(df)
    di.DATA.mkdir(parents=True, exist_ok=True)
    summ.to_csv(di.DATA / "summary_metrics.csv", index=False)
    print("\n" + summ.round(3).to_string(index=False))


if __name__ == "__main__":
    main()