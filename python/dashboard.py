"""dashboard.py - supervision interactive SRG-Rehab (FP7).

Rejoue les resultats de simulation exportes par MATLAB (results/data/dashboard_data.csv).
Ce n'est PAS une simulation temps reel ; le signal haptique est un signal logiciel.

Execution :  python python/dashboard.py            (fenetre interactive)
             python python/dashboard.py --save     (image results/figures/dashboard_snapshot.png)
"""
import sys

import matplotlib

SAVE = "--save" in sys.argv
if SAVE:
    matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.widgets import CheckButtons, RadioButtons, Slider

import data_interface as di

COL = {"free": "tab:blue", "pd": "tab:orange", "ad": "tab:green"}
SHORT = {"free": "Libre", "pd": "PD", "ad": "Adapt."}
BY_LABEL = {v: k for k, v in SHORT.items()}


def main():
    df = di.load_dashboard_data()
    t = df["t"].to_numpy()
    dt = t[1] - t[0]
    M = {(m, j): di.metrics(df, m, j) for m in di.MODES for j in (1, 2)}
    state = {"joint": 1, "on": {"free": True, "pd": True, "ad": True},
             "k": int(round(2.0 / dt)) if SAVE else 0}

    fig = plt.figure(figsize=(14, 8.5))
    fig.suptitle("SRG-Rehab : rejeu des resultats de simulation - aucune valeur n'est utilisable sur une personne",
                 fontsize=11)
    ax_hand = fig.add_axes([0.04, 0.52, 0.24, 0.38])
    ax_rad = fig.add_axes([0.04, 0.37, 0.09, 0.11])
    ax_chk = fig.add_axes([0.14, 0.37, 0.14, 0.11])
    ax_txt = fig.add_axes([0.04, 0.05, 0.26, 0.29])
    axes = [fig.add_axes([0.37, y, 0.60, 0.13]) for y in (0.79, 0.62, 0.45, 0.28, 0.11)]
    ax_ang, ax_err, ax_P, ax_tau, ax_hap = axes
    ax_sl = fig.add_axes([0.37, 0.03, 0.60, 0.025])
    ax_rad.set_title("Articulation", fontsize=9)
    ax_chk.set_title("Modes", fontsize=9)

    cursors = []

    def draw_series():
        j = state["joint"]
        for ax in axes:
            ax.clear()
            ax.grid(alpha=0.3)
            ax.set_xlim(t[0], t[-1])
        ax_ang.plot(t, df[f"qref{j}_deg"], "k--", lw=1.2, label="consigne")
        for m, on in state["on"].items():
            if not on:
                continue
            ax_ang.plot(t, di.signal(df, "q", m, j), color=COL[m], lw=1.4, label=SHORT[m])
            ax_err.plot(t, di.signal(df, "e", m, j), color=COL[m], lw=1.2)
            if m != "free":
                ax_P.plot(t, di.signal(df, "P", m, j), color=COL[m], lw=1.3)
                ax_tau.plot(t, di.signal(df, "taua", m, j) * 1e3, color=COL[m], lw=1.3,
                            label=f"tau_a {SHORT[m]}")
            ax_hap.plot(t, di.signal(df, "hap", m, j) * 1e3, color=COL[m], lw=1.2)
        ax_tau.plot(t, di.signal(df, "tauh", "free", j) * 1e3, color="gray", ls="--", lw=1.2,
                    label="tau_h utilisateur")
        ax_P.axhline(di.P_MAX_KPA, color="k", ls=":", lw=1)
        ax_hap.axhline(di.HAP_MAX_MNM, color="k", ls=":", lw=1)
        ax_hap.axhline(-di.HAP_MAX_MNM, color="k", ls=":", lw=1)
        ax_ang.set_ylabel("angle (deg)")
        ax_ang.legend(loc="upper right", ncol=4, fontsize=8)
        ax_ang.set_title(di.JOINTS[j], loc="left", fontsize=10)
        ax_err.set_ylabel("erreur (deg)")
        ax_P.set_ylabel("P (kPa)")
        ax_tau.set_ylabel("couple (mN.m)")
        ax_tau.legend(loc="upper right", ncol=3, fontsize=8)
        ax_hap.set_ylabel("tau_hap (mN.m)")
        ax_hap.set_xlabel("t (s)")
        cursors.clear()
        cursors.extend(ax.axvline(t[state["k"]], color="k", lw=0.8) for ax in axes)
        update_cursor()

    def update_cursor():
        k, j = state["k"], state["joint"]
        for c in cursors:
            c.set_xdata([t[k], t[k]])

        ax_hand.clear()
        ax_hand.set_aspect("equal")
        ax_hand.grid(alpha=0.3)
        ax_hand.set_xlim(-45, 100)
        ax_hand.set_ylim(-5, 62)
        ref = di.finger_points(df["qref1_deg"].iloc[k], df["qref2_deg"].iloc[k]) * 1000
        ax_hand.plot(ref[:, 0], ref[:, 1], "k--o", ms=4, lw=1.2, label="consigne")
        for m, on in state["on"].items():
            if on:
                pts = di.finger_points(di.signal(df, "q", m, 1)[k], di.signal(df, "q", m, 2)[k]) * 1000
                ax_hand.plot(pts[:, 0], pts[:, 1], "-o", color=COL[m], ms=4, lw=2, label=SHORT[m])
        ax_hand.set_title("Doigt (plan, mm)", fontsize=10)
        ax_hand.set_xlabel("x (mm)")
        ax_hand.set_ylabel("y (mm), vers la paume")
        ax_hand.legend(fontsize=7, loc="upper right")

        lines = [f"t = {t[k]:.3f} s | {di.JOINTS[j]}",
                 f"consigne : {df[f'qref{j}_deg'].iloc[k]:6.1f} deg", ""]
        for m, on in state["on"].items():
            if on:
                lines += [SHORT[m],
                          f"  q {di.signal(df, 'q', m, j)[k]:6.1f} | e {di.signal(df, 'e', m, j)[k]:6.1f} deg",
                          f"  P {di.signal(df, 'P', m, j)[k]:6.1f} kPa | ta {di.signal(df, 'taua', m, j)[k] * 1e3:5.1f} mN.m",
                          f"  hap {di.signal(df, 'hap', m, j)[k] * 1e3:6.1f} mN.m"]
        lines += ["", "Indicateurs (8 s) :"]
        for m, on in state["on"].items():
            if on:
                lines.append(f"{SHORT[m]:6s} RMSE {M[(m, j)]['rmse_deg']:5.2f} deg | Pmax {M[(m, j)]['Pmax_kPa']:4.1f} kPa")
        lines += ["", "hap = signal logiciel (pas de", "sensation physique)"]
        ax_txt.clear()
        ax_txt.axis("off")
        ax_txt.text(0, 1, "\n".join(lines), va="top", family="monospace", fontsize=8)
        fig.canvas.draw_idle()

    def on_joint(label):
        state["joint"] = 1 if label == "MCP" else 2
        draw_series()

    def on_check(label):
        m = BY_LABEL[label]
        state["on"][m] = not state["on"][m]
        draw_series()

    def on_slider(val):
        state["k"] = min(max(int(round((val - t[0]) / dt)), 0), len(t) - 1)
        update_cursor()

    radio = RadioButtons(ax_rad, ("MCP", "PIP"))
    radio.on_clicked(on_joint)
    chk = CheckButtons(ax_chk, [SHORT[m] for m in di.MODES], [True, True, True])
    chk.on_clicked(on_check)
    slider = Slider(ax_sl, "t (s)", t[0], t[-1], valinit=t[state["k"]], valstep=dt)
    slider.on_changed(on_slider)

    draw_series()
    if SAVE:
        di.FIGS.mkdir(parents=True, exist_ok=True)
        out = di.FIGS / "dashboard_snapshot.png"
        fig.savefig(out, dpi=150)
        print("image :", out)
    else:
        plt.show()


if __name__ == "__main__":
    main()