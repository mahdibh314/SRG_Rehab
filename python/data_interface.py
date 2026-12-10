"""data_interface.py - lecture des CSV exportes par MATLAB, indicateurs et auto-test (SRG-Rehab).

Auto-test :  python python/data_interface.py
"""
from pathlib import Path

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parent.parent
DATA = ROOT / "results" / "data"
FIGS = ROOT / "results" / "figures"

MODES = {"free": "Libre", "pd": "PD fixe", "ad": "Adaptatif"}
JOINTS = {1: "MCP", 2: "PIP"}

# Geometrie (H01-H03, H09) : identique a matlab/models/finger_params.m
L1, L2, L3 = 0.045, 0.025, 0.020
DIP_RATIO = 0.67
P_MAX_KPA = 60.0      # H08
HAP_MAX_MNM = 40.0    # H29


def load_dashboard_data(path=None):
    path = Path(path) if path else DATA / "dashboard_data.csv"
    if not path.exists():
        raise FileNotFoundError(f"{path} introuvable : lancez d'abord test_haptics dans MATLAB.")
    return pd.read_csv(path)


def signal(df, kind, mode, joint):
    """kind : q, e (deg) ; P (kPa) ; taua, tauh, hap, tauint (N.m). Retourne un tableau numpy."""
    suffix = {"q": "_deg", "e": "_deg", "P": "_kPa"}.get(kind, "")
    return df[f"{kind}_{mode}_{joint}{suffix}"].to_numpy()


def finger_points(q1_deg, q2_deg):
    """Cinematique directe plane : points MCP, PIP, DIP, bout du doigt [m]. Repere : y vers la paume."""
    q1, q2 = np.deg2rad(q1_deg), np.deg2rad(q2_deg)
    a1, a2 = q1, q1 + q2
    a3 = a2 + DIP_RATIO * q2
    p0 = np.zeros(2)
    p1 = p0 + L1 * np.array([np.cos(a1), np.sin(a1)])
    p2 = p1 + L2 * np.array([np.cos(a2), np.sin(a2)])
    p3 = p2 + L3 * np.array([np.cos(a3), np.sin(a3)])
    return np.vstack([p0, p1, p2, p3])


def metrics(df, mode, joint):
    """Indicateurs recalcules en Python (memes definitions que compute_metrics.m)."""
    ref = df[f"qref{joint}_deg"].to_numpy()
    q = signal(df, "q", mode, joint)
    e = ref - q
    return {
        "rmse_deg": float(np.sqrt(np.mean(e ** 2))),
        "overshoot_deg": float(max(np.max(q - ref), 0.0)),
        "Pmax_kPa": float(np.max(signal(df, "P", mode, joint))),
        "taua_max_mNm": float(np.max(signal(df, "taua", mode, joint)) * 1e3),
        "rms_hap_mNm": float(np.sqrt(np.mean(signal(df, "hap", mode, joint) ** 2)) * 1e3),
    }


def summary_table(df):
    rows = []
    for m, label in MODES.items():
        for j, jn in JOINTS.items():
            rows.append({"mode": label, "articulation": jn, **metrics(df, m, j)})
    return pd.DataFrame(rows)


def selftest():
    # 1. Cinematique : valeurs calculees a la main (identiques a test_kinematics.m)
    assert np.allclose(finger_points(90, 90)[2], [-0.025, 0.045], atol=1e-6)
    assert np.allclose(finger_points(90, 90)[3], [-0.034909, 0.027627], atol=1e-5)
    assert np.allclose(finger_points(0, 0)[3], [0.090, 0.0], atol=1e-9)
    print("OK 1 : cinematique Python = valeurs MATLAB calculees a la main")

    df = load_dashboard_data()
    t = df["t"].to_numpy()

    # 2. Echantillonnage
    assert abs((t[1] - t[0]) - 1e-3) < 1e-9 and len(t) == 8001, (t[1] - t[0], len(t))
    print("OK 2 : 8001 echantillons, pas de 1 ms")

    # 3. RMSE libre = (1 - rho) * 0.612 * qpk (calcul exact a la main : 16.53 / 22.05 deg)
    for j, expected in ((1, 16.53), (2, 22.05)):
        r = metrics(df, "free", j)["rmse_deg"]
        assert abs(r - expected) < 0.05, (j, r)
    print("OK 3 : RMSE libre = 16.53 / 22.05 deg (valeurs a la main)")

    # 4. Colonne d'erreur coherente avec consigne - angle
    for m in MODES:
        for j in (1, 2):
            e_calc = df[f"qref{j}_deg"].to_numpy() - signal(df, "q", m, j)
            assert np.allclose(e_calc, signal(df, "e", m, j), atol=5e-3), (m, j)
    print("OK 4 : erreur = consigne - angle")

    # 5. Bornes physiques et absence d'assistance en mode libre
    for j in (1, 2):
        assert np.allclose(signal(df, "P", "free", j), 0.0, atol=1e-9)
        for m in ("pd", "ad"):
            P = signal(df, "P", m, j)
            assert P.min() >= -1e-6 and P.max() <= P_MAX_KPA + 1e-6, (m, j)
        for m in MODES:
            assert np.max(np.abs(signal(df, "hap", m, j))) * 1e3 <= HAP_MAX_MNM + 1e-6, (m, j)
    print("OK 5 : pressions dans [0, 60] kPa, signal haptique dans +-40 mN.m, libre sans assistance")

    # 6. L'assistance reduit l'erreur
    for j in (1, 2):
        assert metrics(df, "pd", j)["rmse_deg"] < metrics(df, "free", j)["rmse_deg"]
    print("OK 6 : PD meilleur que libre")
    print("\nAuto-test Python : tous les controles passent.")


if __name__ == "__main__":
    selftest()