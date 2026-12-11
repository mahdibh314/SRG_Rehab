# SRG-Rehab

**Conception, modélisation et simulation d'un gant robotisé souple à assistance adaptative pour la rééducation de la main.**

Projet académique individuel (ingénierie robotique et systèmes intelligents) : un doigt (l'index) modélisé dans un plan, un actionneur pneumatique souple équivalent, des capteurs virtuels, une commande PD, une assistance à gain adaptatif, un signal haptique virtuel et un tableau de bord Python.

> **Avertissement.** Ce dépôt est une **simulation académique**. Ce n'est pas un dispositif médical, ni un protocole de traitement. Tous les paramètres sont des **hypothèses de simulation** (voir [`documentation/hypotheses.md`](documentation/hypotheses.md)) et aucune pression, force ou trajectoire issue de ce modèle ne doit être utilisée sur une personne. Les indicateurs comparent des configurations simulées ; ils ne démontrent aucune efficacité clinique.

---

## Sommaire

1. [Résultats principaux](#résultats-principaux)
2. [Architecture](#architecture)
3. [Démarrage rapide](#démarrage-rapide)
4. [Structure du dépôt](#structure-du-dépôt)
5. [Modèles](#modèles)
6. [Validation](#validation)
7. [Figures](#figures)
8. [Limites et périmètre](#limites-et-périmètre)
9. [Documentation et références](#documentation-et-références)

---

## Résultats principaux

Scénario de référence : utilisateur affaibli (il fournit 40 % du couple nécessaire), trajectoire de flexion-extension de 4 s sur deux cycles, MCP 45° et PIP 60°.

| RMSE de suivi (MCP / PIP) | Sans assistance | PD fixe | Adaptatif |
|---|---|---|---|
| Trajectoire cosinus | 16,53° / 22,04° | 4,70° / 4,47° | **3,15° / 2,95°** |

- L'assistance PD divise l'erreur par 3,5 (MCP) et 4,9 (PIP) ; l'adaptatif la réduit encore d'environ **un tiers** par rapport au PD (33 % et 34 %).
- L'adaptatif reste meilleur que le PD dans **12 variantes paramétriques sur 12** (inertie, amortissement, raideur, retard de pression, gain de l'actionneur), avec une exception où l'avantage est quasi nul.
- Son avantage **croît quand l'utilisateur est plus faible** (environ 17 % à 80 % de capacité, 40 % sans force utilisateur).
- **Compromis :** sur un échelon, l'adaptatif monte 3,2 fois plus vite que le PD mais **dépasse la consigne** (24 % et 17 % avec le réglage de référence). Un second réglage supprime ce dépassement au prix d'un mouvement moins doux et de marges de phase réduites. Voir le rapport.
- Les marges de phase à gain maximal tombent à 22°–31° dans trois variantes : **le réglage de référence est proche de la limite de robustesse**.

---

## Architecture

```
Trajectoire de référence → erreur → contrôleur (PD ou adaptatif) → pression de commande
        → actionneur pneumatique (1er ordre, saturation) → couple d'assistance
        → modèle du doigt (2 DDL) → angles, vitesses
        → capteurs virtuels (angle 100 Hz, pression 50 Hz) → retour au contrôleur
                                                          → CSV → tableau de bord Python

Signal haptique virtuel : calculé après coup sur la simulation,
jamais réinjecté dans la dynamique (distinct de l'assistance mécanique).
```

| Module | Outil | Dossier |
|---|---|---|
| Cinématique, dynamique, actionneur | MATLAB | `matlab/models/` |
| Commande PD et adaptative | MATLAB | `matlab/controllers/` |
| Signal haptique virtuel, capteur d'effort | MATLAB | `matlab/haptics/` |
| Scénarios, indicateurs, tests | MATLAB | `matlab/simulation/` |
| Figures, tableau de bord, recoupement | Python | `python/` |

---

## Démarrage rapide

### Prérequis

- **MATLAB R2024b** avec **Control System Toolbox** (utilisée pour les marges de stabilité). Simulink n'est pas utilisé par le code.
- **Python 3.11** (testé avec numpy 2.4.6, pandas 3.1.2, matplotlib 3.11.2, scipy 1.17.1).
- Git. LaTeX est facultatif (rapport).

### Installation

```powershell
git clone https://github.com/mahdibh314/SRG_Rehab.git
cd SRG_Rehab
python -m venv .venv
.venv\Scripts\Activate.ps1          # Windows PowerShell  (Linux/macOS : source .venv/bin/activate)
pip install -r python/requirements.txt
```

### Rejouer tous les résultats

Dans MATLAB, à la racine du dépôt :

```matlab
run_all
```

`run_all` exécute tous les tests, régénère les données (`results/data/`) et les figures (`results/figures/`), puis écrit un journal complet dans `results/run_all_log.txt` avec un **bilan** par test. Compte quelques minutes (l'étude de sensibilité est la plus longue).

Ensuite, dans le terminal Python (environnement activé) :

```powershell
python python/data_interface.py        # auto-test : recalcule des valeurs MATLAB de façon indépendante
python python/plots.py                 # figures finales et tableau d'indicateurs
python python/dashboard.py             # tableau de bord interactif
python python/dashboard.py --save      # image results/figures/dashboard_snapshot.png
```

Les fichiers CSV de `results/data/` sont régénérés par MATLAB et ne sont pas versionnés.

### Exécuter un seul test

```matlab
startup_srg            % ajoute le projet au chemin MATLAB
test_adaptive          % par exemple : PD fixe contre adaptatif
```

---

## Structure du dépôt

```
SRG_Rehab/
├── run_all.m                    rejoue tout et écrit results/run_all_log.txt
├── startup_srg.m                configure le chemin MATLAB
├── matlab/
│   ├── models/                  finger_params, finger_kinematics, enforce_limits, simulate_finger,
│   │                            actuator_params, pneumatic_actuator, pressure_from_torque,
│   │                            simulate_system, reference_trajectory, user_model
│   ├── controllers/             controller_params, pd_controller, adaptive_controller
│   ├── haptics/                 haptic_params, haptic_model
│   └── simulation/              scenario_params, compute_metrics, step_metrics, check_env,
│                                test_kinematics, test_free_motion, test_actuator, test_assistance,
│                                test_adaptive, test_resistance, test_haptics, test_sensitivity,
│                                scan_step_overshoot, scan_kd_cosine
├── python/                      data_interface.py, plots.py, dashboard.py, check_env.py, requirements.txt
├── documentation/               hypotheses.md, references.md, rapport.tex
├── results/
│   ├── figures/                 figures générées (versionnées)
│   └── data/                    CSV générés (non versionnés)
└── simulink/                    vide : aucun modèle Simulink n'a été développé
```

---

## Modèles

Convention : doigt dans un plan, MCP à l'origine, axe *x* le long du métacarpe, axe *y* vers la paume. Unités SI en interne.

**Cinématique** : positions de la MCP, de la PIP, de la DIP et du bout du doigt, avec un angle distal simplifié $q_3 = 0{,}67\,q_2$ (visualisation).

**Dynamique** (par articulation, découplée) :

$$J\,\ddot q + B\,\dot q + K\,(q - q_0) = \tau_h + \tau_a$$

Sans couple, le doigt revient passivement vers l'extension. Intégration RK4 à pas fixe de 1 ms, butées inélastiques.

**Actionneur pneumatique équivalent** :

$$T_p\,\dot P + P = \mathrm{sat}_{[0,P_{\max}]}(P_{\mathrm{ref}}), \qquad \tau_a = r_{\mathrm{eff}}\,A_{\mathrm{eff}}\,P$$

La pression étant positive, l'actionneur ne peut que fléchir : **l'extension est passive**.

**Commande PD** : $\tau_{\mathrm{cmd}} = K_p\,e + K_d\,\dot e$, convertie en pression par l'inverse de l'actionneur. Angle échantillonné à 100 Hz, vitesse estimée par différence arrière filtrée, pression mise à jour à 50 Hz.

**Assistance adaptative** : $K_p(t) = \mathrm{sat}_{[K_{\min},K_{\max}]}\bigl(K_{\min} + \alpha\,|e|\bigr)$ avec une pente de $K_p$ limitée pour éviter les variations brusques.

**Signal haptique virtuel** : $\tau_{\mathrm{hap}} = K_h\,(q_{\mathrm{ref}} - q) - B_h\,\dot q$, saturé. C'est un signal logiciel : sans matériel haptique, il ne produit aucune sensation physique.

**Utilisateur simulé** : $\tau_h = \rho\,\tau_{\mathrm{req}}$, où $\tau_{\mathrm{req}}$ est le couple dont le doigt aurait besoin pour suivre la consigne seul. $\rho = 1$ est un utilisateur sain, $\rho = 0{,}4$ le scénario de référence.

---

## Validation

Chaque module est validé par un test dont les valeurs attendues sont, quand c'est possible, **calculées à la main avant la simulation**. Le journal `run_all` du 10 décembre 2026 affiche un bilan **OK** pour les huit scripts de test (cinématique, dynamique libre, actionneur, PD, adaptatif, résistance variable, haptique, sensibilité).

| Vérification | Calcul manuel | Simulé |
|---|---|---|
| Écart à la solution analytique du 2ᵉ ordre | — | 2,5·10⁻¹¹ rad |
| Couple maximal de l'actionneur | 0,0900 N·m | 0,0900 N·m |
| RMSE sans assistance (MCP / PIP) | 16,53° / 22,05° | 16,53° / 22,04° |
| Erreur statique du PD après un échelon | 5,14° / 4,80° | 5,14° / 4,80° |
| Erreur statique de l'adaptatif après un échelon | 3,56° / 3,29° | 3,56° / 3,29° |
| Marge de phase du PD | ≈ 58° / 58° | 57,9° / 57,5° |

Un auto-test Python (`python/data_interface.py`) recalcule indépendamment la cinématique et la RMSE sans assistance à partir des CSV exportés par MATLAB.

| Test | Contenu |
|---|---|
| `test_kinematics` | Cinématique, limites articulaires |
| `test_free_motion` | Mouvement libre (T1), solution analytique, convergence en pas |
| `test_actuator` | Dynamique de pression, saturations, conversion pression–couple |
| `test_assistance` | Commande PD (T2), stabilité, indicateurs |
| `test_adaptive` | PD fixe contre adaptatif (T4), échelon, réglage de α |
| `test_resistance` | Capacité utilisateur variable, fatigue, perturbation (T3) |
| `test_haptics` | Signal haptique virtuel (T5), capteur d'effort |
| `test_sensitivity` | 12 variantes de paramètres |
| `scan_step_overshoot`, `scan_kd_cosine` | Balayages de α et de Kd (sans assertion) |

---

## Figures

PD contre sans assistance :

![PD](results/figures/phase5_pd.png)

PD fixe contre assistance adaptative :

![Adaptatif](results/figures/phase6_adaptive.png)

Signal haptique virtuel et capteur d'effort virtuel :

![Haptique](results/figures/phase7_haptics.png)

Tableau de bord (rejeu des résultats) :

![Tableau de bord](results/figures/dashboard_snapshot.png)

---

## Limites et périmètre

Ce qui est réalisé : la version minimale (un doigt, 2 DDL, actionneur équivalent, capteurs virtuels, PD) et les extensions V2 (adaptatif, haptique virtuel, interface Python).

Ce qui ne l'est pas, ou qu'il faut lire avec précaution :

- **Paramètres illustratifs.** Inerties, raideurs et paramètres de l'actionneur sont des valeurs de départ, non mesurées. La sensibilité est testée un paramètre à la fois.
- **Utilisateur simulé arbitraire.** Le modèle $\tau_h = \rho\,\tau_{\mathrm{req}}$ et $\rho = 0{,}4$ sont des choix, sans dynamique musculaire ni spasticité.
- **Pas d'action intégrale** : l'erreur statique n'est pas nulle et la fatigue n'est pas compensée.
- **Actionneur unidirectionnel** : la commande est saturée à 0 kPa pendant 12 à 18 % du temps.
- **Compromis de l'adaptatif** : dépassement sur échelon contre douceur et marges, selon Kd.
- **Un cas non expliqué** : avec une raideur divisée par deux, l'avantage de l'adaptatif disparaît presque.
- **Haptique** : signal logiciel, paramètres arbitraires.
- **Tableau de bord** : rejeu de résultats exportés, pas de simulation en temps réel.
- **Simulink** : prévu par le cahier des charges, **non développé**. La simulation de référence est un code MATLAB à pas fixe.
- **Non réalisés** : extension multi-doigts, visualisation 3D, ROS 2, prototype physique, validation expérimentale.

---

## Documentation et références

- [`documentation/rapport.tex`](documentation/rapport.tex) : rapport complet (méthode, équations, résultats, limites). Compilation : `pdflatex rapport.tex` deux fois, depuis `documentation/`.
- [`documentation/hypotheses.md`](documentation/hypotheses.md) : registre des hypothèses H01 à H34, avec leur provenance.
- [`documentation/references.md`](documentation/references.md) : sources bibliographiques. Certaines entrées sont à compléter (DOI, auteurs) et à vérifier avant toute citation.

## Auteur et licence

Auteur : *à compléter*. Licence : *à définir* (aucune licence n'est choisie pour l'instant ; sans licence, tous les droits sont réservés).
