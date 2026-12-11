| ID | Paramètre | Valeur | Statut | Source | Vérifié en phase |
|----|-----------|--------|--------|--------|------------------|
| H01 | l1 | 45 mm | Hypothèse CdC | CdC §8 | 1 |
| H02 | l2 | 25 mm | Hypothèse CdC | CdC §8 | 1 |
| H03 | l3 | 20 mm | Hypothèse CdC | CdC §8 | 1 |
| H04 | Limites MCP / PIP / DIP | 70° / 90° / 60° | Enveloppe conservatrice (inférieure aux ROM normales publiées) | CdC §8, R5 | 1 |
| H05 | J1 / J2 | 1e-3 / 5e-4 kg·m² | Illustratif, à tester en sensibilité | CdC §8 | 3 |
| H06 | B1/B2, K1/K2 | 0,01/0,008 N·m·s/rad ; 0,04/0,025 N·m/rad | Illustratif | CdC §8 | 3 |
| H07 | Aeff, reff, Tp | 100 mm², 15 mm, 0,15 s | Hypothèse | CdC §8 | 4 |
| H08 | Pression | 0 à 60 kPa | Borne numérique provisoire | CdC §8 | 4 |
| H09 | q3 = 0,67·q2 | — | Simplification (visualisation seulement) | CdC §7.1, R6 | 1 |
| H10 | x = reff·q | — | Hypothèse de modélisation | Claude | 4 |
| H11 | 1 actionneur par articulation | — | Hypothèse de modélisation | Claude | 4 |
| H12 | Actionneur unidirectionnel (P ≥ 0), extension passive | — | Hypothèse de modélisation | Claude | 4 |
| H13 | Plage des angles | q ≥ 0 (pas d'hyperextension) | Simplification | Claude | 2 |
| H14 | Repère | MCP à l'origine, x le long du métacarpe, y vers la paume | Convention | Claude | 2 |
| H15 | Butée articulaire | Saturation de q + vitesse sortante annulée (choc inélastique) | Simplification | Claude | 3 |
| H16 | Position de repos q0 | [0 0] rad (doigt tendu) | Hypothèse | Claude | 3 |
| H17 | Modèle dynamique | J, B, K diagonaux : pas de couplage MCP-PIP, pas de gravité | Simplification CdC §7.2 | CdC §7.2 | 3 |
| H18 | Intégration | RK4 à pas fixe, dt = 1 ms | Choix numérique | Claude | 3 |
| H19 | Ka, Ba (raideur et amortissement propres de l'actionneur) | 0 | Absents du CdC ; effet supposé inclus dans K, B du doigt | Claude | 4 |
| H20 | Commande de pression (boucle ouverte) | Maintenue constante sur chaque pas (dt = 1 ms), puis saturée | Simplification ; remplacée par H23 avec le contrôleur PD | Claude | 4 |
| H21 | Modèle utilisateur | τh = ρ·τreq (dynamique du doigt inversée), ρ = 0,4 (affaibli) | Hypothèse arbitraire, variée en T3 | Claude | 5 |
| H22 | Gains PD | Kp = 0,10 N·m/rad ; Kd = 0,03 N·m·s/rad | Valeurs de départ (analyse de stabilité à la main) | Claude | 5 |
| H23 | Échantillonnage | Angle 100 Hz ; vitesse par différence arrière filtrée (τf = 10 ms) ; pression 50 Hz | CdC §8 + choix de filtre | CdC §8, Claude | 5 |
| H24 | Trajectoire de référence | Cosinus relevé, qpk = [45° 60°], Tc = 4 s | Hypothèse de scénario | Claude | 5 |
| H25 | Loi adaptative | Kp = sat(Kmin + α·\|e\|), Kmin = 0,10, Kmax = 0,20 N·m/rad, α = 1,0 N·m/rad², pente max 1,0 N·m/rad/s | Valeurs de départ ; Kmax plafonné par la marge de phase (retard Tp) | Claude | 6 |
| H26 | Kd | Fixe (0,03 N·m·s/rad) dans l'adaptatif | CdC §7.5 (seul Kp varie) | CdC §7.5 | 6 |
| H27 | Indicateurs d'échelon | Montée 10-90 %, établissement ±2 %, dépassement : tous relatifs à la valeur finale ; erreur statique séparée | Choix de définition (pas d'action intégrale) | Claude | 6 |
| H28 | Scénarios de résistance (T3) | Balayage ρ ∈ {1…0} ; fatigue ρ(t) = 0,8 − 0,075·t ; perturbation −0,01 N·m, impulsion cosinus de 1 s à t = 1 s | Scénarios arbitraires, à justifier comme « illustratifs » | Claude | 6 |
| H29 | Paramètres haptiques | Kh = 0,05 N·m/rad ; Bh = 0,005 N·m·s/rad ; τhmax = 0,04 N·m | Absents du CdC ; choix de rendu arbitraires | Claude | 7 |
| H30 | Nature du signal haptique | Calculé a posteriori sur la simulation, jamais réinjecté ; aucune sensation physique | CdC §6.2, §7.6 | CdC | 7 |
| H31 | Capteur d'effort virtuel | τint = r_eff·Aeff·P échantillonnée à 50 Hz (exact si Ka = Ba = 0) | Choix de modélisation | Claude, H19 | 7 |
| H32 | Dashboard | Rejeu de résultats exportés (CSV), pas de simulation temps réel ; indicateurs recalculés en Python pour recoupement | Choix d'architecture V2 | Claude | 7 |
| H33 | Étude de sensibilité | Un paramètre varié à la fois ; couple utilisateur nominal fixe ; contrôleur basé sur le modèle d'actionneur nominal | Choix d'étude | Claude | 8 |
| H34 | Variante Kd = 0,06 | Mesurée sur l'échelon et la trajectoire cosinus seulement | Choix d'étude | Claude | 8 |