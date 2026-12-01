'use strict';
// ============================================================================
// LOGICIEL DE SIMULATION CINÉMATIQUE — MÉCANISMES PLANS
// Conforme norme ISO 3952 / NF EN 23952
// Usage pédagogique BUT GMP — Sciences de l'Ingénieur
// ============================================================================
// Architecture :
//   SECTION 1 — Constantes et utilitaires mathématiques
//   SECTION 2 — Moteur cinématique (solveurs, mobilité, contraintes)
//   SECTION 3 — Définitions des mécanismes (paramètres, validation)
//   SECTION 4 — Rendu graphique (Canvas 2D, symboles ISO 3952)
//   SECTION 5 — Traceur de graphiques (position/vitesse/accélération)
//   SECTION 6 — Contrôleur d'animation (requestAnimationFrame)
//   SECTION 7 — Interface utilisateur (contrôles, export, pan/zoom)
//   SECTION 8 — Initialisation et tests de validation numérique
// ============================================================================


// ============================================================================
// SECTION 1 — CONSTANTES ET UTILITAIRES MATHÉMATIQUES
// ============================================================================

const DEG2RAD = Math.PI / 180;
const RAD2DEG = 180 / Math.PI;
const TWO_PI = 2 * Math.PI;
const EPSILON = 1e-6; // Tolérance de convergence pour vérification des contraintes

/** Conversion degrés → radians */
function toRad(deg) { return deg * DEG2RAD; }

/** Conversion radians → degrés */
function toDeg(rad) { return rad * RAD2DEG; }

/** Limiter une valeur entre min et max */
function clamp(val, min, max) { return Math.min(Math.max(val, min), max); }

/** Formater un nombre avec n décimales */
function fmt(val, n = 2) { return val.toFixed(n); }

/** Normaliser un angle dans [-π, π] */
function normalizeAngle(a) {
    while (a > Math.PI) a -= TWO_PI;
    while (a < -Math.PI) a += TWO_PI;
    return a;
}

// Couleurs normalisées pour les pièces (classes d'équivalence)
const PIECE_COLORS = [
    '#6e7681', // 0 = bâti (gris)
    '#58a6ff', // 1 = manivelle (bleu)
    '#f85149', // 2 = bielle/coupleur (rouge)
    '#3fb950', // 3 = piston/balancier (vert)
    '#d29922', // 4 = pièce 4 (orange)
    '#bc8cff', // 5 = violet
];

// Thèmes du Canvas de visualisation
const CANVAS_THEMES = {
    light: {
        bg: '#fafafa',
        gridMajor: '#bdbdbd',
        gridMinor: '#e0e0e0',
        axes: '#333333',
        text: '#333333',
        groundHatch: '#555555',
        pivotFill: '#ffffff',
        dimension: '#666666'
    },
    dark: {
        bg: '#0d1117',
        gridMajor: '#30363d',
        gridMinor: '#161b22',
        axes: '#8b949e',
        text: '#c9d1d9',
        groundHatch: '#484f58',
        pivotFill: '#161b22',
        dimension: '#8b949e'
    }
};


// ============================================================================
// SECTION 2 — MOTEUR CINÉMATIQUE (pur, sans DOM, testable indépendamment)
// ============================================================================

// --------------------------------------------------------------------------
// 2.1 Calcul de mobilité — Formule de Grübler/Kutzbach plane
// m = 3(n-1) - 2·Lc - Lr
// n = nombre de pièces (bâti inclus)
// Lc = nombre de liaisons à 1 ddl (pivot, glissière)
// Lr = nombre de liaisons à 2 ddl (pivot glissant)
// --------------------------------------------------------------------------
function computeMobility(n, Lc, Lr = 0) {
    return 3 * (n - 1) - 2 * Lc - Lr;
}

// --------------------------------------------------------------------------
// 2.2 Solveur BIELLE-MANIVELLE (slider-crank) — Méthode analytique
// --------------------------------------------------------------------------
// Schéma : O (pivot fixe) → A (pivot mobile) → B (pivot-glissant sur axe x)
//   Manivelle OA : longueur r, angle θ par rapport à l'axe x
//   Bielle AB : longueur L
//   Coulisseau B : se déplace sur l'axe x (y_B = 0)
//
// Fermeture géométrique (boucle vectorielle OA + AB = OB) :
//   Projection x : r·cos(θ) + L·cos(φ) = x_B
//   Projection y : r·sin(θ) + L·sin(φ) = 0
//
// Résolution analytique :
//   sin(φ) = -r·sin(θ) / L
//   x_B(θ) = r·cos(θ) + √(L² - r²·sin²(θ))
//
// Vitesse du piston (ω = dθ/dt, vitesse angulaire constante) :
//   v_B = dx/dt = -r·ω·[sin(θ) + r·sin(2θ) / (2·√(L² - r²·sin²(θ)))]
//
// Accélération du piston :
//   a_B = d²x/dt² = -r·ω²·[cos(θ) + r·(4·cos(2θ)·D + r²·sin²(2θ)) / (4·D^(3/2))]
//   où D = L² - r²·sin²(θ)
// --------------------------------------------------------------------------
function solveSliderCrank(r, L, theta, omega) {
    const sinT = Math.sin(theta);
    const cosT = Math.cos(theta);
    const sin2T = Math.sin(2 * theta);
    const cos2T = Math.cos(2 * theta);

    // D = L² - r²·sin²(θ) — discriminant géométrique
    const D = L * L - r * r * sinT * sinT;
    if (D < 0) return null; // Configuration géométriquement impossible

    const sqrtD = Math.sqrt(D);

    // Position du piston (projection x)
    const xB = r * cosT + sqrtD;

    // Angle de la bielle
    const phi = Math.asin(clamp(-r * sinT / L, -1, 1));

    // Position du point A (fin de manivelle)
    const Ax = r * cosT;
    const Ay = r * sinT;

    // Vitesse du piston : v = dx/dθ · ω
    const dxdtheta = -r * (sinT + r * sin2T / (2 * sqrtD));
    const vB = dxdtheta * omega;

    // Accélération du piston : a = d²x/dθ² · ω²
    // d²x/dθ² = -r·[cos(θ) + r·(4·cos(2θ)·D + r²·sin²(2θ)) / (4·D^(3/2))]
    const d2xdtheta2 = -r * (cosT + r * (4 * cos2T * D + r * r * sin2T * sin2T) / (4 * D * sqrtD));
    const aB = d2xdtheta2 * omega * omega;

    // Vitesse angulaire de la bielle (dφ/dt)
    const omegaBielle = -r * omega * cosT / (L * Math.cos(phi));

    // Vitesses des points clés
    const vAx = -r * omega * sinT;
    const vAy = r * omega * cosT;

    // Point milieu de la bielle (pour trajectoire)
    const Mx = (Ax + xB) / 2;
    const My = Ay / 2;

    // Vérification de la contrainte : distance AB doit valoir L
    const residual = Math.abs(Math.sqrt((Ax - xB) * (Ax - xB) + Ay * Ay) - L);

    return {
        // Positions
        xB, phi,
        points: {
            O: { x: 0, y: 0 },
            A: { x: Ax, y: Ay },
            B: { x: xB, y: 0 },
            M: { x: Mx, y: My }
        },
        // Vitesses
        vB, aB,
        velocities: {
            A: { x: vAx, y: vAy },
            B: { x: vB, y: 0 },
            M: { x: (vAx + vB) / 2, y: vAy / 2 }
        },
        // Vitesses angulaires
        omegaBielle,
        // Validation
        valid: D >= 0 && residual < EPSILON * 100,
        residual
    };
}

// --------------------------------------------------------------------------
// 2.3 Solveur QUADRILATÈRE ARTICULÉ (four-bar linkage) — Freudenstein
// --------------------------------------------------------------------------
// Schéma : O₂ (pivot fixe) — a₂ (manivelle) — A (pivot) — a₃ (coupleur)
//          — B (pivot) — a₄ (balancier) — O₄ (pivot fixe)
//   Bâti O₂O₄ : longueur a₁ (sur l'axe x, O₂ à l'origine)
//   Manivelle : longueur a₂, angle θ₂ (entrée)
//   Coupleur : longueur a₃, angle θ₃ (calculé)
//   Balancier : longueur a₄, angle θ₄ (calculé)
//
// Fermeture géométrique :
//   a₂·cos(θ₂) + a₃·cos(θ₃) = a₁ + a₄·cos(θ₄)
//   a₂·sin(θ₂) + a₃·sin(θ₃) = a₄·sin(θ₄)
//
// Élimination de θ₃ → Équation de Freudenstein :
//   A·cos(θ₄) + B·sin(θ₄) + C = 0
//   A = 2·a₄·(a₁ - a₂·cos(θ₂))
//   B = -2·a₂·a₄·sin(θ₂)
//   C = a₁² + a₂² - a₃² + a₄² - 2·a₁·a₂·cos(θ₂)
//
// Substitution tan(θ₄/2) = t :
//   (C - A)·t² + 2B·t + (A + C) = 0
//   t = (-B ± √(A² + B² - C²)) / (C - A)
//   θ₄ = 2·arctan(t)
//
// Puis θ₃ = atan2(a₄·sin(θ₄) - a₂·sin(θ₂), a₁ + a₄·cos(θ₄) - a₂·cos(θ₂))
// --------------------------------------------------------------------------
function solveFourBar(a1, a2, a3, a4, theta2, omega2, config = 1) {
    const s2 = Math.sin(theta2), c2 = Math.cos(theta2);

    // Coefficients de l'équation de Freudenstein
    const A = 2 * a4 * (a1 - a2 * c2);
    const B = -2 * a2 * a4 * s2;
    const C = a1 * a1 + a2 * a2 - a3 * a3 + a4 * a4 - 2 * a1 * a2 * c2;

    // Discriminant pour la substitution tan(θ₄/2)
    const disc = A * A + B * B - C * C;

    if (disc < 0) {
        // Pas de solution : mécanisme bloqué à cette position
        return null;
    }

    const sqrtDisc = Math.sqrt(disc);

    // Deux solutions (configurations ouverte/croisée)
    // config = 1 → signe −, config = -1 → signe +
    const t = (-B + config * sqrtDisc) / (C - A);

    // Éviter la division par zéro (cas dégénéré)
    if (!isFinite(t)) return null;

    const theta4 = 2 * Math.atan(t);

    // Calcul de θ₃ à partir de la fermeture
    const s4 = Math.sin(theta4), c4 = Math.cos(theta4);
    const theta3 = Math.atan2(
        a4 * s4 - a2 * s2,
        a1 + a4 * c4 - a2 * c2
    );
    const s3 = Math.sin(theta3), c3 = Math.cos(theta3);

    // --- Analyse des vitesses ---
    // Système linéaire 2×2 pour ω₃ et ω₄ :
    // | -a₃·sinθ₃   a₄·sinθ₄ | | ω₃ |   | a₂·ω₂·sinθ₂ |
    // |  a₃·cosθ₃  -a₄·cosθ₄ | | ω₄ | = | -a₂·ω₂·cosθ₂|
    const det = a3 * a4 * Math.sin(theta3 - theta4);
    let omega3 = 0, omega4 = 0;
    let alpha3 = 0, alpha4 = 0;

    if (Math.abs(det) > EPSILON) {
        omega3 = a2 * omega2 * Math.sin(theta4 - theta2) / (a3 * Math.sin(theta3 - theta4));
        omega4 = a2 * omega2 * Math.sin(theta3 - theta2) / (a4 * Math.sin(theta3 - theta4));

        // --- Analyse des accélérations (α₂ = 0 pour vitesse d'entrée constante) ---
        // Même matrice, second membre différent :
        const rhs1 = a2 * omega2 * omega2 * c2 + a3 * omega3 * omega3 * c3 - a4 * omega4 * omega4 * c4;
        const rhs2 = a2 * omega2 * omega2 * s2 + a3 * omega3 * omega3 * s3 - a4 * omega4 * omega4 * s4;

        alpha3 = (-a4 * c4 * rhs1 + a4 * s4 * rhs2) / det;
        alpha4 = (-a3 * s3 * rhs2 - a3 * c3 * rhs1) / det;
    }

    // Positions des points
    const Ax = a2 * c2;
    const Ay = a2 * s2;
    const Bx = a1 + a4 * c4;
    const By = a4 * s4;

    // Vitesses des points
    const vAx = -a2 * omega2 * s2;
    const vAy = a2 * omega2 * c2;
    const vBx = -a4 * omega4 * s4;
    const vBy = a4 * omega4 * c4;

    // Point milieu du coupleur (pour trajectoire / coupler curve)
    const Mx = (Ax + Bx) / 2;
    const My = (Ay + By) / 2;
    const vMx = (vAx + vBx) / 2;
    const vMy = (vAy + vBy) / 2;

    // Vérification de la contrainte : distance AB doit valoir a₃
    const abDist = Math.sqrt((Bx - Ax) * (Bx - Ax) + (By - Ay) * (By - Ay));
    const residual = Math.abs(abDist - a3);

    return {
        theta3, theta4,
        omega3, omega4,
        alpha3, alpha4,
        points: {
            O2: { x: 0, y: 0 },
            A: { x: Ax, y: Ay },
            B: { x: Bx, y: By },
            O4: { x: a1, y: 0 },
            M: { x: Mx, y: My }
        },
        velocities: {
            A: { x: vAx, y: vAy },
            B: { x: vBx, y: vBy },
            M: { x: vMx, y: vMy }
        },
        valid: disc >= 0 && residual < 0.1,
        residual
    };
}

// --------------------------------------------------------------------------
// 2.4 Classification de Grashof pour quadrilatère articulé
// --------------------------------------------------------------------------
// Condition de Grashof : s + l ≤ p + q
// s = plus petit maillon, l = plus grand, p et q = intermédiaires
// Si satisfaite : au moins un maillon peut faire un tour complet
// --------------------------------------------------------------------------
function classifyGrashof(a1, a2, a3, a4) {
    const lengths = [
        { name: 'bâti (a₁)', val: a1, idx: 0 },
        { name: 'manivelle (a₂)', val: a2, idx: 1 },
        { name: 'coupleur (a₃)', val: a3, idx: 2 },
        { name: 'balancier (a₄)', val: a4, idx: 3 }
    ];
    const sorted = [...lengths].sort((a, b) => a.val - b.val);
    const s = sorted[0].val, l = sorted[3].val;
    const p = sorted[1].val, q = sorted[2].val;

    const isGrashof = (s + l) <= (p + q);
    const isEqual = Math.abs((s + l) - (p + q)) < EPSILON;

    let type = '';
    let description = '';

    if (!isGrashof) {
        type = 'non-grashof';
        description = 'Non-Grashof : double balancier (aucune barre ne fait un tour complet)';
    } else if (isEqual) {
        type = 'grashof-special';
        description = 'Cas limite de Grashof (s+l = p+q) : positions singulières possibles';
    } else {
        // Identifier quelle barre est la plus courte
        const shortestIdx = sorted[0].idx;
        if (shortestIdx === 0) {
            type = 'double-manivelle';
            description = 'Double manivelle (drag link) : le bâti est le plus court';
        } else if (shortestIdx === 1) {
            type = 'manivelle-balancier';
            description = 'Manivelle-balancier (crank-rocker) : la manivelle est le plus court';
        } else if (shortestIdx === 3) {
            type = 'manivelle-balancier';
            description = 'Manivelle-balancier inversé : le balancier est le plus court';
        } else {
            type = 'double-balancier-grashof';
            description = 'Double balancier (Grashof) : le coupleur est le plus court';
        }
    }

    return { isGrashof, type, description, s, l, p, q };
}

// --------------------------------------------------------------------------
// 2.5 Solveur TRAIN D'ENGRENAGES
// --------------------------------------------------------------------------
// Rapport de transmission (engrenages externes) :
//   2 roues : i = ω₂/ω₁ = -Z₁/Z₂  (signe - = rotation inversée)
//   3 roues : i = ω₃/ω₁ = (-Z₁/Z₂)·(-Z₂/Z₃) = Z₁/Z₃
// --------------------------------------------------------------------------
function solveGearTrain(Z1, Z2, Z3, theta1, omega1, module_m) {
    const R1 = module_m * Z1 / 2; // Rayon primitif roue 1
    const R2 = module_m * Z2 / 2; // Rayon primitif roue 2

    // Rapport de transmission 2 roues
    const ratio12 = -Z1 / Z2;
    const omega2 = omega1 * ratio12;
    const theta2Offset = -theta1 * Z1 / Z2; // Phase d'engrènement

    let R3 = 0, omega3 = 0, theta3Offset = 0, ratio13 = 0;
    const hasThird = Z3 > 0;

    if (hasThird) {
        R3 = module_m * Z3 / 2;
        ratio13 = Z1 / Z3; // Le signe s'annule avec 3 roues
        omega3 = omega1 * ratio13;
        theta3Offset = theta1 * Z1 / Z3;
    }

    // Entraxes
    const entraxe12 = R1 + R2;
    const entraxe23 = hasThird ? R2 + R3 : 0;

    // Points de trajectoire (sur les diamètres primitifs)
    const P1x = R1 * Math.cos(theta1);
    const P1y = R1 * Math.sin(theta1);

    const theta2 = theta1 * ratio12;
    const P2x = entraxe12 + R2 * Math.cos(theta2);
    const P2y = R2 * Math.sin(theta2);

    const points = {
        O1: { x: 0, y: 0 },
        O2: { x: entraxe12, y: 0 },
        P1: { x: P1x, y: P1y },
        P2: { x: P2x, y: P2y }
    };

    const velocities = {
        P1: { x: -R1 * omega1 * Math.sin(theta1), y: R1 * omega1 * Math.cos(theta1) },
        P2: { x: -R2 * omega2 * Math.sin(theta2), y: R2 * omega2 * Math.cos(theta2) }
    };

    if (hasThird) {
        const theta3 = theta2 * (-Z2 / Z3);
        const P3x = entraxe12 + entraxe23 + R3 * Math.cos(theta3);
        const P3y = R3 * Math.sin(theta3);
        points.O3 = { x: entraxe12 + entraxe23, y: 0 };
        points.P3 = { x: P3x, y: P3y };
        velocities.P3 = { x: -R3 * omega3 * Math.sin(theta3), y: R3 * omega3 * Math.cos(theta3) };
    }

    return {
        R1, R2, R3,
        omega1, omega2, omega3,
        ratio12, ratio13,
        entraxe12, entraxe23,
        theta1, theta2Offset, theta3Offset,
        hasThird,
        points,
        velocities,
        valid: true,
        residual: 0
    };
}

// --------------------------------------------------------------------------
// 2.6 Solveur PIGNON-CRÉMAILLÈRE
// --------------------------------------------------------------------------
// Roulement sans glissement : X = R·θ, V = R·ω
// R = rayon primitif = m·Z/2
// --------------------------------------------------------------------------
function solveRackPinion(Z, module_m, theta, omega) {
    const R = module_m * Z / 2;
    const X = R * theta;    // Déplacement linéaire de la crémaillère
    const V = R * omega;    // Vitesse linéaire
    const A = 0;            // Accélération (nulle si ω constant)

    const P1x = R * Math.cos(theta);
    const P1y = R * Math.sin(theta);
    const P2x = -X;
    const P2y = -R; // Crémaillère en y = -R

    return {
        R, X, V, A,
        theta, omega,
        points: {
            O: { x: 0, y: 0 },
            P1: { x: P1x, y: P1y },
            P2: { x: P2x, y: P2y }
        },
        velocities: {
            P1: { x: -R * omega * Math.sin(theta), y: R * omega * Math.cos(theta) },
            P2: { x: -V, y: 0 }
        },
        valid: true,
        residual: 0
    };
}

// --------------------------------------------------------------------------
// 2.7 Solveur EXCENTRIQUE (came circulaire excentrée)
// --------------------------------------------------------------------------
// Disque de rayon R dont le centre est décalé de e par rapport à l'axe
// de rotation. Suiveur plat en translation verticale.
//   Levée : h(θ) = e·(1 - cos(θ))
//   Vitesse : dh/dt = e·ω·sin(θ)
//   Accélération : d²h/dt² = e·ω²·cos(θ)
// --------------------------------------------------------------------------
function solveEccentric(e, R, theta, omega) {
    const h = e * (1 - Math.cos(theta));
    const v = e * omega * Math.sin(theta);
    const a = e * omega * omega * Math.cos(theta);

    // Position du centre du disque
    const cx = e * Math.cos(theta);
    const cy = e * Math.sin(theta);

    return {
        h, v, a,
        center: { x: cx, y: cy },
        R, e,
        followerY: R + h,
        valid: true,
        residual: 0
    };
}

// --------------------------------------------------------------------------
// 2.8 Solveur CAME ET GALET (profil paramétrable)
// --------------------------------------------------------------------------
// Lois de levée implémentées :
//   Harmonique  : h(θ) = H/2·(1 - cos(π·θ/β))
//   Cycloïdale  : h(θ) = H·(θ/β - sin(2π·θ/β)/(2π))
//   Polynomiale 3-4-5 : h(θ) = H·(10·(θ/β)³ - 15·(θ/β)⁴ + 6·(θ/β)⁵)
//
// Phase complète sur 360° :
//   [0, β₁]     : montée (rise)
//   [β₁, β₂]    : repos haut (dwell)
//   [β₂, β₃]    : descente (return)
//   [β₃, 360°]  : repos bas (dwell)
// --------------------------------------------------------------------------
function camLiftLaw(type, tau, H) {
    // tau = fraction normalisée dans la phase [0, 1]
    tau = clamp(tau, 0, 1);
    switch (type) {
        case 'harmonic':
            return {
                h: H / 2 * (1 - Math.cos(Math.PI * tau)),
                dh: H / 2 * Math.PI * Math.sin(Math.PI * tau),
                d2h: H / 2 * Math.PI * Math.PI * Math.cos(Math.PI * tau)
            };
        case 'cycloidal':
            return {
                h: H * (tau - Math.sin(TWO_PI * tau) / TWO_PI),
                dh: H * (1 - Math.cos(TWO_PI * tau)),
                d2h: H * TWO_PI * Math.sin(TWO_PI * tau)
            };
        case 'polynomial345': {
            const t2 = tau * tau, t3 = t2 * tau, t4 = t3 * tau, t5 = t4 * tau;
            return {
                h: H * (10 * t3 - 15 * t4 + 6 * t5),
                dh: H * (30 * t2 - 60 * t3 + 30 * t4),
                d2h: H * (60 * tau - 180 * t2 + 120 * t3)
            };
        }
        default:
            return { h: 0, dh: 0, d2h: 0 };
    }
}

function solveCamFollower(Rb, Rg, H, betaRise, betaDwell1, betaFall, liftType, theta, omega) {
    // betaRise, betaDwell1, betaFall en radians
    // betaDwell2 = 2π - betaRise - betaDwell1 - betaFall
    const betaDwell2 = TWO_PI - betaRise - betaDwell1 - betaFall;
    let thetaMod = ((theta % TWO_PI) + TWO_PI) % TWO_PI;

    let h = 0, dh = 0, d2h = 0;

    if (thetaMod < betaRise) {
        // Phase de montée
        const tau = thetaMod / betaRise;
        const lift = camLiftLaw(liftType, tau, H);
        h = lift.h;
        dh = lift.dh / betaRise;
        d2h = lift.d2h / (betaRise * betaRise);
    } else if (thetaMod < betaRise + betaDwell1) {
        // Repos haut
        h = H; dh = 0; d2h = 0;
    } else if (thetaMod < betaRise + betaDwell1 + betaFall) {
        // Phase de descente (loi inversée)
        const tau = (thetaMod - betaRise - betaDwell1) / betaFall;
        const lift = camLiftLaw(liftType, tau, H);
        h = H - lift.h;
        dh = -lift.dh / betaFall;
        d2h = -lift.d2h / (betaFall * betaFall);
    } else {
        // Repos bas
        h = 0; dh = 0; d2h = 0;
    }

    const v = dh * omega;
    const a = d2h * omega * omega;

    // Calcul du profil de came (pour le rendu)
    const followerY = Rb + Rg + h;

    return {
        h, v, a,
        followerY,
        Rb, Rg, H,
        liftType,
        valid: true,
        residual: 0
    };
}

// Calculer le profil de la came (série de points pour le dessin)
function computeCamProfile(Rb, Rg, H, betaRise, betaDwell1, betaFall, liftType, nPoints = 360) {
    const profile = [];
    for (let i = 0; i <= nPoints; i++) {
        const angle = (i / nPoints) * TWO_PI;
        const result = solveCamFollower(Rb, Rg, H, betaRise, betaDwell1, betaFall, liftType, angle, 0);
        // Le rayon du profil de came à cet angle (vu dans le référentiel de la came)
        // = Rb + h(θ) (profil primitif, sans offset du galet)
        const rPrim = Rb + result.h;
        // Profil réel = profil primitif (le galet roule dessus)
        profile.push({ angle, r: rPrim, h: result.h });
    }
    return profile;
}


// ============================================================================
// SECTION 3 — DÉFINITIONS DES MÉCANISMES
// ============================================================================

const MECHANISMS = {
    'slider-crank': {
        name: 'Bielle-Manivelle',
        description: 'Manivelle + bielle + coulisseau (pivot-pivot-glissière)',
        mobility: { n: 4, Lc: 4, Lr: 0, expected: 1 },
        pieces: ['Bâti (0)', 'Manivelle (1)', 'Bielle (2)', 'Piston (3)'],
        joints: ['Pivot O (0-1)', 'Pivot A (1-2)', 'Pivot B (2-3)', 'Glissière (0-3)'],
        params: [
            { id: 'r', label: 'Rayon manivelle (r)', unit: 'mm', min: 5, max: 200, default: 50, step: 1 },
            { id: 'L', label: 'Longueur bielle (L)', unit: 'mm', min: 10, max: 500, default: 150, step: 1 },
            { id: 'omega', label: 'Vitesse angulaire (ω)', unit: 'tr/min', min: 1, max: 600, default: 60, step: 1 }
        ],
        trackablePoints: [
            { id: 'A', label: 'Point A (pivot manivelle-bielle)' },
            { id: 'B', label: 'Point B (piston)' },
            { id: 'M', label: 'Point M (milieu bielle)' }
        ],
        validate(p) {
            if (p.L <= p.r) return { valid: false, msg: `La bielle (L=${p.L}mm) doit être plus longue que la manivelle (r=${p.r}mm) pour que le mécanisme puisse fonctionner.` };
            return { valid: true };
        },
        graphLabels: {
            position: { label: 'Position piston x', unit: 'mm' },
            velocity: { label: 'Vitesse piston v', unit: 'mm/s' },
            acceleration: { label: 'Accélération piston a', unit: 'mm/s²' }
        }
    },

    'four-bar': {
        name: 'Quadrilatère Articulé',
        description: '4 barres, 4 liaisons pivot — Grashof / Freudenstein',
        mobility: { n: 4, Lc: 4, Lr: 0, expected: 1 },
        pieces: ['Bâti (0)', 'Manivelle (1)', 'Coupleur (2)', 'Balancier (3)'],
        joints: ['Pivot O₂ (0-1)', 'Pivot A (1-2)', 'Pivot B (2-3)', 'Pivot O₄ (0-3)'],
        params: [
            { id: 'a1', label: 'Bâti (a₁)', unit: 'mm', min: 10, max: 400, default: 100, step: 1 },
            { id: 'a2', label: 'Manivelle (a₂)', unit: 'mm', min: 5, max: 300, default: 30, step: 1 },
            { id: 'a3', label: 'Coupleur (a₃)', unit: 'mm', min: 10, max: 400, default: 80, step: 1 },
            { id: 'a4', label: 'Balancier (a₄)', unit: 'mm', min: 10, max: 400, default: 70, step: 1 },
            { id: 'omega', label: 'Vitesse angulaire (ω₂)', unit: 'tr/min', min: 1, max: 300, default: 30, step: 1 }
        ],
        trackablePoints: [
            { id: 'A', label: 'Point A (pivot manivelle-coupleur)' },
            { id: 'B', label: 'Point B (pivot coupleur-balancier)' },
            { id: 'M', label: 'Point M (milieu coupleur)' }
        ],
        validate(p) {
            const vals = [p.a1, p.a2, p.a3, p.a4];
            const maxL = Math.max(...vals);
            const sum = vals.reduce((a, b) => a + b, 0);
            if (maxL >= sum - maxL) return { valid: false, msg: 'Configuration impossible : la somme des 3 plus courtes barres doit être supérieure à la plus longue.' };
            return { valid: true };
        },
        graphLabels: {
            position: { label: 'Angle balancier θ₄', unit: '°' },
            velocity: { label: 'Vitesse ang. ω₄', unit: 'rad/s' },
            acceleration: { label: 'Accél. ang. α₄', unit: 'rad/s²' }
        }
    },

    'gear-train': {
        name: 'Train d\'Engrenages',
        description: '2 ou 3 roues dentées — rapport de transmission',
        mobility: { n: 3, Lc: 2, Lr: 1, expected: 1 },
        pieces: ['Bâti (0)', 'Roue 1 (1)', 'Roue 2 (2)'],
        joints: ['Pivot 1 (0-1)', 'Pivot 2 (0-2)', 'Engr. (1-2)'],
        params: [
            { id: 'Z1', label: 'Dents roue 1 (Z₁)', unit: '', min: 8, max: 100, default: 20, step: 1 },
            { id: 'Z2', label: 'Dents roue 2 (Z₂)', unit: '', min: 8, max: 100, default: 40, step: 1 },
            { id: 'Z3', label: 'Dents roue 3 (Z₃, 0=aucune)', unit: '', min: 0, max: 100, default: 0, step: 1 },
            { id: 'module_m', label: 'Module (m)', unit: 'mm', min: 0.5, max: 10, default: 2, step: 0.5 },
            { id: 'omega', label: 'Vitesse roue 1 (ω₁)', unit: 'tr/min', min: 1, max: 300, default: 60, step: 1 }
        ],
        trackablePoints: [
            { id: 'P1', label: 'Point P1 (périphérie roue 1)' },
            { id: 'P2', label: 'Point P2 (périphérie roue 2)' },
            { id: 'P3', label: 'Point P3 (périphérie roue 3)' }
        ],
        validate(p) { return { valid: true }; },
        graphLabels: {
            position: { label: 'Angle roue 2 θ₂', unit: '°' },
            velocity: { label: 'Vitesse ω₂', unit: 'tr/min' },
            acceleration: { label: 'Rapport i', unit: '' }
        }
    },

    'rack-pinion': {
        name: 'Pignon-Crémaillère',
        description: 'Transformation rotation ↔ translation',
        mobility: { n: 3, Lc: 2, Lr: 1, expected: 1 },
        pieces: ['Bâti (0)', 'Pignon (1)', 'Crémaillère (2)'],
        joints: ['Pivot (0-1)', 'Glissière (0-2)', 'Contact RSG (1-2)'],
        params: [
            { id: 'Z', label: 'Nombre de dents (Z)', unit: '', min: 8, max: 60, default: 20, step: 1 },
            { id: 'module_m', label: 'Module (m)', unit: 'mm', min: 0.5, max: 10, default: 2, step: 0.5 },
            { id: 'omega', label: 'Vitesse pignon (ω)', unit: 'tr/min', min: 1, max: 300, default: 30, step: 1 }
        ],
        trackablePoints: [
            { id: 'P1', label: 'Point P1 (périphérie pignon)' },
            { id: 'P2', label: 'Point P2 (crémaillère)' }
        ],
        validate(p) { return { valid: true }; },
        graphLabels: {
            position: { label: 'Déplacement X', unit: 'mm' },
            velocity: { label: 'Vitesse V', unit: 'mm/s' },
            acceleration: { label: 'Accélération', unit: 'mm/s²' }
        }
    },

    'eccentric': {
        name: 'Excentrique',
        description: 'Came circulaire excentrée + suiveur plat',
        mobility: { n: 3, Lc: 2, Lr: 1, expected: 1 },
        pieces: ['Bâti (0)', 'Disque (1)', 'Suiveur (2)'],
        joints: ['Pivot (0-1)', 'Glissière (0-2)', 'Contact (1-2)'],
        params: [
            { id: 'e', label: 'Excentricité (e)', unit: 'mm', min: 1, max: 100, default: 20, step: 1 },
            { id: 'R', label: 'Rayon disque (R)', unit: 'mm', min: 10, max: 200, default: 60, step: 1 },
            { id: 'omega', label: 'Vitesse angulaire (ω)', unit: 'tr/min', min: 1, max: 300, default: 60, step: 1 }
        ],
        trackablePoints: [
            { id: 'center', label: 'Centre du disque' }
        ],
        validate(p) {
            if (p.e >= p.R) return { valid: false, msg: 'L\'excentricité doit être inférieure au rayon du disque.' };
            return { valid: true };
        },
        graphLabels: {
            position: { label: 'Levée h', unit: 'mm' },
            velocity: { label: 'Vitesse v', unit: 'mm/s' },
            acceleration: { label: 'Accélération a', unit: 'mm/s²' }
        }
    },

    'cam-follower': {
        name: 'Came et Galet',
        description: 'Came à profil paramétrable + suiveur à galet',
        mobility: { n: 3, Lc: 2, Lr: 1, expected: 1 },
        pieces: ['Bâti (0)', 'Came (1)', 'Galet/Suiveur (2)'],
        joints: ['Pivot (0-1)', 'Glissière (0-2)', 'Contact (1-2)'],
        params: [
            { id: 'Rb', label: 'Rayon de base (Rb)', unit: 'mm', min: 10, max: 150, default: 40, step: 1 },
            { id: 'Rg', label: 'Rayon du galet (Rg)', unit: 'mm', min: 2, max: 30, default: 8, step: 1 },
            { id: 'H', label: 'Levée maximale (H)', unit: 'mm', min: 1, max: 80, default: 20, step: 1 },
            { id: 'betaRise', label: 'Angle de montée (β₁)', unit: '°', min: 30, max: 180, default: 120, step: 5 },
            { id: 'betaFall', label: 'Angle de descente (β₃)', unit: '°', min: 30, max: 180, default: 120, step: 5 },
            { id: 'liftType', label: 'Loi de levée', unit: '', min: 0, max: 2, default: 0, step: 1,
              options: ['Harmonique', 'Cycloïdale', 'Polynomiale 3-4-5'] },
            { id: 'omega', label: 'Vitesse came (ω)', unit: 'tr/min', min: 1, max: 300, default: 60, step: 1 }
        ],
        trackablePoints: [],
        validate(p) {
            const totalAngle = p.betaRise + p.betaFall;
            if (totalAngle > 360) return { valid: false, msg: 'La somme des angles de montée et descente ne peut pas dépasser 360°.' };
            return { valid: true };
        },
        graphLabels: {
            position: { label: 'Levée h', unit: 'mm' },
            velocity: { label: 'Vitesse v', unit: 'mm/s' },
            acceleration: { label: 'Accélération a', unit: 'mm/s²' }
        }
    },
    'custom': {
        name: 'Conception Libre',
        description: 'Mécanisme personnalisé libre',
        mobility: { n: 0, Lc: 0, Lr: 0, expected: 0 },
        pieces: [],
        joints: [],
        params: [
            { id: 'omega', label: 'Vitesse entrée (ω)', unit: 'tr/min', min: 1, max: 300, default: 60, step: 1 }
        ],
        trackablePoints: [],
        validate(p) {
            return { valid: true };
        },
        graphLabels: {
            position: { label: 'Déplacement', unit: 'mm' },
            velocity: { label: 'Vitesse', unit: 'mm/s' },
            acceleration: { label: 'Accélération', unit: 'mm/s²' }
        }
    }
};


// ============================================================================
// SECTION 4 — RENDU GRAPHIQUE (Canvas 2D, symboles ISO 3952)
// ============================================================================

class Renderer {
    constructor(canvas) {
        this.canvas = canvas;
        this.ctx = canvas.getContext('2d');
        // Transformation monde → écran
        this.scale = 2.0;      // px par mm
        this.offsetX = 0;      // décalage en px
        this.offsetY = 0;
        this.centerX = 0;      // centre du canvas
        this.centerY = 0;
        this.themeName = 'light';
        this.theme = CANVAS_THEMES.light;
    }

    setTheme(name) {
        this.themeName = name;
        this.theme = CANVAS_THEMES[name];
    }

    resize() {
        const rect = this.canvas.parentElement.getBoundingClientRect();
        const dpr = window.devicePixelRatio || 1;
        this.canvas.width = rect.width * dpr;
        this.canvas.height = rect.height * dpr;
        this.canvas.style.width = rect.width + 'px';
        this.canvas.style.height = rect.height + 'px';
        this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
        this.centerX = rect.width / 2;
        this.centerY = rect.height / 2;
    }

    /** Convertir coordonnées monde (mm) → écran (px) */
    toScreen(wx, wy) {
        return {
            x: this.centerX + (wx * this.scale) + this.offsetX,
            y: this.centerY - (wy * this.scale) + this.offsetY // y inversé
        };
    }

    /** Convertir écran → monde */
    toWorld(sx, sy) {
        return {
            x: (sx - this.centerX - this.offsetX) / this.scale,
            y: -(sy - this.centerY - this.offsetY) / this.scale
        };
    }

    clear() {
        const w = this.canvas.width / (window.devicePixelRatio || 1);
        const h = this.canvas.height / (window.devicePixelRatio || 1);
        this.ctx.clearRect(0, 0, w, h);
        // Fond selon le thème
        this.ctx.fillStyle = this.theme.bg;
        this.ctx.fillRect(0, 0, w, h);
    }

    // --- Grille de référence ---
    drawGrid() {
        const ctx = this.ctx;
        const w = this.canvas.width / (window.devicePixelRatio || 1);
        const h = this.canvas.height / (window.devicePixelRatio || 1);

        // Déterminer le pas de grille en mm
        let gridStep = 10; // mm
        if (this.scale < 1) gridStep = 50;
        else if (this.scale < 2) gridStep = 20;
        else if (this.scale > 5) gridStep = 5;

        const topLeft = this.toWorld(0, 0);
        const bottomRight = this.toWorld(w, h);

        const startX = Math.floor(topLeft.x / gridStep) * gridStep;
        const startY = Math.floor(bottomRight.y / gridStep) * gridStep;
        const endX = Math.ceil(bottomRight.x / gridStep) * gridStep;
        const endY = Math.ceil(topLeft.y / gridStep) * gridStep;

        ctx.save();
        ctx.lineWidth = 0.5;

        for (let x = startX; x <= endX; x += gridStep) {
            const sx = this.toScreen(x, 0).x;
            const isMajor = (x % (gridStep * 5) === 0);
            ctx.strokeStyle = isMajor ? this.theme.gridMajor : this.theme.gridMinor;
            ctx.lineWidth = isMajor ? 0.8 : 0.4;
            ctx.beginPath();
            ctx.moveTo(sx, 0);
            ctx.lineTo(sx, h);
            ctx.stroke();
        }

        for (let y = startY; y <= endY; y += gridStep) {
            const sy = this.toScreen(0, y).y;
            const isMajor = (y % (gridStep * 5) === 0);
            ctx.strokeStyle = isMajor ? this.theme.gridMajor : this.theme.gridMinor;
            ctx.lineWidth = isMajor ? 0.8 : 0.4;
            ctx.beginPath();
            ctx.moveTo(0, sy);
            ctx.lineTo(w, sy);
            ctx.stroke();
        }
        ctx.restore();
    }

    // --- Repère (O, x, y) ---
    drawAxes() {
        const ctx = this.ctx;
        const w = this.canvas.width / (window.devicePixelRatio || 1);
        const h = this.canvas.height / (window.devicePixelRatio || 1);
        const o = this.toScreen(0, 0);

        ctx.save();
        ctx.lineWidth = 1.5;
        ctx.strokeStyle = this.theme.axes;
        ctx.fillStyle = this.theme.axes;
        ctx.font = '12px "Roboto Mono", monospace';

        // Axe X
        ctx.beginPath();
        ctx.moveTo(0, o.y);
        ctx.lineTo(w, o.y);
        ctx.stroke();
        // Flèche X
        const arrX = Math.min(w - 5, o.x + 200 * this.scale);
        ctx.beginPath();
        ctx.moveTo(arrX, o.y);
        ctx.lineTo(arrX - 8, o.y - 4);
        ctx.lineTo(arrX - 8, o.y + 4);
        ctx.fill();
        ctx.fillText('x', arrX - 5, o.y - 8);

        // Axe Y
        ctx.beginPath();
        ctx.moveTo(o.x, 0);
        ctx.lineTo(o.x, h);
        ctx.stroke();
        // Flèche Y
        const arrY = Math.max(5, o.y - 200 * this.scale);
        ctx.beginPath();
        ctx.moveTo(o.x, arrY);
        ctx.lineTo(o.x - 4, arrY + 8);
        ctx.lineTo(o.x + 4, arrY + 8);
        ctx.fill();
        ctx.fillText('y', o.x + 8, arrY + 5);

        // Label O
        ctx.fillText('O', o.x + 6, o.y + 14);

        ctx.restore();
    }

    // --- Symbole PIVOT FIXE (ISO 3952) ---
    // Petit cercle plein + triangle vers le bâti + hachures
    drawFixedPivot(wx, wy, groundAngle = -Math.PI / 2) {
        const ctx = this.ctx;
        const s = this.toScreen(wx, wy);
        const r = 5; // rayon du cercle en px

        ctx.save();
        ctx.translate(s.x, s.y);
        // Rotation selon la direction du bâti
        ctx.rotate(-groundAngle - Math.PI / 2);

        // Triangle (support vers le bâti)
        ctx.beginPath();
        ctx.moveTo(-10, 6);
        ctx.lineTo(10, 6);
        ctx.lineTo(0, -2);
        ctx.closePath();
        ctx.fillStyle = this.themeName === 'dark' ? 'rgba(110,118,129,0.15)' : 'rgba(110,118,129,0.3)';
        ctx.fill();
        ctx.strokeStyle = this.theme.axes;
        ctx.lineWidth = 1.5;
        ctx.stroke();

        // Hachures du bâti (sous le triangle)
        ctx.strokeStyle = this.theme.groundHatch;
        ctx.lineWidth = 1;
        for (let i = -12; i <= 12; i += 3) {
            ctx.beginPath();
            ctx.moveTo(i, 6);
            ctx.lineTo(i - 4, 12);
            ctx.stroke();
        }
        // Ligne de base
        ctx.strokeStyle = this.theme.axes;
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        ctx.moveTo(-14, 6);
        ctx.lineTo(14, 6);
        ctx.stroke();

        // Cercle du pivot
        ctx.beginPath();
        ctx.arc(0, 0, r, 0, TWO_PI);
        ctx.fillStyle = this.theme.pivotFill;
        ctx.fill();
        ctx.strokeStyle = this.theme.axes;
        ctx.lineWidth = 1.5;
        ctx.stroke();
        // Point central
        ctx.beginPath();
        ctx.arc(0, 0, 2, 0, TWO_PI);
        ctx.fillStyle = this.theme.axes;
        ctx.fill();

        ctx.restore();
    }

    // --- Symbole PIVOT MOBILE ---
    drawMobilePivot(wx, wy) {
        const ctx = this.ctx;
        const s = this.toScreen(wx, wy);

        ctx.save();
        ctx.beginPath();
        ctx.arc(s.x, s.y, 5, 0, TWO_PI);
        ctx.fillStyle = this.theme.pivotFill;
        ctx.fill();
        ctx.strokeStyle = this.theme.axes;
        ctx.lineWidth = 1.5;
        ctx.stroke();
        ctx.beginPath();
        ctx.arc(s.x, s.y, 2, 0, TWO_PI);
        ctx.fillStyle = this.theme.axes;
        ctx.fill();
        ctx.restore();
    }

    // --- Symbole GLISSIÈRE (ISO 3952) ---
    drawSlider(wx, wy, angle = 0, length = 30) {
        const ctx = this.ctx;
        const s = this.toScreen(wx, wy);
        const hw = 10; // demi-hauteur en px
        const hl = length / 2;  // demi-longueur en px

        ctx.save();
        ctx.translate(s.x, s.y);
        ctx.rotate(-angle); // Angle inversé car y est inversé

        // Rectangle de guidage (glissière)
        ctx.strokeStyle = this.theme.axes;
        ctx.lineWidth = 1.5;
        ctx.strokeRect(-hl, -hw, length, hw * 2);

        // Hachures extérieures (bâti)
        ctx.strokeStyle = this.theme.groundHatch;
        ctx.lineWidth = 0.8;
        for (let i = -hl; i <= hl; i += 4) {
            ctx.beginPath();
            ctx.moveTo(i, -hw);
            ctx.lineTo(i - 3, -hw - 5);
            ctx.stroke();
            ctx.beginPath();
            ctx.moveTo(i, hw);
            ctx.lineTo(i + 3, hw + 5);
            ctx.stroke();
        }

        // Piston (petit rectangle intérieur)
        ctx.fillStyle = 'rgba(63,185,80,0.3)';
        ctx.fillRect(-8, -6, 16, 12);
        ctx.strokeStyle = this.theme.axes;
        ctx.lineWidth = 1;
        ctx.strokeRect(-8, -6, 16, 12);

        ctx.restore();
    }

    // --- Barre (pièce mécanique) ---
    drawBar(wx1, wy1, wx2, wy2, color, label = '', lineWidth = 3) {
        const ctx = this.ctx;
        const s1 = this.toScreen(wx1, wy1);
        const s2 = this.toScreen(wx2, wy2);

        ctx.save();
        ctx.strokeStyle = color;
        ctx.lineWidth = lineWidth;
        ctx.lineCap = 'round';
        ctx.beginPath();
        ctx.moveTo(s1.x, s1.y);
        ctx.lineTo(s2.x, s2.y);
        ctx.stroke();

        // Numéro de la pièce
        if (label) {
            const mx = (s1.x + s2.x) / 2;
            const my = (s1.y + s2.y) / 2;
            ctx.font = 'bold 11px "Inter", sans-serif';
            ctx.fillStyle = color;
            ctx.textAlign = 'center';
            ctx.textBaseline = 'middle';
            // Fond arrondi
            const tw = ctx.measureText(label).width + 8;
            ctx.fillStyle = this.theme.bg + 'd9'; // semi-transparent matching theme background
            ctx.beginPath();
            ctx.roundRect(mx - tw / 2, my - 8, tw, 16, 3);
            ctx.fill();
            ctx.fillStyle = color;
            ctx.fillText(label, mx, my);
        }

        ctx.restore();
    }

    // --- Hachures de bâti (ligne fixe) ---
    drawGround(wx1, wy1, wx2, wy2) {
        const ctx = this.ctx;
        const s1 = this.toScreen(wx1, wy1);
        const s2 = this.toScreen(wx2, wy2);
        const angle = Math.atan2(s2.y - s1.y, s2.x - s1.x);
        const len = Math.sqrt((s2.x - s1.x) ** 2 + (s2.y - s1.y) ** 2);

        ctx.save();
        ctx.translate(s1.x, s1.y);
        ctx.rotate(angle);

        // Ligne principale
        ctx.strokeStyle = this.theme.axes;
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(0, 0);
        ctx.lineTo(len, 0);
        ctx.stroke();

        // Hachures
        ctx.strokeStyle = this.theme.groundHatch;
        ctx.lineWidth = 1;
        for (let i = 0; i <= len; i += 5) {
            ctx.beginPath();
            ctx.moveTo(i, 0);
            ctx.lineTo(i - 4, 6);
            ctx.stroke();
        }

        ctx.restore();
    }

    // --- Trajectoire (trace) ---
    drawTrajectory(points, color = '#ff6b6b') {
        if (points.length < 2) return;
        const ctx = this.ctx;

        ctx.save();
        ctx.strokeStyle = color;
        ctx.lineWidth = 1.5;
        ctx.globalAlpha = 0.6;
        ctx.setLineDash([4, 2]);
        ctx.beginPath();

        const s0 = this.toScreen(points[0].x, points[0].y);
        ctx.moveTo(s0.x, s0.y);
        for (let i = 1; i < points.length; i++) {
            const s = this.toScreen(points[i].x, points[i].y);
            ctx.lineTo(s.x, s.y);
        }
        ctx.stroke();
        ctx.restore();
    }

    // --- Vecteur vitesse (flèche) ---
    drawVelocityVector(wx, wy, vx, vy, vScale = 0.3, color = '#e040fb') {
        const ctx = this.ctx;
        const s = this.toScreen(wx, wy);
        const evx = vx * vScale;
        const evy = -vy * vScale; // y inversé
        const len = Math.sqrt(evx * evx + evy * evy);
        if (len < 2) return;

        ctx.save();
        ctx.strokeStyle = color;
        ctx.fillStyle = color;
        ctx.lineWidth = 1.5;

        // Ligne
        ctx.beginPath();
        ctx.moveTo(s.x, s.y);
        ctx.lineTo(s.x + evx, s.y + evy);
        ctx.stroke();

        // Pointe de flèche
        const angle = Math.atan2(evy, evx);
        const headLen = Math.min(8, len * 0.3);
        ctx.beginPath();
        ctx.moveTo(s.x + evx, s.y + evy);
        ctx.lineTo(s.x + evx - headLen * Math.cos(angle - 0.4), s.y + evy - headLen * Math.sin(angle - 0.4));
        ctx.lineTo(s.x + evx - headLen * Math.cos(angle + 0.4), s.y + evy - headLen * Math.sin(angle + 0.4));
        ctx.closePath();
        ctx.fill();

        // Label vitesse (norme)
        const norm = Math.sqrt(vx * vx + vy * vy);
        ctx.font = '9px "Roboto Mono", monospace';
        ctx.fillText(fmt(norm, 0) + ' mm/s', s.x + evx + 4, s.y + evy - 4);

        ctx.restore();
    }

    // --- Roue dentée ---
    drawGear(wx, wy, R_mm, Z, angleDeg, color = PIECE_COLORS[1]) {
        const ctx = this.ctx;
        const s = this.toScreen(wx, wy);
        const R = R_mm * this.scale;
        const module_px = R * 2 / Z;
        const addendum = module_px; // hauteur de dent
        const angle = angleDeg;

        ctx.save();
        ctx.translate(s.x, s.y);
        ctx.rotate(-angle); // inversé car canvas

        // Cercle primitif (pointillé)
        ctx.setLineDash([3, 3]);
        ctx.strokeStyle = this.theme.groundHatch;
        ctx.lineWidth = 0.8;
        ctx.beginPath();
        ctx.arc(0, 0, R, 0, TWO_PI);
        ctx.stroke();
        ctx.setLineDash([]);

        // Profil des dents (simplifié)
        ctx.strokeStyle = color;
        ctx.fillStyle = color + '20';
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        for (let i = 0; i < Z; i++) {
            const a0 = (i / Z) * TWO_PI;
            const a1 = ((i + 0.15) / Z) * TWO_PI;
            const a2 = ((i + 0.35) / Z) * TWO_PI;
            const a3 = ((i + 0.5) / Z) * TWO_PI;

            const ri = R - addendum * 0.4;
            const ro = R + addendum * 0.6;

            if (i === 0) {
                ctx.moveTo(ri * Math.cos(a0), ri * Math.sin(a0));
            }
            ctx.lineTo(ri * Math.cos(a1), ri * Math.sin(a1));
            ctx.lineTo(ro * Math.cos(a1), ro * Math.sin(a1));
            ctx.lineTo(ro * Math.cos(a2), ro * Math.sin(a2));
            ctx.lineTo(ri * Math.cos(a2), ri * Math.sin(a2));
            ctx.lineTo(ri * Math.cos(a3), ri * Math.sin(a3));
        }
        ctx.closePath();
        ctx.fill();
        ctx.stroke();

        // Trou central (axe)
        ctx.beginPath();
        ctx.arc(0, 0, Math.max(3, R * 0.12), 0, TWO_PI);
        ctx.fillStyle = this.theme.pivotFill;
        ctx.fill();
        ctx.strokeStyle = this.theme.axes;
        ctx.lineWidth = 1;
        ctx.stroke();

        // Repère (trait de référence)
        ctx.strokeStyle = color;
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.moveTo(0, 0);
        ctx.lineTo(R * 0.8, 0);
        ctx.stroke();

        ctx.restore();
    }

    // --- Crémaillère ---
    drawRack(wx, wy, length_mm, module_m, offsetX_mm, angle = 0) {
        const ctx = this.ctx;
        const pitch = Math.PI * module_m; // pas
        const toothH = module_m * 2.2; // hauteur dent en mm
        const s = this.toScreen(wx + offsetX_mm, wy);

        ctx.save();
        ctx.translate(s.x, s.y);

        // Dessiner les dents
        const nTeeth = Math.ceil(length_mm / pitch) + 4;
        const startX = -length_mm * this.scale / 2;

        ctx.strokeStyle = PIECE_COLORS[2];
        ctx.fillStyle = PIECE_COLORS[2] + '20';
        ctx.lineWidth = 1.5;

        const ph = toothH * this.scale;
        const pp = pitch * this.scale;

        ctx.beginPath();
        ctx.moveTo(startX, 0);
        for (let i = 0; i < nTeeth; i++) {
            const bx = startX + i * pp;
            ctx.lineTo(bx + pp * 0.15, 0);
            ctx.lineTo(bx + pp * 0.15, -ph);
            ctx.lineTo(bx + pp * 0.35, -ph);
            ctx.lineTo(bx + pp * 0.35, 0);
            ctx.lineTo(bx + pp * 0.5, 0);
        }
        // Bas de la crémaillère
        const endX = startX + nTeeth * pp;
        ctx.lineTo(endX, ph * 0.5);
        ctx.lineTo(startX, ph * 0.5);
        ctx.closePath();
        ctx.fill();
        ctx.stroke();

        // Hachures du bâti sous la crémaillère
        ctx.strokeStyle = this.theme.groundHatch;
        ctx.lineWidth = 0.8;
        for (let i = startX; i < endX; i += 5) {
            ctx.beginPath();
            ctx.moveTo(i, ph * 0.5);
            ctx.lineTo(i - 3, ph * 0.5 + 5);
            ctx.stroke();
        }

        ctx.restore();
    }

    // --- Profil de came ---
    drawCamProfile(wx, wy, profile, Rg, theta, color = PIECE_COLORS[1]) {
        const ctx = this.ctx;
        const s = this.toScreen(wx, wy);

        ctx.save();
        ctx.translate(s.x, s.y);
        ctx.rotate(-theta); // La came tourne

        // Profil de came (polygone)
        ctx.strokeStyle = color;
        ctx.fillStyle = color + '15';
        ctx.lineWidth = 2;
        ctx.beginPath();
        for (let i = 0; i < profile.length; i++) {
            const p = profile[i];
            const px = p.r * this.scale * Math.cos(p.angle);
            const py = -p.r * this.scale * Math.sin(p.angle);
            if (i === 0) ctx.moveTo(px, py);
            else ctx.lineTo(px, py);
        }
        ctx.closePath();
        ctx.fill();
        ctx.stroke();

        // Centre + axe
        ctx.beginPath();
        ctx.arc(0, 0, 4, 0, TWO_PI);
        ctx.fillStyle = this.theme.axes;
        ctx.fill();
        ctx.strokeStyle = color;
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.moveTo(0, 0);
        ctx.lineTo(profile[0].r * this.scale * 0.5, 0);
        ctx.stroke();

        ctx.restore();

        // Galet (ne tourne pas avec la came)
        // Position du galet : sur l'axe y, à la distance Rb + h + Rg du centre
    }

    // --- Disque excentrique ---
    drawEccentric(wx, wy, e, R, theta, color = PIECE_COLORS[1]) {
        const ctx = this.ctx;
        const s = this.toScreen(wx, wy);

        ctx.save();
        // Axe de rotation (point fixe)
        ctx.beginPath();
        ctx.arc(s.x, s.y, 4, 0, TWO_PI);
        ctx.fillStyle = this.theme.axes;
        ctx.fill();

        // Centre du disque
        const cx = wx + e * Math.cos(theta);
        const cy = wy + e * Math.sin(theta);
        const sc = this.toScreen(cx, cy);

        // Disque
        ctx.beginPath();
        ctx.arc(sc.x, sc.y, R * this.scale, 0, TWO_PI);
        ctx.fillStyle = color + '20';
        ctx.fill();
        ctx.strokeStyle = color;
        ctx.lineWidth = 2;
        ctx.stroke();

        // Ligne axe → centre
        ctx.setLineDash([3, 3]);
        ctx.strokeStyle = this.theme.groundHatch;
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.moveTo(s.x, s.y);
        ctx.lineTo(sc.x, sc.y);
        ctx.stroke();
        ctx.setLineDash([]);

        // Centre du disque
        ctx.beginPath();
        ctx.arc(sc.x, sc.y, 3, 0, TWO_PI);
        ctx.fillStyle = color;
        ctx.fill();

        ctx.restore();
    }

    // --- Poignée interactive pour rotation à la souris ---
    drawInteractiveHandle(wx, wy) {
        const s = this.toScreen(wx, wy);
        this.ctx.save();
        this.ctx.strokeStyle = '#e040fb'; // Couleur rose/violet néon distincte
        this.ctx.lineWidth = 1.5;
        this.ctx.beginPath();
        this.ctx.arc(s.x, s.y, 10, 0, TWO_PI);
        this.ctx.stroke();

        // Halo transparent
        this.ctx.fillStyle = 'rgba(224,64,251,0.15)';
        this.ctx.fill();
        this.ctx.restore();
    }
}


// ============================================================================
// SECTION 5 — TRACEUR DE GRAPHIQUES
// ============================================================================

class GraphPlotter {
    constructor(canvas) {
        this.canvas = canvas;
        this.ctx = canvas.getContext('2d');
    }

    resize() {
        const rect = this.canvas.parentElement.getBoundingClientRect();
        const dpr = window.devicePixelRatio || 1;
        this.canvas.width = rect.width * dpr;
        this.canvas.height = rect.height * dpr;
        this.canvas.style.width = rect.width + 'px';
        this.canvas.style.height = rect.height + 'px';
        this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    }

    /**
     * Tracer un graphique de données
     * @param {number[]} data - Tableau de valeurs (un par degré, 0 à 360)
     * @param {string} label - Nom de la grandeur
     * @param {string} unit - Unité
     * @param {string} color - Couleur de la courbe
     * @param {number} currentIdx - Index de la position actuelle (pour le marqueur)
     */
    draw(data, label, unit, color, currentIdx = 0) {
        const ctx = this.ctx;
        const w = this.canvas.width / (window.devicePixelRatio || 1);
        const h = this.canvas.height / (window.devicePixelRatio || 1);

        if (!data || data.length === 0) return;

        // Marges
        const ml = 50, mr = 10, mt = 22, mb = 20;
        const pw = w - ml - mr;
        const ph = h - mt - mb;

        // Fond
        ctx.fillStyle = '#161b22';
        ctx.fillRect(0, 0, w, h);

        // Déterminer l'échelle Y
        let yMin = Infinity, yMax = -Infinity;
        for (const v of data) {
            if (isFinite(v)) {
                if (v < yMin) yMin = v;
                if (v > yMax) yMax = v;
            }
        }
        if (yMin === yMax) { yMin -= 1; yMax += 1; }
        const yRange = yMax - yMin;
        yMin -= yRange * 0.1;
        yMax += yRange * 0.1;

        // Fonction de mapping
        const mapX = (i) => ml + (i / (data.length - 1)) * pw;
        const mapY = (v) => mt + ph - ((v - yMin) / (yMax - yMin)) * ph;

        // Grille horizontale (3-5 lignes)
        ctx.strokeStyle = '#30363d';
        ctx.lineWidth = 0.5;
        ctx.fillStyle = '#6e7681';
        ctx.font = '9px "Roboto Mono", monospace';
        ctx.textAlign = 'right';
        const nGridY = 4;
        for (let i = 0; i <= nGridY; i++) {
            const val = yMin + (i / nGridY) * (yMax - yMin);
            const y = mapY(val);
            ctx.beginPath();
            ctx.moveTo(ml, y);
            ctx.lineTo(w - mr, y);
            ctx.stroke();
            ctx.fillText(fmt(val, 1), ml - 4, y + 3);
        }

        // Grille verticale (tous les 90°)
        ctx.textAlign = 'center';
        for (let deg = 0; deg <= 360; deg += 90) {
            const x = mapX(deg);
            ctx.beginPath();
            ctx.moveTo(x, mt);
            ctx.lineTo(x, h - mb);
            ctx.stroke();
            ctx.fillText(deg + '°', x, h - 4);
        }

        // Ligne de zéro
        if (yMin < 0 && yMax > 0) {
            const y0 = mapY(0);
            ctx.strokeStyle = '#4e5560';
            ctx.lineWidth = 0.8;
            ctx.beginPath();
            ctx.moveTo(ml, y0);
            ctx.lineTo(w - mr, y0);
            ctx.stroke();
        }

        // Courbe
        ctx.strokeStyle = color;
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        let started = false;
        for (let i = 0; i < data.length; i++) {
            if (!isFinite(data[i])) continue;
            const x = mapX(i);
            const y = mapY(data[i]);
            if (!started) { ctx.moveTo(x, y); started = true; }
            else ctx.lineTo(x, y);
        }
        ctx.stroke();

        // Marqueur de position actuelle
        if (currentIdx >= 0 && currentIdx < data.length && isFinite(data[currentIdx])) {
            const cx = mapX(currentIdx);
            const cy = mapY(data[currentIdx]);

            // Ligne verticale
            ctx.strokeStyle = '#fff';
            ctx.lineWidth = 0.8;
            ctx.globalAlpha = 0.4;
            ctx.beginPath();
            ctx.moveTo(cx, mt);
            ctx.lineTo(cx, h - mb);
            ctx.stroke();
            ctx.globalAlpha = 1;

            // Point
            ctx.beginPath();
            ctx.arc(cx, cy, 4, 0, TWO_PI);
            ctx.fillStyle = color;
            ctx.fill();
            ctx.strokeStyle = '#fff';
            ctx.lineWidth = 1;
            ctx.stroke();

            // Valeur
            ctx.fillStyle = '#fff';
            ctx.font = 'bold 10px "Roboto Mono", monospace';
            ctx.textAlign = cx > w / 2 ? 'right' : 'left';
            const offset = cx > w / 2 ? -8 : 8;
            ctx.fillText(fmt(data[currentIdx], 2) + ' ' + unit, cx + offset, cy - 8);
        }

        // Unité de l'axe Y
        ctx.fillStyle = '#8b949e';
        ctx.font = '9px "Roboto Mono", monospace';
        ctx.textAlign = 'left';
        ctx.fillText('[' + unit + ']', ml + 4, mt - 4);
    }
}


// ============================================================================
// SECTION 6 — CONTRÔLEUR D'ANIMATION
// ============================================================================

class AnimationController {
    constructor() {
        this.playing = false;
        this.theta = 0;          // Angle d'entrée actuel (radians)
        this.omega = 0;          // Vitesse d'entrée (rad/s), calculé depuis tr/min
        this.speedMultiplier = 1;
        this.stepSize = toRad(1); // Pas en mode step (1°)
        this.lastTime = 0;
        this.rafId = null;
        this.onUpdate = null;    // Callback à chaque frame
    }

    setOmega(rpm) {
        this.omega = rpm * TWO_PI / 60; // tr/min → rad/s
    }

    play() {
        if (this.playing) return;
        this.playing = true;
        this.lastTime = performance.now();
        this._loop();
    }

    pause() {
        this.playing = false;
        if (this.rafId) cancelAnimationFrame(this.rafId);
    }

    reset() {
        this.pause();
        this.theta = 0;
        if (this.onUpdate) this.onUpdate(this.theta);
    }

    step() {
        this.theta += this.stepSize;
        if (this.onUpdate) this.onUpdate(this.theta);
    }

    _loop() {
        if (!this.playing) return;
        this.rafId = requestAnimationFrame((now) => {
            const dt = Math.min((now - this.lastTime) / 1000, 0.05); // Cap à 50ms
            this.lastTime = now;
            this.theta += this.omega * this.speedMultiplier * dt;
            if (this.onUpdate) this.onUpdate(this.theta);
            this._loop();
        });
    }
}


// ============================================================================
// SECTION 7 — INTERFACE UTILISATEUR
// ============================================================================

class App {
    constructor() {
        // Éléments DOM
        this.mechanismSelect = document.getElementById('mechanismSelect');
        this.paramsContainer = document.getElementById('paramsContainer');
        this.validationMsg = document.getElementById('validationMsg');
        this.grashofInfo = document.getElementById('grashofInfo');
        this.mobilityBadge = document.getElementById('mobilityBadge');
        this.mobilityValue = document.getElementById('mobilityValue');
        this.valuesBody = document.getElementById('valuesBody');
        this.inputDisplay = document.getElementById('inputDisplay');
        this.overlayAngle = document.getElementById('overlayAngle');
        this.overlayZoom = document.getElementById('overlayZoom');
        this.blockedIndicator = document.getElementById('blockedIndicator');
        this.trajectoryPointSelect = document.getElementById('trajectoryPoint');

        // Canvas et renderers
        this.renderer = new Renderer(document.getElementById('mainCanvas'));
        this.graphPosition = new GraphPlotter(document.getElementById('graphPosition'));
        this.graphVelocity = new GraphPlotter(document.getElementById('graphVelocity'));
        this.graphAcceleration = new GraphPlotter(document.getElementById('graphAcceleration'));

        // Animation
        this.anim = new AnimationController();
        this.anim.onUpdate = (theta) => this.update(theta);

        // État
        this.currentMechId = 'slider-crank';
        this.params = {};         // Paramètres actuels du mécanisme
        this.graphData = { pos: [], vel: [], acc: [] }; // Pré-calculé
        this.trajectory = [];     // Points de trajectoire
        this.maxTrajectoryPoints = 2000;
        this.showTrajectory = false;
        this.showVelocity = false;
        this.showLabels = true;
        this.showGrid = true;
        this.showDimensions = false;
        this.showDarkCanvas = false;
        this.isDraggingAngle = false;
        this.trackPointId = '';
        this.camProfile = null;   // Profil de came pré-calculé
        this.fourBarConfig = -1;  // Configuration du quadrilatère (-1 ou 1)

        // Pan / Zoom
        this.isPanning = false;
        this.panStartX = 0;
        this.panStartY = 0;

        this._init();
    }

    _init() {
        // Redimensionnement
        this._resize();
        window.addEventListener('resize', () => this._resize());

        // Sélecteur de mécanisme
        this.mechanismSelect.addEventListener('change', (e) => {
            this.switchMechanism(e.target.value);
        });

        // Contrôles d'animation
        document.getElementById('btnPlay').addEventListener('click', () => {
            this.anim.play();
            this._updateAnimButtons();
        });
        document.getElementById('btnPause').addEventListener('click', () => {
            this.anim.pause();
            this._updateAnimButtons();
        });
        document.getElementById('btnReset').addEventListener('click', () => {
            this.anim.reset();
            this.trajectory = [];
            this._updateAnimButtons();
        });
        document.getElementById('btnStep').addEventListener('click', () => {
            this.anim.step();
        });

        // Vitesse d'animation
        const speedSlider = document.getElementById('speedSlider');
        const speedValue = document.getElementById('speedValue');
        speedSlider.addEventListener('input', () => {
            this.anim.speedMultiplier = parseFloat(speedSlider.value);
            speedValue.textContent = parseFloat(speedSlider.value).toFixed(1) + '×';
        });

        // Options d'affichage
        document.getElementById('chkTrajectory').addEventListener('change', (e) => {
            this.showTrajectory = e.target.checked;
            this.trajectoryPointSelect.style.display = e.target.checked ? 'block' : 'none';
            this.trajectory = [];
            this.update(this.anim.theta);
        });
        document.getElementById('chkVelocity').addEventListener('change', (e) => {
            this.showVelocity = e.target.checked;
            this.update(this.anim.theta);
        });
        document.getElementById('chkLabels').addEventListener('change', (e) => {
            this.showLabels = e.target.checked;
            this.update(this.anim.theta);
        });
        document.getElementById('chkGrid').addEventListener('change', (e) => {
            this.showGrid = e.target.checked;
            this.update(this.anim.theta);
        });
        document.getElementById('chkDimensions').addEventListener('change', (e) => {
            this.showDimensions = e.target.checked;
            this.update(this.anim.theta);
        });
        document.getElementById('chkDarkCanvas').addEventListener('change', (e) => {
            this.showDarkCanvas = e.target.checked;
            this.renderer.setTheme(this.showDarkCanvas ? 'dark' : 'light');
            this.update(this.anim.theta);
        });

        // Sélection du point de trajectoire
        this.trajectoryPointSelect.addEventListener('change', () => {
            this.trackPointId = this.trajectoryPointSelect.value;
            this.trajectory = [];
        });

        // Pan / Zoom & Drag d'angle interactif
        const wrapper = document.getElementById('canvasWrapper');
        wrapper.addEventListener('mousedown', (e) => {
            const rect = this.renderer.canvas.getBoundingClientRect();
            const mouseX = e.clientX - rect.left;
            const mouseY = e.clientY - rect.top;
            const worldPos = this.renderer.toWorld(mouseX, mouseY);

            if (this.isCustomMode) {
                // Appliquer l'accroche
                const snapped = this._applySnapping(worldPos);
                
                if (this.activeTool === 'select') {
                    const node = this._findNodeAt(worldPos);
                    if (node) {
                        this.isDraggingNode = true;
                        this.draggedNodeId = node.id;
                        this.selectedNodeId = node.id;
                        this.selectedConstraint = null;
                        this._updateContextualParams();
                        this.update(this.anim.theta);
                        return;
                    }
                    const bar = this._findBarAt(worldPos);
                    if (bar) {
                        this.selectedConstraint = bar;
                        this.selectedNodeId = null;
                        this._updateContextualParams();
                        this.update(this.anim.theta);
                        return;
                    }
                    
                    // Sinon, déselectionner et commencer le panoramique
                    this.selectedNodeId = null;
                    this.selectedConstraint = null;
                    this._updateContextualParams();
                    this.isPanning = true;
                    this.panStartX = e.clientX - this.renderer.offsetX;
                    this.panStartY = e.clientY - this.renderer.offsetY;
                } else if (this.activeTool === 'measure') {
                    const snapNode = this._findNodeAt(worldPos);
                    const startPos = snapNode ? { x: snapNode.x, y: snapNode.y } : { x: snapped.x, y: snapped.y };
                    this.measureStart = startPos;
                    this.measureEnd = startPos;
                    this.update(this.anim.theta);
                }
                return;
            }

            // Moteurs préréglés (Interactive command handle)
            const omegaRad = this.params.omega * TWO_PI / 60;
            const result = this._solve(this.anim.theta, omegaRad);
            const handle = this._getInteractiveHandle(result);

            if (handle) {
                const dist = Math.sqrt((worldPos.x - handle.x) ** 2 + (worldPos.y - handle.y) ** 2);
                if (dist < 12) {
                    this.isDraggingAngle = true;
                    this.anim.pause();
                    this._updateAnimButtons();
                    return;
                }
            }

            this.isPanning = true;
            this.panStartX = e.clientX - this.renderer.offsetX;
            this.panStartY = e.clientY - this.renderer.offsetY;
        });

        window.addEventListener('mousemove', (e) => {
            const rect = this.renderer.canvas.getBoundingClientRect();
            const mouseX = e.clientX - rect.left;
            const mouseY = e.clientY - rect.top;
            const worldPos = this.renderer.toWorld(mouseX, mouseY);
            this.mouseWorldPos = worldPos;

            if (this.isDraggingAngle) {
                let angle = Math.atan2(worldPos.y, worldPos.x);
                if (angle < 0) angle += TWO_PI;
                this.anim.theta = angle;
                this.update(this.anim.theta);
                return;
            }

            if (this.isCustomMode) {
                const snapped = this._applySnapping(worldPos, this.draggedNodeId);
                
                if (this.isDraggingNode && this.draggedNodeId) {
                    const node = this.customMech.nodes.find(n => n.id === this.draggedNodeId);
                    if (node) {
                        node.x = snapped.x;
                        node.y = snapped.y;
                        
                        // Si le nœud est un moteur, recalculer angleOffset par rapport à son parent
                        if (node.type === 'motor') {
                            const parent = this.customMech.nodes.find(p => p.id === node.parentId);
                            if (parent) {
                                node.radius = Math.sqrt((node.x - parent.x)**2 + (node.y - parent.y)**2);
                                node.angleOffset = Math.atan2(node.y - parent.y, node.x - parent.x);
                            }
                        }
                        
                        this._updateContextualParams();
                        this.update(this.anim.theta);
                    }
                    return;
                }
                
                if (this.activeTool === 'measure' && this.measureStart) {
                    const snapNode = this._findNodeAt(worldPos);
                    this.measureEnd = snapNode ? { x: snapNode.x, y: snapNode.y } : { x: snapped.x, y: snapped.y };
                    this.update(this.anim.theta);
                    return;
                }
                
                // Mettre à jour l'aperçu de la ligne en cours de construction
                if (this.activeTool === 'bar' && this.selectedNodeId) {
                    this.update(this.anim.theta);
                    return;
                }
                
                // Rendu continu de l'aimantation
                this.update(this.anim.theta);
                return;
            }

            if (!this.isPanning) return;
            this.renderer.offsetX = e.clientX - this.panStartX;
            this.renderer.offsetY = e.clientY - this.panStartY;
            this.update(this.anim.theta);
        });

        window.addEventListener('mouseup', () => {
            if (this.isDraggingNode) {
                this.isDraggingNode = false;
                this.draggedNodeId = null;
                this.saveHistoryState();
            }
            if (this.activeTool === 'measure') {
                this.measureStart = null;
                this.measureEnd = null;
                this.update(this.anim.theta);
            }
            this.isPanning = false;
            this.isDraggingAngle = false;
        });
        wrapper.addEventListener('wheel', (e) => {
            e.preventDefault();
            const zoomFactor = e.deltaY > 0 ? 0.9 : 1.1;
            this.renderer.scale *= zoomFactor;
            this.renderer.scale = clamp(this.renderer.scale, 0.3, 20);
            this.overlayZoom.textContent = 'Zoom: ' + Math.round(this.renderer.scale * 50) + '%';
            this.update(this.anim.theta);
        }, { passive: false });

        document.getElementById('btnZoomIn').addEventListener('click', () => {
            this.renderer.scale = clamp(this.renderer.scale * 1.2, 0.3, 20);
            this.overlayZoom.textContent = 'Zoom: ' + Math.round(this.renderer.scale * 50) + '%';
            this.update(this.anim.theta);
        });
        document.getElementById('btnZoomOut').addEventListener('click', () => {
            this.renderer.scale = clamp(this.renderer.scale * 0.8, 0.3, 20);
            this.overlayZoom.textContent = 'Zoom: ' + Math.round(this.renderer.scale * 50) + '%';
            this.update(this.anim.theta);
        });
        document.getElementById('btnZoomReset').addEventListener('click', () => {
            this.renderer.scale = 2;
            this.renderer.offsetX = 0;
            this.renderer.offsetY = 0;
            this.overlayZoom.textContent = 'Zoom: 100%';
            this.update(this.anim.theta);
        });

        // Export
        document.getElementById('btnExportCSV').addEventListener('click', () => this.exportCSV());
        document.getElementById('btnExportSVG').addEventListener('click', () => this.exportSVG());

        // Initialisation Dashboard et Éditeur
        this._initDashboard();
        this._initCreatorToolbar();

        // Charger le mécanisme initial
        this.switchMechanism('slider-crank');

        // Exécuter les tests de validation
        this._runValidationTests();
    }

    _resize() {
        this.renderer.resize();
        this.graphPosition.resize();
        this.graphVelocity.resize();
        this.graphAcceleration.resize();
        this.update(this.anim.theta);
    }

    _updateAnimButtons() {
        document.getElementById('btnPlay').classList.toggle('active', this.anim.playing);
        document.getElementById('btnPause').classList.toggle('active', !this.anim.playing);
    }

    // ---- Changer de mécanisme ----
    switchMechanism(id) {
        this.currentMechId = id;
        if (this.presetItems) {
            this.presetItems.forEach(i => i.classList.toggle('active', i.dataset.preset === id));
        }
        const mech = MECHANISMS[id];
        if (!mech) return;

        this.anim.reset();
        this.trajectory = [];
        this.camProfile = null;
        this.fourBarConfig = -1;

        // Mobilité
        const mob = mech.mobility;
        const m = computeMobility(mob.n, mob.Lc, mob.Lr);
        this.mobilityValue.textContent = m;
        this.mobilityBadge.className = 'mobility-badge ' + (m === mob.expected ? 'ok' : (m < mob.expected ? 'error' : 'warn'));

        // Paramètres par défaut
        this.params = {};
        mech.params.forEach(p => {
            this.params[p.id] = p.default;
        });

        // Générer les contrôles
        this._buildParamControls(mech);

        // Points de trajectoire
        this.trajectoryPointSelect.innerHTML = '';
        if (mech.trackablePoints.length > 0) {
            mech.trackablePoints.forEach(tp => {
                const opt = document.createElement('option');
                opt.value = tp.id;
                opt.textContent = tp.label;
                this.trajectoryPointSelect.appendChild(opt);
            });
            this.trackPointId = mech.trackablePoints[0].id;
        }

        // Grashof (quadrilatère)
        this.grashofInfo.style.display = 'none';

        // Adapter le zoom
        this._autoZoom(id);

        // Valider et pré-calculer
        this._onParamsChanged();
    }

    _autoZoom(id) {
        switch (id) {
            case 'slider-crank':
                this.renderer.scale = 2;
                this.renderer.offsetX = -50;
                this.renderer.offsetY = 20;
                break;
            case 'four-bar':
                this.renderer.scale = 2.5;
                this.renderer.offsetX = -80;
                this.renderer.offsetY = 30;
                break;
            case 'gear-train':
                this.renderer.scale = 1.5;
                this.renderer.offsetX = 0;
                this.renderer.offsetY = 0;
                break;
            case 'rack-pinion':
                this.renderer.scale = 2;
                this.renderer.offsetX = 0;
                this.renderer.offsetY = -20;
                break;
            case 'eccentric':
            case 'cam-follower':
                this.renderer.scale = 2.5;
                this.renderer.offsetX = 0;
                this.renderer.offsetY = -30;
                break;
            default:
                this.renderer.scale = 2;
                this.renderer.offsetX = 0;
                this.renderer.offsetY = 0;
        }
        this.overlayZoom.textContent = 'Zoom: ' + Math.round(this.renderer.scale * 50) + '%';
    }

    // ---- Générer les contrôles de paramètres ----
    _buildParamControls(mech) {
        this.paramsContainer.innerHTML = '';

        mech.params.forEach(p => {
            if (p.options) {
                // Sélecteur déroulant (pour la loi de levée par ex.)
                const row = document.createElement('div');
                row.className = 'param-row';
                row.innerHTML = `
                    <div class="param-header">
                        <span class="param-label">${p.label}</span>
                    </div>
                    <select class="trajectory-select" data-param="${p.id}">
                        ${p.options.map((o, i) => `<option value="${i}" ${i === p.default ? 'selected' : ''}>${o}</option>`).join('')}
                    </select>
                `;
                row.querySelector('select').addEventListener('change', (e) => {
                    this.params[p.id] = parseInt(e.target.value);
                    this._onParamsChanged();
                });
                this.paramsContainer.appendChild(row);
                return;
            }

            const row = document.createElement('div');
            row.className = 'param-row';
            row.innerHTML = `
                <div class="param-header">
                    <span class="param-label">${p.label}</span>
                    <div class="param-value-wrap">
                        <input type="number" class="param-input" data-param="${p.id}"
                               value="${p.default}" min="${p.min}" max="${p.max}" step="${p.step}">
                        <span class="param-unit">${p.unit}</span>
                    </div>
                </div>
                <input type="range" class="param-slider" data-param="${p.id}"
                       min="${p.min}" max="${p.max}" step="${p.step}" value="${p.default}">
            `;

            const slider = row.querySelector('input[type="range"]');
            const input = row.querySelector('input[type="number"]');

            // Synchronisation bidirectionnelle
            slider.addEventListener('input', () => {
                const val = parseFloat(slider.value);
                input.value = val;
                this.params[p.id] = val;
                this._onParamsChanged();
            });
            input.addEventListener('change', () => {
                let val = parseFloat(input.value);
                val = clamp(val, p.min, p.max);
                input.value = val;
                slider.value = val;
                this.params[p.id] = val;
                this._onParamsChanged();
            });

            this.paramsContainer.appendChild(row);
        });
    }

    // ---- Quand les paramètres changent ----
    _onParamsChanged() {
        const mech = MECHANISMS[this.currentMechId];

        // Validation
        const validation = mech.validate(this.params);
        if (!validation.valid) {
            this.validationMsg.textContent = '⚠ ' + validation.msg;
            this.validationMsg.className = 'validation-msg show error';
        } else {
            this.validationMsg.className = 'validation-msg';
        }

        // Grashof (pour quadrilatère)
        if (this.currentMechId === 'four-bar') {
            const g = classifyGrashof(this.params.a1, this.params.a2, this.params.a3, this.params.a4);
            this.grashofInfo.textContent = g.description;
            this.grashofInfo.style.display = 'block';
        } else {
            this.grashofInfo.style.display = 'none';
        }

        // Mettre à jour ω
        if (this.params.omega !== undefined) {
            this.anim.setOmega(this.params.omega);
        }

        // Cam profile pré-calculé
        if (this.currentMechId === 'cam-follower') {
            const liftTypes = ['harmonic', 'cycloidal', 'polynomial345'];
            const betaDwell1 = toRad(Math.max(0, 360 - this.params.betaRise - this.params.betaFall) / 2);
            this.camProfile = computeCamProfile(
                this.params.Rb, this.params.Rg, this.params.H,
                toRad(this.params.betaRise), betaDwell1,
                toRad(this.params.betaFall),
                liftTypes[this.params.liftType || 0]
            );
        }

        // Pré-calculer les graphiques (un cycle complet, 360 points)
        this._precomputeGraphs();

        // Effacer la trajectoire
        this.trajectory = [];

        // Mettre à jour l'affichage
        this.update(this.anim.theta);
    }

    // ---- Pré-calculer les données des graphiques ----
    _precomputeGraphs() {
        const pos = [], vel = [], acc = [];
        const omegaRad = this.params.omega * TWO_PI / 60;

        for (let deg = 0; deg <= 360; deg++) {
            const theta = toRad(deg);
            const result = this._solve(theta, omegaRad);

            if (!result || !result.valid) {
                pos.push(NaN);
                vel.push(NaN);
                acc.push(NaN);
                continue;
            }

            switch (this.currentMechId) {
                case 'slider-crank':
                    pos.push(result.xB);
                    vel.push(result.vB);
                    acc.push(result.aB);
                    break;
                case 'four-bar':
                    pos.push(toDeg(result.theta4));
                    vel.push(result.omega4);
                    acc.push(result.alpha4);
                    break;
                case 'gear-train':
                    pos.push(toDeg(theta * result.ratio12));
                    vel.push(result.omega2 * 60 / TWO_PI); // rad/s → tr/min
                    acc.push(result.ratio12);
                    break;
                case 'rack-pinion':
                    pos.push(result.X);
                    vel.push(result.V);
                    acc.push(result.A);
                    break;
                case 'eccentric':
                    pos.push(result.h);
                    vel.push(result.v);
                    acc.push(result.a);
                    break;
                case 'cam-follower':
                    pos.push(result.h);
                    vel.push(result.v);
                    acc.push(result.a);
                    break;
            }
        }

        this.graphData = { pos, vel, acc };
    }

    // ---- Trouver la poignée interactive pour le drag à la souris ----
    _getInteractiveHandle(result) {
        if (!result) return null;
        if (this.currentMechId === 'cam-follower') {
            const theta = this.anim.theta;
            return { x: this.params.Rb * Math.cos(theta), y: this.params.Rb * Math.sin(theta) };
        }
        if (result.points) {
            if (result.points.A) return result.points.A;
            if (result.points.P1) return result.points.P1;
            if (result.points.center) return result.points.center;
        }
        return null;
    }

    // ---- Résoudre le mécanisme pour un angle donné ----
    _solve(theta, omega) {
        switch (this.currentMechId) {
            case 'slider-crank':
                return solveSliderCrank(this.params.r, this.params.L, theta, omega);

            case 'four-bar':
                return solveFourBar(this.params.a1, this.params.a2, this.params.a3, this.params.a4,
                    theta, omega, this.fourBarConfig);

            case 'gear-train':
                return solveGearTrain(this.params.Z1, this.params.Z2, this.params.Z3 || 0,
                    theta, omega, this.params.module_m);

            case 'rack-pinion':
                return solveRackPinion(this.params.Z, this.params.module_m, theta, omega);

            case 'eccentric':
                return solveEccentric(this.params.e, this.params.R, theta, omega);

            case 'cam-follower': {
                const liftTypes = ['harmonic', 'cycloidal', 'polynomial345'];
                const betaDwell1 = toRad(Math.max(0, 360 - this.params.betaRise - this.params.betaFall) / 2);
                return solveCamFollower(
                    this.params.Rb, this.params.Rg, this.params.H,
                    toRad(this.params.betaRise), betaDwell1,
                    toRad(this.params.betaFall),
                    liftTypes[this.params.liftType || 0],
                    theta, omega
                );
            }

            case 'custom': {
                if (!this.customMech) return null;
                const solvedNodes = JSON.parse(JSON.stringify(this.customMech.nodes));
                const res = solveCustomMechanism(solvedNodes, this.customMech.constraints, theta);
                const points = {};
                solvedNodes.forEach(n => {
                    points[n.id] = { x: n.x, y: n.y, type: n.type, label: n.label };
                });
                return {
                    valid: res.valid,
                    residual: res.residual,
                    points,
                    solvedNodes
                };
            }

            default:
                return null;
        }
    }

    // ---- Mise à jour complète (appelée à chaque frame) ----
    update(theta) {
        const omegaRad = this.params.omega * TWO_PI / 60;
        const result = this._solve(theta, omegaRad);
        const r = this.renderer;

        // Vérifier la validité
        const blocked = !result || !result.valid;
        this.blockedIndicator.classList.toggle('show', blocked);

        // Mettre à jour l'affichage de l'angle
        const thetaDeg = toDeg(((theta % TWO_PI) + TWO_PI) % TWO_PI);
        const thetaRad = ((theta % TWO_PI) + TWO_PI) % TWO_PI;
        this.overlayAngle.textContent = 'θ = ' + fmt(thetaDeg) + '°';
        this.inputDisplay.textContent = 'θ = ' + fmt(thetaDeg) + '° (' + fmt(thetaRad, 3) + ' rad)';

        // Effacer le canvas
        r.clear();

        // Grille et repère
        if (this.showGrid) r.drawGrid();
        r.drawAxes();

        // Dessiner le mécanisme
        if (result) {
            this._renderMechanism(result, theta);

            // Trajectoire
            if (this.showTrajectory && this.trackPointId && result.points) {
                const pt = result.points[this.trackPointId];
                if (pt) {
                    this.trajectory.push({ x: pt.x, y: pt.y });
                    if (this.trajectory.length > this.maxTrajectoryPoints) {
                        this.trajectory.splice(0, this.trajectory.length - this.maxTrajectoryPoints);
                    }
                    r.drawTrajectory(this.trajectory, '#ff6b6b');
                }
            }

            // Vecteurs vitesse
            if (this.showVelocity && result.velocities) {
                for (const [key, vel] of Object.entries(result.velocities)) {
                    const pt = result.points[key];
                    if (pt && vel) {
                        r.drawVelocityVector(pt.x, pt.y, vel.x, vel.y);
                    }
                }
            }

            // Dessiner la poignée interactive
            const handle = this._getInteractiveHandle(result);
            if (handle) {
                r.drawInteractiveHandle(handle.x, handle.y);
            }

            // Mettre à jour le tableau de valeurs
            this._updateValuesTable(result, theta);
        }

        // Dessiner les graphiques
        const mech = MECHANISMS[this.currentMechId];
        const gl = mech.graphLabels;
        const currentDeg = Math.round(thetaDeg) % 361;
        this.graphPosition.draw(this.graphData.pos, gl.position.label, gl.position.unit, '#58a6ff', currentDeg);
        this.graphVelocity.draw(this.graphData.vel, gl.velocity.label, gl.velocity.unit, '#3fb950', currentDeg);
        this.graphAcceleration.draw(this.graphData.acc, gl.acceleration.label, gl.acceleration.unit, '#f85149', currentDeg);
        if (this._updateStructureTree) {
            this._updateStructureTree();
        }
    }

    // ---- Rendu spécifique à chaque mécanisme ----
    _renderMechanism(result, theta) {
        const r = this.renderer;

        switch (this.currentMechId) {
            case 'slider-crank':
                this._renderSliderCrank(result, theta);
                break;
            case 'four-bar':
                this._renderFourBar(result, theta);
                break;
            case 'gear-train':
                this._renderGearTrain(result, theta);
                break;
            case 'rack-pinion':
                this._renderRackPinion(result, theta);
                break;
            case 'eccentric':
                this._renderEccentric(result, theta);
                break;
            case 'cam-follower':
                this._renderCamFollower(result, theta);
                break;
            case 'custom':
                this._renderCustomMechanism(result, theta);
                break;
        }
    }

    _renderCustomMechanism(res, theta) {
        const r = this.renderer;
        
        // Propager les angles des engrenages
        propagateGearAngles(res.solvedNodes, this.customMech.constraints, theta);

        // 1. Dessiner les contraintes (liaisons)
        this.customMech.constraints.forEach(c => {
            const pA = res.points[c.nodeAId || c.nodeId];
            const pB = res.points[c.nodeBId || c.anchorId];
            if (!pA || !pB) return;
            
            if (c.type === 'distance') {
                r.drawBar(pA.x, pA.y, pB.x, pB.y, '#2b6cb0', '', 3);
            } else if (c.type === 'slider') {
                // Ligne de glissement
                const dx = 150 * Math.cos(c.angle);
                const dy = 150 * Math.sin(c.angle);
                r.drawGround(pB.x - dx, pB.y - dy, pB.x + dx, pB.y + dy);
                r.drawSlider(pA.x, pA.y, c.angle, 35);
            }
        });
        
        // 2. Dessiner les barres virtuelles ou réelles des moteurs
        res.solvedNodes.forEach(n => {
            if (n.type === 'motor') {
                const parent = res.solvedNodes.find(p => p.id === n.parentId);
                if (parent) {
                    r.drawBar(parent.x, parent.y, n.x, n.y, '#bc8cff', 'Moteur', 3.5); // Violet pour le moteur d'entrée
                }
            }
        });
        
        // 3. Dessiner les articulations
        res.solvedNodes.forEach(n => {
            if (n.isGear) {
                if (!n.Z) n.Z = Math.round(n.radius * 0.8);
                r.drawGear(n.x, n.y, n.radius, n.Z, n.angleDeg || 0, '#2b6cb0');
            }
            if (n.type === 'fixed') {
                r.drawFixedPivot(n.x, n.y);
            } else {
                r.drawMobilePivot(n.x, n.y);
            }
            
            // Label si activé
            if (this.showLabels) {
                const s = r.toScreen(n.x, n.y);
                r.ctx.font = 'bold 11px "Inter", sans-serif';
                r.ctx.fillStyle = n.type === 'motor' ? '#bc8cff' : (n.type === 'fixed' ? '#495057' : '#2b6cb0');
                r.ctx.textAlign = 'center';
                // Petit décalage vers le haut
                r.ctx.fillText(n.label || 'Pivot', s.x, s.y - 12);
            }
            
            // Sélectionné ?
            if (this.selectedNodeId === n.id) {
                const s = r.toScreen(n.x, n.y);
                r.ctx.save();
                r.ctx.strokeStyle = '#c53030'; // Rouge de sélection
                r.ctx.lineWidth = 2;
                r.ctx.beginPath();
                r.ctx.arc(s.x, s.y, 12, 0, TWO_PI);
                r.ctx.stroke();
                
                // Indicateur pointillé léger
                r.ctx.setLineDash([2, 2]);
                r.ctx.strokeStyle = '#c5303060';
                r.ctx.beginPath();
                r.ctx.arc(s.x, s.y, 16, 0, TWO_PI);
                r.ctx.stroke();
                r.ctx.restore();
            }
        });

        // 3.5 Mettre en valeur la contrainte (barre) sélectionnée
        if (this.selectedConstraint && this.selectedConstraint.type === 'distance') {
            const pA = res.points[this.selectedConstraint.nodeAId];
            const pB = res.points[this.selectedConstraint.nodeBId];
            if (pA && pB) {
                const s1 = r.toScreen(pA.x, pA.y);
                const s2 = r.toScreen(pB.x, pB.y);
                r.ctx.save();
                r.ctx.strokeStyle = '#c53030';
                r.ctx.lineWidth = 6;
                r.ctx.globalAlpha = 0.4;
                r.ctx.lineCap = 'round';
                r.ctx.beginPath();
                r.ctx.moveTo(s1.x, s1.y);
                r.ctx.lineTo(s2.x, s2.y);
                r.ctx.stroke();
                r.ctx.restore();
            }
        }

        // 4. Dessiner la ligne fantôme pointillée si l'outil de création de barre est actif
        if (this.activeTool === 'bar' && this.selectedNodeId && this.mouseWorldPos) {
            const startNode = this.customMech.nodes.find(n => n.id === this.selectedNodeId);
            if (startNode) {
                const snapped = this._applySnapping(this.mouseWorldPos, this.selectedNodeId);
                const sStart = r.toScreen(startNode.x, startNode.y);
                const sEnd = r.toScreen(snapped.x, snapped.y);
                
                r.ctx.save();
                r.ctx.strokeStyle = '#3182ce';
                r.ctx.lineWidth = 2;
                r.ctx.setLineDash([4, 4]);
                r.ctx.beginPath();
                r.ctx.moveTo(sStart.x, sStart.y);
                r.ctx.lineTo(sEnd.x, sEnd.y);
                r.ctx.stroke();
                r.ctx.restore();

                // Afficher la longueur en temps réel
                const len = Math.sqrt((startNode.x - snapped.x)**2 + (startNode.y - snapped.y)**2);
                r.ctx.save();
                r.ctx.fillStyle = '#2b6cb0';
                r.ctx.font = '12px "Inter", sans-serif';
                r.ctx.textAlign = 'center';
                r.ctx.fillText(`${len.toFixed(1)} mm`, (sStart.x + sEnd.x) / 2, (sStart.y + sEnd.y) / 2 - 10);
                r.ctx.restore();
            }
        }

        // 5. Dessiner la ligne de mesure si l'outil de mesure est actif
        if (this.activeTool === 'measure' && this.measureStart && this.measureEnd) {
            const sStart = r.toScreen(this.measureStart.x, this.measureStart.y);
            const sEnd = r.toScreen(this.measureEnd.x, this.measureEnd.y);
            r.ctx.save();
            r.ctx.strokeStyle = '#dd6b20';
            r.ctx.lineWidth = 2;
            r.ctx.setLineDash([6, 3]);
            r.ctx.beginPath();
            r.ctx.moveTo(sStart.x, sStart.y);
            r.ctx.lineTo(sEnd.x, sEnd.y);
            r.ctx.stroke();

            // Petits repères perpendiculaires aux extrémités
            const angle = Math.atan2(sEnd.y - sStart.y, sEnd.x - sStart.x);
            const perp = angle + Math.PI / 2;
            const drawTick = (s) => {
                r.ctx.beginPath();
                r.ctx.moveTo(s.x - 8 * Math.cos(perp), s.y - 8 * Math.sin(perp));
                r.ctx.lineTo(s.x + 8 * Math.cos(perp), s.y + 8 * Math.sin(perp));
                r.ctx.stroke();
            };
            drawTick(sStart);
            drawTick(sEnd);

            // Texte de mesure
            const len = Math.sqrt((this.measureStart.x - this.measureEnd.x)**2 + (this.measureStart.y - this.measureEnd.y)**2);
            r.ctx.fillStyle = '#dd6b20';
            r.ctx.font = 'bold 12px "Inter", sans-serif';
            r.ctx.textAlign = 'center';
            r.ctx.fillText(`${len.toFixed(1)} mm`, (sStart.x + sEnd.x) / 2, (sStart.y + sEnd.y) / 2 - 12);
            r.ctx.restore();
        }

        // 6. Dessiner l'indicateur d'aimantation (snap) courant
        if (this.mouseWorldPos) {
            const snapped = this._applySnapping(this.mouseWorldPos, this.draggedNodeId || this.selectedNodeId);
            if (snapped.snapType) {
                const sSnap = r.toScreen(snapped.x, snapped.y);
                r.ctx.save();
                r.ctx.strokeStyle = snapped.snapType === 'node' || snapped.snapType === 'midpoint' ? '#3182ce' : '#dd6b20';
                r.ctx.lineWidth = 1.5;
                r.ctx.beginPath();
                r.ctx.arc(sSnap.x, sSnap.y, 6, 0, TWO_PI);
                r.ctx.stroke();
                // Réticule
                r.ctx.beginPath();
                r.ctx.moveTo(sSnap.x - 10, sSnap.y); r.ctx.lineTo(sSnap.x + 10, sSnap.y);
                r.ctx.moveTo(sSnap.x, sSnap.y - 10); r.ctx.lineTo(sSnap.x, sSnap.y + 10);
                r.ctx.stroke();

                // Label d'aimantation
                r.ctx.fillStyle = r.ctx.strokeStyle;
                r.ctx.font = '10px "Inter", sans-serif';
                r.ctx.textAlign = 'left';
                r.ctx.fillText(snapped.snapLabel, sSnap.x + 12, sSnap.y + 3);
                r.ctx.restore();
            }
        }

        // 7. Gérer le bandeau d'erreur du solveur pour la création libre
        const isSolverFailed = !res.valid;
        const resAlert = document.getElementById('resolutionAlert');
        if (resAlert) {
            resAlert.style.display = isSolverFailed ? 'block' : 'none';
        }

        // 8. Mettre à jour la mobilité cinématique en direct dans l'en-tête
        if (this.mobilityValue && this.mobilityBadge) {
            const mob = this.computeMobility();
            this.mobilityValue.textContent = mob;
            this.mobilityBadge.className = 'mobility-badge ' + (mob === 1 ? 'ok' : (mob < 1 ? 'error' : 'warn'));
        }
    }

    // Mobilité d'un schéma dessiné en création libre.
    // Chaque pivot libre apporte 2 ddl ; chaque barre qui touche un pivot libre en retire 1,
    // chaque glissière en retire 1 ; chaque moteur est une entrée (1 ddl piloté).
    //   m = moteurs + 2·(pivots libres) − barres − glissières
    // Bielle-manivelle ou quadrilatère dessinés avec un moteur : m = 1, comme Grübler.
    computeMobility() {
        const mech = this.customMech;
        if (!mech) return 0;
        const libres = new Set(mech.nodes.filter(n => n.type === 'free').map(n => n.id));
        const moteurs = mech.nodes.filter(n => n.type === 'motor').length;
        let liaisons = 0;
        mech.constraints.forEach(c => {
            if (c.type === 'distance' && (libres.has(c.nodeAId) || libres.has(c.nodeBId))) liaisons += 1;
            else if (c.type === 'slider' && libres.has(c.nodeId)) liaisons += 1;
        });
        return moteurs + 2 * libres.size - liaisons;
    }

    _renderSliderCrank(res, theta) {
        const r = this.renderer;
        const p = res.points;

        // Bâti : ligne horizontale (axe du piston) + hachures
        r.drawGround(-20, 0, this.params.r + this.params.L + 30, 0);

        // Manivelle OA (pièce 1)
        r.drawBar(p.O.x, p.O.y, p.A.x, p.A.y, PIECE_COLORS[1], this.showLabels ? '1' : '');

        // Bielle AB (pièce 2)
        r.drawBar(p.A.x, p.A.y, p.B.x, p.B.y, PIECE_COLORS[2], this.showLabels ? '2' : '');

        // Glissière au point B (piston, pièce 3)
        r.drawSlider(p.B.x, p.B.y, 0, 30);
        if (this.showLabels) {
            const s = r.toScreen(p.B.x, p.B.y);
            r.ctx.font = 'bold 11px "Inter", sans-serif';
            r.ctx.fillStyle = PIECE_COLORS[3];
            r.ctx.textAlign = 'center';
            r.ctx.fillText('3', s.x, s.y - 20);
        }

        // Pivot fixe en O
        r.drawFixedPivot(p.O.x, p.O.y);

        // Pivot mobile en A
        r.drawMobilePivot(p.A.x, p.A.y);

        // Pivot au point B est un pivot-glissant → dessiné par la glissière

        // Cotes si demandé
        if (this.showDimensions) {
            this._drawDimension(p.O.x, p.O.y, p.A.x, p.A.y, 'r=' + fmt(this.params.r, 0) + 'mm');
            this._drawDimension(p.A.x, p.A.y, p.B.x, p.B.y, 'L=' + fmt(this.params.L, 0) + 'mm');
        }
    }

    _renderFourBar(res, theta) {
        const r = this.renderer;
        const p = res.points;

        // Bâti O₂O₄ (pièce 0) + hachures
        r.drawGround(p.O2.x - 20, p.O2.y, p.O4.x + 20, p.O4.y);
        r.drawBar(p.O2.x, p.O2.y, p.O4.x, p.O4.y, PIECE_COLORS[0], this.showLabels ? '0' : '', 2);

        // Manivelle O₂A (pièce 1)
        r.drawBar(p.O2.x, p.O2.y, p.A.x, p.A.y, PIECE_COLORS[1], this.showLabels ? '1' : '');

        // Coupleur AB (pièce 2)
        r.drawBar(p.A.x, p.A.y, p.B.x, p.B.y, PIECE_COLORS[2], this.showLabels ? '2' : '');

        // Balancier O₄B (pièce 3)
        r.drawBar(p.O4.x, p.O4.y, p.B.x, p.B.y, PIECE_COLORS[3], this.showLabels ? '3' : '');

        // Pivots fixes
        r.drawFixedPivot(p.O2.x, p.O2.y);
        r.drawFixedPivot(p.O4.x, p.O4.y);

        // Pivots mobiles
        r.drawMobilePivot(p.A.x, p.A.y);
        r.drawMobilePivot(p.B.x, p.B.y);

        // Cotes
        if (this.showDimensions) {
            this._drawDimension(p.O2.x, p.O2.y, p.A.x, p.A.y, 'a₂=' + fmt(this.params.a2, 0));
            this._drawDimension(p.A.x, p.A.y, p.B.x, p.B.y, 'a₃=' + fmt(this.params.a3, 0));
            this._drawDimension(p.O4.x, p.O4.y, p.B.x, p.B.y, 'a₄=' + fmt(this.params.a4, 0));
        }
    }

    _renderGearTrain(res, theta) {
        const r = this.renderer;
        const omega1Rad = this.params.omega * TWO_PI / 60;

        // Roue 1 (centrée à l'origine)
        r.drawGear(0, 0, res.R1, this.params.Z1, theta, PIECE_COLORS[1]);
        r.drawFixedPivot(0, 0);
        if (this.showLabels) {
            const s = r.toScreen(0, -res.R1 - 10);
            r.ctx.font = 'bold 11px "Inter", sans-serif';
            r.ctx.fillStyle = PIECE_COLORS[1];
            r.ctx.textAlign = 'center';
            r.ctx.fillText('Z₁=' + this.params.Z1, s.x, s.y);
        }

        // Roue 2 (à droite)
        const x2 = res.entraxe12;
        const theta2 = theta * res.ratio12;
        r.drawGear(x2, 0, res.R2, this.params.Z2, theta2, PIECE_COLORS[2]);
        r.drawFixedPivot(x2, 0);
        if (this.showLabels) {
            const s = r.toScreen(x2, -res.R2 - 10);
            r.ctx.font = 'bold 11px "Inter", sans-serif';
            r.ctx.fillStyle = PIECE_COLORS[2];
            r.ctx.textAlign = 'center';
            r.ctx.fillText('Z₂=' + this.params.Z2, s.x, s.y);
        }

        // Roue 3 (si présente)
        if (res.hasThird) {
            const x3 = x2 + res.entraxe23;
            const theta3 = theta2 * (-this.params.Z2 / this.params.Z3);
            r.drawGear(x3, 0, res.R3, this.params.Z3, theta3, PIECE_COLORS[3]);
            r.drawFixedPivot(x3, 0);
            if (this.showLabels) {
                const s = r.toScreen(x3, -res.R3 - 10);
                r.ctx.font = 'bold 11px "Inter", sans-serif';
                r.ctx.fillStyle = PIECE_COLORS[3];
                r.ctx.textAlign = 'center';
                r.ctx.fillText('Z₃=' + this.params.Z3, s.x, s.y);
            }
        }

        // Ratio affiché
        const s = r.toScreen(x2 / 2, res.R1 + 20);
        r.ctx.font = '12px "Roboto Mono", monospace';
        r.ctx.fillStyle = '#333';
        r.ctx.textAlign = 'center';
        r.ctx.fillText('i = ' + fmt(res.hasThird ? res.ratio13 : res.ratio12, 3), s.x, s.y);
    }

    _renderRackPinion(res, theta) {
        const r = this.renderer;
        const R = res.R;

        // Pignon (centré à l'origine)
        r.drawGear(0, 0, R, this.params.Z, theta, PIECE_COLORS[1]);
        r.drawFixedPivot(0, 0);

        // Crémaillère (sous le pignon)
        const rackY = -R;
        r.drawRack(0, rackY, 300, this.params.module_m, -res.X);

        if (this.showLabels) {
            const s = r.toScreen(0, R + 10);
            r.ctx.font = 'bold 11px "Inter", sans-serif';
            r.ctx.fillStyle = PIECE_COLORS[1];
            r.ctx.textAlign = 'center';
            r.ctx.fillText('1 (pignon)', s.x, s.y);

            const s2 = r.toScreen(-res.X, rackY - 15);
            r.ctx.fillStyle = PIECE_COLORS[2];
            r.ctx.fillText('2 (crémaillère)', s2.x, s2.y);
        }
    }

    _renderEccentric(res, theta) {
        const r = this.renderer;

        // Disque excentrique
        r.drawEccentric(0, 0, this.params.e, this.params.R, theta, PIECE_COLORS[1]);

        // Suiveur (ligne horizontale au-dessus)
        const followerY = res.followerY;
        r.drawGround(-80, followerY, 80, followerY);

        // Indicateur de position du suiveur
        const sf = r.toScreen(0, followerY);
        r.ctx.strokeStyle = PIECE_COLORS[3];
        r.ctx.lineWidth = 3;
        r.ctx.beginPath();
        r.ctx.moveTo(sf.x - 25, sf.y);
        r.ctx.lineTo(sf.x + 25, sf.y);
        r.ctx.stroke();

        // Ligne de contact
        const sc = r.toScreen(res.center.x, res.center.y);
        r.ctx.strokeStyle = '#999';
        r.ctx.lineWidth = 0.8;
        r.ctx.setLineDash([3, 3]);
        r.ctx.beginPath();
        r.ctx.moveTo(sf.x, sf.y);
        r.ctx.lineTo(sc.x, sc.y);
        r.ctx.stroke();
        r.ctx.setLineDash([]);

        r.drawFixedPivot(0, 0);

        if (this.showLabels) {
            const s = r.toScreen(this.params.R + 10, 0);
            r.ctx.font = 'bold 11px "Inter", sans-serif';
            r.ctx.fillStyle = PIECE_COLORS[1];
            r.ctx.fillText('1', s.x, s.y);
        }
    }

    _renderCamFollower(res, theta) {
        const r = this.renderer;

        // Profil de la came
        if (this.camProfile) {
            r.drawCamProfile(0, 0, this.camProfile, this.params.Rg, theta, PIECE_COLORS[1]);
        }

        // Galet (cercle au sommet)
        const galetY = res.followerY;
        const sg = r.toScreen(0, galetY);
        r.ctx.beginPath();
        r.ctx.arc(sg.x, sg.y, this.params.Rg * r.scale, 0, TWO_PI);
        r.ctx.strokeStyle = PIECE_COLORS[3];
        r.ctx.lineWidth = 2;
        r.ctx.fillStyle = PIECE_COLORS[3] + '20';
        r.ctx.fill();
        r.ctx.stroke();

        // Tige du suiveur (ligne verticale au-dessus)
        const sTop = r.toScreen(0, galetY + 50);
        r.ctx.strokeStyle = PIECE_COLORS[3];
        r.ctx.lineWidth = 2;
        r.ctx.beginPath();
        r.ctx.moveTo(sg.x, sg.y);
        r.ctx.lineTo(sTop.x, sTop.y);
        r.ctx.stroke();

        // Guide de la tige (hachures)
        const guideY = galetY + 40;
        r.drawGround(-15, guideY, 15, guideY);

        r.drawFixedPivot(0, 0);

        if (this.showLabels) {
            const s1 = r.toScreen(-this.params.Rb - 10, 0);
            r.ctx.font = 'bold 11px "Inter", sans-serif';
            r.ctx.fillStyle = PIECE_COLORS[1];
            r.ctx.fillText('1 (came)', s1.x, s1.y);
        }
    }

    // ---- Cotation ----
    _drawDimension(wx1, wy1, wx2, wy2, text) {
        const r = this.renderer;
        const s1 = r.toScreen(wx1, wy1);
        const s2 = r.toScreen(wx2, wy2);
        const mx = (s1.x + s2.x) / 2;
        const my = (s1.y + s2.y) / 2;

        r.ctx.save();
        r.ctx.font = '10px "Roboto Mono", monospace';
        r.ctx.fillStyle = '#666';
        r.ctx.textAlign = 'center';
        r.ctx.fillText(text, mx, my - 14);
        r.ctx.restore();
    }

    // ---- Tableau de valeurs instantanées ----
    _updateValuesTable(result, theta) {
        const thetaDeg = toDeg(((theta % TWO_PI) + TWO_PI) % TWO_PI);
        const thetaRad = ((theta % TWO_PI) + TWO_PI) % TWO_PI;
        let rows = '';

        const row = (name, val, unit) => `<tr><td>${name}</td><td>${val} <span class="unit-cell">${unit}</span></td></tr>`;

        rows += row('θ entrée', fmt(thetaDeg) + '° / ' + fmt(thetaRad, 3) + ' rad', '');

        switch (this.currentMechId) {
            case 'slider-crank':
                rows += row('x piston', fmt(result.xB), 'mm');
                rows += row('φ bielle', fmt(toDeg(result.phi)) + '°', '');
                rows += row('v piston', fmt(result.vB), 'mm/s');
                rows += row('a piston', fmt(result.aB), 'mm/s²');
                rows += row('ω bielle', fmt(result.omegaBielle, 3), 'rad/s');
                rows += row('résidu', result.residual.toExponential(2), 'mm');
                break;
            case 'four-bar':
                rows += row('θ₃ coupleur', fmt(toDeg(result.theta3)) + '°', '');
                rows += row('θ₄ balancier', fmt(toDeg(result.theta4)) + '°', '');
                rows += row('ω₃', fmt(result.omega3, 3), 'rad/s');
                rows += row('ω₄', fmt(result.omega4, 3), 'rad/s');
                rows += row('α₃', fmt(result.alpha3, 2), 'rad/s²');
                rows += row('α₄', fmt(result.alpha4, 2), 'rad/s²');
                rows += row('résidu', result.residual.toExponential(2), 'mm');
                break;
            case 'gear-train':
                rows += row('ω₁', fmt(this.params.omega), 'tr/min');
                rows += row('ω₂', fmt(result.omega2 * 60 / TWO_PI), 'tr/min');
                rows += row('i₁₂', fmt(result.ratio12, 4), '');
                if (result.hasThird) {
                    rows += row('ω₃', fmt(result.omega3 * 60 / TWO_PI), 'tr/min');
                    rows += row('i₁₃', fmt(result.ratio13, 4), '');
                }
                rows += row('entraxe', fmt(result.entraxe12), 'mm');
                break;
            case 'rack-pinion':
                rows += row('R primitif', fmt(result.R), 'mm');
                rows += row('X déplacement', fmt(result.X), 'mm');
                rows += row('V linéaire', fmt(result.V), 'mm/s');
                break;
            case 'eccentric':
                rows += row('levée h', fmt(result.h), 'mm');
                rows += row('vitesse v', fmt(result.v), 'mm/s');
                rows += row('accélération a', fmt(result.a), 'mm/s²');
                break;
            case 'cam-follower':
                rows += row('levée h', fmt(result.h), 'mm');
                rows += row('vitesse v', fmt(result.v), 'mm/s');
                rows += row('accélération a', fmt(result.a), 'mm/s²');
                rows += row('position suiveur', fmt(result.followerY), 'mm');
                break;
            case 'custom':
                rows += row('Articulations', this.customMech.nodes.length, '');
                rows += row('Liaisons', this.customMech.constraints.length, '');
                rows += row('Résidu NR', result.residual.toExponential(2), 'mm');
                if (this.selectedNodeId) {
                    const node = this.customMech.nodes.find(n => n.id === this.selectedNodeId);
                    if (node) {
                        rows += row(`Nom [${node.id.substring(0, 4)}]`, node.label || 'Pivot', '');
                        rows += row('Type', node.type, '');
                        rows += row('Coord X', fmt(node.x, 1), 'mm');
                        rows += row('Coord Y', fmt(node.y, 1), 'mm');
                    }
                }
                break;
        }

        this.valuesBody.innerHTML = rows;
    }

    // ---- Export CSV ----
    exportCSV() {
        const mech = MECHANISMS[this.currentMechId];
        const omegaRad = this.params.omega * TWO_PI / 60;
        let csv = '';

        switch (this.currentMechId) {
            case 'slider-crank':
                csv = 'theta_deg;theta_rad;x_mm;v_mm_s;a_mm_s2;phi_deg\n';
                for (let deg = 0; deg <= 360; deg++) {
                    const theta = toRad(deg);
                    const res = solveSliderCrank(this.params.r, this.params.L, theta, omegaRad);
                    if (res) csv += `${deg};${fmt(theta, 4)};${fmt(res.xB)};${fmt(res.vB)};${fmt(res.aB)};${fmt(toDeg(res.phi))}\n`;
                }
                break;
            case 'four-bar':
                csv = 'theta2_deg;theta3_deg;theta4_deg;omega3_rad_s;omega4_rad_s;alpha3_rad_s2;alpha4_rad_s2\n';
                for (let deg = 0; deg <= 360; deg++) {
                    const theta = toRad(deg);
                    const res = solveFourBar(this.params.a1, this.params.a2, this.params.a3, this.params.a4, theta, omegaRad, this.fourBarConfig);
                    if (res && res.valid) {
                        csv += `${deg};${fmt(toDeg(res.theta3))};${fmt(toDeg(res.theta4))};${fmt(res.omega3, 4)};${fmt(res.omega4, 4)};${fmt(res.alpha3)};${fmt(res.alpha4)}\n`;
                    }
                }
                break;
            default:
                csv = 'theta_deg;position;velocity;acceleration\n';
                for (let deg = 0; deg <= 360; deg++) {
                    csv += `${deg};${fmt(this.graphData.pos[deg] || 0)};${fmt(this.graphData.vel[deg] || 0)};${fmt(this.graphData.acc[deg] || 0)}\n`;
                }
        }

        this._downloadFile(csv, `cinematique_${this.currentMechId}.csv`, 'text/csv;charset=utf-8');
    }

    // ---- Export SVG ----
    exportSVG() {
        const omegaRad = this.params.omega * TWO_PI / 60;
        const result = this._solve(this.anim.theta, omegaRad);
        if (!result) return;

        const scale = 2;
        const w = 800, h = 500;
        const cx = w / 2, cy = h / 2;
        const tx = (wx) => cx + wx * scale;
        const ty = (wy) => cy - wy * scale;

        let svg = `<?xml version="1.0" encoding="UTF-8"?>\n`;
        svg += `<svg xmlns="http://www.w3.org/2000/svg" width="${w}" height="${h}" viewBox="0 0 ${w} ${h}">\n`;
        svg += `<rect width="100%" height="100%" fill="#fafafa"/>\n`;

        // Axes de référence
        svg += `<line x1="0" y1="${cy}" x2="${w}" y2="${cy}" stroke="#bdbdbd" stroke-width="1" stroke-dasharray="3,3"/>\n`;
        svg += `<line x1="${cx}" y1="0" x2="${cx}" y2="${h}" stroke="#bdbdbd" stroke-width="1" stroke-dasharray="3,3"/>\n`;
        svg += `<text x="${w-20}" y="${cy-5}" font-size="12" fill="#666">x</text>\n`;
        svg += `<text x="${cx+5}" y="15" font-size="12" fill="#666">y</text>\n`;

        // Éléments géométriques spécifiques par mécanisme
        if (this.currentMechId === 'slider-crank') {
            const pts = result.points;
            svg += `<line x1="${tx(pts.O.x)}" y1="${ty(pts.O.y)}" x2="${tx(pts.A.x)}" y2="${ty(pts.A.y)}" stroke="${PIECE_COLORS[1]}" stroke-width="4" stroke-linecap="round"/>\n`;
            svg += `<line x1="${tx(pts.A.x)}" y1="${ty(pts.A.y)}" x2="${tx(pts.B.x)}" y2="${ty(pts.B.y)}" stroke="${PIECE_COLORS[2]}" stroke-width="4" stroke-linecap="round"/>\n`;
            // Piston
            svg += `<rect x="${tx(pts.B.x)-15}" y="${ty(pts.B.y)-8}" width="30" height="16" fill="${PIECE_COLORS[3]}30" stroke="${PIECE_COLORS[3]}" stroke-width="2" rx="2"/>\n`;
        } else if (this.currentMechId === 'four-bar') {
            const pts = result.points;
            svg += `<line x1="${tx(pts.O2.x)}" y1="${ty(pts.O2.y)}" x2="${tx(pts.O4.x)}" y2="${ty(pts.O4.y)}" stroke="${PIECE_COLORS[0]}" stroke-width="2"/>\n`;
            svg += `<line x1="${tx(pts.O2.x)}" y1="${ty(pts.O2.y)}" x2="${tx(pts.A.x)}" y2="${ty(pts.A.y)}" stroke="${PIECE_COLORS[1]}" stroke-width="4" stroke-linecap="round"/>\n`;
            svg += `<line x1="${tx(pts.A.x)}" y1="${ty(pts.A.y)}" x2="${tx(pts.B.x)}" y2="${ty(pts.B.y)}" stroke="${PIECE_COLORS[2]}" stroke-width="4" stroke-linecap="round"/>\n`;
            svg += `<line x1="${tx(pts.O4.x)}" y1="${ty(pts.O4.y)}" x2="${tx(pts.B.x)}" y2="${ty(pts.B.y)}" stroke="${PIECE_COLORS[3]}" stroke-width="4" stroke-linecap="round"/>\n`;
        } else if (this.currentMechId === 'gear-train') {
            // Roue 1
            svg += `<circle cx="${tx(0)}" cy="${ty(0)}" r="${result.R1 * scale}" fill="${PIECE_COLORS[1]}20" stroke="${PIECE_COLORS[1]}" stroke-width="2"/>\n`;
            svg += `<line x1="${tx(0)}" y1="${ty(0)}" x2="${tx(result.points.P1.x)}" y2="${ty(result.points.P1.y)}" stroke="${PIECE_COLORS[1]}" stroke-width="2"/>\n`;
            // Roue 2
            svg += `<circle cx="${tx(result.entraxe12)}" cy="${ty(0)}" r="${result.R2 * scale}" fill="${PIECE_COLORS[2]}20" stroke="${PIECE_COLORS[2]}" stroke-width="2"/>\n`;
            svg += `<line x1="${tx(result.entraxe12)}" y1="${ty(0)}" x2="${tx(result.points.P2.x)}" y2="${ty(result.points.P2.y)}" stroke="${PIECE_COLORS[2]}" stroke-width="2"/>\n`;
            // Roue 3
            if (result.hasThird) {
                const x3 = result.entraxe12 + result.entraxe23;
                svg += `<circle cx="${tx(x3)}" cy="${ty(0)}" r="${result.R3 * scale}" fill="${PIECE_COLORS[3]}20" stroke="${PIECE_COLORS[3]}" stroke-width="2"/>\n`;
                svg += `<line x1="${tx(x3)}" y1="${ty(0)}" x2="${tx(result.points.P3.x)}" y2="${ty(result.points.P3.y)}" stroke="${PIECE_COLORS[3]}" stroke-width="2"/>\n`;
            }
        } else if (this.currentMechId === 'rack-pinion') {
            // Pinion
            svg += `<circle cx="${tx(0)}" cy="${ty(0)}" r="${result.R * scale}" fill="${PIECE_COLORS[1]}20" stroke="${PIECE_COLORS[1]}" stroke-width="2"/>\n`;
            svg += `<line x1="${tx(0)}" y1="${ty(0)}" x2="${tx(result.points.P1.x)}" y2="${ty(result.points.P1.y)}" stroke="${PIECE_COLORS[1]}" stroke-width="2"/>\n`;
            // Crémaillère
            const rackY = -result.R;
            svg += `<line x1="${tx(-200)}" y1="${ty(rackY)}" x2="${tx(200)}" y2="${ty(rackY)}" stroke="${PIECE_COLORS[2]}" stroke-width="4"/>\n`;
            svg += `<line x1="${tx(-200)}" y1="${ty(rackY)}" x2="${tx(-200)}" y2="${ty(rackY - 10)}" stroke="${PIECE_COLORS[2]}" stroke-width="2"/>\n`;
            svg += `<line x1="${tx(200)}" y1="${ty(rackY)}" x2="${tx(200)}" y2="${ty(rackY - 10)}" stroke="${PIECE_COLORS[2]}" stroke-width="2"/>\n`;
        } else if (this.currentMechId === 'eccentric') {
            // Disque
            svg += `<circle cx="${tx(result.center.x)}" cy="${ty(result.center.y)}" r="${result.R * scale}" fill="${PIECE_COLORS[1]}20" stroke="${PIECE_COLORS[1]}" stroke-width="2"/>\n`;
            svg += `<line x1="${tx(0)}" y1="${ty(0)}" x2="${tx(result.center.x)}" y2="${ty(result.center.y)}" stroke="#666" stroke-width="1.5" stroke-dasharray="3,3"/>\n`;
            // Suiveur plat
            svg += `<line x1="${tx(-70)}" y1="${ty(result.followerY)}" x2="${tx(70)}" y2="${ty(result.followerY)}" stroke="${PIECE_COLORS[3]}" stroke-width="4"/>\n`;
        } else if (this.currentMechId === 'cam-follower') {
            // Profil came
            if (this.camProfile) {
                let ptsStr = '';
                for (const p of this.camProfile) {
                    const angle = p.angle - this.anim.theta;
                    const px = p.r * Math.cos(angle);
                    const py = p.r * Math.sin(angle);
                    ptsStr += `${tx(px)},${ty(py)} `;
                }
                svg += `<polygon points="${ptsStr}" fill="${PIECE_COLORS[1]}20" stroke="${PIECE_COLORS[1]}" stroke-width="2"/>\n`;
            }
            // Galet
            svg += `<circle cx="${tx(0)}" cy="${ty(result.followerY)}" r="${this.params.Rg * scale}" fill="${PIECE_COLORS[3]}20" stroke="${PIECE_COLORS[3]}" stroke-width="2"/>\n`;
            // Tige suiveur
            svg += `<line x1="${tx(0)}" y1="${ty(result.followerY)}" x2="${tx(0)}" y2="${ty(result.followerY + 50)}" stroke="${PIECE_COLORS[3]}" stroke-width="3"/>\n`;
        }

        // Pivots & Liaisons fixes
        if (result.points) {
            for (const [key, pt] of Object.entries(result.points)) {
                // Ne dessiner que les articulations physiques principales
                if (key.startsWith('O') || key === 'A' || key === 'B') {
                    const isFixed = key.startsWith('O');
                    svg += `<circle cx="${tx(pt.x)}" cy="${ty(pt.y)}" r="4.5" fill="#fff" stroke="#333" stroke-width="1.5"/>\n`;
                    svg += `<circle cx="${tx(pt.x)}" cy="${ty(pt.y)}" r="1.5" fill="#333"/>\n`;
                    svg += `<text x="${tx(pt.x)+8}" y="${ty(pt.y)-8}" font-size="10" font-family="'Roboto Mono', monospace" fill="#555">${key}</text>\n`;
                }
            }
        } else {
            // Pivot central pour came/excentrique/pignon
            svg += `<circle cx="${tx(0)}" cy="${ty(0)}" r="4.5" fill="#fff" stroke="#333" stroke-width="1.5"/>\n`;
            svg += `<circle cx="${tx(0)}" cy="${ty(0)}" r="1.5" fill="#333"/>\n`;
            svg += `<text x="${tx(0)+8}" y="${ty(0)-8}" font-size="10" font-family="'Roboto Mono', monospace" fill="#555">O</text>\n`;
        }

        // Info mécanisme en légende
        const mech = MECHANISMS[this.currentMechId];
        svg += `<rect x="15" y="15" width="220" height="60" fill="#ffffff" stroke="#e0e0e0" rx="4"/>\n`;
        svg += `<text x="25" y="34" font-size="13" font-family="-apple-system, BlinkMacSystemFont, sans-serif" font-weight="bold" fill="#333">${mech.name}</text>\n`;
        svg += `<text x="25" y="52" font-size="10" font-family="'Roboto Mono', monospace" fill="#666">Angle theta = ${fmt(toDeg(this.anim.theta))}°</text>\n`;
        svg += `<text x="25" y="66" font-size="9" font-family="-apple-system, sans-serif" fill="#999">SimCinématique ISO 3952</text>\n`;

        svg += `</svg>`;

        this._downloadFile(svg, `schema_${this.currentMechId}.svg`, 'image/svg+xml');
    }


    // ========================================================================
    // LOGIQUE DU TABLEAU DE BORD INTÉGRÉ (BIBLIOTHÈQUE & CONCEPTION)
    // ========================================================================

    _initDashboard() {
        this.btnToggleLibrary = document.getElementById('btnToggleLibrary');
        this.btnToggleCreator = document.getElementById('btnToggleCreator');
        this.leftSidebar = document.getElementById('leftSidebar');
        this.sidebarLibrary = document.getElementById('sidebarLibrary');
        this.sidebarCreator = document.getElementById('sidebarCreator');
        this.presetItems = document.querySelectorAll('.preset-item');
        this.savesList = document.getElementById('savesList');
        
        this.btnTriggerImport = document.getElementById('btnTriggerImport');
        this.importFile = document.getElementById('importFile');
        this.btnDownloadSave = document.getElementById('btnDownloadSave');

        // Basculer vers l'onglet Bibliothèque
        this.btnToggleLibrary.addEventListener('click', () => {
            this.btnToggleLibrary.classList.add('active');
            this.btnToggleCreator.classList.remove('active');
            this.sidebarLibrary.style.display = 'block';
            this.sidebarCreator.style.display = 'none';
            this.leftSidebar.classList.add('active');
            
            // Revenir au preset sélectionné s'il y en a un
            if (this.currentMechId !== 'custom') {
                this.isCustomMode = false;
                this.switchMechanism(this.currentMechId);
            }
        });

        // Basculer vers l'onglet Mode Création
        this.btnToggleCreator.addEventListener('click', () => {
            this.btnToggleCreator.classList.add('active');
            this.btnToggleLibrary.classList.remove('active');
            this.sidebarLibrary.style.display = 'none';
            this.sidebarCreator.style.display = 'block';
            this.leftSidebar.classList.add('active');
            
            if (!this.isCustomMode) {
                this.startCustomMode();
            }
        });

        // Charger un modèle prédéfini
        this.presetItems.forEach(item => {
            item.addEventListener('click', () => {
                const presetId = item.dataset.preset;
                this.isCustomMode = false;
                document.getElementById('editorToolbar').style.display = 'none';
                this.mechanismSelect.value = presetId;
                this.switchMechanism(presetId);
            });
        });

        // Importer JSON
        this.btnTriggerImport.addEventListener('click', () => this.importFile.click());
        this.importFile.addEventListener('change', (e) => {
            const file = e.target.files[0];
            if (!file) return;
            const reader = new FileReader();
            reader.onload = (evt) => {
                try {
                    const data = JSON.parse(evt.target.result);
                    if (data.nodes && data.constraints) {
                        this.customMech = data;
                        this.isCustomMode = true;
                        this.currentMechId = 'custom';
                        
                        // Activer l'onglet création
                        this.btnToggleCreator.click();
                        
                        this.update(0);
                    } else {
                        alert("Format JSON invalide. Il doit contenir 'nodes' et 'constraints'.");
                    }
                } catch (err) {
                    alert("Fichier corrompu ou illisible.");
                }
            };
            reader.readAsText(file);
        });

        // Exporter JSON
        this.btnDownloadSave.addEventListener('click', () => {
            if (!this.isCustomMode || !this.customMech) {
                alert("Créez d'abord un schéma en mode création pour pouvoir l'exporter.");
                return;
            }
            const content = JSON.stringify(this.customMech, null, 2);
            this._downloadFile(content, `${this.customMech.name || 'custom'}.json`, 'application/json');
        });

        // Charger la liste des sauvegardes locales initialement
        this._loadSavesList();
    }

    startCustomMode() {
        this.isCustomMode = true;
        this.currentMechId = 'custom';
        this.mechanismSelect.value = '';
        
        if (!this.customMech) {
            this.customMech = {
                name: "Nouveau Mécanisme",
                nodes: [
                    { id: "O", x: 0, y: 0, type: "fixed", label: "Bâti O" }
                ],
                constraints: []
            };
        }
        this.selectedNodeId = null;
        this.activeTool = 'select';
        this._updateToolbarButtons();
        
        this.anim.reset();
        this.trajectory = [];
        this.update(0);
    }

    _loadSavesList() {
        if (!this.savesList) return;
        this.savesList.innerHTML = '';
        const saves = JSON.parse(localStorage.getItem('sim_cinematique_saves') || '{}');
        const keys = Object.keys(saves);
        if (keys.length === 0) {
            this.savesList.innerHTML = '<div class="empty-saves-msg">Aucune sauvegarde locale disponible.</div>';
            return;
        }

        keys.forEach(key => {
            const mech = saves[key];
            const card = document.createElement('div');
            card.className = 'save-card';
            card.innerHTML = `
                <div class="save-card-header">
                    <span class="save-title">${mech.name || 'Sans titre'}</span>
                    <span class="save-date">${mech.date || ''}</span>
                </div>
                <div class="save-card-actions">
                    <button class="save-load-btn" data-id="${key}">Ouvrir</button>
                    <button class="save-delete-btn" data-id="${key}">Supprimer</button>
                </div>
            `;

            card.querySelector('.save-load-btn').addEventListener('click', () => {
                this.customMech = mech;
                this.isCustomMode = true;
                this.currentMechId = 'custom';
                
                // Activer l'onglet création
                this.btnToggleCreator.click();
                
                this.update(0);
            });

            card.querySelector('.save-delete-btn').addEventListener('click', () => {
                if (confirm(`Supprimer la sauvegarde "${mech.name}" ?`)) {
                    delete saves[key];
                    localStorage.setItem('sim_cinematique_saves', JSON.stringify(saves));
                    this._loadSavesList();
                }
            });

            this.savesList.appendChild(card);
        });
    }

    _updateStructureTree() {
        const tree = document.getElementById('structureTree');
        if (!tree) return;
        tree.innerHTML = '';
        
        if (!this.isCustomMode || !this.customMech) {
            tree.innerHTML = '<li class="empty-saves-msg">Passez en mode Création pour voir les composants.</li>';
            return;
        }

        // Articulations (Nodes)
        this.customMech.nodes.forEach(node => {
            const li = document.createElement('li');
            li.className = 'tree-item';
            if (this.selectedNodeId === node.id) {
                li.classList.add('selected');
            }
            
            let icon = '◦';
            let typeLabel = 'Pivot Libre';
            if (node.type === 'fixed') {
                icon = '⊙';
                typeLabel = 'Pivot Fixe';
            } else if (node.type === 'motor') {
                icon = '↻';
                typeLabel = 'Moteur';
            }

            li.innerHTML = `
                <span class="tree-item-label" title="${typeLabel}">${icon} ${node.label || node.id}</span>
                <button class="tree-item-action delete-item" title="Supprimer">🗑</button>
            `;

            li.querySelector('.tree-item-label').addEventListener('click', () => {
                this.selectedNodeId = node.id;
                this._updateStructureTree();
                this.update(this.anim.theta);
            });

            li.querySelector('.delete-item').addEventListener('click', (e) => {
                e.stopPropagation();
                this.selectedNodeId = node.id;
                this._deleteSelectedElement();
            });

            tree.appendChild(li);
        });

        // Liaisons (Constraints)
        this.customMech.constraints.forEach((c, idx) => {
            const li = document.createElement('li');
            li.className = 'tree-item';
            
            let label = '';
            let icon = '▬';
            if (c.type === 'distance') {
                const nA = this.customMech.nodes.find(n => n.id === c.nodeAId);
                const nB = this.customMech.nodes.find(n => n.id === c.nodeBId);
                label = `Barre ${nA ? nA.label || nA.id : '?'}-${nB ? nB.label || nB.id : '?'}`;
            } else if (c.type === 'slider') {
                const nA = this.customMech.nodes.find(n => n.id === c.nodeId);
                label = `Glissière ${nA ? nA.label || nA.id : '?'}`;
                icon = '⬚';
            }

            li.innerHTML = `
                <span class="tree-item-label">${icon} ${label}</span>
                <button class="tree-item-action delete-item" title="Supprimer">🗑</button>
            `;

            li.querySelector('.delete-item').addEventListener('click', (e) => {
                e.stopPropagation();
                this.customMech.constraints.splice(idx, 1);
                this.update(this.anim.theta);
            });

            tree.appendChild(li);
        });
    }

    // ========================================================================
    // LOGIQUE DU MODE CRÉATION LIBRE (TOOLBAR & INTERACTIONS)
    // ========================================================================

    _initCreatorToolbar() {
        this.toolButtons = {
            select: document.getElementById('toolSelect'),
            anchor: document.getElementById('toolAnchor'),
            point: document.getElementById('toolPoint'),
            bar: document.getElementById('toolBar'),
            slider: document.getElementById('toolSlider'),
            motor: document.getElementById('toolMotor'),
            gear: document.getElementById('toolGear'),
            measure: document.getElementById('toolMeasure'),
            duplicate: document.getElementById('toolDuplicate'),
            delete: document.getElementById('toolDelete'),
            save: document.getElementById('toolSave')
        };

        Object.keys(this.toolButtons).forEach(tool => {
            if (tool === 'delete') {
                this.toolButtons[tool].addEventListener('click', () => this._deleteSelectedElement());
            } else if (tool === 'save') {
                this.toolButtons[tool].addEventListener('click', () => this._saveCurrentMechanism());
            } else {
                this.toolButtons[tool].addEventListener('click', () => {
                    this.setTool(tool);
                });
            }
        });

        // Initialiser l'historique et raccourcis
        this._initHistory();
        
        window.addEventListener('keydown', (e) => {
            if (!this.isCustomMode) return;
            if (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT' || e.target.tagName === 'TEXTAREA') {
                return;
            }
            
            // Ctrl+Z (Undo)
            if ((e.ctrlKey || e.metaKey) && e.key === 'z') {
                e.preventDefault();
                this.undo();
                return;
            }
            // Ctrl+Y (Redo)
            if ((e.ctrlKey || e.metaKey) && e.key === 'y') {
                e.preventDefault();
                this.redo();
                return;
            }
            
            const key = e.key.toLowerCase();
            if (key === 'v') this.setTool('select');
            else if (key === 'a') this.setTool('anchor');
            else if (key === 'p') this.setTool('point');
            else if (key === 'l') this.setTool('bar');
            else if (key === 'g') this.setTool('slider');
            else if (key === 'm') this.setTool('motor');
            else if (key === 'e') this.setTool('gear');
            else if (key === 'd') this.setTool('measure');
            else if (key === 'c') this.setTool('duplicate');
            else if (e.key === 'Delete' || e.key === 'Backspace') {
                this._deleteSelectedElement();
            } else if (e.key === 'Escape') {
                this.selectedNodeId = null;
                this.update(this.anim.theta);
            }
        });

        // Écouteur de clic sur le canvas de dessin
        const wrapper = document.getElementById('canvasWrapper');
        wrapper.addEventListener('click', (e) => {
            if (!this.isCustomMode) return;
            if (this.isPanning || this.isDraggingAngle || this.isDraggingNode) return;

            const rect = this.renderer.canvas.getBoundingClientRect();
            const mouseX = e.clientX - rect.left;
            const mouseY = e.clientY - rect.top;
            const worldPos = this.renderer.toWorld(mouseX, mouseY);

            this._handleCanvasClick(worldPos);
        });
    }

    setTool(tool) {
        if (!this.toolButtons[tool]) return;
        this.activeTool = tool;
        this._updateToolbarButtons();
        this.selectedNodeId = null;
        this.selectedConstraint = null;
        this._updateContextualParams();
        
        const wrapper = document.getElementById('canvasWrapper');
        if (wrapper) {
            wrapper.className = 'canvas-wrapper';
            if (tool === 'select') {
                wrapper.classList.add('tool-select');
            } else {
                wrapper.classList.add('tool-active');
            }
        }
        this.update(this.anim.theta);
    }

    _updateToolbarButtons() {
        Object.keys(this.toolButtons).forEach(tool => {
            if (tool !== 'delete' && tool !== 'save') {
                this.toolButtons[tool].classList.toggle('active', this.activeTool === tool);
            }
        });
    }

    _handleCanvasClick(pos) {
        const snapped = this._applySnapping(pos, this.selectedNodeId);
        const clickedNode = this._findNodeAt(pos);

        if (this.activeTool === 'select') {
            if (clickedNode) {
                this.selectedNodeId = clickedNode.id;
                this.selectedConstraint = null;
            } else {
                const clickedBar = this._findBarAt(pos);
                if (clickedBar) {
                    this.selectedConstraint = clickedBar;
                    this.selectedNodeId = null;
                } else {
                    this.selectedNodeId = null;
                    this.selectedConstraint = null;
                }
            }
            this._updateContextualParams();
            this.update(this.anim.theta);
            return;
        }

        if (this.activeTool === 'anchor') {
            if (!clickedNode) {
                const id = 'N' + Date.now();
                this.customMech.nodes.push({
                    id, x: snapped.x, y: snapped.y, type: 'fixed', label: 'Bâti ' + (this.customMech.nodes.length)
                });
                this.saveHistoryState();
                this.update(this.anim.theta);
            }
            return;
        }

        if (this.activeTool === 'point') {
            if (!clickedNode) {
                const id = 'N' + Date.now();
                this.customMech.nodes.push({
                    id, x: snapped.x, y: snapped.y, type: 'free', label: 'Pivot ' + (this.customMech.nodes.length)
                });
                this.saveHistoryState();
                this.update(this.anim.theta);
            }
            return;
        }

        if (this.activeTool === 'bar') {
            if (clickedNode) {
                if (this.selectedNodeId && this.selectedNodeId !== clickedNode.id) {
                    const nodeA = this.customMech.nodes.find(n => n.id === this.selectedNodeId);
                    const len = Math.sqrt((nodeA.x - clickedNode.x)**2 + (nodeA.y - clickedNode.y)**2);
                    
                    this.customMech.constraints.push({
                        type: 'distance',
                        nodeAId: this.selectedNodeId,
                        nodeBId: clickedNode.id,
                        length: len
                    });
                    this.selectedNodeId = clickedNode.id;
                    this.saveHistoryState();
                    this.update(this.anim.theta);
                } else {
                    this.selectedNodeId = clickedNode.id;
                    this.update(this.anim.theta);
                }
            } else {
                // Clic dans le vide : crée un nœud libre et le connecte
                const id = 'N' + Date.now();
                const newNode = {
                    id, x: snapped.x, y: snapped.y, type: 'free', label: 'Pivot ' + (this.customMech.nodes.length)
                };
                this.customMech.nodes.push(newNode);
                
                if (this.selectedNodeId) {
                    const nodeA = this.customMech.nodes.find(n => n.id === this.selectedNodeId);
                    const len = Math.sqrt((nodeA.x - snapped.x)**2 + (nodeA.y - snapped.y)**2);
                    this.customMech.constraints.push({
                        type: 'distance',
                        nodeAId: this.selectedNodeId,
                        nodeBId: id,
                        length: len
                    });
                }
                
                this.selectedNodeId = id;
                this.saveHistoryState();
                this.update(this.anim.theta);
            }
            return;
        }

        if (this.activeTool === 'slider') {
            if (clickedNode && clickedNode.type === 'free') {
                const alreadySlider = this.customMech.constraints.find(c => c.type === 'slider' && c.nodeId === clickedNode.id);
                if (!alreadySlider) {
                    this.customMech.constraints.push({
                        type: 'slider',
                        nodeId: clickedNode.id,
                        anchorId: 'O',
                        angle: 0
                    });
                    this.saveHistoryState();
                    this.update(this.anim.theta);
                }
            }
            return;
        }

        if (this.activeTool === 'motor') {
            if (clickedNode && clickedNode.type === 'free') {
                const bar = this.customMech.constraints.find(c => 
                    c.type === 'distance' && 
                    (c.nodeAId === clickedNode.id || c.nodeBId === clickedNode.id)
                );
                if (bar) {
                    const parentId = bar.nodeAId === clickedNode.id ? bar.nodeBId : bar.nodeAId;
                    const parentNode = this.customMech.nodes.find(n => n.id === parentId);
                    
                    if (parentNode && parentNode.type === 'fixed') {
                        clickedNode.type = 'motor';
                        clickedNode.parentId = parentNode.id;
                        clickedNode.radius = bar.length;
                        clickedNode.speed = 1.0;
                        clickedNode.angleOffset = Math.atan2(clickedNode.y - parentNode.y, clickedNode.x - parentNode.x);
                        
                        this.customMech.constraints = this.customMech.constraints.filter(c => c !== bar);
                        this.saveHistoryState();
                        this.update(this.anim.theta);
                    }
                } else {
                    alert("L'articulation doit être liée par une barre à un pivot fixe pour pouvoir la motoriser.");
                }
            }
            return;
        }

        if (this.activeTool === 'gear') {
            if (clickedNode) {
                if (clickedNode.isGear) {
                    clickedNode.isGear = false;
                } else {
                    // Par défaut, engrenage de 30mm avec 24 dents
                    clickedNode.isGear = true;
                    clickedNode.radius = 30;
                    clickedNode.Z = 24;
                    this.selectedNodeId = clickedNode.id;
                    this.selectedConstraint = null;
                    this._updateContextualParams();
                }
                this.saveHistoryState();
                this.update(this.anim.theta);
            } else {
                alert("Veuillez cliquer sur un pivot existant (fixe ou mobile) pour le transformer en engrenage.");
            }
            return;
        }

        if (this.activeTool === 'duplicate') {
            if (this.selectedNodeId) {
                const original = this.customMech.nodes.find(n => n.id === this.selectedNodeId);
                if (original) {
                    const id = 'N' + Date.now();
                    const copy = JSON.parse(JSON.stringify(original));
                    copy.id = id;
                    copy.x = snapped.x;
                    copy.y = snapped.y;
                    copy.label = original.label + ' (Copie)';
                    this.customMech.nodes.push(copy);
                    
                    this.selectedNodeId = id;
                    this.saveHistoryState();
                    this.update(this.anim.theta);
                }
            } else {
                alert("Sélectionnez d'abord un pivot (outil Sélection) pour pouvoir le dupliquer.");
            }
            return;
        }
    }

    _findNodeAt(pos) {
        if (!this.customMech || !this.customMech.nodes) return null;
        return this.customMech.nodes.find(n => {
            const dist = Math.sqrt((n.x - pos.x)**2 + (n.y - pos.y)**2);
            return dist < 8;
        });
    }

    _deleteSelectedElement() {
        if (!this.selectedNodeId) return;
        this.customMech.nodes = this.customMech.nodes.filter(n => n.id !== this.selectedNodeId);
        this.customMech.constraints = this.customMech.constraints.filter(c => 
            c.nodeId !== this.selectedNodeId && 
            c.nodeAId !== this.selectedNodeId && 
            c.nodeBId !== this.selectedNodeId
        );
        this.selectedNodeId = null;
        this.update(this.anim.theta);
    }

    _saveCurrentMechanism() {
        if (!this.isCustomMode || !this.customMech) return;
        const name = prompt("Titre de la simulation :", this.customMech.name || "Mécanisme Personnalisé");
        if (name === null) return;
        this.customMech.name = name;
        this.customMech.date = new Date().toLocaleDateString('fr-FR') + ' ' + new Date().toLocaleTimeString('fr-FR', {hour: '2-digit', minute:'2-digit'});

        const saves = JSON.parse(localStorage.getItem('sim_cinematique_saves') || '{}');
        const key = 'save_' + Date.now();
        saves[key] = this.customMech;
        localStorage.setItem('sim_cinematique_saves', JSON.stringify(saves));
        alert("Simulation enregistrée avec succès !");
    }

    _downloadFile(content, filename, mimeType) {
        const blob = new Blob([content], { type: mimeType });
        const url = URL.createObjectURL(blob);
        const a = document.createElement('a');
        a.href = url;
        a.download = filename;
        document.body.appendChild(a);
        a.click();
        document.body.removeChild(a);
        URL.revokeObjectURL(url);
    }

    _initHistory() {
        this.historyStack = [];
        this.redoStack = [];
        
        document.getElementById('btnUndo').addEventListener('click', () => this.undo());
        document.getElementById('btnRedo').addEventListener('click', () => this.redo());
        this._updateHistoryButtons();
    }

    saveHistoryState() {
        if (!this.isCustomMode || !this.customMech) return;
        const snapshot = JSON.stringify(this.customMech);
        
        if (this.historyStack.length > 0 && this.historyStack[this.historyStack.length - 1] === snapshot) {
            return;
        }
        
        this.historyStack.push(snapshot);
        if (this.historyStack.length > 50) {
            this.historyStack.shift();
        }
        this.redoStack = [];
        this._updateHistoryButtons();
    }

    undo() {
        if (this.historyStack.length <= 1) return;
        const current = this.historyStack.pop();
        this.redoStack.push(current);
        
        const previous = this.historyStack[this.historyStack.length - 1];
        this.customMech = JSON.parse(previous);
        this.selectedNodeId = null;
        this.selectedConstraint = null;
        this._updateStructureTree();
        this._updateHistoryButtons();
        this._updateContextualParams();
        this.update(this.anim.theta);
    }

    redo() {
        if (this.redoStack.length === 0) return;
        const next = this.redoStack.pop();
        this.historyStack.push(next);
        
        this.customMech = JSON.parse(next);
        this.selectedNodeId = null;
        this.selectedConstraint = null;
        this._updateStructureTree();
        this._updateHistoryButtons();
        this._updateContextualParams();
        this.update(this.anim.theta);
    }

    _updateHistoryButtons() {
        const undoBtn = document.getElementById('btnUndo');
        const redoBtn = document.getElementById('btnRedo');
        if (undoBtn && redoBtn) {
            undoBtn.disabled = this.historyStack.length <= 1;
            redoBtn.disabled = this.redoStack.length === 0;
            
            undoBtn.classList.toggle('disabled', this.historyStack.length <= 1);
            redoBtn.classList.toggle('disabled', this.redoStack.length === 0);
        }
    }

    _updateContextualParams() {
        const container = document.getElementById('contextualParams');
        const fields = document.getElementById('contextualParamsFields');
        const staticParams = document.getElementById('sectionStaticParams');
        
        if (!this.isCustomMode || (!this.selectedNodeId && !this.selectedConstraint)) {
            if (container) container.style.display = 'none';
            if (staticParams) staticParams.style.display = 'block';
            return;
        }
        
        if (container) container.style.display = 'block';
        if (staticParams) staticParams.style.display = 'none';
        
        if (!fields) return;
        fields.innerHTML = '';
        
        if (this.selectedNodeId) {
            const node = this.customMech.nodes.find(n => n.id === this.selectedNodeId);
            if (!node) return;
            
            let typeText = 'Pivot Libre';
            if (node.type === 'fixed') typeText = 'Pivot Fixe (Bâti)';
            else if (node.type === 'motor') typeText = 'Entrée Moteur';
            
            const title = document.createElement('h3');
            title.className = 'contextual-params-title';
            title.textContent = `Articulation : ${typeText}`;
            fields.appendChild(title);
            
            const rowLabel = this._createContextInput('Nom / Repère', node.label || node.id, (val) => {
                node.label = val;
                this.saveHistoryState();
                this.update(this.anim.theta);
            });
            fields.appendChild(rowLabel);
            
            const rowX = this._createContextNumberInput('Coordonnée X', node.x, 'mm', (val) => {
                node.x = val;
                this.saveHistoryState();
                this.update(this.anim.theta);
            }, node.type === 'motor');
            
            const rowY = this._createContextNumberInput('Coordonnée Y', node.y, 'mm', (val) => {
                node.y = val;
                this.saveHistoryState();
                this.update(this.anim.theta);
            }, node.type === 'motor');
            
            fields.appendChild(rowX);
            fields.appendChild(rowY);
            
            if (node.type === 'motor') {
                const rowSpeed = this._createContextSliderInput('Vitesse rotation', node.speed || 1.0, 0.1, 5, 0.1, 'x', (val) => {
                    node.speed = val;
                    this.saveHistoryState();
                    this.update(this.anim.theta);
                });
                fields.appendChild(rowSpeed);
                
                const rowPhase = this._createContextSliderInput('Déphasage initial', toDeg(node.angleOffset || 0), 0, 360, 1, '°', (val) => {
                    node.angleOffset = toRad(val);
                    this.saveHistoryState();
                    this.update(this.anim.theta);
                });
                fields.appendChild(rowPhase);
            }
            
            if (node.isGear) {
                const subTitle = document.createElement('h4');
                subTitle.className = 'context-label';
                subTitle.style.marginTop = '10px';
                subTitle.textContent = 'Paramètres Engrenage';
                fields.appendChild(subTitle);
                
                const rowR = this._createContextNumberInput('Rayon primitif R', node.radius || 25, 'mm', (val) => {
                    node.radius = val;
                    this.saveHistoryState();
                    this.update(this.anim.theta);
                });
                
                const rowZ = this._createContextNumberInput('Nombre de dents Z', node.Z || 20, 'dents', (val) => {
                    node.Z = val;
                    this.saveHistoryState();
                    this.update(this.anim.theta);
                });
                
                fields.appendChild(rowR);
                fields.appendChild(rowZ);
                
                const modVal = 2 * (node.radius || 25) / (node.Z || 20);
                const rowMod = document.createElement('div');
                rowMod.className = 'context-row';
                rowMod.innerHTML = `<span class="context-label">Module m = 2R/Z : <strong class="context-unit">${modVal.toFixed(2)}</strong></span>`;
                fields.appendChild(rowMod);
            }
        } else if (this.selectedConstraint) {
            const c = this.selectedConstraint;
            
            const title = document.createElement('h3');
            title.className = 'contextual-params-title';
            title.textContent = c.type === 'distance' ? 'Barre Cinématique' : 'Liaison Glissière';
            fields.appendChild(title);
            
            if (c.type === 'distance') {
                const rowLen = this._createContextNumberInput('Longueur de la barre', c.length, 'mm', (val) => {
                    c.length = val;
                    const nB = this.customMech.nodes.find(n => n.id === c.nodeBId);
                    const nA = this.customMech.nodes.find(n => n.id === c.nodeAId);
                    if (nB && nA && nB.type === 'free') {
                        const angle = Math.atan2(nB.y - nA.y, nB.x - nA.x);
                        nB.x = nA.x + val * Math.cos(angle);
                        nB.y = nA.y + val * Math.sin(angle);
                    }
                    this.saveHistoryState();
                    this.update(this.anim.theta);
                });
                fields.appendChild(rowLen);
            } else if (c.type === 'slider') {
                const rowAngle = this._createContextSliderInput('Angle de glissement', toDeg(c.angle || 0), 0, 360, 1, '°', (val) => {
                    c.angle = toRad(val);
                    this.saveHistoryState();
                    this.update(this.anim.theta);
                });
                fields.appendChild(rowAngle);
            }
        }
    }

    _createContextInput(label, defaultVal, onChange) {
        const row = document.createElement('div');
        row.className = 'context-row';
        row.innerHTML = `
            <span class="context-label">${label}</span>
            <input type="text" class="context-input" value="${defaultVal}">
        `;
        row.querySelector('input').addEventListener('change', (e) => onChange(e.target.value));
        return row;
    }

    _createContextNumberInput(label, defaultVal, unit, onChange, disabled = false) {
        const row = document.createElement('div');
        row.className = 'context-row context-row-inline';
        row.innerHTML = `
            <span class="context-label" style="flex:1">${label}</span>
            <input type="number" step="any" class="context-input" value="${parseFloat(defaultVal.toFixed(2))}" ${disabled ? 'disabled' : ''}>
            <span class="context-unit">${unit}</span>
        `;
        row.querySelector('input').addEventListener('change', (e) => onChange(parseFloat(e.target.value) || 0));
        return row;
    }

    _createContextSliderInput(label, defaultVal, min, max, step, unit, onChange) {
        const row = document.createElement('div');
        row.className = 'context-row';
        row.innerHTML = `
            <div style="display:flex; justify-content:space-between; align-items:center; margin-bottom:4px">
                <span class="context-label">${label}</span>
                <span class="context-unit"><strong class="val-lbl">${defaultVal}</strong> ${unit}</span>
            </div>
            <input type="range" class="param-slider" min="${min}" max="${max}" step="${step}" value="${defaultVal}">
        `;
        const slider = row.querySelector('input');
        const lbl = row.querySelector('.val-lbl');
        slider.addEventListener('input', () => {
            lbl.textContent = slider.value;
            onChange(parseFloat(slider.value));
        });
        return row;
    }

    _applySnapping(pos, excludeNodeId = null) {
        const snapGrid = document.getElementById('chkSnapToGrid').checked;
        const snapSmart = document.getElementById('chkSnapSmart').checked;
        
        let result = { x: pos.x, y: pos.y, snapType: null, snapLabel: '' };
        
        if (!this.isCustomMode || !this.customMech) return result;
        
        const targetNode = this._findNodeAt(pos);
        if (targetNode && targetNode.id !== excludeNodeId) {
            result.x = targetNode.x;
            result.y = targetNode.y;
            result.snapType = 'node';
            result.snapLabel = targetNode.label || targetNode.id;
            return result;
        }
        
        const captureRadiusWorld = Math.max(10 / this.renderer.scale, 3.0);
        
        if (snapSmart) {
            let minBarDist = Infinity;
            this.customMech.constraints.forEach(c => {
                if (c.type !== 'distance') return;
                const nA = this.customMech.nodes.find(n => n.id === c.nodeAId);
                const nB = this.customMech.nodes.find(n => n.id === c.nodeBId);
                if (!nA || !nB) return;
                
                const midX = (nA.x + nB.x) / 2;
                const midY = (nA.y + nB.y) / 2;
                const dist = Math.sqrt((pos.x - midX)**2 + (pos.y - midY)**2);
                if (dist < captureRadiusWorld && dist < minBarDist) {
                    minBarDist = dist;
                    result.x = midX;
                    result.y = midY;
                    result.snapType = 'midpoint';
                    result.snapLabel = `Milieu de barre`;
                }
            });
            
            if (result.snapType) return result;
            
            if (this.selectedNodeId && (this.activeTool === 'bar' || this.activeTool === 'select')) {
                const refNode = this.customMech.nodes.find(n => n.id === this.selectedNodeId);
                if (refNode) {
                    const dx = pos.x - refNode.x;
                    const dy = pos.y - refNode.y;
                    const dist = Math.sqrt(dx*dx + dy*dy);
                    if (dist > 10) {
                        let angle = Math.atan2(dy, dx);
                        let angleDeg = toDeg(angle);
                        angleDeg = (angleDeg + 360) % 360;
                        
                        const snapAngles = [0, 15, 30, 45, 60, 75, 90, 105, 120, 135, 150, 165, 180, 195, 210, 225, 240, 255, 270, 285, 300, 315, 330, 345];
                        let closestAngle = snapAngles[0];
                        let minDiff = Infinity;
                        
                        snapAngles.forEach(ang => {
                            const diff = Math.abs(angleDeg - ang);
                            if (diff < minDiff) {
                                minDiff = diff;
                                closestAngle = ang;
                            }
                        });
                        
                        if (minDiff < 3.5) {
                            const rad = toRad(closestAngle);
                            result.x = refNode.x + dist * Math.cos(rad);
                            result.y = refNode.y + dist * Math.sin(rad);
                            result.snapType = 'angle';
                            result.snapLabel = `${closestAngle}°`;
                            return result;
                        }
                    }
                }
            }
        }
        
        if (snapGrid) {
            const step = 10;
            result.x = Math.round(pos.x / step) * step;
            result.y = Math.round(pos.y / step) * step;
            result.snapType = 'grid';
            result.snapLabel = `Grille`;
        }
        
        return result;
    }

    _pointToSegmentDistance(p, a, b) {
        const abx = b.x - a.x;
        const aby = b.y - a.y;
        const apx = p.x - a.x;
        const apy = p.y - a.y;
        
        const ab2 = abx*abx + aby*aby;
        if (ab2 === 0) return Math.sqrt(apx*apx + apy*apy);
        
        let t = (apx*abx + apy*aby) / ab2;
        t = Math.max(0, Math.min(1, t));
        
        const projx = a.x + t*abx;
        const projy = a.y + t*aby;
        
        return Math.sqrt((p.x - projx)**2 + (p.y - projy)**2);
    }

    _findBarAt(pos) {
        if (!this.customMech || !this.customMech.constraints) return null;
        const captureRadiusWorld = Math.max(10 / this.renderer.scale, 3.0);
        
        let closestConstraint = null;
        let minDist = Infinity;
        
        this.customMech.constraints.forEach(c => {
            if (c.type !== 'distance') return;
            const nA = this.customMech.nodes.find(n => n.id === c.nodeAId);
            const nB = this.customMech.nodes.find(n => n.id === c.nodeBId);
            if (!nA || !nB) return;
            
            const dist = this._pointToSegmentDistance(pos, nA, nB);
            if (dist < captureRadiusWorld && dist < minDist) {
                minDist = dist;
                closestConstraint = c;
            }
        });
        
        return closestConstraint;
    }

    _findNodeAt(pos) {
        if (!this.customMech || !this.customMech.nodes) return null;
        const captureRadiusWorld = Math.max(10 / this.renderer.scale, 3.0);
        return this.customMech.nodes.find(n => {
            const dist = Math.sqrt((n.x - pos.x)**2 + (n.y - pos.y)**2);
            return dist < captureRadiusWorld;
        });
    }

    // ---- Tests de validation numérique ----
    _runValidationTests() {
        console.log('=== TESTS DE VALIDATION CINÉMATIQUE ===');
        let allPassed = true;

        // Test 1 : Bielle-manivelle, r=50, L=150, θ=90°
        // x = r·cos(90°) + √(L² - r²·sin²(90°)) = 0 + √(22500-2500) = √20000 ≈ 141.42mm
        {
            const res = solveSliderCrank(50, 150, toRad(90), 1);
            const expected = Math.sqrt(20000); // ≈ 141.4214
            const pass = res && Math.abs(res.xB - expected) < 0.01;
            console.log(`[${pass ? 'OK' : 'ÉCHEC'}] Bielle-manivelle θ=90° : x = ${res ? fmt(res.xB, 4) : 'null'}mm (attendu: ${fmt(expected, 4)}mm)`);
            if (!pass) allPassed = false;
        }

        // Test 2 : θ=0° → x = r + L = 200mm (PMH)
        {
            const res = solveSliderCrank(50, 150, 0, 1);
            const pass = res && Math.abs(res.xB - 200) < 0.01;
            console.log(`[${pass ? 'OK' : 'ÉCHEC'}] Bielle-manivelle θ=0° (PMH) : x = ${res ? fmt(res.xB, 4) : 'null'}mm (attendu: 200mm)`);
            if (!pass) allPassed = false;
        }

        // Test 3 : θ=180° → x = L - r = 100mm (PMB)
        {
            const res = solveSliderCrank(50, 150, Math.PI, 1);
            const pass = res && Math.abs(res.xB - 100) < 0.01;
            console.log(`[${pass ? 'OK' : 'ÉCHEC'}] Bielle-manivelle θ=180° (PMB) : x = ${res ? fmt(res.xB, 4) : 'null'}mm (attendu: 100mm)`);
            if (!pass) allPassed = false;
        }

        // Test 4 : Vitesse nulle aux points morts (θ=0° et θ=180°)
        {
            const res0 = solveSliderCrank(50, 150, 0, 1);
            const res180 = solveSliderCrank(50, 150, Math.PI, 1);
            const pass = res0 && res180 && Math.abs(res0.vB) < 0.01 && Math.abs(res180.vB) < 0.01;
            console.log(`[${pass ? 'OK' : 'ÉCHEC'}] Vitesse nulle aux points morts : v(0°)=${res0 ? fmt(res0.vB, 4) : '?'}, v(180°)=${res180 ? fmt(res180.vB, 4) : '?'}`);
            if (!pass) allPassed = false;
        }

        // Test 5 : Quadrilatère articulé — fermeture à θ₂=0°
        {
            const res = solveFourBar(100, 30, 80, 70, 0, 1, -1);
            const pass = res && res.residual < 0.1;
            console.log(`[${pass ? 'OK' : 'ÉCHEC'}] Quadrilatère θ₂=0° : résidu = ${res ? res.residual.toExponential(2) : 'null'} (θ₃=${res ? fmt(toDeg(res.theta3)) : '?'}°, θ₄=${res ? fmt(toDeg(res.theta4)) : '?'}°)`);
            if (!pass) allPassed = false;
        }

        // Test 6 : Quadrilatère — fermeture sur un cycle complet
        {
            let maxResidual = 0;
            let fails = 0;
            for (let deg = 0; deg < 360; deg++) {
                const res = solveFourBar(100, 30, 80, 70, toRad(deg), 1, -1);
                if (!res || !res.valid) { fails++; continue; }
                if (res.residual > maxResidual) maxResidual = res.residual;
            }
            const pass = fails === 0 && maxResidual < 0.1;
            console.log(`[${pass ? 'OK' : 'ÉCHEC'}] Quadrilatère cycle complet : max résidu = ${maxResidual.toExponential(2)}, échecs = ${fails}/360`);
            if (!pass) allPassed = false;
        }

        // Test 7 : Classification de Grashof
        {
            const g1 = classifyGrashof(100, 30, 80, 70); // s=30, l=100, s+l=130, p+q=150 → Grashof, s=manivelle → crank-rocker
            const pass1 = g1.isGrashof && g1.type === 'manivelle-balancier';
            console.log(`[${pass1 ? 'OK' : 'ÉCHEC'}] Grashof (100,30,80,70) : ${g1.description}`);

            const g2 = classifyGrashof(50, 40, 60, 70); // s=40, l=70, s+l=110, p+q=110 → limite
            console.log(`[INFO] Grashof (50,40,60,70) : ${g2.description}`);
            if (!pass1) allPassed = false;
        }

        // Test 8 : Train d'engrenages Z1=20, Z2=40 → i=-0.5, ω₂=-50rpm (pour ω₁=100rpm)
        {
            const omegaRad = 100 * TWO_PI / 60;
            const res = solveGearTrain(20, 40, 0, 0, omegaRad, 2);
            const omega2rpm = res.omega2 * 60 / TWO_PI;
            const pass = Math.abs(omega2rpm - (-50)) < 0.1;
            console.log(`[${pass ? 'OK' : 'ÉCHEC'}] Engrenages Z1=20,Z2=40,ω₁=100rpm : ω₂ = ${fmt(omega2rpm)} tr/min (attendu: -50)`);
            if (!pass) allPassed = false;
        }

        // Test 9 : Pignon-crémaillère Z=20, m=2, θ=π → X = R·π = 20π ≈ 62.83mm
        {
            const res = solveRackPinion(20, 2, Math.PI, 1);
            const expected = 20 * Math.PI;
            const pass = Math.abs(res.X - expected) < 0.01;
            console.log(`[${pass ? 'OK' : 'ÉCHEC'}] Pignon-crémaillère θ=π : X = ${fmt(res.X, 4)}mm (attendu: ${fmt(expected, 4)}mm)`);
            if (!pass) allPassed = false;
        }

        // Test 10 : Mobilité
        {
            const m1 = computeMobility(4, 4, 0); // Bielle-manivelle et quadrilatère
            const pass = m1 === 1;
            console.log(`[${pass ? 'OK' : 'ÉCHEC'}] Mobilité (n=4, Lc=4) : m = ${m1} (attendu: 1)`);
            if (!pass) allPassed = false;
        }

        console.log(`\n=== RÉSULTAT : ${allPassed ? 'TOUS LES TESTS PASSENT ✓' : 'CERTAINS TESTS ÉCHOUENT ✗'} ===`);
    }
}

// ============================================================================
// FONCTIONS GLOBALES : SOLVEUR DE CONTRAINTES DE NEWTON-RAPHSON 2D
// ============================================================================

/** Résolution d'un système linéaire par Pivot de Gauss amorti */
function solveLinearSystem(A, b) {
    const n = A.length;
    for (let i = 0; i < n; i++) {
        let maxRow = i;
        for (let k = i + 1; k < n; k++) {
            if (Math.abs(A[k][i]) > Math.abs(A[maxRow][i])) {
                maxRow = k;
            }
        }
        const tempA = A[i]; A[i] = A[maxRow]; A[maxRow] = tempA;
        const tempB = b[i]; b[i] = b[maxRow]; b[maxRow] = tempB;
        
        if (Math.abs(A[i][i]) < 1e-12) return null;
        
        for (let k = i + 1; k < n; k++) {
            const c = -A[k][i] / A[i][i];
            for (let j = i; j < n; j++) {
                if (i === j) A[k][j] = 0;
                else A[k][j] += c * A[i][j];
            }
            b[k] += c * b[i];
        }
    }
    
    const x = Array(n).fill(0);
    for (let i = n - 1; i >= 0; i--) {
        let sum = b[i];
        for (let j = i + 1; j < n; j++) {
            sum -= A[i][j] * x[j];
        }
        x[i] = sum / A[i][i];
    }
    return x;
}

/** Solveur numérique Newton-Raphson */
function solveCustomMechanism(nodes, constraints, theta) {
    const freeNodes = nodes.filter(n => n.type === 'free');
    const nVars = freeNodes.length * 2;
    
    // Mettre à jour les positions imposées par les moteurs
    nodes.forEach(n => {
        if (n.type === 'motor') {
            const parent = nodes.find(p => p.id === n.parentId);
            if (parent) {
                const currentAngle = n.angleOffset + theta * (n.speed || 1);
                n.x = parent.x + n.radius * Math.cos(currentAngle);
                n.y = parent.y + n.radius * Math.sin(currentAngle);
            }
        }
    });

    if (nVars === 0) return { valid: true, residual: 0 };

    const maxIter = 60;
    const tol = 1e-6;
    const damping = 1e-4; // Damping factor (Levenberg-Marquardt style)

    for (let iter = 0; iter < maxIter; iter++) {
        const R = [];
        constraints.forEach(c => {
            const nA = nodes.find(n => n.id === c.nodeAId || n.id === c.nodeId);
            const nB = nodes.find(n => n.id === c.nodeBId || n.id === c.anchorId);
            if (!nA || !nB) return;
            
            if (c.type === 'distance') {
                const dx = nA.x - nB.x;
                const dy = nA.y - nB.y;
                R.push(dx * dx + dy * dy - c.length * c.length);
            } else if (c.type === 'slider') {
                const dx = nA.x - nB.x;
                const dy = nA.y - nB.y;
                const s = Math.sin(c.angle);
                const c_ang = Math.cos(c.angle);
                R.push(dx * s - dy * c_ang);
            }
        });

        if (R.length === 0) return { valid: true, residual: 0 };

        let maxR = 0;
        R.forEach(val => { if (Math.abs(val) > maxR) maxR = Math.abs(val); });
        if (maxR < tol) {
            return { valid: true, residual: maxR };
        }

        // Construire la matrice Jacobienne (M x 2N)
        const J = Array(R.length).fill(0).map(() => Array(nVars).fill(0));
        constraints.forEach((c, idx) => {
            const nA = nodes.find(n => n.id === c.nodeAId || n.id === c.nodeId);
            const nB = nodes.find(n => n.id === c.nodeBId || n.id === c.anchorId);
            if (!nA || !nB) return;
            
            const idxA = freeNodes.indexOf(nA);
            const idxB = freeNodes.indexOf(nB);

            if (c.type === 'distance') {
                if (idxA !== -1) {
                    J[idx][idxA * 2] = 2 * (nA.x - nB.x);
                    J[idx][idxA * 2 + 1] = 2 * (nA.y - nB.y);
                }
                if (idxB !== -1) {
                    J[idx][idxB * 2] = -2 * (nA.x - nB.x);
                    J[idx][idxB * 2 + 1] = -2 * (nA.y - nB.y);
                }
            } else if (c.type === 'slider') {
                const s = Math.sin(c.angle);
                const c_ang = Math.cos(c.angle);
                if (idxA !== -1) {
                    J[idx][idxA * 2] = s;
                    J[idx][idxA * 2 + 1] = -c_ang;
                }
                if (idxB !== -1) {
                    J[idx][idxB * 2] = -s;
                    J[idx][idxB * 2 + 1] = c_ang;
                }
            }
        });

        // Damped least squares resolution: (J^T J + lambda I) deltaX = J^T (-R)
        const JT = Array(nVars).fill(0).map(() => Array(R.length).fill(0));
        for (let i = 0; i < R.length; i++) {
            for (let j = 0; j < nVars; j++) {
                JT[j][i] = J[i][j];
            }
        }

        const JTJ = Array(nVars).fill(0).map(() => Array(nVars).fill(0));
        for (let i = 0; i < nVars; i++) {
            for (let j = 0; j < nVars; j++) {
                let sum = 0;
                for (let k = 0; k < R.length; k++) {
                    sum += JT[i][k] * J[k][j];
                }
                JTJ[i][j] = sum + (i === j ? damping : 0);
            }
        }

        const JTRhs = Array(nVars).fill(0);
        for (let i = 0; i < nVars; i++) {
            let sum = 0;
            for (let k = 0; k < R.length; k++) {
                sum += JT[i][k] * (-R[k]);
            }
            JTRhs[i] = sum;
        }

        const deltaX = solveLinearSystem(JTJ, JTRhs);
        if (!deltaX) return { valid: false, residual: maxR };

        // Mettre à jour les variables
        for (let i = 0; i < freeNodes.length; i++) {
            freeNodes[i].x += deltaX[i * 2];
            freeNodes[i].y += deltaX[i * 2 + 1];
        }
    }

    return { valid: false, residual: Infinity };
}

// ============================================================================
// SECTION 8 — INITIALISATION
// ============================================================================

document.addEventListener('DOMContentLoaded', () => {
    window.app = new App();
});

/** Propager les angles des engrenages */
function propagateGearAngles(nodes, constraints, theta) {
    // 1. Initialiser tous les angles à 0, sauf les moteurs
    nodes.forEach(n => {
        if (n.type === 'motor') {
            n.angleDeg = toDeg(n.angleOffset + theta * (n.speed || 1));
        } else {
            n.angleDeg = 0;
        }
    });

    // 2. Propager les angles par itération (propagation de proche en proche)
    let changed = true;
    const visited = new Set(nodes.filter(n => n.type === 'motor').map(n => n.id));

    for (let iter = 0; iter < 10 && changed; iter++) {
        changed = false;
        
        // Parcourir les barres/liaisons pour trouver les engrenages en contact
        constraints.forEach(c => {
            if (c.type === 'distance') {
                const nA = nodes.find(n => n.id === c.nodeAId);
                const nB = nodes.find(n => n.id === c.nodeBId);
                if (!nA || !nB || !nA.isGear || !nB.isGear) return;

                // Si l'un des deux a un angle défini (visité) et pas l'autre
                if (visited.has(nA.id) && !visited.has(nB.id)) {
                    const angleCenters = Math.atan2(nB.y - nA.y, nB.x - nA.x);
                    const thetaA_rad = toRad(nA.angleDeg);
                    const thetaB_rad = angleCenters + Math.PI - (nA.Z / nB.Z) * (thetaA_rad - angleCenters);
                    
                    nB.angleDeg = toDeg(thetaB_rad);
                    visited.add(nB.id);
                    changed = true;
                } else if (visited.has(nB.id) && !visited.has(nA.id)) {
                    const angleCenters = Math.atan2(nA.y - nB.y, nA.x - nB.x);
                    const thetaB_rad = toRad(nB.angleDeg);
                    const thetaA_rad = angleCenters + Math.PI - (nB.Z / nA.Z) * (thetaB_rad - angleCenters);
                    
                    nA.angleDeg = toDeg(thetaA_rad);
                    visited.add(nA.id);
                    changed = true;
                }
            }
        });
    }
}
