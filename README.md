# Simulateur de cinématique (SimCinématique)

Un simulateur de mécanismes plans qui tourne dans le navigateur.
On choisit un mécanisme, on change ses cotes, et on le voit bouger.
En même temps, l'appli trace la position, la vitesse et l'accélération.

Il n'y a rien à installer. Pas de compte, pas de serveur.
Trois fichiers suffisent : `index.html`, `style.css` et `app.js`.

![La bielle-manivelle en mouvement, avec ses trois courbes](docs/images/bielle-manivelle.gif)

**Démo en ligne : <https://matthias037.github.io/simulateur-cinematique/>**

---

## Sommaire

1. [À qui ça sert](#à-qui-ça-sert)
2. [Ce que fait l'appli](#ce-que-fait-lappli)
3. [Les 6 mécanismes](#les-6-mécanismes)
4. [Le mode création libre](#le-mode-création-libre)
5. [Les courbes](#les-courbes)
6. [Affichage et commandes](#affichage-et-commandes)
7. [Exports et sauvegardes](#exports-et-sauvegardes)
8. [Utiliser l'appli](#utiliser-lappli)
9. [Comment ça calcule](#comment-ça-calcule)
10. [Architecture du code](#architecture-du-code)
11. [Validation](#validation)
12. [Limites connues](#limites-connues)
13. [Auteur](#auteur)
14. [Licence](#licence)

---

## À qui ça sert

- **Aux étudiants** de BUT GMP (Génie Mécanique et Productique), de BTS, de prépa ou de lycée en sciences de l'ingénieur.
  On voit enfin bouger le mécanisme du TD.
  On peut vérifier un calcul à la main : la valeur exacte est dans le tableau.
- **Aux enseignants.**
  On projette un mécanisme en cours et on change une cote devant la classe.
  On prépare un TP : un schéma enregistré en `.json` se partage en un fichier.

Ce qu'on peut faire en quelques clics :

- voir le point mort haut et le point mort bas d'un piston ;
- voir pourquoi un quadrilatère se bloque, et lire le cas de Grashof ;
- comparer les lois de came (harmonique, cycloïdale, polynomiale 3-4-5) ;
- calculer un rapport de réduction d'engrenages ;
- exporter les valeurs dans un tableur (CSV) ou le schéma en image (SVG).

---

## Ce que fait l'appli

- **6 mécanismes prêts à l'emploi** : bielle-manivelle, quadrilatère articulé, train d'engrenages, pignon-crémaillère, excentrique, came et galet.
- **Des réglages au curseur** : chaque cote se règle avec un curseur ou une case.
  L'appli signale les cas impossibles et explique pourquoi.
- **La mobilité** du mécanisme, en haut à droite (formule de Grübler / Kutzbach).
- **Une animation** : lecture, pause, retour à zéro, pas à pas de 1°, vitesse de 0,1× à 5×.
  On peut aussi tourner la manivelle à la souris.
- **Trois courbes** sur un tour complet : position, vitesse, accélération.
  Un point suit l'angle en cours.
- **Un tableau de valeurs instantanées** : angles, positions, vitesses, accélérations.
- **Des options d'affichage** : trajectoire d'un point, vecteurs vitesse, numéros des pièces, grille, cotes.
- **Des symboles de schéma cinématique** selon la norme ISO 3952 : bâti hachuré, pivot fixe, pivot mobile, glissière.
  Chaque pièce a sa couleur (bâti gris, pièce 1 bleue, pièce 2 rouge, pièce 3 verte).
- **Un mode création libre** pour dessiner son propre mécanisme (en cours de développement, voir les [limites](#limites-connues)).
- **Des exports** : CSV, SVG, et JSON pour les schémas libres.
- **Des tests de calcul** lancés à chaque ouverture de la page (voir [Validation](#validation)).

---

## Les 6 mécanismes

On choisit un mécanisme dans la colonne de gauche, « Bibliothèque de TP ».
Les réglages apparaissent à droite, dans « Paramètres géométriques ».

### 1. Bielle-manivelle

![Bielle-manivelle à 55°, avec la trajectoire du milieu de bielle et les vecteurs vitesse](docs/images/01-bielle-manivelle.png)

Transforme une rotation en translation, comme dans un moteur ou un compresseur.
Pièces : bâti (0), manivelle (1), bielle (2), piston (3).
Liaisons : 3 pivots et 1 glissière.

Sur la capture (θ = 55°, réglages de départ) :

- la manivelle bleue, la bielle rouge et le piston vert dans sa glissière ;
- la trajectoire du milieu de la bielle (point M), en pointillés : une courbe fermée en forme d'ellipse ;
- les vecteurs vitesse en violet, avec leur valeur en mm/s ;
- les cotes r = 50 mm et L = 150 mm ;
- les courbes du piston : position x, vitesse v, accélération a ;
- le tableau : x = 172,98 mm, v = −308,49 mm/s, a = −916,39 mm/s².

| Réglage | Plage | Départ |
|---|---|---|
| Rayon de manivelle r | 5 à 200 mm | 50 mm |
| Longueur de bielle L | 10 à 500 mm | 150 mm |
| Vitesse angulaire ω | 1 à 600 tr/min | 60 tr/min |

L'appli demande L > r. Sinon, le mécanisme ne peut pas faire un tour.
Points dont on peut tracer la trajectoire : A (manivelle-bielle), B (piston), M (milieu de bielle).

### 2. Quadrilatère articulé

![Quadrilatère articulé à 60°, avec la courbe du point M et la classe de Grashof](docs/images/02-quadrilatere-articule.png)

Quatre barres reliées par quatre pivots.
Pièces : bâti (0), manivelle (1), coupleur ou bielle (2), balancier (3).

Sur la capture (θ₂ = 60°, réglages de départ) :

- la manivelle bleue fait le tour, le balancier vert oscille ;
- la courbe décrite par le milieu du coupleur (point M), en pointillés ;
- l'encadré bleu donne le cas de Grashof : manivelle-balancier, car la manivelle est la barre la plus courte ;
- les courbes du balancier : angle θ₄, vitesse ω₄, accélération α₄ ;
- le tableau : θ₃ = 31,63°, θ₄ = 103,96°, ω₄ = 0,671 rad/s, α₄ = 4,65 rad/s².

| Réglage | Plage | Départ |
|---|---|---|
| Bâti a₁ | 10 à 400 mm | 100 mm |
| Manivelle a₂ | 5 à 300 mm | 30 mm |
| Coupleur a₃ | 10 à 400 mm | 80 mm |
| Balancier a₄ | 10 à 400 mm | 70 mm |
| Vitesse ω₂ | 1 à 300 tr/min | 30 tr/min |

La plus longue barre doit être plus courte que la somme des trois autres.
Si le mécanisme ne peut pas se fermer à un angle, l'appli affiche « Mécanisme bloqué ».
Les courbes n'ont pas de valeur à ces angles.

### 3. Train d'engrenages

![Train de trois roues dentées : Z₁ = 20, Z₂ = 40, Z₃ = 30](docs/images/03-train-engrenages.png)

Deux ou trois roues dentées extérieures, alignées.
Mettre Z₃ = 0 pour n'avoir que deux roues.

Sur la capture (Z₁ = 20, Z₂ = 40, Z₃ = 30, module 2 mm, θ = 40°) :

- les trois roues avec leurs dents et leur nombre de dents ;
- les vecteurs vitesse d'un point de chaque roue, sur son cercle primitif ;
- le tableau : i₁₂ = −0,5, ω₂ = −30 tr/min, i₁₃ = 0,667, ω₃ = 40 tr/min, entraxe 60 mm ;
- les courbes : angle de la roue 2, vitesse ω₂ (constante), rapport i (constant).

| Réglage | Plage | Départ |
|---|---|---|
| Dents de la roue 1, Z₁ | 8 à 100 | 20 |
| Dents de la roue 2, Z₂ | 8 à 100 | 40 |
| Dents de la roue 3, Z₃ (0 = aucune) | 0 à 100 | 0 |
| Module m | 0,5 à 10 mm | 2 mm |
| Vitesse de la roue 1, ω₁ | 1 à 300 tr/min | 60 tr/min |

### 4. Pignon-crémaillère

![Pignon-crémaillère après un tour et 100°](docs/images/04-pignon-cremaillere.png)

Le pignon tourne, la crémaillère avance en ligne droite.
Pièces : bâti (0), pignon (1), crémaillère (2).

Sur la capture (Z = 20, m = 2 mm, donc R = 20 mm) :

- le pignon a fait un tour et 100° ;
- la crémaillère a avancé de 160,57 mm (X = R·θ, en comptant le tour complet) ;
- la vitesse linéaire vaut 62,83 mm/s (V = R·ω, avec ω = 30 tr/min) ;
- les courbes sur un tour : X monte en ligne droite, V est constante, l'accélération est nulle.

| Réglage | Plage | Départ |
|---|---|---|
| Nombre de dents Z | 8 à 60 | 20 |
| Module m | 0,5 à 10 mm | 2 mm |
| Vitesse du pignon ω | 1 à 300 tr/min | 30 tr/min |

### 5. Excentrique

![Excentrique à 120° : disque excentré et poussoir plat](docs/images/05-excentrique.png)

Un disque de rayon R tourne autour d'un axe décalé de e.
Il pousse un poussoir plat qui monte et descend.

Sur la capture (e = 20 mm, R = 60 mm, θ = 120°) :

- le disque bleu et son centre décalé, relié à l'axe en pointillés ;
- le poussoir plat en haut (trait vert) ;
- les courbes : levée h, vitesse v et accélération a, trois sinusoïdes ;
- le tableau : h = 30 mm, v = 108,83 mm/s, a = −394,78 mm/s².

Attention : sur le dessin, le poussoir ne touche pas toujours le disque.
Les valeurs et les courbes, elles, suivent bien la formule. Voir les [limites](#limites-connues).

| Réglage | Plage | Départ |
|---|---|---|
| Excentricité e | 1 à 100 mm | 20 mm |
| Rayon du disque R | 10 à 200 mm | 60 mm |
| Vitesse ω | 1 à 300 tr/min | 60 tr/min |

L'appli demande e < R.

### 6. Came et galet

![Came à loi cycloïdale, à 80°, avec ses courbes de levée, vitesse et accélération](docs/images/06-came-et-galet.png)

Une came tourne et soulève un galet monté sur une tige.
On choisit la loi de levée dans une liste : harmonique, cycloïdale ou polynomiale 3-4-5.

Un tour de came se découpe en quatre phases :

1. montée, sur l'angle β₁ ;
2. repos en haut ;
3. descente, sur l'angle β₃ ;
4. repos en bas.

Les deux repos ont la même durée : (360° − β₁ − β₃) / 2.

Sur la capture (Rb = 40 mm, Rg = 8 mm, H = 20 mm, β₁ = β₃ = 120°, loi cycloïdale, θ = 80°) :

- le profil de came bleu et le galet vert sur sa tige ;
- la courbe de levée : montée, palier, descente, palier ;
- la vitesse et l'accélération qui reviennent à zéro aux paliers ;
- le tableau : h = 16,09 mm, v = 90,00 mm/s, a = −979,45 mm/s².

Comme pour l'excentrique, le galet peut se décoller de la came sur le dessin.
Les courbes et les valeurs restent justes. Voir les [limites](#limites-connues).

| Réglage | Plage | Départ |
|---|---|---|
| Rayon de base Rb | 10 à 150 mm | 40 mm |
| Rayon du galet Rg | 2 à 30 mm | 8 mm |
| Levée maximale H | 1 à 80 mm | 20 mm |
| Angle de montée β₁ | 30 à 180° | 120° |
| Angle de descente β₃ | 30 à 180° | 120° |
| Loi de levée | harmonique, cycloïdale, polynomiale 3-4-5 | harmonique |
| Vitesse de la came ω | 1 à 300 tr/min | 60 tr/min |

L'appli demande β₁ + β₃ ≤ 360°.

---

## Le mode création libre

![Mode création libre : un quadrilatère dessiné à la souris, avec la fiche du pivot sélectionné](docs/images/07-mode-creation-libre.png)

Le bouton « Mode Création Libre », en haut, ouvre un petit atelier de dessin.
On y construit son propre mécanisme plan, point par point.

Sur la capture, un quadrilatère a été dessiné à la souris :

- deux pivots fixes (« Bâti O » et « Bâti 1 », à 100 mm l'un de l'autre) ;
- une manivelle motorisée de 30 mm (« Moteur ») ;
- deux barres qui ferment la boucle ;
- à droite, la fiche du pivot sélectionné (nom, coordonnées X et Y).

Sur cette capture, les courbes et le tableau du bas sont encore ceux de la bielle-manivelle.
C'est un défaut connu du mode création, décrit dans les [limites](#limites-connues).

### Les outils

| Outil | Touche | Ce qu'il fait |
|---|---|---|
| Sélection | V | Choisir et déplacer un pivot ou une barre. Glisser dans le vide déplace la vue. |
| Pivot fixe | A | Poser un pivot lié au bâti. |
| Point libre | P | Poser un pivot mobile. |
| Liaison barre | L | Relier deux pivots par une barre rigide. Un clic dans le vide crée le pivot et la barre. |
| Glissière | G | Faire glisser un pivot libre le long d'une droite horizontale. |
| Moteur | M | Motoriser un pivot libre relié par une barre à un pivot fixe : il devient une manivelle. |
| Engrenage | E | Transformer un pivot en roue dentée (rayon et nombre de dents réglables). |
| Mesurer | D | Mesurer une distance en glissant. |
| Dupliquer | C | Copier le pivot sélectionné à l'endroit cliqué. |
| Supprimer | Suppr ou ⌫ | Effacer le pivot sélectionné et ses liaisons. |
| Désélectionner | Échap | |
| Annuler / Rétablir | Ctrl+Z / Ctrl+Y (⌘ sur Mac) | Jusqu'à 50 étapes. |

Les raccourcis ne marchent qu'en mode création, et pas pendant la saisie dans une case.

### Les aides au dessin

- **Accroche grille** : les points tombent sur une grille de 10 mm.
- **Alignement** : accroche aux autres pivots, au milieu des barres, et aux angles multiples de 15° (à 3,5° près).
- **Ligne fantôme** : pendant le tracé d'une barre, sa longueur s'affiche en direct.

### La fiche de propriétés

En sélectionnant un élément, une fiche s'ouvre à droite :

- **pivot** : nom, coordonnées X et Y ;
- **moteur** : vitesse de rotation (0,1× à 5×) et déphasage de départ (0 à 360°) ;
- **engrenage** : rayon primitif R, nombre de dents Z, et module calculé m = 2R/Z ;
- **barre** : longueur.

### Le calcul

Le mécanisme libre est résolu par une méthode numérique (Newton-Raphson amortie).
Voir [Comment ça calcule](#7-mécanisme-libre--newton-raphson-amorti).
Si aucune position ne respecte toutes les barres, un bandeau s'affiche :
« Configuration cinématique non résoluble à cette position. Mouvement gelé. »

---

## Les courbes

Les trois courbes du bas sont calculées d'avance sur un tour complet.
L'angle d'entrée va de 0 à 360°, par pas de 1°, soit 361 points.

- Elles sont recalculées dès qu'on change un réglage.
- Un point de couleur suit l'angle en cours, avec sa valeur.
- Aux angles où le mécanisme est bloqué, il n'y a pas de valeur : la courbe relie directement les points voisins.

Ce que montre chaque courbe :

| Mécanisme | Position | Vitesse | Troisième courbe |
|---|---|---|---|
| Bielle-manivelle | x du piston (mm) | v (mm/s) | a (mm/s²) |
| Quadrilatère | angle du balancier θ₄ (°) | ω₄ (rad/s) | α₄ (rad/s²) |
| Train d'engrenages | angle de la roue 2 θ₂ (°) | ω₂ (tr/min) | rapport i₁₂ |
| Pignon-crémaillère | déplacement X (mm) | V (mm/s) | accélération (nulle) |
| Excentrique | levée h (mm) | v (mm/s) | a (mm/s²) |
| Came et galet | levée h (mm) | v (mm/s) | a (mm/s²) |

---

## Affichage et commandes

### Animation

| Bouton | Action |
|---|---|
| ▶ | Lecture |
| ⏸ | Pause |
| ⏹ | Retour à θ = 0 et effacement de la trajectoire |
| ⏭ | Avance de 1° |
| Curseur « Vitesse » | Accélère ou ralentit l'animation, de 0,1× à 5× |

La vitesse réelle du mécanisme (ω, en tr/min) se règle avec les paramètres.
Le curseur « Vitesse » ne change que le rythme de l'animation, pas les calculs.

### À la souris

- **Tourner à la main** : un rond violet marque la manivelle (ou la roue 1, le pignon, la came).
  On l'attrape et on le fait tourner. L'animation se met en pause. Ce rond n'existe pas pour l'excentrique.
- **Déplacer la vue** : glisser dans le vide.
- **Zoomer** : molette, ou boutons + et − en bas à droite. Le bouton ⊙ recentre la vue.

### Options d'affichage

- **Trajectoire** : trace le chemin d'un point choisi dans la liste (jusqu'à 2000 points).
- **Vecteurs vitesse** : flèches violettes avec la valeur en mm/s.
- **Numéros des pièces** : 1, 2, 3… sur chaque pièce.
- **Grille de référence** : grille millimétrée qui s'adapte au zoom.
- **Cotes** : longueurs des barres (bielle-manivelle et quadrilatère).

### Valeurs instantanées

Le tableau de droite donne les valeurs exactes à l'angle en cours.
Il affiche aussi le **résidu** : l'écart entre la longueur calculée d'une barre et sa vraie longueur.
Un résidu proche de zéro (par exemple 1,42e-14 mm) prouve que la boucle se ferme bien.

---

## Exports et sauvegardes

| Bouton | Fichier | Contenu |
|---|---|---|
| 📊 CSV | `cinematique_<mécanisme>.csv` | Un tour complet, de 0 à 360° par pas de 1°. |
| 🖼 SVG | `schema_<mécanisme>.svg` | Le schéma à l'angle en cours, en image vectorielle (800 × 500). |
| 📤 Exporter (.json) | `<nom>.json` | Le schéma du mode création libre. |
| 📂 Importer TP (.json) | | Recharge un schéma `.json`. |
| 💾 Sauvegarder | | Garde le schéma libre dans le navigateur (liste « Conceptions enregistrées »). |

### Colonnes du CSV

- Bielle-manivelle : `theta_deg;theta_rad;x_mm;v_mm_s;a_mm_s2;phi_deg`
- Quadrilatère : `theta2_deg;theta3_deg;theta4_deg;omega3_rad_s;omega4_rad_s;alpha3_rad_s2;alpha4_rad_s2`
- Autres mécanismes : `theta_deg;position;velocity;acceleration`

Le séparateur est le point-virgule. Les décimales s'écrivent avec un point.
Dans un tableur français, choisir le point comme séparateur décimal à l'import.

### Format JSON d'un schéma libre

Un fichier contient une liste de pivots (`nodes`) et une liste de liaisons (`constraints`).
Exemple : un quadrilatère avec une manivelle motorisée de 30 mm.

```json
{
  "name": "Quadrilatère d'essai",
  "nodes": [
    { "id": "O",  "x": 0,   "y": 0,  "type": "fixed", "label": "Bâti O" },
    { "id": "O4", "x": 100, "y": 0,  "type": "fixed", "label": "Bâti O4" },
    { "id": "A",  "x": 0,   "y": 30, "type": "motor", "label": "A",
      "parentId": "O", "radius": 30, "angleOffset": 1.5708, "speed": 1 },
    { "id": "B",  "x": 60,  "y": 70, "type": "free",  "label": "B" }
  ],
  "constraints": [
    { "type": "distance", "nodeAId": "A", "nodeBId": "B",  "length": 72.11 },
    { "type": "distance", "nodeAId": "B", "nodeBId": "O4", "length": 80.62 }
  ]
}
```

- `type` d'un pivot : `fixed` (bâti), `free` (libre) ou `motor` (manivelle motorisée).
- Un moteur tourne autour de `parentId`, au rayon `radius` (mm).
  `angleOffset` est l'angle de départ en radians. `speed` multiplie la vitesse d'entrée.
- Un engrenage ajoute `"isGear": true`, `"radius"` et `"Z"` à un pivot.
- Une barre : `{ "type": "distance", "nodeAId", "nodeBId", "length" }`.
- Une glissière : `{ "type": "slider", "nodeId", "anchorId", "angle" }` (angle en radians).

Les coordonnées et les longueurs sont en millimètres.

Les sauvegardes « 💾 » restent dans le navigateur (`localStorage`).
Elles ne quittent pas l'ordinateur. Effacer les données du site les efface aussi.

---

## Utiliser l'appli

### En ligne

Ouvrir <https://matthias037.github.io/simulateur-cinematique/>.

### Sur son ordinateur

1. Télécharger le dépôt (bouton « Code » puis « Download ZIP »), ou :

   ```bash
   git clone https://github.com/matthias037/simulateur-cinematique.git
   ```

2. Ouvrir `index.html` dans un navigateur récent (Chrome, Firefox, Edge ou Safari).
   Un double-clic suffit.

On peut aussi servir le dossier en local :

```bash
cd simulateur-cinematique
python3 -m http.server 8000
# puis ouvrir http://localhost:8000
```

L'appli n'utilise aucune bibliothèque.
Seules les polices Inter et Roboto Mono viennent de Google Fonts.
Sans Internet, le navigateur prend ses polices habituelles, et tout le reste marche.

### Prise en main en 1 minute

1. Cliquer sur « Bielle-Manivelle » à gauche.
2. Appuyer sur ▶.
3. Cocher « Trajectoire », puis choisir « Point M (milieu bielle) ».
4. Bouger le curseur « Longueur bielle (L) » : la courbe d'accélération change de forme.
5. Mettre L plus petit que r : l'appli affiche pourquoi c'est impossible.
6. Cliquer sur « 📊 CSV » pour récupérer les valeurs.

---

## Comment ça calcule

Notations communes :

- θ : angle d'entrée (manivelle, roue 1, pignon, came), en radians ;
- ω : vitesse d'entrée en rad/s, avec ω = N · 2π / 60 si N est en tr/min ;
- la vitesse d'entrée est **constante** : dω/dt = 0.

Les six mécanismes de la bibliothèque sont calculés **par des formules exactes**.
Il n'y a pas d'approximation pas à pas. Seul le mode création libre utilise une méthode numérique.

### 1. Mobilité (Grübler / Kutzbach, cas plan)

```
m = 3·(n − 1) − 2·Lc − Lr

n  = nombre de pièces, bâti compris
Lc = nombre de liaisons à 1 degré de liberté (pivot, glissière)
Lr = nombre de liaisons à 2 degrés de liberté (contact, engrènement)
```

Exemples :

- bielle-manivelle : n = 4, 3 pivots + 1 glissière, donc Lc = 4. m = 3·3 − 2·4 = **1** ;
- quadrilatère : n = 4, 4 pivots. m = 9 − 8 = **1** ;
- engrenages, pignon-crémaillère, excentrique, came : n = 3, Lc = 2, Lr = 1. m = 6 − 4 − 1 = **1**.

Le badge passe au vert quand m vaut la mobilité attendue (1).

### 2. Bielle-manivelle (fermeture géométrique)

La boucle O → A → B se referme : OA + AB = OB.
Le piston B reste sur l'axe x.

```
Projection sur x :  r·cos θ + L·cos φ = x_B
Projection sur y :  r·sin θ + L·sin φ = 0
```

On en tire l'angle de la bielle φ et la position du piston :

```
sin φ = − r·sin θ / L

D     = L² − r²·sin² θ
x_B   = r·cos θ + √D
```

On dérive par rapport au temps (ω constant) :

```
v_B = − r·ω · [ sin θ + r·sin 2θ / (2·√D) ]

a_B = − r·ω² · [ cos θ + r·(4·cos 2θ·D + r²·sin² 2θ) / (4·D^(3/2)) ]

ω_bielle = − r·ω·cos θ / (L·cos φ)
```

Contrôles simples : x_B = r + L au point mort haut (θ = 0), x_B = L − r au point mort bas (θ = 180°).
La course vaut donc 2r. La vitesse du piston est nulle aux deux points morts.

### 3. Quadrilatère articulé (équation de Freudenstein)

Le bâti O₂O₄ mesure a₁ et suit l'axe x. La manivelle a₂ fait l'angle θ₂.
On cherche l'angle du coupleur θ₃ et celui du balancier θ₄.

Fermeture de la boucle :

```
a₂·cos θ₂ + a₃·cos θ₃ = a₁ + a₄·cos θ₄
a₂·sin θ₂ + a₃·sin θ₃ =      a₄·sin θ₄
```

On élimine θ₃. Il reste l'équation de Freudenstein :

```
A·cos θ₄ + B·sin θ₄ + C = 0

A = 2·a₄·(a₁ − a₂·cos θ₂)
B = − 2·a₂·a₄·sin θ₂
C = a₁² + a₂² − a₃² + a₄² − 2·a₁·a₂·cos θ₂
```

Avec t = tan(θ₄ / 2), elle devient une équation du second degré :

```
(C − A)·t² + 2B·t + (A + C) = 0

t  = ( − B ± √(A² + B² − C²) ) / (C − A)
θ₄ = 2·arctan t
θ₃ = atan2( a₄·sin θ₄ − a₂·sin θ₂ ,  a₁ + a₄·cos θ₄ − a₂·cos θ₂ )
```

Si A² + B² − C² < 0, il n'y a pas de solution : le mécanisme est bloqué à cet angle.
Le signe ± choisit l'une des deux façons d'assembler (ouverte ou croisée).

Vitesses (on dérive la fermeture, système 2 × 2) :

```
ω₃ = a₂·ω₂·sin(θ₄ − θ₂) / ( a₃·sin(θ₃ − θ₄) )
ω₄ = a₂·ω₂·sin(θ₃ − θ₂) / ( a₄·sin(θ₃ − θ₄) )
```

Accélérations α₃ et α₄ : même système 2 × 2, avec un second membre qui contient les termes en ω², et α₂ = 0.

### 4. Classification de Grashof

On trie les quatre longueurs : s (la plus courte), l (la plus longue), p et q (les deux autres).

```
Condition de Grashof :  s + l ≤ p + q
```

| Cas | Résultat affiché |
|---|---|
| s + l > p + q | Non-Grashof : double balancier, aucune barre ne fait un tour complet |
| s + l = p + q | Cas limite : positions singulières possibles |
| la plus courte est le bâti | Double manivelle |
| la plus courte est la manivelle | Manivelle-balancier |
| la plus courte est le balancier | Manivelle-balancier inversé |
| la plus courte est le coupleur | Double balancier (Grashof) |

### 5. Engrenages et pignon-crémaillère

Rayon primitif d'une roue de Z dents, au module m :

```
R = m·Z / 2
```

Train de roues extérieures :

```
2 roues :  i₁₂ = ω₂ / ω₁ = − Z₁ / Z₂            (le signe − : le sens s'inverse)
3 roues :  i₁₃ = ω₃ / ω₁ = (−Z₁/Z₂)·(−Z₂/Z₃) = Z₁ / Z₃
Entraxe :  a₁₂ = R₁ + R₂ = m·(Z₁ + Z₂) / 2
```

La roue du milieu ne change pas le rapport. Elle remet seulement le sens de rotation à l'endroit.

Pignon-crémaillère, roulement sans glissement au point de contact :

```
X = R·θ        V = R·ω        accélération = 0 (ω constant)
```

### 6. Excentrique et lois de came

Excentrique (disque d'excentricité e, poussoir plat) :

```
h(θ) = e·(1 − cos θ)
v(θ) = e·ω·sin θ
a(θ) = e·ω²·cos θ
```

La course vaut 2e.

Came et galet : sur chaque phase de montée ou de descente, on pose τ = (angle dans la phase) / (angle de la phase), entre 0 et 1.
Les trois lois de levée, pour une levée totale H :

```
Harmonique         h = H/2 · (1 − cos(π·τ))
Cycloïdale         h = H · (τ − sin(2π·τ) / (2π))
Polynomiale 3-4-5  h = H · (10·τ³ − 15·τ⁴ + 6·τ⁵)
```

Vitesse et accélération du galet, pour une phase d'angle β :

```
v = (dh/dτ) · ω / β
a = (d²h/dτ²) · ω² / β²
```

En descente, la levée vaut H − h(τ). Aux repos, h est constant et v = a = 0.

Ce que montrent les courbes :

- harmonique : l'accélération saute au début et à la fin de chaque phase ;
- cycloïdale : l'accélération part de zéro et revient à zéro, sans saut ;
- polynomiale 3-4-5 : même chose, avec une courbe plus douce au milieu.

### 7. Mécanisme libre : Newton-Raphson amorti

Les inconnues sont les coordonnées (x, y) des pivots libres.
Les pivots fixes ne bougent pas. Un moteur impose la position de son pivot :

```
x = x_parent + rayon · cos(déphasage + θ·k)
y = y_parent + rayon · sin(déphasage + θ·k)        (k = vitesse du moteur, 0,1 à 5)
```

Chaque liaison donne une équation, qui doit valoir zéro :

```
Barre de longueur L :      (x_A − x_B)² + (y_A − y_B)² − L² = 0
Glissière d'angle α :      (x_A − x_B)·sin α − (y_A − y_B)·cos α = 0
```

À chaque pas, on corrige la position par moindres carrés amortis (façon Levenberg-Marquardt) :

```
(Jᵀ·J + λ·I) · Δx = − Jᵀ · R

J = matrice jacobienne des équations
R = valeurs des équations (les résidus)
λ = 1e-4 (amortissement)
```

Le système linéaire est résolu par la méthode de Gauss avec choix du pivot.
Arrêt quand tous les résidus sont sous 1e-6, ou après 60 itérations.

Engrenages du mode libre : deux roues reliées par une barre engrènent.
L'angle de l'une se déduit de l'autre, avec le rapport Z_A / Z_B, et le sens s'inverse au contact.

---

## Architecture du code

```
simulateur-cinematique/
├── index.html      la page : en-tête, bibliothèque, zone de dessin, courbes, panneau de réglages
├── style.css       la mise en forme (thème clair)
├── app.js          tout le code, en JavaScript pur, sans bibliothèque (≈ 4 300 lignes)
├── docs/images/    les captures de ce README
├── LICENSE
└── README.md
```

`app.js` est découpé en 8 sections, annoncées en tête du fichier :

| Section | Contenu |
|---|---|
| 1. Constantes et utilitaires | Conversions degrés ↔ radians, `clamp`, mise en forme des nombres, couleurs des pièces, thèmes du dessin. |
| 2. Moteur cinématique | Fonctions pures, sans lien avec la page : `computeMobility`, `solveSliderCrank`, `solveFourBar`, `classifyGrashof`, `solveGearTrain`, `solveRackPinion`, `solveEccentric`, `camLiftLaw`, `solveCamFollower`, `computeCamProfile`. On peut les tester seules. |
| 3. Définitions des mécanismes | L'objet `MECHANISMS` : pièces, liaisons, mobilité attendue, réglages (plage, pas, valeur de départ), règles de validité, titres des courbes, points traçables. |
| 4. Rendu graphique | La classe `Renderer` (Canvas 2D) : grille, axes, bâti hachuré, pivots fixes et mobiles, glissière, barres, roues dentées, crémaillère, came, excentrique, trajectoires, vecteurs vitesse. |
| 5. Traceur de graphiques | La classe `GraphPlotter` : une courbe sur 0–360°, ses axes et le point qui suit l'angle. |
| 6. Contrôleur d'animation | La classe `AnimationController` : boucle `requestAnimationFrame`, lecture, pause, retour à zéro, pas de 1°. Le pas de temps est limité à 50 ms. |
| 7. Interface utilisateur | La classe `App` : réglages, mise à jour de l'affichage, tableau de valeurs, exports CSV et SVG, bibliothèque, sauvegardes, mode création libre (outils, accroches, historique annuler/rétablir), et les tests `_runValidationTests()`. Juste après : le solveur de contraintes du mode libre (`solveLinearSystem`, `solveCustomMechanism`). |
| 8. Initialisation | Création de l'appli au chargement de la page (`window.app = new App()`), qui lance aussi les tests. Propagation des angles des engrenages du mode libre (`propagateGearAngles`). |

Le principe : la section 2 calcule, les sections 4 et 5 dessinent, la section 7 relie le tout.
À chaque image, `App.update(θ)` appelle le bon solveur, dessine le mécanisme, puis les courbes et le tableau.

---

## Validation

Dix tests numériques comparent le moteur de calcul à des valeurs connues.
Ils se lancent tout seuls à l'ouverture de la page.
On peut les relancer dans la console du navigateur (touche F12, onglet « Console ») :

```js
app._runValidationTests()
```

Résultat réel, relevé dans Google Chrome le 1er décembre 2026 :

```
=== TESTS DE VALIDATION CINÉMATIQUE ===
[OK] Bielle-manivelle θ=90° : x = 141.4214mm (attendu: 141.4214mm)
[OK] Bielle-manivelle θ=0° (PMH) : x = 200.0000mm (attendu: 200mm)
[OK] Bielle-manivelle θ=180° (PMB) : x = 100.0000mm (attendu: 100mm)
[OK] Vitesse nulle aux points morts : v(0°)=0.0000, v(180°)=-0.0000
[OK] Quadrilatère θ₂=0° : résidu = 1.42e-14 (θ₃=55.15°, θ₄=110.30°)
[OK] Quadrilatère cycle complet : max résidu = 2.84e-14, échecs = 0/360
[OK] Grashof (100,30,80,70) : Manivelle-balancier (crank-rocker) : la manivelle est le plus court
[INFO] Grashof (50,40,60,70) : Cas limite de Grashof (s+l = p+q) : positions singulières possibles
[OK] Engrenages Z1=20,Z2=40,ω₁=100rpm : ω₂ = -50.00 tr/min (attendu: -50)
[OK] Pignon-crémaillère θ=π : X = 62.8319mm (attendu: 62.8319mm)
[OK] Mobilité (n=4, Lc=4) : m = 1 (attendu: 1)

=== RÉSULTAT : TOUS LES TESTS PASSENT ✓ ===
```

**10 tests sur 10 passent**, plus une ligne d'information (le cas limite de Grashof).

Ce que vérifient ces tests :

| Test | Valeur attendue | Comment on la trouve à la main |
|---|---|---|
| Bielle-manivelle à 90° (r = 50, L = 150) | x = √(150² − 50²) = 141,4214 mm | La manivelle est verticale. |
| Point mort haut, θ = 0° | x = r + L = 200 mm | Tout est aligné. |
| Point mort bas, θ = 180° | x = L − r = 100 mm | Tout est aligné, dans l'autre sens. |
| Vitesse aux points morts | v = 0 | Le piston change de sens. |
| Quadrilatère (100, 30, 80, 70) à 0° | résidu ≈ 0 | La barre AB garde sa longueur a₃. |
| Quadrilatère sur 360 positions | résidu max ≈ 3e-14 mm, 0 blocage | Même contrôle, à chaque degré. |
| Grashof (100, 30, 80, 70) | manivelle-balancier | 30 + 100 = 130 ≤ 80 + 70 = 150, et la manivelle est la plus courte. |
| Engrenages Z₁ = 20, Z₂ = 40, ω₁ = 100 tr/min | ω₂ = −50 tr/min | ω₂ = −ω₁·Z₁/Z₂. |
| Pignon-crémaillère Z = 20, m = 2, θ = π | X = 20π = 62,8319 mm | X = R·θ avec R = m·Z/2 = 20 mm. |
| Mobilité n = 4, Lc = 4 | m = 1 | 3·3 − 2·4 = 1. |

Les tests couvrent la bielle-manivelle, le quadrilatère, Grashof, les engrenages, le pignon-crémaillère et la mobilité.
L'excentrique, la came et le mode création libre n'ont pas encore de test automatique.

---

## Limites connues

### Ce que l'appli ne fait pas

- **Mécanismes plans seulement.** Tout se passe dans un plan (x, y). Pas de 3D, pas de liaison rotule.
- **Vitesse d'entrée constante.** Pas de démarrage ni de freinage : l'accélération angulaire d'entrée vaut toujours zéro.
  C'est pour cela que l'accélération de la crémaillère est toujours nulle.
- **Cinématique seulement.** Pas de masses, pas d'efforts, pas de couple, pas de frottement, pas de jeu.
- **Quadrilatère** : une seule façon d'assembler est utilisée (`fourBarConfig = -1`). Il n'y a pas de bouton pour passer à l'autre.
- **Engrenages** : 2 ou 3 roues extérieures en ligne. Pas de train épicycloïdal, pas de denture intérieure.
  Les dents sont dessinées de façon symbolique, sans profil en développante de cercle.
- **Came** : galet centré en translation (pas de déport, pas de levier). Les deux repos ont toujours la même durée.
  Le profil dessiné est approché (rayon Rb + h). Pas de calcul d'angle de pression ni de rayon de courbure.
- **Mode création libre** : seulement des barres, des glissières, des moteurs et des engrenages.
  Une glissière créée à la souris est horizontale et rapportée au pivot O.
  On ne peut pas encore la sélectionner pour changer son angle : il faut passer par le fichier `.json`.
  Pas de courbe pour un mécanisme libre : le calcul d'avance des courbes ne traite que les 6 mécanismes de la bibliothèque.
- **Sauvegardes** : elles restent dans le navigateur utilisé. Pour changer d'ordinateur, passer par l'export `.json`.

### Défauts connus

- **Mode création libre** : la zone des courbes n'est pas recalculée pour un schéma libre.
  Elle garde les courbes du dernier mécanisme de la bibliothèque ouvert.
- **Excentrique** : le disque est dessiné avec son centre en (e·cos θ, e·sin θ), alors que la levée suit h = e·(1 − cos θ).
  Les deux sont décalés de 90°. À l'écran, le poussoir décolle du disque ou entre dedans.
  Exemple à 120° : le poussoir est à 90 mm, le haut du disque à 77,3 mm.
  Les valeurs et les courbes suivent bien la formule h = e·(1 − cos θ).
- **Came et galet** : même type de décalage entre la rotation du profil dessiné et la levée calculée.
  À l'écran, le galet ne reste pas collé à la came (environ 16 mm d'écart à 80° sur la capture).
  Les valeurs et les courbes suivent bien la loi de levée choisie.
- **Excentrique** : l'option « Trajectoire — Centre du disque » ne trace rien.
- **Historique du mode libre** : « Annuler » ne revient pas avant la première action, et une suppression n'est pas enregistrée.
- **Raccourci Ctrl+S** : il est annoncé dans l'infobulle du bouton « Sauvegarder », mais il n'est pas branché. Utiliser le bouton.

---

## Auteur

**Matthias Vandewalle**, étudiant en BUT Génie Mécanique et Productique (GMP).

- GitHub : [@matthias037](https://github.com/matthias037)

Les remarques, corrections et idées sont les bienvenues : ouvrir une *issue* sur ce dépôt.

---

## Licence

Ce projet est sous licence **MIT**. Voir le fichier [LICENSE](LICENSE).

On peut l'utiliser, le copier, le modifier et le partager librement, y compris en cours,
à condition de garder la mention de copyright et le texte de la licence.
