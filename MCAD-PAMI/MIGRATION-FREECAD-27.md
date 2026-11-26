# MCAD-PAMI — migration FreeCAD 27.1

Copie de `Karibous-2025-PAMI/MCAD` (FreeCAD 1.1-dev « 2024.113 ») remise en état pour
**FreeCAD 27.1** (`27.1.0dev.20261020`, OCC 8.0.1), base de travail pour le PAMI 2027.
Le dépôt d'origine `Karibous-2025-PAMI` n'a pas été modifié.

**Règle suivie : aucune cote, aucune esquisse, aucune fonction n'a été modifiée sur le plan
de la conception.** Chaque correction a pour seul but que 27.1 recalcule *exactement* la
forme enregistrée en 2025. Chaque fichier a été vérifié en le rouvrant, en forçant un
recalcul complet (équivalent Ctrl+Maj+R), puis en comparant chaque objet au BREP d'origine
contenu dans le fichier 2025 (volume, aire, boîte englobante, et pour chaque solide
PartDesign les sommets un à un à 1 µm près), ainsi que la géométrie et les contraintes
de chaque esquisse.

Les sauvegardes automatiques (`*.FCStd1`, `*.FCBak`) n'ont pas été copiées.

## Ce qui ne fonctionnait plus, et pourquoi

| Problème | Cause | Correction |
|---|---|---|
| 7 objets « Import… » (binders) non chargés, liens perdus | type `Part::SubShapeBinder` de la version dev 2024, supprimé depuis | type remplacé par `PartDesign::SubShapeBinder` (mêmes propriétés) |
| Congés / chanfreins « Invalid edge link », esquisses « subshape not found », ShapeBinders « Invalid shape name ?Face2 » | les noms topologiques (TNP) et cartes d'éléments enregistrés en 2024 sont illisibles par 27.1 (`geo element version change`) | cartes 2024 retirées ; chaque référence reprise par son index enregistré puis **vérifiée géométriquement** et réattribuée à l'élément identique quand la numérotation a changé |
| Esquisses qui « glissent » sans erreur (ex. batterie ENEGON) | référence retombée silencieusement sur la mauvaise arête | même traitement que ci-dessus |
| Esquisses tournées de 90° | l'attacheur de 27.1 n'oriente plus pareil certaines faces d'appui | `AttachmentOffset` compensé pour retrouver exactement le placement 2025 |
| `Origin` invalides (« doesn't contain feature with role X_Axis ») dans 5 App::Part (PAMI) et 2 (proto-01) | ces Origins ne contenaient déjà plus que le point d'origine dans le fichier 2025 | axes et plans recréés (placements standards) |

## Corrections spécifiques (PAMI-2025.FCStd)

Différences de comportement de 27.1, chacune contrôlée à l'identique sur la forme 2025 :

- **Clone** (Roue60mm3dPrint) : `UseLegacyBaseFeaturePlacement = False` (le mode « legacy » le faisait pivoter).
- **Pad079_Profile** (binder de `path2`, Bras02) : 27.1 calcule autrement le contexte d'un
  binder relatif ; un `Placement` de binder (rotation 180° Z + translation 14 / 95,1 / 15)
  redonne le profil 2025 sommet pour sommet (114/114).
- **Draft001** : `Reversed = True` (sens de dépouille inversé par 27.1 dans ce cas).
- **Draft003 / Draft004** : le plan neutre n'était pas renseigné, 2024 le devinait, 27.1 n'y
  arrive plus (échec). Plan neutre explicite = la face que 2024 utilisait
  (`Chamfer014.Face12` et `Draft003.Face12`).
- **Sketch173** (ENEGON LP-E6) : 27.1 projette l'arête BSpline `Boolean.Edge274` (vue par la
  tranche) en un point au lieu d'un segment. Cette géométrie externe est **gelée** (Frozen) :
  elle garde la projection 2025. À savoir si la batterie est modifiée en 2027 : la dégeler
  (clic droit sur la géométrie externe dans l'esquisse) ou la référencer autrement.

- **Sketch128, Sketch130, Sketch195** : même défaut de projection (segment → point,
  droite → BSpline, cercle → ellipse) sur des arêtes des imports SVG/STEP. La géométrie
  résolue restait juste, mais ces externes portent des contraintes : elles sont gelées
  aussi (`Import001.Edge385`, `Import001.Edge10`, `Pocket064.Edge30`, `Import006.Edge208`).
- Fichier renommé `PAMI-2025.FCStd` → **`PAMI-2027.FCStd`**, pièce racine « PAMI-2025 » →
  « PAMI-2027 » (étiquette seulement). Les sous-fichiers (`mini-ampli-2025`, …) et les
  exports (`.glb`, `.3mf`, `.step`) gardent leur nom 2025 : ce sont les exports d'origine.

## Évolutions 2027

### Carter rehaussé à 150 mm (+67 mm)

- `Pad055` 89 → 156 mm : carter de 83 → 150 mm (z −23 → 127). Tout ce qui est accroché à
  la face du haut suit seul : baie électronique et consoles d'angle de la carte (`Pad056`),
  support de crête, logements des yeux, encoches du haut.
- Ouvertures cotées en absolu remontées de +67 : fenêtre capteur avant (`Sketch141`,
  Pocket073), les deux fenêtres des capteurs du support sous la carte (`Sketch144`,
  Pocket076) et le trou de vis du diffuseur (`Sketch170`, Pocket090).
- Restent en place : passages de roues, trous des axes servo (Pocket074/075), fixations
  motorisation (Pocket070/071), accès batterie (Pocket092).
- Pièces remontées de +67 (placement) : carte `PCB-MainBoard-PAMI` (avec support capteur
  et BAU), capot transparent, crête, yeux, diffuseur, cales et NewSpacer, tirette et son
  guide. Entretoises, vis et écrous accrochés au carter ont suivi seuls.
- Le carter n'a pas de plancher : sous la carte, l'espace reste ouvert jusqu'à la
  motorisation.
- Hauteur hors tout du robot : ~172 mm du sol (crête).

## Résultat de la vérification

| Fichier | Objets | Invalides | Esquisses identiques |
|---|---|---|---|
| PAMI-2027.FCStd | 819 | 0 | 95 / 95 |
| electronics/support-sensor.FCStd | 24 | 0 | 5 / 5 |
| mini-ampli/mini-ampli-2025.FCStd | 52 | 0 | 11 / 11 |
| prototypes/proto-01.FCStd | 83 | 0 | 5 / 5 |

Les fichiers s'ouvrent sans aucun objet à recalculer. Les couleurs, visibilités et la vue
sont reprises du fichier 2025 (`GuiDocument.xml`).

### Écarts résiduels (noyau OpenCASCADE 8, pas des références)

- **Fillet090 (Moustache01)** : congé R1 sur deux arêtes BSpline de 1 mm en pointe de
  moustache. OCC 8 calcule un congé un peu différent (45 faces au lieu de 47, ±0,04 mm à la
  pointe, −0,001 mm³) et la forme est signalée « non valide » par le vérificateur BREP.
  Pas d'erreur au recalcul. Rien n'y fait côté paramètres sans changer la forme ; à refaire
  si la moustache est retouchée (ex. rayon 0,9 ou congé appliqué avant la découpe).
- **Hole (Roue60mmCNC)** : même trou M3 ; la couture du cylindre a tourné de 90°
  (écart 0,012 mm³ sur 14 167 mm³).
- **mini-ampli Pad002 (Grille)** : sommets identiques à 10⁻¹³ mm, écart numérique de
  0,019 mm³ sur les surfaces BSpline.
- **Chamfer010, Pad087** : volume identique à 10⁻¹¹ près ; 27.1 fusionne une arête / deux
  faces coplanaires de plus (« Refine »). Pad087 était d'ailleurs en erreur dans le fichier
  2025 et se recalcule maintenant correctement.
