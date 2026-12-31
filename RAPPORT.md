# VÉLORA : rapport de projet (23 décembre 2026)

## Résultat

Les huit étapes du projet sont terminées. VÉLORA évolue dans une clairière en forêt. Le robot roule jusqu'à la cible, ouvre
ses ailes, prend un gland posé sur une souche, le range à l'intérieur et referme ses ailes. Il dépose ensuite le gland dans
un nid, puis revient à son point de départ.

![Le robot prend le gland](screenshots/13_forest_takes_acorn.png)

## Lancer le projet

Dans un terminal Ubuntu :

```bash
source ~/velora_ws/install/setup.bash
ros2 launch velora_mission mission.launch.py
```

Gazebo s'ouvre, le robot attend 15 secondes, puis la mission dure environ une minute et demie. Le terminal affiche les
15 étapes et les résultats. Appuyez sur `Ctrl+C` pour arrêter. Pour revoir la mission, relancez la dernière ligne.

| Autres commandes | Ce qu'elles font |
|---|---|
| `ros2 launch velora_description display.launch.py` | Le robot dans RViz, avec un curseur pour chaque articulation |
| `ros2 launch velora_bringup velora.launch.py` | Gazebo et le robot, sans la mission |
| `ros2 launch velora_mission mission.launch.py world:=velora_world.sdf` | La mission dans la zone de test simple, sans la forêt |
| `ros2 run velora_analysis stability_study.py` | Calcule la stabilité et trace les graphiques 1 et 2 |
| `ros2 run velora_analysis tipping_test.py` | Vérifie le calcul dans Gazebo, sans fenêtre (graphique 3) |
| `ros2 launch velora_analysis analysis.launch.py` | La mission, enregistrée (graphiques 4 et 5) |
| `cd ~/velora_ws && colcon test && colcon test-result` | Tous les tests automatiques |

Les graphiques et les tableaux sont enregistrés dans `~/velora_results` sous Ubuntu. Une copie se trouve ici, dans `results`.

`drive_test.py` n'est qu'un petit test des roues : 1 m, un virage de 90°, puis arrêt. Ce n'est pas la mission.

## Ce qui a été mesuré

| Mesure | Résultat |
|---|---|
| Erreur d'arrivée à la cible | 1,6 mm |
| Gland déposé dans le nid | à 2,0 mm du centre |
| Erreur au retour au point de départ | 4,5 mm et 0,25° |
| Inclinaison maximale pendant la mission | 0,00° |
| Tests automatiques | 36 réussis sur 36 |

Ces valeurs viennent de l'essai final. Le projet a aussi été copié dans un dossier vide, compilé et lancé une fois : la
mission a réussi. Avant le calibrage des virages (`wheel_separation_multiplier`), l'objet était déposé à 19,5 mm du centre.

Les erreurs comparent la position réelle dans Gazebo à la position voulue. Le robot, lui, n'utilise que ses propres capteurs.

### Stabilité (masse totale : 10,98 kg)

Le robot bascule quand son centre de gravité sort du triangle formé par les deux roues et la roulette arrière.

La marge est la distance qui reste avant le basculement.

| Position | Marge à vide | Marge avec le gland de 100 g | Charge qui fait basculer |
|---|---|---|---|
| Bras replié, ailes fermées | 80,7 mm | 81,2 mm | jamais |
| Bras replié, ailes ouvertes | 84,0 mm | 84,6 mm | jamais |
| Bras tendu vers l'avant | 90,4 mm | 86,4 mm | 2,88 kg |
| Bras tendu sur le côté | 75,6 mm | 72,5 mm | 3,05 kg |
| Bras tendu vers l'arrière gauche (le cas le plus défavorable) | 72,2 mm | 68,5 mm | 2,34 kg |
| Bras tendu vers l'arrière | 76,5 mm | 74,2 mm | 4,85 kg |

« Jamais » signifie que la charge se trouve à l'intérieur du triangle : elle ne peut donc pas faire basculer le robot.

**Vérification dans Gazebo :** 24 copies du robot, avec des charges de 80 % à 120 % de la limite calculée. Gazebo et le
calcul concordent dans les 24 cas.

![Limite calculée et comportement observé dans Gazebo](results/3_tipping_test.png)

*Charge dans la pince, bras tendu. Trait noir : limite calculée. Points bleus : le robot est resté debout. Croix
bordeaux : il a basculé.*

**Pendant la mission :** la marge n'est jamais descendue sous 77,8 mm, accélérations et virages compris.

![Marge avant basculement pendant la mission](results/4_stability_during_mission.png)

*Marge en millimètres au cours du temps. En bordeaux : le poids seul. En bleu : avec les accélérations et les virages.*

### Distances de sécurité entre les pièces

| Vérification | Plus petite distance |
|---|---|
| Bras replié et objet, par rapport aux ailes fermées | 21,8 mm |
| Ailes en cours d'ouverture, par rapport aux roues et à leurs caches | 17,3 mm |
| Bras en mouvement, par rapport au corps et aux ailes ouvertes | 10,6 mm |

## Ce qui a changé par rapport à l'image du Scarabée

- **Le bras est plus bas et se replie à plat dans le corps.** Pour cela, le bras supérieur est placé à côté de l'avant-bras.
- **Le bas du corps est fixe ; seul le haut s'ouvre.** Des ailes de pleine hauteur touchaient les roues. Le nom reste aussi lisible.
- **La pince a deux doigts qui se ferment vraiment**, au lieu des trois griffes fixes de l'image.
- **Le robot recule de 25 cm avant de tourner**, car son arrière toucherait la souche.

## Par rapport à la fiche du professeur

| Demandé | Où le trouver |
|---|---|
| Un seul modèle URDF, base plus bras 2-3 DDL | `velora.urdf.xacro`, bras à 3 DDL (les ailes et les doigts sont des articulations en plus) |
| Vérification du centre de gravité | `robot_model.py`, `stability_study.py` |
| `diff_drive_controller` et contrôleur de trajectoire dans le même `controller_manager` | `controllers.yaml` |
| Nœud séquentiel : aller à un point, tendre le bras, revenir | `mission.py` |
| Stabilité selon la position du bras, erreur d'arrivée | `velora_analysis`, tableaux ci-dessus |

## Limites à connaître

- Le robot n'a pas de caméra : la position du gland est écrite dans `mission.yaml`.
- Les ailes n'ont pas de forme de collision dans Gazebo. La vérification des distances la remplace.
- Les roues touchent le sol sur une bande étroite, et la roulette est une bille à faible frottement.
- Toutes les masses sont estimées, donc les charges de basculement aussi. Les moteurs du bras n'ont pas été vérifiés pour des charges proches de ces limites.
- Le test de basculement utilise des robots immobiles, aux articulations bloquées.
- Pour les contacts, le gland est un simple cylindre. Les arbres éloignés, l'herbe, les fougères, les champignons et les pierres sont décoratifs.

## En cas de problème

- **Vue Gazebo noire pendant quelques secondes :** c'est normal pendant le chargement.
- **Image saccadée :** déverrouillez l'écran d'Ubuntu. Quand il est verrouillé, l'affichage s'arrête presque.
- **`MISSION STOPPED` (mission arrêtée) :** le message indique l'étape qui a échoué. Appuyez sur `Ctrl+C` et recommencez.
- **Vous avez modifié un fichier :** lancez `cd ~/velora_ws && colcon build`, puis de nouveau la ligne `source`.
- **Ubuntu n'a pas de réseau :** lancez `nmcli device connect ens33` dans Ubuntu.

Le projet se trouve ici dans `velora_ws/src`, et dans `~/velora_ws/src` sous Ubuntu. C'est la copie d'Ubuntu qui s'exécute.
