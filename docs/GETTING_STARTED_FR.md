# Guide de démarrage — Swarm-Rescue

> [English version](GETTING_STARTED_EN.md)

Ce guide résume les premières tâches à effectuer, les fichiers clés du dépôt et la marche à suivre recommandée pour développer votre essaim de drones dans le cadre de la compétition [Swarm-Rescue](https://emmanuel-battesti.github.io/swarm-rescue-website/).

---

## 1. Objectif et critères de score

Vous programmez en Python le comportement autonome d'un essaim de **10 drones** (tous exécutent la même classe, différenciés par `self.identifier`) pour :
1. Explorer une carte inconnue ;
2. Repérer et secourir des personnes blessées (fixes ou mobiles) vers le *Rescue Center* ;
3. Ramener les drones en vie dans la *Return Area* avant la fin du temps imparti.

### Calcul du score (sur 100)
Défini dans [`score_manager.py`](../src/swarm_rescue/simulation/reporting/score_manager.py) :
- **50 %** — Pourcentage de blessés ramenés au *Rescue Center*
- **20 %** — Pourcentage de la carte explorée
- **20 %** — Points de vie restants des drones revenus dans la *Return Area* en fin de mission
- **10 %** — Bonus de temps restant (accordé **uniquement** si 100 % des blessés sont sauvés **et** > 97 % de la carte est explorée)

### Jalons de la compétition (édition 2026–2027)
1. **Évaluation intermédiaire 1 (`intermediate01`)** *(rendu : 01/12/2026 — revue : 08/12/2026)* : fonctions de **navigation** (évitement, cartographie, sauvetage, survie en zone *No-GPS*).
2. **Évaluation intermédiaire 2 (`intermediate02`)** *(rendu : 19/01/2027 — revue : 26/01/2027)* : **communication et coordination** de l'essaim (zones *No-Com* et *Kill Zone*).
3. **Évaluation finale (`final`)** *(rendu : 11/03/2027 — présentation : 18/03/2027)* : cartes entièrement inconnues + soutenance devant jury.

---

## 2. Cartographie des fichiers importants

> **Règle d'architecture :** tout votre code doit résider **exclusivement** dans `src/swarm_rescue/solutions/`. Ne modifiez jamais `src/swarm_rescue/simulation/`.

| Fichier / Dossier | Rôle | Action attendue |
| --- | --- | --- |
| [`API.md`](../API.md) | Contrat officiel de l'API drone (capteurs, actionneurs, règles) | **À lire en premier** |
| [`README.md`](../README.md) | Présentation globale de l'environnement et du lanceur | Référence générale |
| [`INSTALL.md`](../INSTALL.md) | Installation et dépannage (notamment OpenGL/shaders sous Windows) | Référence installation |
| [`src/swarm_rescue/solutions/team_info.yml`](../src/swarm_rescue/solutions/team_info.yml) | Identité de l'équipe (`team_number`, `team_name`, `team_members`) | **À remplir dès le début** |
| `src/swarm_rescue/solutions/my_drone_<nom>.py` | Votre contrôleur de drone (hérite de `DroneAbstract`) | **À créer et développer** |
| [`src/swarm_rescue/solutions/my_drone_eval.py`](../src/swarm_rescue/solutions/my_drone_eval.py) | Point d'entrée chargé par le simulateur (`class MyDroneEval(...)`) | **À modifier** pour hériter de votre classe |
| [`src/swarm_rescue/launcher.py`](../src/swarm_rescue/launcher.py) | Lanceur principal d'une évaluation | **À exécuter** pour tester |
| [`config/my_eval_plan.yml`](../config/my_eval_plan.yml) / [`config/intermediate_eval_plan.yml`](../config/intermediate_eval_plan.yml) | Plans de test YAML (cartes, nombre de rounds, zones spéciales) | **À adapter** pour vos tests |
| [`pyproject.toml`](../pyproject.toml) | Dépendances Python du projet | À mettre à jour uniquement si vous ajoutez des bibliothèques |
| [`submission_guidelines.md`](../submission_guidelines.md) | Règles officielles de soumission | **À lire avant chaque rendu** |

---

## 3. Les premières étapes dans l'ordre

### Étape 1 — Vérifier l'environnement et lancer une simulation
Activez l'environnement virtuel puis lancez une première évaluation :

```powershell
# PowerShell (Windows, avec le dossier env/ du dépôt)
.\env\Scripts\Activate.ps1
python src/swarm_rescue/launcher.py --config config/default_eval_plan.yml --seed 42
```

```bash
# Linux / macOS / Git Bash (selon le nom de votre venv : .venv ou env)
source .venv/bin/activate
python src/swarm_rescue/launcher.py --config config/default_eval_plan.yml --seed 42
```

- **Raccourcis clavier utiles :** `Q` (quitter le round en cours), `E` (quitter tout le programme).
- **Dépannage Windows (shaders OpenGL) :** si le LiDAR traverse les murs ou si le capteur sémantique se comporte de façon anormale (voir [`INSTALL.md`](../INSTALL.md)), désactivez les shaders GPU :
  ```powershell
  $env:SWARM_RESCUE_USE_SHADERS="false"
  python src/swarm_rescue/launcher.py
  ```
- **Tests rapides et reproductibles (mode headless) :** sans fenêtre graphique, la simulation n'est plus bridée à 30 FPS :
  ```powershell
  python src/swarm_rescue/launcher.py --headless --config config/my_eval_plan.yml --seed 42
  ```

### Étape 2 — Configurer votre équipe et créer votre squelette de drone
1. Complétez [`src/swarm_rescue/solutions/team_info.yml`](../src/swarm_rescue/solutions/team_info.yml).
2. Créez votre fichier `src/swarm_rescue/solutions/my_drone_team.py` (en vous inspirant de [`my_drone_motionless.py`](../src/swarm_rescue/solutions/my_drone_motionless.py) et de l'exemple complet dans [`API.md`](../API.md)) avec une classe héritant de `DroneAbstract` qui implémente :
   - `control(self)` : appelé à chaque pas de simulation (30 Hz), retourne `{"forward": ..., "lateral": ..., "rotation": ..., "grasper": ...}`.
   - `define_message_for_all(self)` : retourne le message envoyé aux voisins dans un rayon de 250 px (`RANGE_COMMUNICATION`).
3. Branchez votre classe dans [`src/swarm_rescue/solutions/my_drone_eval.py`](../src/swarm_rescue/solutions/my_drone_eval.py) :
   ```python
   from swarm_rescue.solutions.my_drone_team import MyDroneTeam

   class MyDroneEval(MyDroneTeam):
       pass
   ```

### Étape 3 — Tester les scripts d'exemples (`examples/`)
Avant d'écrire des algorithmes complexes, parcourez les exemples autonomes fournis :
- **Prise en main & LiDAR** : [`example_keyboard.py`](../examples/example_keyboard.py), [`example_display_lidar.py`](../examples/example_display_lidar.py)
- **Détection & sauvetage** : [`example_semantic_sensor.py`](../examples/example_semantic_sensor.py), [`example_moving_wounded.py`](../examples/example_moving_wounded.py)
- **Asservissement & cartographie** : [`example_pid_rotation.py`](../examples/example_pid_rotation.py), [`example_pid_translation.py`](../examples/example_pid_translation.py), [`example_mapping.py`](../examples/example_mapping.py)
- **Zones spéciales & zone de retour** : [`example_disablers.py`](../examples/example_disablers.py), [`example_gps_disablers.py`](../examples/example_gps_disablers.py), [`example_com_disabler.py`](../examples/example_com_disabler.py), [`example_return_area.py`](../examples/example_return_area.py)
- **Communication entre drones** : [`my_drone_lidar_communication.py`](../src/swarm_rescue/solutions/my_drone_lidar_communication.py)
- **Benchmark headless** : [`example_headless.py`](../examples/example_headless.py)

### Étape 4 — Feuille de route technique recommandée

#### Phase 1 — Navigation et sauvetage mono-drone (objectif `intermediate01`)
- **Évitement d'obstacles** fiable à partir de `lidar_values()` afin de préserver les points de vie.
- **Estimation de pose robuste** : GPS (`measured_gps_position()`) + boussole (`measured_compass_angle()`), avec **repli par odométrie** (`odometer_values()`) dès que le GPS renvoie `None` (*No-GPS Zone*).
- **Cartographie** : construction d'une grille d'occupation (*occupancy grid*) et exploration par frontières (*frontier exploration*).
- **Planification & suivi de trajectoire** : A* / Dijkstra sur la grille + contrôleur PID pour suivre des waypoints.
- **Machine à états de mission** :
  `EXPLORER` → `APPROCHER BLESSÉ` → `SAISIR (grasper=1)` → `RAMENER AU RESCUE CENTER` → `RELÂCHER (grasper=0)` → `RENTRER EN RETURN AREA` (`is_inside_return_area`) avant la fin du temps imparti.

#### Phase 2 — Coordination d'essaim et robustesse (objectifs `intermediate02` et `final`)
- **Partage d'information** via `define_message_for_all()` et `self.communicator.received_messages` (fusion de cartes, positions des blessés, cibles déjà prises en charge, zones explorées).
- **Allocation des tâches** pour éviter que plusieurs drones poursuivent le même blessé ou explorent la même zone.
- **Gestion des perturbations** : fonctionnement dégradé en *No-Com Zone*, détection et évitement des *Kill Zones* (perte de voisins), suivi des blessés mobiles et contournement des épaves.

---

## 4. Règles d'or et pièges à éviter

- **Interdiction de la vérité terrain :** ne jamais appeler `true_position()`, `true_angle()`, `true_velocity()` (ni `.position`/`.angle`) dans `control()` ou `define_message_for_all()` — le simulateur lève `TrueStateAccessError`.
- **Capteurs pouvant valoir `None` :** chaque capteur peut être désactivé par une zone spéciale. Vérifiez systématiquement `if val is None:`.
- **Bornes de commandes :** `forward`, `lateral`, `rotation` doivent être dans `[-1.0, 1.0]` et `grasper` dans `{0, 1}`, sinon une exception interrompt le round.
- **Le capteur sémantique ne voit pas les murs :** utilisez toujours le LiDAR pour la détection d'obstacles et la cartographie des murs.
- **Attention au *walltime* (temps réel maximum) :** un algorithme trop coûteux en CPU (par ex. A* recalculé à chaque step sur une grille trop fine) atteindra la limite de temps réel avant la fin des timesteps.

---

## 5. Checklist avant chaque soumission

Consultez [`submission_guidelines.md`](../submission_guidelines.md) et vérifiez les points suivants :
1. Aucun appel aux fonctions interdites (`true_*`).
2. Suppression ou désactivation des `print(...)` et fenêtres de debug (OpenCV / matplotlib).
3. Aucun crash ni boucle infinie dans les zones spéciales (*No-GPS*, *No-Com*, *Kill Zone*).
4. Exécution fonctionnelle en mode `--headless` et sur un dépôt propre sans modifications hors `solutions/`.
5. Archive nommée `teamXXX_evalstep.zip` (générable sous Linux via [`create_zip_submission.sh`](../create_zip_submission.sh) ou manuellement) contenant **uniquement** le contenu de `src/swarm_rescue/solutions/`, `team_info.yml` et `pyproject.toml` (jamais `.venv` / `env`).
