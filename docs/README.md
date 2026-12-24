# Documentation Axiom FC

Ce guide décrit l'état actuel du dépôt : un cœur de contrôle en C, un simulateur vertical local, ainsi qu'une scène Gazebo reliée à ROS 2. Des fichiers de modèle MuJoCo sont également présents, mais aucune application ni commande de lancement MuJoCo n'est fournie. Il n'y a pas de pilote pour une carte réelle ni de RTOS.

## Démarrage rapide

Prérequis : `make` et un compilateur C compatible avec le code du projet, par exemple GCC.

```sh
make
./axiom_sim
```

Ou directement :

```sh
make run
```

La simulation effectue 2 500 pas de 2 ms, soit 5 secondes de temps simulé. Elle affiche l'altitude, la vitesse verticale estimée et la poussée demandée toutes les 0,5 seconde. La durée simulée n'est pas synchronisée avec l'horloge réelle de l'ordinateur.

Exécuter les tests automatisés avec :

```sh
make test
```

Les tests couvrent la cadence de 500 Hz, le contrôle d'altitude, les estimateurs verticaux et d'attitude, le filtrage complémentaire, les entrées invalides, la singularité Euler et les bornes du mélangeur.

## Simulation Gazebo et ROS 2

Le paquet `sim/axiom_ros_bridge` contient un nœud ROS 2 et une configuration `ros_gz_bridge`. La scène `sim/worlds/axiom_world.sdf` charge un modèle X500 avec les systèmes Gazebo de physique, IMU, pression atmosphérique et moteurs.

Le paquet doit être construit dans un environnement ROS 2 qui fournit `colcon`, `ros_gz_bridge`, Gazebo Sim et les dépendances ROS déclarées dans `package.xml` (`rclcpp`, `sensor_msgs`, `actuator_msgs`). Depuis la racine du dépôt :

```sh
source /opt/ros/$ROS_DISTRO/setup.bash
colcon build --base-paths sim/axiom_ros_bridge
source install/setup.bash
ros2 launch axiom_ros_bridge sil.launch.py
```

Le lancement démarre Gazebo, le pont `ros_gz_bridge` et `axm_bridge_node`. Le pont configuré transfère `/clock`, l'IMU vers `/axiom/imu`, la pression vers `/axiom/air_pressure` et les commandes de `/axiom/motor_speed` vers le modèle. Le pas physique Gazebo est de 4 ms (250 Hz), tandis que la boucle du simulateur C est à 2 ms (500 Hz) ; ces cadences ne sont pas reliées par la passerelle actuelle.

**Cette intégration est encore une démonstration de câblage, pas le contrôleur Axiom en boucle fermée.** Le nœud ROS lie la bibliothèque C, mais n'appelle ni ses estimateurs ni son contrôleur. Il publie une séquence de vitesses moteur prédéfinie selon le temps écoulé depuis le premier message IMU. La mesure de pression n'est pas consommée par le nœud. Les noms et formats des commandes suivent le modèle Gazebo et ne sont pas directement les commandes normalisées `0..1` de la HAL C.

### Mixer FLU et test ROS 2

Le mixer C (`firmware/src/axm_mixer.c`) prend la poussée totale `T` et les couples FLU `τx, τy, τz`, puis calcule les carrés des vitesses. Avec `qᵢ = ωᵢ²`, `a` le bras, `kf` le coefficient de poussée et `km = kf × moment_constant`, sa matrice directe est :

```text
[ T  ]   [ kf   kf   kf   kf  ] [ q0 ]
[ τx ] = [-a kf +a kf +a kf -a kf] [ q1 ]
[ τy ]   [-a kf +a kf -a kf +a kf] [ q2 ]
[ τz ]   [-km  -km  +km  +km ] [ q3 ]
```

Ordre moteur utilisé par le modèle : M0 avant-droite (CCW), M1 arrière-gauche (CCW), M2 avant-gauche (CW), M3 arrière-droite (CW). Ainsi `τx > 0` augmente la poussée à gauche, `τy > 0` augmente la poussée à l'arrière et `τz > 0` augmente celle des moteurs CW. Les vitesses demandées sont `sqrt(qᵢ)`, limitées individuellement entre les bornes configurées ; `saturated` indique qu'au moins un moteur a été limité. Une saturation signifie que la poussée et/ou les couples demandés ne sont plus garantis.

Les valeurs par défaut correspondent au X500 du dépôt : masse 2 kg, bras 0,174 m, `kf = 8.54858e-6`, ratio `km/kf = 0.016` et vitesse max 1000 rad/s. Le stationnaire idéal donne environ 757,5 rad/s par moteur. Ce résultat est calculé à partir du modèle, pas validé en vol ni garanti par le plugin Gazebo.

Le nœud de test ROS 2 est maintenu dans le package parent Faucon (`faucon_drone`), pas dans le sous-module Axiom-FC. Après avoir compilé le workspace Faucon et démarré son monde Gazebo et son pont, lancer le testeur :

```sh
ros2 run faucon_drone axm_mixer_test_node --ros-args \
  -p simulation_only_acknowledged:=true \
  -p enable_actuator_output:=true
```

Les deux paramètres sont faux par défaut : sans leur activation explicite, le nœud ne publie aucune commande. Par défaut, `test_axis:=all` publie à 50 Hz sur `/axiom/motor_speed` (`actuator_msgs/msg/Actuators`, champ `velocity`, en rad/s) : impulsion de décollage à 1,2 `mg`, freinage vertical à 0,8 `mg`, stationnaire, puis les impulsions roll, pitch et yaw. La durée de décollage par défaut est 0,5 s ; le freinage est calculé pour annuler idéalement la vitesse verticale. Le package `axiom_ros_bridge` du sous-module possède encore une démo historique `axm_bridge_node` qui publie elle aussi des commandes moteur : ne pas lancer cette démo en même temps que le testeur Faucon. Pour commencer, lancer seulement le profil `takeoff` :

```sh
ros2 run faucon_drone axm_mixer_test_node --ros-args \
  -p simulation_only_acknowledged:=true \
  -p enable_actuator_output:=true \
  -p test_axis:=takeoff
```

Le profil `takeoff` maintient ensuite le stationnaire 3 s puis publie une commande nulle; le modèle retombera donc après le test. Pour isoler les axes et réinitialiser le modèle entre essais, utiliser `test_axis:=roll`, `pitch` ou `yaw` : chacun effectue d'abord le décollage, puis son impulsion. `test_axis:=hover` reste un test de poussée d'équilibre au sol et ne doit pas être interprété comme un ordre de décollage. Les couples d'axes par défaut sont 0,01 N·m et chaque impulsion dure 0,5 s. Pour observer les valeurs, utiliser dans un autre terminal `ros2 topic echo /axiom/motor_speed`.

Visuellement, vérifier que le profil `takeoff` décolle brièvement, freine la montée puis tient approximativement le stationnaire; vérifier ensuite que le roll positif fait descendre le côté droit, que le pitch positif fait descendre le nez, et que le yaw positif tourne vers la gauche (rotation positive autour de +Z en ENU). Le profil de poussée est une approximation **en boucle ouverte**, sans mesure d'altitude ni contrôleur d'attitude : la hauteur et la stabilité ne sont pas garanties, et la commande finale nulle fera retomber le drone. Réinitialiser le modèle entre les essais. Ce test n'est pas sûr pour un drone matériel, même si les gardes sont activés, et le mixer seul ne constitue pas un firmware de vol.

La scène importe le plancher et le soleil depuis Gazebo Fuel, ce qui requiert un accès réseau au premier téléchargement si ces ressources ne sont pas en cache. Les modèles MuJoCo sous `sim/models/mujoco/x500/` sont des ressources seules ; le dépôt ne fournit pas de script d'exécution ou d'adaptateur MuJoCo.

## Organisation du dépôt

| Chemin | Rôle actuel |
|---|---|
| `firmware/include/axm_types.h` | Constantes et types partagés pour capteurs, état, consigne et commandes. |
| `firmware/include/axm_hal.h` | Contrat portable pour lire les capteurs, écrire les moteurs et lire le temps. |
| `firmware/include/axm_estimator.h` | Interface de l'estimateur d'état et état interne de son historique. |
| `firmware/include/axm_attitude_estimator.h` | Interface de l'estimateur d'attitude complémentaire. |
| `firmware/include/axm_controller.h` | Interface du contrôleur. |
| `firmware/include/axm_mixer.h` | Interface du mixer de poussée et couples vers vitesses des moteurs. |
| `firmware/src/axm_estimator.c` | Estimation verticale à partir de l'altitude et des horodatages. |
| `firmware/src/axm_attitude_estimator.c` | Filtre complémentaire pour le roulis, le tangage et le lacet. |
| `firmware/src/axm_controller.c` | Contrôleur proportionnel-dérivé d'altitude. |
| `firmware/src/axm_mixer.c` | Allocation FLU des couples et saturation des vitesses moteur. |
| `sim/axm_hal_sim.c` | Implémentation de la HAL et modèle vertical de la simulation. |
| `sim/axm_hal_sim.h` | Fonctions spécifiques pour initialiser et avancer la simulation et répartir la poussée verticale. |
| `sim/sim_main.c` | Boucle d'exécution, orchestration des estimateurs et affichage des résultats. |
| `sim/axiom_ros_bridge/` | Paquet ROS 2 autonome : pont Gazebo et ancienne démo moteur en boucle ouverte. |
| `sim/axiom_ros_bridge/src/axm_bridge_node.cpp` | Démo historique ROS 2, indépendante du contrôleur C. |
| `../../src/axm_mixer_test_node.cpp` | Nœud de test ROS 2 de l'intégration Faucon, situé hors du sous-module. |
| `sim/worlds/axiom_world.sdf` | Scène Gazebo avec monde, capteurs et modèle X500. |
| `sim/models/gazebo/` | Modèles Gazebo X500 et ressources associées. |
| `sim/models/mujoco/x500/` | Fichiers XML et ressources X500 pour MuJoCo, sans lanceur fourni. |
| `tests/test_controller.c` | Tests du contrôleur, des limites moteur et de la cadence. |
| `tests/test_estimator.c` | Tests de l'estimation verticale et des horodatages. |
| `tests/test_attitude_estimator.c` | Tests de l'attitude, du filtrage et des entrées IMU invalides. |
| `Makefile` | Compilation de l'exécutable `axiom_sim` et cible `run`. |

## Architecture et flux d'exécution

Le contrat HAL de [axm_hal.h](../firmware/include/axm_hal.h) sépare les appels du programme C de leur implémentation. Le simulateur local fournit ces fonctions dans `sim/axm_hal_sim.c`. Le nœud ROS 2 est pour l'instant un chemin indépendant : il ne remplace pas cette HAL et n'appelle pas le contrôleur C.

À chaque itération de la boucle :

1. `sim_main.c` demande un échantillon à `axm_hal_read_sensors`.
2. `axm_estimator_update` valide l'altitude et estime la vitesse verticale avec le temps écoulé depuis le dernier échantillon valide.
3. `axm_attitude_estimator_update` intègre les vitesses du gyroscope et corrige le roulis et le tangage à partir de l'accéléromètre lorsque sa norme est compatible avec la gravité.
4. `axm_controller_update` compare l'état estimé à la consigne d'altitude et calcule une poussée verticale demandée.
5. Le mélangeur de simulation convertit cette poussée en une commande normalisée identique sur les quatre moteurs.
6. La HAL reçoit ces commandes ; le pas du modèle simule la gravité, la poussée et le contact avec le sol.
7. La HAL avance son horloge simulée de 2 ms.

Les types distinguent les données brutes de capteurs (`axm_sensors_t`), l'état estimé (`axm_state_t`), la consigne (`axm_setpoint_t`), la sortie intermédiaire du contrôleur (`axm_control_output_t`) et les commandes moteurs (`axm_motors_t`). La sortie intermédiaire est exprimée en accélération de poussée (m/s²), tandis que les commandes moteurs sont normalisées entre 0 et 1.

## Cadence et unités

La cadence commune est définie par `AXM_LOOP_HZ`, actuellement à 500 Hz. `AXM_DT_SEC` en déduit un pas de 0,002 s. Le modèle physique et l'estimation utilisent ce même pas. L'horloge HAL expose le temps en millisecondes et avance de 2 ms par pas à cette cadence.

Le modèle utilise `AXM_GRAVITY` pour la gravité et `AXM_MAX_THRUST_ACCEL_MPS2` pour convertir les commandes moteurs normalisées en poussée simulée. Cette limite de poussée est provisoire : elle ne représente pas encore un moteur, une hélice ou un véhicule calibré.

## Repères et conventions

Les vecteurs et angles suivent des conventions communes afin d'éviter les changements de signe ou d'axe entre capteurs, estimateur, contrôleur et simulateur.

| Donnée | Repère et convention |
|---|---|
| Repère monde | ENU : X vers l'est, Y vers le nord, Z vers le haut. |
| Repère corps | FLU : X vers l'avant, Y vers la gauche, Z vers le haut. |
| Altitude et vitesse verticale | Axe Z du monde ; altitude et vitesse positives vers le haut. |
| Gyroscope | Vitesse angulaire dans le repère corps FLU, rad/s. |
| Accéléromètre | Force spécifique dans le repère corps FLU, m/s². Au repos à plat, l'axe Z mesure une force spécifique positive. |
| Attitude | Angles d'Euler yaw-pitch-roll, ordre ZYX, en radians ; rotations positives selon la règle de la main droite. |
| Commandes moteurs | Ordre M1 avant-droit, M2 arrière-droit, M3 arrière-gauche, M4 avant-gauche ; valeurs normalisées de 0 à 1. |

L'estimateur vertical utilise `AXM_SENSOR_STATUS_ALTITUDE_OK`. L'estimateur d'attitude utilise `AXM_SENSOR_STATUS_IMU_OK`. Ils mettent à jour séparément les champs concernés de `axm_state_t`.

## Estimateur vertical

`axm_estimator_update` reçoit les mesures et l'horodatage HAL en millisecondes. Au premier échantillon valide, il initialise l'altitude et met la vitesse verticale à zéro. Ensuite, il calcule la vitesse par différence d'altitude divisée par le temps écoulé réel entre les échantillons valides. La soustraction non signée des horodatages permet le débordement normal du compteur.

La fonction renvoie `false` si les arguments sont invalides, si le capteur d'altitude n'est pas valide, si l'altitude n'est pas finie ou si l'horodatage est dupliqué. Dans ces cas, elle ne modifie ni l'état de sortie ni sa référence précédente. Cette estimation n'est pas filtrée et ne constitue pas encore une fusion IMU/baromètre.

## Estimateur d'attitude

`axm_attitude_estimator_update` utilise les taux angulaires du gyroscope exprimés dans le repère corps FLU et le même horodatage HAL. Il intègre les vitesses du gyroscope avec les équations cinématiques d'Euler ZYX, puis applique un filtre complémentaire au roulis et au tangage. Le lacet est uniquement intégré à partir du gyroscope : sans magnétomètre ou autre référence, il dérive et son cap absolu n'est pas observable.

La correction accéléromètre n'est appliquée que si la norme de la force spécifique est à moins de 20 % de `AXM_GRAVITY`. Cela limite les erreurs pendant les accélérations linéaires, sans les éliminer complètement. La constante de temps du filtre est de 0,5 s. L'estimateur rejette un IMU invalide, un taux non fini, un horodatage dupliqué ou un tangage proche de la singularité Euler. Les angles produits sont une estimation de prototype, pas une solution calibrée ou validée en vol.

## Comportement actuellement implémenté

- Le contrôleur ne régule que l'altitude. Il utilise un terme proportionnel sur l'erreur d'altitude (`kp = 4`) et un terme dérivé sur la vitesse verticale (`kd = 3`).
- L'estimateur vertical est maintenant un module firmware indépendant ; il dérive la vitesse à partir des mesures d'altitude valides et de l'horloge HAL.
- L'estimateur d'attitude est indépendant et calcule roulis, tangage et lacet ; le contrôleur actuel n'utilise pas encore ces angles.
- La commande de poussée est bornée entre 0 et `AXM_MAX_THRUST_ACCEL_MPS2`.
- Le modèle simule uniquement la dynamique verticale : poussée, gravité et sol à l'altitude zéro.
- Le modèle simplifié ne simule pas les forces de contact mesurées par un accéléromètre lorsque le drone repose au sol.
- Les quatre commandes moteurs sont identiques. Il n'y a pas encore de stabilisation en roulis, tangage ou lacet, ni de mélangeur de vol complet.
- L'estimation de vitesse par différence d'altitude est simple et non filtrée. Elle convient au modèle déterministe actuel, pas directement aux mesures bruitées d'une IMU réelle.
- Le simulateur C ne fait pas tourner le drone en attitude et ne fournit donc pas de scénarios de validation pour le filtre d'attitude. Gazebo fournit une scène avec attitude et capteurs, mais son nœud ROS ne ferme pas la boucle avec le contrôleur C.

## Limites et sécurité

Le cœur C et son simulateur local constituent un premier banc de développement logiciel, pas une preuve de sûreté ni un firmware prêt à flasher. Le cœur C n'intègre pas de contrôleur d'attitude, d'allocation complète aux moteurs, de watchdog, d'armement ou de failsafe. La scène Gazebo simule un modèle X500 avec moteurs et capteurs, mais elle n'est pas encore pilotée par les estimateurs et le contrôleur C. Les commandes égales aux quatre moteurs dans le simulateur C ne permettent pas de contrôler une attitude.

La HAL C actuelle n'a qu'une implémentation de simulation. La passerelle ROS 2 est indépendante et n'utilise pas encore le contrôleur C. Le fait que le contrat soit portable ne signifie pas que des pilotes ou des paramètres pour une carte réelle existent déjà. Toute intégration matérielle devra être calibrée, testée sans hélices puis validée avec des procédures de sécurité appropriées.

## Étapes de développement envisagées

1. Étendre les tests automatisés au comportement de bout en bout de la boucle et aux erreurs de capteurs.
2. Valider et calibrer l'estimateur d'attitude avec des données IMU réalistes et des scénarios simulés en rotation.
3. Relier la passerelle Gazebo aux interfaces du cœur C, puis valider le modèle et les capteurs avec des scénarios reproductibles. Ajouter un adaptateur MuJoCo si nécessaire.
4. Définir la carte cible et implémenter ses pilotes dans une nouvelle HAL.
5. Ajouter progressivement le contrôle d'attitude et l'allocation des commandes aux moteurs.
6. Introduire un RTOS lorsque la plateforme et les besoins de tâches concurrentes seront connus, en gardant le calcul de contrôle indépendant de l'OS.

Chaque étape doit conserver la possibilité de compiler et de tester le cœur de contrôle sur l'hôte avant toute validation matérielle.
