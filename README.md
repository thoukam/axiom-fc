# Axiom FC

Axiom FC est un prototype de contrôleur de vol en C, accompagné de deux environnements de simulation : un modèle vertical autonome et une scène Gazebo reliée à ROS 2. Le cœur C reste séparé des dépendances de plateforme par une interface HAL.

## Démarrage rapide

Pour compiler et lancer le modèle vertical local :

```sh
make run
```

Pour lancer les tests du cœur C :

```sh
make test
```

Le paquet ROS 2 autonome et les modèles sont décrits dans le [guide de documentation](docs/README.md). L'intégration Faucon et son nœud de test ROS 2 sont dans le package parent `faucon_drone`. La passerelle autonome historique publie un profil moteur en boucle ouverte et n'est pas un contrôleur de vol.

## Contenu

- `firmware/` : types, interface HAL, estimateurs vertical et d'attitude, contrôleur d'altitude.
- `sim/axm_hal_sim.c` et `sim/sim_main.c` : simulation C autonome à un axe.
- `sim/axiom_ros_bridge/` : paquet ROS 2, configuration du pont `ros_gz_bridge` et lancement Gazebo.
- `sim/worlds/` et `sim/models/gazebo/` : scène Gazebo et modèle X500.
- `sim/models/mujoco/` : fichiers de modèle X500 pour MuJoCo, sans intégration d'exécution fournie.
- `tests/` : tests unitaires du contrôleur et des estimateurs.

Le projet reste expérimental et ne constitue pas un firmware prêt à voler. Voir les [limites et l'état détaillé](docs/README.md#limites-et-sécurité).
