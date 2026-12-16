# Axiom FC

Firmware de contrôle de vol en C, développé avec une simulation locale. Le projet vise à garder le cœur du firmware indépendant de la plateforme afin de pouvoir ajouter ultérieurement un simulateur externe et une carte réelle.

## Démarrer

```sh
make run
```

Cette commande compile puis lance la simulation verticale. Pour comprendre l'architecture actuelle, les limites du modèle et les prochaines étapes, consulter le [guide du projet](docs/README.md) et les [diagrammes d'architecture](.github/modernize/assessment/engines/facts/architecture-diagram.md).

Lancer les tests automatisés avec `make test`.
