# Système de pilotage de moteurs triphasés à distance

## Résumé
Ce projet consiste en la conception et la réalisation d'un système embarqué sur microcontrôleur STM32 permettant le contrôle à distance de la vitesse, du sens de rotation et de l'amplitude de moteurs triphasés. La commande s'effectue depuis un ordinateur via une interface Python (joystick) transmettant les consignes de pilotage sans fil par liaison Bluetooth (UART).

## Fonctionnement
Le système repose sur la chaîne de contrôle globale suivante :
1. **Interface utilisateur (Python)** : Une application Python acquiert les entrées d'un joystick physique et calcule en temps réel les consignes de vitesse et de direction pour les moteurs.
2. **Transmission de données** : Les consignes sont formatées et transmises sans fil via des modules Bluetooth émulant une liaison série UART.
3. **Génération de puissance (STM32)** : La carte STM32, programmée sous **Keil**, décode les commandes reçues et génère des signaux modulés en largeur d'impulsion (PWM) triphasés pour piloter individuellement chaque moteur via des drivers de puissance.

## Implémentation technique
Le cœur algorithmique et de gestion des périphériques est implémenté dans le fichier [pilotage_moteur.c](Projet_freq_32_bit/src/pilotage_moteur.c).

### Génération sinus et PWM par timers
* **Configuration matérielle** : Les timers `TIM1`, `TIM2`, `TIM3` et `TIM4` sont configurés pour générer des signaux PWM sur 3 canaux distincts chacun, avec une fréquence de commutation fixée à 20 kHz.
* **Déphasage de 120°** : Pour chaque moteur, trois rapports cycliques sont générés en appliquant des décalages d'index prédéfinis de 120° (480 pas) et 240° (960 pas) sur une table de sinus de 1440 points.
* **Interpolation** : La fonction `interp_sin` interpole linéairement le signal entre deux valeurs successives de la table pour assurer une forme d'onde sinusoïdale fluide et précise.

### Accumulateur de phase
* **Structure de contrôle** : Chaque moteur est régi par une structure de données `motor_ctrl_t`.
* **Mise à jour de phase** : L'état courant de l'onde est stocké dans un accumulateur de phase 32 bits (`phase_acc`). À chaque période d'interruption du timer, l'accumulateur est incrémenté d'un pas de phase (`phase_step`) proportionnel à la vitesse souhaitée.

### Contrôle de vitesse et de sens
* **Vitesse** : Le pas de phase (`phase_step`), calculé via la fonction `motor_update_phase_step`, fait varier directement la fréquence du sinus généré et donc la vitesse de rotation des moteurs.
* **Inversion de sens** : Le sens de rotation est contrôlé par l'inversion du parcours de la table de sinus. Si le booléen `direction` est faux, le pas de phase est soustrait de l'accumulateur de phase au lieu d'être ajouté.

### Soft start et gestion des transitions
* **Démarrage progressif** : L'amplitude de tension est ajustée de manière incrémentale dans la fonction `interp_sin` afin de limiter les appels de courant lors des démarrages.
* **Rampes de vitesse** : La fonction `motor_update_pwm` intègre une rampe de fréquence linéaire pour amortir les transitions de vitesse et éliminer les à-coups mécaniques.

### Protocole de communication simplifié
* **Machine à états** : Le décodage est géré par interruption dans la routine `USART3_IRQHandler` via une machine à états à 4 étapes.
* **Trame de données** : Le protocole transmet le numéro du moteur, le sens de rotation, l'amplitude souhaitée ainsi que la fréquence cible codée sur plusieurs octets.

## Validation
Le bon fonctionnement du système a été validé sur un prototype physique réel composé de :
* 4 moteurs triphasés équipés de leurs modules de commande de puissance (drivers)
* Une carte STM32 interfacée en Bluetooth avec l'application de contrôle

[Vidéo de démonstration](demo.mp4)

## Contexte
Ce projet s'inscrit dans le cadre du module **Projet Pluridisciplinaire Industriel et Laboratoire (PPIL)** en 5ème année.

* **Superviseur** : M. Francis Bras
* **Membres du groupe** :
  * BENSIDHOUM Nicolas
  * FILALI DARAI Ahmed
  * JIANG Zimeng

## Conclusion
Ce projet implémente une solution robuste de génération de signaux triphasés par accumulateur de phase et PWM sur microcontrôleur basse consommation. La structure modulaire du code facilite l'adaptation des rampes de démarrage et l'intégration de différents profils d'actionneurs.
