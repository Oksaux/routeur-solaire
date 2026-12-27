# Routeur solaire ESP32-C6

Envoie le surplus de panneaux solaires dans un chauffe-eau au lieu de l'injecter sur le réseau. La puissance échangée avec le réseau est lue dans Home Assistant, et un dimmer à triac règle la puissance du ballon.

> ⚠ **Montage raccordé au 230 V : danger de mort.** À réaliser par une personne compétente, circuit coupé, protégé par un différentiel 30 mA. Garde le thermostat d'origine du ballon. Projet personnel, sans garantie : utilisation à tes risques.

## Ce qu'il fait
- Régulation en continu pour garder le réseau proche de 0 W.
- Chauffe forcée en heures creuses si le soleil n'a pas suffi, jusqu'à une cible en kWh.
- Limite de puissance prise au réseau pendant la chauffe forcée.
- Batterie domestique : sa décharge n'est jamais envoyée dans le ballon, et elle se charge en priorité.
- Arrêt si Home Assistant ne répond plus, si le triac surchauffe ou si la sonde est en défaut.
- Écran, menu, état publié dans Home Assistant, mise à jour par Wi-Fi.
- En option : cible de nuit réglée selon la prévision solaire.

## Matériel
ESP32-C6, dimmer RobotDyn 40 A (triac, passage à zéro, courant, température), écran OLED SH1106, encodeur EC11, deux boutons, ventilateur 5 V. Schémas, câblage, mode d'emploi et dépannage : [`docs/dossier_routeur.html`](docs/dossier_routeur.html) (à télécharger puis ouvrir dans un navigateur).

## Installation
1. Arduino IDE 2 ou `arduino-cli`, core ESP32 3.3, bibliothèques **U8g2** et **ArduinoJson 7**.
2. Dans `routeur_solaire/`, copie `secrets.exemple.h` en `secrets.h` et remplis-le.
3. En tête de `routeur_solaire.ino`, adapte les noms de capteurs, `LOAD_W_NOMINAL`, `LIMITE_RESEAU_W`, les heures creuses (`PLAGES_FORCE`, `RAZ_ENERGIE`) et les broches. Z-C et DIM sont sur GPIO11 et GPIO10.
4. Compile et téléverse :

```
arduino-cli compile -b esp32:esp32:esp32c6:CDCOnBoot=default,PartitionScheme=min_spiffs -p /dev/ttyACM0 -u routeur_solaire
```

La partition `min_spiffs` est nécessaire pour la mise à jour par Wi-Fi, ensuite accessible sur `http://ADRESSE_DU_ROUTEUR/update` (utilisateur `admin`, mot de passe `OTA_PASS`). La page est en HTTP simple : ne l'expose pas sur Internet.

**Ne partage jamais `secrets.h` ni un fichier `.bin` compilé : le mot de passe Wi-Fi et le jeton y sont lisibles.**

## Home Assistant
- `home-assistant/entrees.yaml` : réglages lus par le routeur et les automatisations.
- `home-assistant/routeur_prevision_*.json` : les deux automatisations de prévision (facultatives), au format de l'API de Home Assistant ; elles se collent aussi dans l'éditeur YAML d'une automatisation. Adapte les horaires. Elles utilisent `sensor.prevision_pv_aujourdhui` et `sensor.prevision_pv_restante`, à fournir par exemple avec l'intégration Forecast.Solar en renommant ses capteurs.

## Licence
[AGPL-3.0](LICENSE)
