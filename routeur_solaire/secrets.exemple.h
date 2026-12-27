// Copie ce fichier sous le nom secrets.h et remplis-le. secrets.h est ignoré par git : ne l'envoie jamais.
#pragma once
const char* WIFI_SSID = "";   // réseau Wi-Fi 2,4 GHz
const char* WIFI_PASS = "";
const char* HA_URL    = "http://ADRESSE_DE_HOME_ASSISTANT:8123";   // sans / final
const char* HA_TOKEN  = "";   // HA → profil → Sécurité → Jetons d'accès longue durée
const char* OTA_PASS  = "";   // mise à jour par Wi-Fi, 8 caractères au moins ; vide = désactivée
