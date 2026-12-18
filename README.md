# ESP32-C3-DEVKITM-1-SCSGATE-AS

Firmware e interfaccia web asincrona evoluta per **ESP32-C3** dedicata al gateway domotico **SCSGATE** (bus **BTicino MyHome SCS**).

---

## 🤖 Assistente AI per Codice, Hardware e Configurazione

Hai dubbi sui collegamenti hardware tra ESP32-C3 e bus SCS, sulla compilazione con PlatformIO o sulla configurazione dell'interfaccia web? 
Puoi interrogare direttamente la documentazione tecnica, i manuali e i sorgenti del progetto tramite l'assistente AI dedicato:

👉 **[Apri l'Assistente AI ESP32-C3 SCSGate (Gemini Notebook)](https://notebook.google.com/notebook/8389550e-f2c0-4b1a-a9dd-db2d3a8e41bb)**

*(Nota: l'assistente risponde basandosi esclusivamente sui documenti ufficiali del progetto. È richiesto un account Google gratuito per l'accesso).*

---

## ✨ Caratteristiche Principali

* **Web Server Asincrono Evoluto:** Interfaccia HTML reattiva e moderna per il controllo e la configurazione rapida del gateway direttamente da browser.
* **Integrazione Bus BTicino MyHome SCS:** Gestione diretta del bus domotico tramite microcontrollore **ESP32-C3** (controllo luci, tapparelle, scenari e monitoraggio).
* **Aggiornamenti OTA (Over-The-Air):** Supporto integrato per l'aggiornamento del firmware via Wi-Fi (`esp32c3_ota`) senza necessità di scollegare il modulo dall'impianto.
* **Ambiente PlatformIO:** Progetto strutturato e pronto per la compilazione su VS Code + PlatformIO.

---

## 📂 Struttura del Repository

* **`/src` & `/include`**: Codice sorgente C/C++ del firmware e file di intestazione.
* **`/lib`**: Librerie dedicate e dipendenze locali del progetto.
* **`/doc`**: Documentazione tecnica, schemi elettrici e guide di configurazione.
* **`platformio.ini`**: File di configurazione degli ambienti di build (incluso il profilo OTA).

---

## ⚙️ Compilazione e Caricamento (PlatformIO)

1. Apri la cartella del progetto con **Visual Studio Code** dotato dell'estensione **PlatformIO IDE**.
2. Verifica i parametri della scheda e della porta seriale (o dell'indirizzo IP per l'upload OTA) nel file `platformio.ini`.
3. Compila e carica il firmware tramite i comandi **Build** e **Upload** di PlatformIO (oppure carica il file `.bin` generato tramite la pagina di aggiornamento OTA).
4. Consulta la cartella [`/doc`](./doc) o chiedi all'**[Assistente AI](https://notebook.google.com/notebook/8389550e-f2c0-4b1a-a9dd-db2d3a8e41bb)** per i dettagli sulla prima configurazione Wi-Fi e bus SCS.
