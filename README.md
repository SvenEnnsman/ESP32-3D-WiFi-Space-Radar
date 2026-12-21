# 📡 ESP32 3D Hybrid Wi-Fi Space Radar & Presence Tracker (V2)

![Platform](https://shields.io)
![UI](https://shields.io)
![Smart Home](https://shields.io)
![Privacy](https://shields.io)

> **Turn a standard $5 ESP32 into a standalone 3D Wi-Fi Space Radar, Heatmap Planner, and Room Presence Sensor – 100% local, zero cloud, zero subscriptions.**  
> *Verwandle einen günstigen ESP32 in ein eigenständiges 3D-WLAN-Raum-Radar mit Echtzeit-Bewegungsortung und 3D-Strahlensimulation – 100 % lokal, ohne Cloud und ohne Abo.*

---

### 🚀 Get the Firmware Package / Firmware-Paket herunterladen



*(Includes pre-compiled `.merged.bin` files – flash in 30 seconds directly in Chrome/Edge without Arduino IDE!)*

---

## 📸 Screenshots & Live Demo

*(Tipp: Lade auf GitHub 2–3 Screenshots deiner 2D-Heatmap, der 3D-Strahlenansicht und des Live-Oszilloskops hoch und verlinke sie hier)*

| 3D Raycasting & Furniture Attenuation | 2D Floorplan, Zones & Live Oscilloscope |
| :---: | :---: |
<img width="3742" height="1806" alt="Screenshot 2026-12-21 234946" src="https://github.com/user-attachments/assets/e79978fb-e156-45f4-b167-3f856bdd9f45" />
<img width="3788" height="1826" alt="Screenshot 2026-12-21 234916" src="https://github.com/user-attachments/assets/7e820ff5-130d-45dd-a950-d9bcb3eea26e" />

---

## ✨ Key Features (English)

* **2D & 3D Floorplan + Real-Time Raycasting:** Draw walls (concrete, drywall, windows, doors) and 3D furniture (desks, couches, beds, wardrobes) with height-based dB attenuation and wall reflection physics.
* **Live Motion & Room Zone Tracking:** Tracks movement in X/Y/Z coordinates, lets you define custom **Room Zones** (e.g., *Desk*, *Couch*, *Bed*), and includes a real-time **Oscilloscope** to dial in the noise threshold.
* **Hybrid Multi-Node Mesh:** Automatically scans neighboring Wi-Fi routers as passive signal anchors (`R1–R8`) and supports pairing up to **8 wireless ESP32-NOW satellites** (`E1–E8`) for multi-room triangulation.
* **Home Assistant & Smart Home Ready:** Built-in JSON Webhook trigger sends instant motion & zone alerts (`{"event":"motion","zone":"Desk"}`) directly to Home Assistant or Node-RED.
* **Travel & Standalone Mode (`BOOT` Button):** Press `BOOT` (`GPIO 0`) once to launch an offline hotspot (`192.168.4.1`) anywhere without an existing router, or hold for 3 seconds to reset Wi-Fi credentials.

---

## ✨ Funktionen im Überblick (Deutsch)

* **2D- & 3D-Grundriss-Planer mit Echtzeit-Raycasting:** Zeichne Wände (Beton, Trockenbau, Fenster, Türen) und 3D-Möbel (Schreibtisch, Couch, Bett, Kleiderschrank) inklusive realer Dämpfung und Wand-Reflexionen.
* **Live-Ortung, Raumzonen & Oszilloskop:** Verfolge Bewegungen live im Raum, definiere eigene Zonen (*Schreibtisch*, *Couch*, *Bett*) und justiere die Empfindlichkeit über das eingebaute **Live-Oszilloskop**.
* **Hybrid-Mesh & Auto-Router-Scan:** Nutzt umliegende WLAN-Router automatisch mit und lässt sich per Knopfdruck um bis zu **8 kabellose ESP32-Satelliten** erweitern.
* **Smart-Home-Webhook:** Direkte Anbindung an Home Assistant oder Node-RED bei Bewegungserkennung.
* **Autarker Offline-Modus (`BOOT`-Taste):** 1× kurz drücken aktiviert den eigenständigen Hotspot-Modus (`192.168.4.1`) ohne fremdes WLAN; 3 Sekunden gedrückt halten setzt die WLAN-Daten zurück.

---

## 🛠️ Hardware Requirements / Benötigte Hardware

* **Main Node (Hauptgerät):** 1x ESP32 DevKit (ESP32-WROOM-32 / WROVER, min. 4MB Flash)
* **Optional Display:** 1x I2C LCD 16x2 (`0x27` or `0x3F` -> `SDA: GPIO 21`, `SCL: GPIO 22`)
* **Optional Satellites:** 1–8x ESP32 boards (USB power only, no display required)

---

## 💬 Beta Testing, Feedback & Support

* Found a bug, tested a new ESP32 board (S3/C3/WROOM), or have an idea for **V3**?  
  👉 Open an **[Issue](../../issues)** or start a **[Discussion](../../discussions)** right here on GitHub!
* **Support this project:** If you like this project, feel free to leave a ⭐ **Star** at the top right!

---

## 📜 License / Lizenz

Proprietary / Personal Use License. See `Lizenz.txt` inside the release package for full terms.
