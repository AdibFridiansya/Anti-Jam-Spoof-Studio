# Anti Jam-Spoof Studio

Desktop 3D/2D INS/GNSS Anti-Jamming & Spoofing Navigation Simulator built with Python (`pywebview`), MapLibre GL JS, Three.js, and a native C++ `GNSSConstellation` bridge.

## Companion Repositories
- **Main C++ Firmware & Models:** [AdibFridiansya/Anti-Jamming-Spoofing](https://github.com/AdibFridiansya/Anti-Jamming-Spoofing)
- **Jupyter Notebooks & Analysis:** [AdibFridiansya/Anti-Jam-Spoof-Notebooks](https://github.com/AdibFridiansya/Anti-Jam-Spoof-Notebooks)

## Project Structure
- `app.py` — Desktop WebView2 application, local HTTP/API server, and UI
- `data_feeds.py` — Live GNSS TLE (CelesTrak), wind grid (Open-Meteo), and terrain elevation feeds
- `mission_io.py` — Mission Planner `.waypoints` / `.ulg` parser and exporter
- `gnss_bridge_client.py` / `gnss_bridge.cpp` — Persistent C++ worker bridge for `GNSSConstellation` evaluation
- `assets/` — 3D drone & sine-wave renderer (`drone_3d.js`), live orbital/wind layers (`live_layers.js`), mission planner (`mission_planner.js`), bundled fonts & thumbnails

## Quick Start
```bash
python app.py
```
