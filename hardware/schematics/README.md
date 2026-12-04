# Circuit schematics

| File | Shows |
|---|---|
| `pole_node_schematic.png` | Pole ESP32: EVD BMP581 (I²C GPIO21/22), TB6600 PUL/DIR/ENA (GPIO25/26/27), tare/auto button (GPIO4), 24 V motor supply, NEMA 17 |
| `tragus_node_schematic.png` | Tragus ESP32 + BMP581 (I²C GPIO21/22) |
| `light_node_schematic.png` | Light ESP32, 12 V → L7805 5 V supply, NeoPixel strip with 330 Ω data resistor |
| `tragus_and_pole_wiring.png` | Breadboard-style wiring of the pole and tragus nodes |
| `light_node_wiring.png` | Breadboard-style wiring of the light node |

The light node's data pin is now **GPIO25** in the firmware (`STRIP_PIN` in `evd_light_node.ino`); the light-node drawings still show GPIO18.
