# PRINT WING GENERATOR — Native SolidCraft Plugin

![PRINT WING GENERATOR in SolidCraft](cover.png)

Parametric 3D-printable RC aircraft wing generator for **SolidCraft** (`craft:plugin@0.2.0` WASI-free WebAssembly Component). Design straight, tapered, swept, dihedral, twisted (washout), and dual-airfoil Loft wings directly inside SolidCraft — ready to export to `.3MF` / `.STL` for **PLA** and **LW-PLA** 3D printing.

---

## Two Print Modes (Built-In Selector)

1. **Spiral Vase Mode (`Wing_VaseMode`)**
   - Carved with `0.08 mm` micro-slots and a `1.00 mm` camber-following center fusion bridge (Arachne-ready) so slicers trace a single continuous wall with zero retractions — ideal for foaming **LW-PLA**.
   - Optional `Tunnel Entry Slots (Vase)` toggle for carbon spar & servo wire channels.
2. **Smooth Skin (1-Wall) (`Wing_SmoothSkin`)**
   - **100% smooth, continuous outer skin** (`0.45 mm` default, configurable up to `2.00 mm`) with zero external slots or seams.
   - Real 1-wall internal `±45°` geodesic ribs (`0.45 mm`) fused to the inner skin face, closed carbon spar & wire sleeves, hollow male joiner lip, and closed-web V-Hinge ailerons.

---

## Key Features

- **Dual 4-Digit NACA Airfoils:** Automatic root-to-tip Loft transitions (e.g. `2412` root → `0012` tip) with taper, sweep, dihedral, and aerodynamic washout.
- **±45° Geodesic Internal Lattice:** High torsional stiffness with adaptive circular lightening holes sized to local airfoil thickness.
- **Carbon Spar Tunnel:** Default `6.20 mm` (fits 6 mm carbon rod) at `30%` chord with hinge-free circular clearance.
- **9g Micro-Servo Bay & Wire Channel:** Flat-mounted `23.5 × 23.0 × 12.50 mm` SG90/MG90S pocket with a **45° support-free sloped roof** and a wire tunnel stopping cleanly at the bay floor.
- **45° V-Hinge Aileron Split:** Optional trailing-edge split ready for tape or CA hinges.
- **Support-Free Male Joiner Lip:** `-0.55 mm` inset tapered lip at `Z = span` for assembling multi-section wings.
- **Sandboxed & Lightweight:** 57 KB WASI-free WebAssembly component requesting only `commands@0.2` (zero network or filesystem access).

---

## Installation

1. Download **`print-wing-generator-1.0.0.zip`** from SolidCraft Workshop (or GitHub Releases).
2. Open **SolidCraft** → **Preferences → Plugins → Install plugin…**
3. Select `print-wing-generator-1.0.0.zip` and approve `commands@0.2`.
4. Open a new **Design** and click **Model → Plugins → PRINT WING GENERATOR**.

---

## Recommended OrcaSlicer Settings (0.4 mm Nozzle)

| Setting | Spiral Vase Mode | Smooth Skin (1-Wall) |
|---|---|---|
| **Spiral vase** | **ON** | **OFF** |
| **Wall generator** | **Arachne** | **Arachne** |
| **Wall loops** | 1 (auto) | **1** |
| **Slice gap closing radius** | **0.00 – 0.01 mm** *(critical)* | 0.00 – 0.01 mm |
| **Line width** | 0.42 – 0.45 mm | 0.42 – 0.45 mm |
| **Sparse infill / Top layers** | 0% / 0 | 0% / 0 |
| **Bottom shell layers** | 0–2 | 0–2 |
| **Seam position** | N/A | Aligned / Back (trailing edge) |

---

## Documentation

- [English User Manual & 1,100 mm Wing Tutorial (PDF)](docs/PRINT_WING_GENERATOR_SolidCraft_Manual_EN.pdf)
- [Manual de Usuario y Tutorial Ala 1,100 mm en Español (PDF)](docs/PRINT_WING_GENERATOR_SolidCraft_Manual_ES.pdf)

## License

MIT License — see [LICENSE](LICENSE).
