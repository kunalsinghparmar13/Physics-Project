# SCARA arm with a real-size human hand

Open `scara_real_hand.blend` in Blender, select `SCARA_CTRL`, then use Object Properties > Custom Properties.

| Slider | Range | What it does |
|---|---|---|
| `theta1_deg`, `theta2_deg` | -90 to 180, -150 to 150 | Shoulder and elbow |
| `z_mm` | -40 to 0 | Lowers the hand |
| `grip` | 0 to 1 | Open hand to thumb and index pinch |
| `skin_mode` | 0, 1, 2 | Full skin, cutaway, no skin |
| `explode` | 0 to 1 | Takes the whole arm apart |
| `explode_joint` | 0 to 1 | Takes one finger joint apart |
| `straight` | 0 to 1 | Holds the four fingers straight |

Playing the timeline runs the demo, which moves the sliders for you.

## Rebuild
`HUMAN_BASE_MESHES` must point to `human_base_meshes_bundle.blend` (Blender's Human Base Meshes, v1.4.1).

    export HUMAN_BASE_MESHES=/path/to/human_base_meshes_bundle.blend
    Blender -b --factory-startup --python cad/build_scara_real_hand.py -- --save cad/scara_real_hand.blend
    Blender -b --factory-startup --python cad/build_scara_real_hand.py -- --check size      (also: static, motion)
    Blender -b cad/scara_real_hand.blend --python cad/real_deliver.py -- stills front,top   (also: frames, glb, stl)
    python cad/real_bom.py
    python cad/build_step_real.py      (needs cadquery)
    python cad/drawing_real.py         (needs matplotlib)

All sizes are in the constants blocks of `real_parts.py` (arm) and `real_hand.py` (forearm and hand).

## Limits
Motor torque and strength were not calculated. This is a display and teaching model, not a tested design.

## Credit
The skin is adapted from "Hand - Realistic" in Human Base Meshes, (c) Blender Foundation, cloud.blender.org, CC BY 4.0.
It was reshaped to fit the skeleton, with creases, veins and nails added.
