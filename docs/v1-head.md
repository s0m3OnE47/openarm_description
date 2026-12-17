# OpenArm V1 · mechanical head and camera frames

The assembled model uses the measured neck and roof angles. The previously fitted stereo frames remain separate. Verify the physical camera pose before using a point from the cameras for motion.

## Geometry

Body X points forward, Y to the robot's left, Z up. In the original head meshes +Y points through the face, +X toward the underside and +Z toward the robot's right. Millimetres below are CAD dimensions. The Xacro applies a scale of 0.001.

- The lower pivot sits at (0, 0, 757.833) mm on the post axis. A 78.5 mm neck, leaning 4° toward the front from vertical, puts the upper pivot at (5.476, 0, 836.142) mm.
- The phone reading of −34° is interpreted as the roof falling toward the front, relative to level. In body coordinates the flat roof slopes 34.0° down toward +X, and its normal points 56.0° above horizontal. The bores run parallel to the roof fore-aft direction. The upper detent is 40° in the original slider frame. Both slider teeth engage at the same setting. The sleeve relief and 32 mm post opening clear the centred insert. This is a fixed assembly. Mesh contact does not predict a physical locking force.
- The Jetson Orin Nano Super developer kit sits in the groove, with the fan toward the roof and connector panel toward the rear. The groove footprint is 118.01 mm fore-aft by 103.59 mm across, centred at (Y, Z) = (−87.34, −90.01) mm, with its support plane at CAD X = −118.4 mm. The model places the 100 × 79 mm reference carrier centred on that datum, 0.05 mm clear at X = −118.45 mm and centred at Y = −87.34 mm, Z = −90.01 mm. The kit spans 103 × 90.5 × 34.77 mm. Its detailed outline clears the shell, but a plain 103 × 90.5 mm rectangular envelope of the same extents intersects the shell by about 698 mm³, and the lateral slot leaves only 0.295 mm per side against the 103 mm overall width. Confirm the actual heatsink and port corners, tolerances, cables, standoffs and ventilation before fabrication.
- Two Arducam B0577 modules each have a 34 mm square camera board and a fixed-focus M12 lens (98° H × 75° V), plus a separate ribbon-linked adapter that is not modelled. The two Ø18.2 mm bores are 80 mm apart. The inner lips sit at faceplate Y = 48 and 49.5 mm, and the camera boards sit behind the faceplate. Rear lens-holder reliefs are 17.2 × 17.2 mm nominal cores, 5.7 mm deep from the plate rear. The lens housings are recessed and only the curved glass extends beyond the inner lips. The right lip varies slightly around its circumference. Raised decorative trim remains outside the inner lips.

The electronics are simplified models for visualisation and collision checks. The connector layout, camera board thickness (1.6 mm), barrel diameter (17.9 mm), glass rise (0.6 mm), lens depth, adapter and supports are nominal or omitted. They are not production drawings. The kit, enclosure and cameras have no assigned mass in this assembly. Do not use the model for a complete balance estimate.

## Optical frames

The fixed joints to camera_head and the post reference the body directly. The faceplate and upper stand follow camera_head. The separate camera_mount, left_camera and right_camera branch preserves the earlier fitted calibration and its 79.16065 mm stereo baseline. Changing the assembly no longer silently moves the fitted frames.

The left seat plane on the lens axis is at body (121.146, 40.000, 807.759) mm. The previous left optical origin is at (121.574, 40.000, 758.321) mm. Their 49.4 mm height difference compares two **different reference points**. The old optical direction points 56.17° down while the mechanical bore now points 34° down. Neither number establishes the true optical centre. Recheck the roof direction, mounting height and a fixed, surveyed target before using vision. Never transfer the mechanical angle or lip offset directly into the hand-eye calibration.

## Rebuild and inspect

The fixed subassembly is defined in `assets/robot/openarm_v1.0/urdf/camera/openarm_camera_head.xacro`. To regenerate just the fitted electronics from the repaired camera shells, use Python with NumPy and Trimesh in the description checkout.

```bash
python3 assets/robot/openarm_v1.0/mesh/camera/build_electronics.py
python3 -m pytest -q test/test_camera_assembly.py
```

Rebuild the ROS package and regenerate downstream expanded models after changing geometry. The assembly checks cover axis alignment, the 4° and −34° angles, lens recession, mesh topology and the preserved optical pair. For an internal view, hide the head shell and faceplate visuals only.

## Component references

- [NVIDIA carrier board specification](https://developer.nvidia.com/embedded/downloads#?search=Jetson%20Orin%20Nano%20Developer%20Kit%20Carrier%20Board%20Specification), SP-11324-001, mechanical drawings in section 4.
- [NVIDIA developer kit layout](https://docs.nvidia.com/jetson/orin-nano-devkit/user-guide/hardware_layout.html).
- [Arducam TrueSight product table](https://www.arducam.com/blog/arducam-truesight-robotics-vision-series/), B0577 column. The generic AR0234 page also covers a 38 mm board. The SKU-specific board size is used here.
