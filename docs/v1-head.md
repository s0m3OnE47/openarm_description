# OpenArm V1 · mechanical head and camera frames

The assembled model uses the measured neck and roof angles. The previously fitted stereo frames remain separate. Verify the physical camera pose before using a point from the cameras for motion.

## Geometry

Body X points forward, Y to the robot's left, Z up. In the original head meshes +Y points through the face, +X toward the underside and +Z toward the robot's right. Millimetres below are CAD dimensions. The Xacro applies a scale of 0.001.

- The lower pivot sits at (0, 0, 757.833) mm on the post axis. A 78.5 mm neck, leaning 4° toward the front from vertical, puts the upper pivot at (5.476, 0, 836.142) mm.
- The phone reading of −34° is interpreted as the roof falling toward the front, relative to level. The upper detent is 40° in the original slider frame. Both slider teeth engage at the same setting. The sleeve relief and 32 mm post opening clear the centred insert. This is a fixed assembly. Mesh contact does not predict a physical locking force.
- The Jetson Orin Nano Super developer kit sits in the groove, with the fan toward the roof and connector panel toward the rear. The reference plane is at CAD X = −118.45 mm with 0.05 mm drawing clearance and the board centred at Y = −81, Z = −90 mm. The nominal kit spans 103 × 90.5 × 34.77 mm. The carrier spans 100 × 79 × 1.57 mm. The 103.59 mm groove leaves about 0.30 mm per side at the widest features. Check real tolerances, port access, cables, standoffs and ventilation before fabrication.
- Two Arducam B0577 AR0234 modules have 34 mm square boards. The two Ø18.2 mm bores are 80 mm apart. The inner lips sit at faceplate Y = 48 and 49.5 mm. The lens housings are recessed and only curved glass extends beyond those lips. The right lip varies slightly around its circumference. Raised decorative trim remains outside the inner lips.

The electronics are simplified models for visualisation and collision checks. The connector layout, camera board thickness (1.6 mm), barrel diameter (17.9 mm), glass rise (0.6 mm), lens depth and supports are nominal. They are not production drawings. The kit, enclosure and cameras have no assigned mass in this assembly. Do not use the model for a complete balance estimate.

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
