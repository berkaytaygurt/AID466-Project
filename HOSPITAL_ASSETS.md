# Hospital world — model sources and local adaptations

Created 18 November 2026 for Gazebo Classic 11. Source assets are cached locally; opening the world does not require Fuel network access.

Original architecture, floor markings and signage in `hospital_world.world` were created for this scene. The downloaded models retain their individual licenses below; the repository MIT notice does not replace those licenses.

| Local folder | Fuel model / creator | Version | License |
|---|---|---|---|
| `hospital_walking_actor` | [Walking actor — chapulina](https://app.gazebosim.org/chapulina/fuel/models/Walking%20actor) | 2 | [Creative Commons Zero v1.0 Universal](https://creativecommons.org/publicdomain/zero/1.0/) |
| `hospital_marble_hd2` | [MARBLE_HD2_VISUALS_ONLY — OpenRobotics](https://app.gazebosim.org/OpenRobotics/fuel/models/MARBLE_HD2_VISUALS_ONLY) | 3 | [Creative Commons Attribution 4.0 International](http://creativecommons.org/licenses/by/4.0/) |
| `hospital_bed` | [CGMVanguard — OpenRobotics](https://app.gazebosim.org/OpenRobotics/fuel/models/CGMVanguard) | 2 | [Creative Commons Attribution 4.0 International](http://creativecommons.org/licenses/by/4.0/) |
| `hospital_bedside_table` | [BedsideTable — OpenRobotics](https://app.gazebosim.org/OpenRobotics/fuel/models/BedsideTable) | 2 | [Creative Commons Attribution 4.0 International](http://creativecommons.org/licenses/by/4.0/) |
| `hospital_iv_stand` | [IVStand — OpenRobotics](https://app.gazebosim.org/OpenRobotics/fuel/models/IVStand) | 2 | [Creative Commons Attribution 4.0 International](http://creativecommons.org/licenses/by/4.0/) |
| `hospital_chair` | [Chair — OpenRobotics](https://app.gazebosim.org/OpenRobotics/fuel/models/Chair) | 3 | [Creative Commons Attribution 4.0 International](http://creativecommons.org/licenses/by/4.0/) |
| `hospital_cabinet` | [MetalCabinet — OpenRobotics](https://app.gazebosim.org/OpenRobotics/fuel/models/MetalCabinet) | 2 | [Creative Commons Attribution 4.0 International](http://creativecommons.org/licenses/by/4.0/) |
| `hospital_nurse_desk` | [NurseDesk — OpenRobotics](https://app.gazebosim.org/OpenRobotics/fuel/models/NurseDesk) | 3 | [Creative Commons Attribution 4.0 International](http://creativecommons.org/licenses/by/4.0/) |
| `hospital_instrument_cart` | [InstrumentCart1 — OpenRobotics](https://app.gazebosim.org/OpenRobotics/fuel/models/InstrumentCart1) | 2 | [Creative Commons Attribution 4.0 International](http://creativecommons.org/licenses/by/4.0/) |
| `hospital_xray` | [XRayMachine — OpenRobotics](https://app.gazebosim.org/OpenRobotics/fuel/models/XRayMachine) | 2 | [Creative Commons Attribution 4.0 International](http://creativecommons.org/licenses/by/4.0/) |
| `hospital_nurse` | [Nurse — OpenRobotics](https://app.gazebosim.org/OpenRobotics/fuel/models/Nurse) | 2 | [Creative Commons Attribution 4.0 International](http://creativecommons.org/licenses/by/4.0/) |

## Adaptations

- Replaced original `model://` folder references with the local `hospital_*` folders, including the MARBLE model’s upstream `model://HD2` references.
- Kept hospital equipment static. The MARBLE robot now has a dynamic planar base, mass/inertia, body/track/gripper collision hulls and ROS odometry. The walking actor uses a custom route/odometry plugin.
- Removed unsupported PBR material blocks from the robot and used its supplied Ogre material/Albedo texture fallback; added alpha to three-component material colors.
- Removed optional missing texture references from MTL files; no replacement texture was invented for an absent upstream file.
- Scaled the MARBLE visual mesh uniformly by 5.5 for this preview (approximately 1 m long). This is a scene presentation choice, not a verified physical robot dimension.
- Replaced the walking actor’s circular trajectory with a one-way route through a 90-degree left turn and up the second corridor. The supplied skin and walk animation are used.
- Source archives, versions, archive SHA-256 and license links are recorded in `config/hospital_assets.json` and each model’s `FUEL_SOURCE.json`.

## Launch and scope

```bash
./aid466 sim world:=hospital_world.world target_gap:=1.2
```

The world automatically selects the hospital 2-D follower. Supported study targets
are 0.6, 1.2 and 2.0 m. `preview:=true` intentionally disables tracking.
The actor publishes `/person/odom`; the dynamic MARBLE publishes `/robot/odom`
and accepts `/cmd_vel`. A rear camera follows the actor and provides the original
`/person/rear_cam/image_raw` topic; the scene overview is `/overview_cam/image_raw`.

The robot uses a planar velocity model with collision hulls, not a full physical
track/suspension drivetrain. Gravity is disabled on this planar base. Tracking
uses simulator ground-truth odometry, as the original project does. The robot
model's maximum forward visual reach at the chosen scale is approximately 0.693 m;
the controller uses a 0.70 m reference plus the person's 0.225 m reference radius.
This is a footprint-reference distance, not animated-mesh minimum clearance.

The route is one-way: east along the first corridor, a 3 m radius left turn,
and north to (24,20), where the actor stops. Hospital architecture is open-roof,
with reception, waiting chairs, five ward beds, bedside tables, IV stands,
supply cabinets and imaging equipment. The original corridor worlds are retained.

## Verification

Gazebo SDF validation, three complete following missions, rear/overview camera
traffic, stationary changes among all three gaps, walking pause/resume and follower
enable/disable were checked. Detailed traces, metrics, plots and camera images are
in `results/hospital_tracking` relative to the Docker setup directory.

Example scene and head-camera renders are included in `docs/images/`. Fresh
verification output is generated locally under `results/hospital_tracking/`.

## Head-mounted camera

The rear camera follows the actor's `Head` landmark with a 0.12 m upward eye
offset and 0.10 m backward offset. Its pitch is fixed at 10 degrees downward;
horizontal field of view is 1.92 radians (about 110 degrees). Roll is held level.
The example image in `docs/images/head-camera.png` comes from an actual recording.
