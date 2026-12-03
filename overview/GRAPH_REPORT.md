# Graph Report - factory_v3  (2026-12-03)

## Corpus Check
- 433 files · ~209,601 words
- Verdict: corpus is large enough that graph structure adds value.
- Unclassified: 90 file(s) not represented in the graph (top: .STL 35, .usd 14, .blend 13)

## Summary
- 2683 nodes · 5831 edges · 160 communities (119 shown, 41 thin omitted)
- Extraction: 90% EXTRACTED · 10% INFERRED · 0% AMBIGUOUS · INFERRED: 610 edges (avg confidence: 0.87)
- Token cost: 270,286 input · 0 output

## Community Hubs (Navigation)
- Multi-Route Controller Core
- Free-Trip Planning & Safety
- Controller Selector & Backends
- MuJoCo Control Panel UI
- Isaac Factory Runtime Tests
- Free-Space Scan & Planner
- Factory Build Scripts
- G1 Locomotion & Joint Targets
- RL Observation Manager (C++)
- Lane Map & Occupancy Grid
- Chat UI Workers
- RGB-D Camera & Stabilizer
- Patrol Scheduler
- Route Manager & Free Legs
- Factory Selector & Launch
- Local Dynamic Avoidance
- Patrol Controller & Command Adapter
- Obstacle Localizer
- RL Env Headers (C++)
- Office Scene Builder
- YOLO Perception Worker
- Chat UI Window
- LLM Agent & Providers
- Robot Tools (Agent)
- RL Action Manager (C++)
- Sim Sensors (Lidar/Camera)
- Directed Route Graph & Docs
- Keep-Right Corridor Lanes
- Robot Bridge HTTP
- Mjlab Velocity Env Config
- YOLO ONNX Detector
- Obstacle Localization Script
- Keyboard Mapping Config
- ONNX Policy Runner (C++)
- G1 Scene & Asset Scripts
- Agent Runtime Session
- RL Base State (C++)
- RL Lab Velocity Env Config
- SONIC Adapters
- Agent Integration Tests
- Event Watcher
- Semantic Navigation Tests
- Mjlab Observations (C++)
- Mjlab Locomotion Config
- Arrival Greeting
- Local Planner & Safety Supervisor
- Project README & Integration Docs
- Semantic Zone Map
- Locomotion Config (v0)
- G1 Keyboard Runtime
- Camera & Keyboard Smoke Tests
- Local Costmap Script
- Manager-Based RL Env (C++)
- MuJoCo Runtime Loop
- Patrol Panel UI
- Local Costmap Tests
- Company Map Builder (Blender)
- Factory Layout v2 Generator (backup)
- Factory Layout v2 Generator
- Isaac Lab Play Script
- Keyboard Controller
- Live YOLO Camera Test
- Bridge Loopback Server
- Factory Layout v2 Reports
- Articulation Data (C++)
- Joint Actions (C++)
- G1 Robot Config
- Local Costmap
- Obstacle Tracker
- G1 Constants (mjlab)
- Blocker Humans & Boxes (MuJoCo)
- Return-Turn Tests
- Autonomy Layer Stack Doc
- In-Place Turning Docs
- RL Lab Robot Config
- SONIC Observation Config
- SONIC Config
- Locomotion Policy Report
- MuJoCo Manual Drive & Reset
- MuJoCo Articulation
- Factory G1 Integration Docs
- Blocker Human Models
- Actuator N7520-14.3
- Actuator N5020-16
- Blocker Placement
- Turning Validation
- Actuator N7520-22.5
- Initial Joint Positions
- Carb Keyboard Input
- Factory Base Generator
- Factory v2 Generator
- RSL-RL PPO Config
- Agent Bridge Docs
- Corridor Grid Footprint
- Policy Observation Groups
- G1 Articulation Docs
- Patrol GUI Docs
- Blocker Humans Spawn
- Office Map v02 Builder
- Environment Report
- Blocker Guidance Path
- Office Costmap Drive
- G1 Scene Capture
- Deploy Actions (mjlab)
- Deploy Commands (mjlab)
- Deploy Observations (mjlab)
- Deploy Actions (v0)
- Deploy Commands (v0)
- Deploy Observations (v0)
- Actuator W4010-25
- Costmap Debug Render
- G1 Scene Capture (backup)
- Keyboard Integration Test
- Chat UI Docs
- Deploy Joints (mjlab)
- Deploy Joints (v0)
- Robot Env Config
- Greeting Helpers
- Blocker Body Tests
- Patrol Obstacle Test
- Factory Scene Export
- Obs Base Ang Vel
- Obs Joint Pos
- Obs Joint Vel
- Obs Last Action
- Obs Projected Gravity
- Obs Base Ang Vel (v0)
- Obs Joint Pos (v0)
- Obs Joint Vel (v0)
- Obs Last Action (v0)
- Obs Projected Gravity (v0)
- Simple Timeline
- Office Map v03
- Office Map v04
- Office Map v05
- Office Map v06
- Office Map v07
- Office Map v08
- Office Map v09
- Office Map v10
- Patrol Test Script
- MuJoCo Sim Entry
- Windows Drive Keys
- Company Map v01
- run_sim.sh
- Manual Brake Note
- Sim YOLO Note

## God Nodes (most connected - your core abstractions)
1. `MultiRouteController` - 76 edges
2. `FactoryG1Runtime` - 71 edges
3. `LaneMap` - 51 edges
4. `pose()` - 51 edges
5. `PatrolController` - 46 edges
6. `OccupancyGrid` - 41 edges
7. `RouteManager` - 39 edges
8. `MujocoRuntime` - 38 edges
9. `SemanticNavigationTests` - 36 edges
10. `NoValidPath` - 34 edges

## Surprising Connections (you probably didn't know these)
- `Carb input subscription with focus gating (order=0)` --references--> `CarbKeyboardInput`  [INFERRED]
  docs/keyboard_report.md → controllers/keyboard_controller.py
- `mujoco_to_isaaclab joint permutation (POLICY_FROM_SDK)` --implements--> `reorder()`  [INFERRED]
  docs/sonic_integration/controller_mapping.md → controllers/sonic_joint_adapter.py
- `Patrol state machine (IDLE→WAITING_START→PLANNING→MOVING_TO_B→…→CYCLE_COMPLETE)` --implements--> `PatrolScheduler`  [INFERRED]
  docs/navigation/patrol_schedule.md → navigation/patrol_scheduler.py
- `Speed profile identity/audit gate (configs/navigation_speed_v2.json)` --implements--> `load_speed_profile()`  [INFERRED]
  docs/navigation/speed_test_report.md → navigation/speed_profile.py
- `Bridge execution model on Isaac/PhysX owning thread` --references--> `EventWatcher`  [INFERRED]
  docs/agent_bridge.md → agent/event_watcher.py

## Import Cycles
- None detected.

## Hyperedges (group relationships)
- **G1 locomotion policy evolution (RL Lab v0 -> RL Mjlab)** — docs_locomotion_report_velocity_v0_checkpoint, docs_locomotion_report_in_place_turn_failure, docs_turning_check_pure_yaw_limitation, docs_keyboard_report_keyboard_test_results, docs_entrance_in_place_turning_unitree_rl_mjlab_policy, docs_entrance_in_place_turning_in_place_turn_results [INFERRED 0.85]
- **Factory asset pipeline (Blender -> USD -> physics layer -> runtime)** — docs_factory_scene_revision_2, docs_blender_isaac_workflow_blender_to_isaac_workflow, docs_factory_physics_factory_physics_usd_layer, docs_factory_g1_integration_integration_lifecycle, docs_factory_v2_integration_report_v2_physics_layer [INFERRED 0.85]
- **Agent command path (Chat UI -> RobotTools -> bridge HTTP API -> sim thread)** — docs_chat_ui_hybrid_ai_control_center, docs_chat_ui_motion_token, docs_agent_bridge_http_api, docs_agent_bridge_command_set, docs_agent_bridge_sim_thread_execution_model [INFERRED 0.85]
- **A/B patrol navigation command pipeline** — navigation_patrol_scheduler_patrolscheduler, navigation_global_planner_globalplanner, navigation_local_planner_localplanner, navigation_command_adapter_commandselector, navigation_safety_supervisor_safetysupervisor, docs_navigation_architecture_patrol_command_pipeline [EXTRACTED 1.00]
- **RGB-D/YOLO costmap dynamic avoidance flow** — docs_perception_dynamic_avoidance_slides_yolo_detector, docs_perception_dynamic_avoidance_slides_local_costmap, docs_perception_dynamic_avoidance_sampled_velocity_avoidance, docs_perception_dynamic_avoidance_snapshot_freshness_gate, navigation_safety_supervisor_safetysupervisor [INFERRED 0.85]
- **SONIC unresolved porting contracts** — docs_sonic_integration_compatibility_report_encoder_decoder_layout, docs_sonic_integration_compatibility_report_actuator_parity_gap, docs_sonic_integration_controller_mapping_mujoco_to_isaaclab_permutation, docs_sonic_integration_controller_mapping_planner_onnx_io, docs_sonic_integration_model_validation_gear_sonic_models [INFERRED 0.85]

## Communities (160 total, 41 thin omitted)

### Community 0 - "Multi-Route Controller Core"
Cohesion: 0.06
Nodes (6): box_distance(), pose(), MultiRouteController, clear(), clear(), room()

### Community 1 - "Free-Trip Planning & Safety"
Cohesion: 0.06
Nodes (21): label_vi(), planner_for(), RelaxedMap, inflate(), path_length(), plan_free_trip(), turning_config(), NoValidPath (+13 more)

### Community 2 - "Controller Selector & Backends"
Cohesion: 0.05
Nodes (22): ControllerBackend, ControllerUnavailable, LocomotionRLBackend, ControllerSelector, validate_selection(), SonicBackend, SonicMotionPlanner, SONIC integration architecture and implemented boundary (+14 more)

### Community 3 - "MuJoCo Control Panel UI"
Cohesion: 0.06
Nodes (7): CameraWindow, launch_panel_thread(), _run(), MujocoControlPanel, _fn(), _fn(), _fn()

### Community 4 - "Isaac Factory Runtime Tests"
Cohesion: 0.07
Nodes (15): FactoryG1Runtime, audit(), build_grid(), main(), main(), main(), main(), main() (+7 more)

### Community 5 - "Free-Space Scan & Planner"
Cohesion: 0.06
Nodes (10): wait_image(), FreeSpace, FreeSpacePlanner, ok(), _hull(), _inside_convex(), LiveLeg, _polygon_masks() (+2 more)

### Community 6 - "Factory Build Scripts"
Cohesion: 0.08
Nodes (3): Keyboard -> velocity command -> ONNX policy -> joint targets -> PhysX, load(), main()

### Community 7 - "G1 Locomotion & Joint Targets"
Cohesion: 0.08
Nodes (16): G1Locomotion, inverse_rotate_wxyz(), as_numpy(), G1JointTargets, G1Locomotion, inverse_rotate_wxyz(), G1MjlabLocomotion, Locomotion runtime audit (98-D observation, 200 Hz PhysX / 50 Hz policy, decimation 4) (+8 more)

### Community 8 - "RL Observation Manager (C++)"
Cohesion: 0.07
Nodes (18): ObservationManager, cfg, env, group_obs_term_cfgs_, use_gym_history, ObservationTermCfg, buff_, clip (+10 more)

### Community 9 - "Lane Map & Occupancy Grid"
Cohesion: 0.10
Nodes (8): GlobalPlanner, LaneMap, OccupancyGrid, UsdTests, config(), PlanningTests, SafetyTests, config()

### Community 10 - "Chat UI Workers"
Cohesion: 0.08
Nodes (6): Cursor, Workers, PollTests, WorkerTests, SonicFactoryTests, SonicFlatTests

### Community 11 - "RGB-D Camera & Stabilizer"
Cohesion: 0.10
Nodes (5): CameraStabilizer, colorize_depth(), matrix(), RgbdCamera, StabilizerTests

### Community 12 - "Patrol Scheduler"
Cohesion: 0.16
Nodes (7): validate_navigation(), PatrolScheduler, validate_schedule(), RouteScheduler, MissionBudgetTests, schedule(), ScheduleTests

### Community 13 - "Route Manager & Free Legs"
Cohesion: 0.11
Nodes (4): FreeSpaceLeg, RouteManager, MultiRouteTests, HumanYieldTests

### Community 14 - "Factory Selector & Launch"
Cohesion: 0.10
Nodes (13): run(), load_factory(), classify(), main(), preflight(), main(), advance(), check() (+5 more)

### Community 15 - "Local Dynamic Avoidance"
Cohesion: 0.09
Nodes (13): Patrol scheduling, Patrol state machine (IDLE→WAITING_START→PLANNING→MOVING_TO_B→…→CYCLE_COMPLETE), Patrol telemetry logs (logs/patrol_runs/<run_id>/telemetry.jsonl), Repeat scheduling and speed fix (2026-11-10), -DynamicAvoidance launch switch (enables RGB-D, YOLO, localization, costmap), Stage 6 local dynamic obstacle avoidance (Factory V2), G1 obstacle detection and avoidance slides (Factory V2), Local costmap with inflation buffer (RGB-D updated) (+5 more)

### Community 17 - "Obstacle Localizer"
Cohesion: 0.11
Nodes (6): ObstacleLocalizer, transform(), camera_pose(), frame(), ObstacleLocalizationTests, render()

### Community 18 - "RL Env Headers (C++)"
Cohesion: 0.10
Nodes (10): observations_map(), ObsMap, MotionLoader, ActionManager, ObservationManager, JointPositionAction, ManagerBasedRLEnv, ObsFunc (+2 more)

### Community 19 - "Office Scene Builder"
Cohesion: 0.13
Nodes (11): _add_blocker_box(), _add_blocker_human(), _armature_and_effort(), build_office_scene(), _euler_to_quat_wxyz(), _OfficeV10Builder, floor_patch(), W() (+3 more)

### Community 20 - "YOLO Perception Worker"
Cohesion: 0.09
Nodes (3): render_topdown(), YoloPerception, YoloWorker

### Community 21 - "Chat UI Window"
Cohesion: 0.14
Nodes (5): ChatUI, redact(), robot_state(), gemini_api_key(), DisplayTests

### Community 22 - "LLM Agent & Providers"
Cohesion: 0.14
Nodes (5): settings(), LLMAgent, Provider, ModelTests, ToolCallTests

### Community 23 - "Robot Tools (Agent)"
Cohesion: 0.10
Nodes (8): elevator_position(), location_ids(), request(), RobotTools, route_ids(), _SystemTLSAdapter, main(), _SystemTLSAdapter

### Community 24 - "RL Action Manager (C++)"
Cohesion: 0.11
Nodes (8): ActionManager, cfg, env, _terms, actions_map(), ActionTerm, cfg, env

### Community 25 - "Sim Sensors (Lidar/Camera)"
Cohesion: 0.11
Nodes (6): MujocoObstacleDetector, PerceptionObstacleDetector, depth_points(), _rays(), SimLidar, SimRgbdCamera

### Community 26 - "Directed Route Graph & Docs"
Cohesion: 0.11
Nodes (9): Multi-route architecture (Factory V2), Route 1 (left/north corridors, center return), Route 2 (left/north corridors, right return), Alternate route mode, Multi-route GUI manual (Factory V2), Multi-Route Patrol test report (0.22 m/s baseline, 2026-11-10), Factory V2 speed test report (2026-11-11), DirectedRouteGraph (+1 more)

### Community 27 - "Keep-Right Corridor Lanes"
Cohesion: 0.12
Nodes (8): CorridorLanes, _heading(), _in_rect(), lanes_for(), path_len(), round_corners(), _wrap(), Right-hand corridor lane rule

### Community 28 - "Robot Bridge HTTP"
Cohesion: 0.12
Nodes (7): RobotBridge, do_GET(), do_POST(), reply(), setup(), QuickActions, HTTPTests

### Community 30 - "YOLO ONNX Detector"
Cohesion: 0.12
Nodes (10): load_config(), verify_model(), annotate(), nms(), preload_cuda_runtime(), resize(), YoloOnnx, config_for() (+2 more)

### Community 31 - "Obstacle Localization Script"
Cohesion: 0.10
Nodes (13): load_config(), robot_pose(), add(), advance(), box_distance(), camera_of(), evaluate(), latest() (+5 more)

### Community 32 - "Keyboard Mapping Config"
Cohesion: 0.07
Nodes (26): acceleration_limit, capture_keys_on_start, deceleration_limit, input_subscription_order, keyboard_mapping, A, D, DOWN (+18 more)

### Community 33 - "ONNX Policy Runner (C++)"
Cohesion: 0.09
Nodes (13): Algorithms, act_mtx_, action, OrtRunner, allocator, env, input_names, input_shapes (+5 more)

### Community 34 - "G1 Scene & Asset Scripts"
Cohesion: 0.13
Nodes (5): main(), sha256(), main(), main(), main()

### Community 35 - "Agent Runtime Session"
Cohesion: 0.15
Nodes (5): timed_before(), AgentSession, prepare(), Locations, normalize()

### Community 36 - "RL Base State (C++)"
Cohesion: 0.09
Nodes (9): State_RLBase, env, policy_thread, policy_thread_running, BaseArticulation, lowstate, REGISTER_OBSERVATION(), State_RLBase::run() (+1 more)

### Community 37 - "RL Lab Velocity Env Config"
Cohesion: 0.10
Nodes (7): ActionsCfg, CommandsCfg, CurriculumCfg, EventCfg, RewardsCfg, RobotSceneCfg, TerminationsCfg

### Community 38 - "SONIC Adapters"
Cohesion: 0.17
Nodes (7): SonicCommandAdapter, reorder(), normalize_wxyz(), state_to_mujoco_qpos(), wxyz_to_xyzw(), xyzw_to_wxyz(), SonicInterfaceTests

### Community 39 - "Agent Integration Tests"
Cohesion: 0.17
Nodes (4): timed_publish(), human_blocks_leg(), vector(), DispatchTests

### Community 42 - "Mjlab Observations (C++)"
Cohesion: 0.10
Nodes (9): clip, history_length, params, scale, gait_phase, period, REGISTER_OBSERVATION(), joint_pos (+1 more)

### Community 43 - "Mjlab Locomotion Config"
Cohesion: 0.09
Nodes (21): backend, checkpoint, checkpoint_sha256, control_hz, decimation, deploy_config, floor_size_m, history_layout (+13 more)

### Community 45 - "Local Planner & Safety Supervisor"
Cohesion: 0.12
Nodes (7): Automatic Patrol Navigation (architecture), SIM GROUND TRUTH obstacle perception, Forward return patrol fix (2026-11-10), LocalPlanner, SceneObstacleDetector, SensorPerception, SafetySupervisor

### Community 46 - "Project README & Integration Docs"
Cohesion: 0.11
Nodes (22): Blender and Isaac Sim workflow doc, Blender edit -> USD export -> physics rebuild -> Isaac workflow, Head preview hides transform gizmos and guides, Factory V2 integration report, V2 acceptance (23 checks PASS, V1 rollback 19 PASS), V2 head camera re-enabled (set_lighting_mode_camera), Robot_Entry_Spawn marker (-8.85,-13.75,0) heading 0, Space = Follow camera lock, X = stop, R = reset (+14 more)

### Community 47 - "Semantic Zone Map"
Cohesion: 0.13
Nodes (4): _in_rect(), _in_zone(), SemanticZoneMap, _shared_edges()

### Community 48 - "Locomotion Config (v0)"
Cohesion: 0.10
Nodes (20): checkpoint, checkpoint_sha256, control_hz, decimation, deploy_config, floor_size_m, history_layout, normalization (+12 more)

### Community 50 - "Camera & Keyboard Smoke Tests"
Cohesion: 0.13
Nodes (9): main(), main(), add(), advance(), fresh(), patch(), project(), sphere_check() (+1 more)

### Community 51 - "Local Costmap Script"
Cohesion: 0.16
Nodes (15): add(), advance(), ahead(), box_distance(), cells_in(), check(), heading(), load_assets() (+7 more)

### Community 52 - "Manager-Based RL Env (C++)"
Cohesion: 0.14
Nodes (11): Articulation, data, ManagerBasedRLEnv, action_manager, alg, cfg, episode_length, global_phase (+3 more)

### Community 53 - "MuJoCo Runtime Loop"
Cohesion: 0.21
Nodes (3): MujocoRuntime, on_key(), MujocoRuntimeTests

### Community 55 - "Local Costmap Tests"
Cohesion: 0.32
Nodes (3): load_config(), LocalCostmapTests, observation()

### Community 56 - "Company Map Builder (Blender)"
Cohesion: 0.23
Nodes (17): box(), camera(), chair(), part(), cyl(), door_y(), glasswall(), move() (+9 more)

### Community 57 - "Factory Layout v2 Generator (backup)"
Cohesion: 0.18
Nodes (15): allowed(), ball(), box(), camera(), distance_segment(), empty(), export(), inside() (+7 more)

### Community 58 - "Factory Layout v2 Generator"
Cohesion: 0.18
Nodes (15): allowed(), ball(), box(), camera(), distance_segment(), empty(), export(), inside() (+7 more)

### Community 60 - "Keyboard Controller"
Cohesion: 0.22
Nodes (3): KeyboardController, hold(), new()

### Community 61 - "Live YOLO Camera Test"
Cohesion: 0.13
Nodes (7): author_camera(), load_config(), add(), advance(), load_props(), observe(), slow()

### Community 63 - "Factory Layout v2 Reports"
Cohesion: 0.15
Nodes (17): Factory layout v2 report (backup before uniform workers), 18 layout acceptance checks, 25 invisible box proxies (no PhysX collider API yet), Corridor widths below 2-2.5 m target, Footprint circle radius 0.67 m (diameter 1.34 m), Initial factory_layout_v2 (20x30 m, 14 machines, 208 objects), Factory layout reference image (Google Docs), Walkable polygon with two holes (machine islands) (+9 more)

### Community 64 - "Articulation Data (C++)"
Cohesion: 0.12
Nodes (12): ArticulationData, default_joint_pos, FORWARD_VEC_B, GRAVITY_VEC_W, joint_damping, joint_ids_map, joint_stiffness, joint_vel (+4 more)

### Community 65 - "Joint Actions (C++)"
Cohesion: 0.16
Nodes (6): JointAction, _clip, _joint_ids, _offset, _scale, JointVelocityAction

### Community 66 - "G1 Robot Config"
Cohesion: 0.12
Nodes (16): asset, expected_dof_count, floor_dynamic_friction, floor_size_m, floor_static_friction, gravity_m_s2, initial_base_orientation_wxyz, initial_sole_clearance_m (+8 more)

### Community 67 - "Local Costmap"
Cohesion: 0.15
Nodes (3): inside(), inside_polygon(), LocalCostmap

### Community 68 - "Obstacle Tracker"
Cohesion: 0.21
Nodes (6): ObstacleTracker, room(), tracker_cfg(), TrackerTests, TrackerVelocityTests, wall()

### Community 69 - "G1 Constants (mjlab)"
Cohesion: 0.14
Nodes (3): get_assets(), get_g1_robot_cfg(), get_spec()

### Community 72 - "Autonomy Layer Stack Doc"
Cohesion: 0.16
Nodes (10): Pre-original-runtime README (office v10 backup), Live costmap and YOLO window, PhysX 360-degree raycast local grid (10 cm, three heights), --sensor-test headless mode, YOLO yolo11n.pt detector with separate Python env, Full autonomy free planning mode (planning_mode=free), Human yield behavior (HUMAN_BLOCKING, PATH_BLOCKED), Obstacle navigation_source: perception vs ground_truth (+2 more)

### Community 73 - "In-Place Turning Docs"
Cohesion: 0.15
Nodes (15): Entrance spawn and in-place turning doc, Door spawn override [0,-4,0] heading 90 deg, EntranceApron 3x2 m static collider, In-place turn results (+155.82 / -128.30 deg in 5 s), Mjlab policy contract (98 obs -> 29 actions, gait phase, history 1), Unitree RL Mjlab velocity policy (commit 1425b15f), G1 keyboard control report, Carb input subscription with focus gating (order=0) (+7 more)

### Community 74 - "RL Lab Robot Config"
Cohesion: 0.16
Nodes (3): UnitreeArticulationCfg, UnitreeUrdfFileCfg, UnitreeUsdFileCfg

### Community 75 - "SONIC Observation Config"
Cohesion: 0.14
Nodes (13): encoder, dimension, encoder_modes, encoder_observations, mode_id, name, required_observations, enabled (+5 more)

### Community 76 - "SONIC Config"
Cohesion: 0.14
Nodes (13): action_dim, control_hz, decoder_input_dim, directory, encoder_input_dim, hf_revision, note, physx_control_enabled (+5 more)

### Community 77 - "Locomotion Policy Report"
Cohesion: 0.17
Nodes (12): unitree_model README, unitree_model repository (Unitree robot 3D models), URDF Direct Import settings (Movable Base, Stiffness, Force, Self-Collision), Unitree RL Lab pinned commit file, Unitree RL Lab commit 4960b84732b0, G1 29-DOF USD asset (HF revision 323e3502), G1 locomotion policy verification report, Locomotion acceptance criteria (+4 more)

### Community 81 - "Factory G1 Integration Docs"
Cohesion: 0.17
Nodes (10): Factory G1 integration and test report, Factory + G1 runtime lifecycle (reference factory_physics.usd at /World/FactoryScene), Mandatory manual keyboard checklist, Self-test A-J (open, spawn, stand, W, S, A/D, release, collision, reset, FPS), Factory physics in Isaac Sim 6.1 doc, Cube drop floor collision test, factory_physics.usd composition layer (192 static colliders), FloorPhysics material (friction 0.8/0.6, restitution 0) (+2 more)

### Community 82 - "Blocker Human Models"
Cohesion: 0.19
Nodes (7): body_parts(), build_person(), look(), _clean(), extent(), _material(), Blocker humans (person on path) testing

### Community 83 - "Actuator N7520-14.3"
Cohesion: 0.17
Nodes (12): actuator_groups, N7520-14.3, .*_hip_.*, waist_yaw_joint, armature, damping, effort_limit_sim, joint_names_expr (+4 more)

### Community 84 - "Actuator N5020-16"
Cohesion: 0.17
Nodes (12): N5020-16, .*_ankle_.*, .*_elbow_.*, .*_shoulder_.*, waist_.*_joint, .*_wrist_roll.*, armature, damping (+4 more)

### Community 85 - "Blocker Placement"
Cohesion: 0.26
Nodes (5): _cumulative(), pick_pose(), point_at(), project(), PlacementTests

### Community 86 - "Turning Validation"
Cohesion: 0.30
Nodes (9): validation(), add(), advance(), motion(), release(), reset(), save(), yaw() (+1 more)

### Community 87 - "Actuator N7520-22.5"
Cohesion: 0.18
Nodes (11): N7520-22.5, .*_hip_roll_.*, .*_knee_.*, armature, damping, effort_limit_sim, joint_names_expr, stiffness (+3 more)

### Community 88 - "Initial Joint Positions"
Cohesion: 0.18
Nodes (11): initial_joint_position_rules_rad, .*_ankle_pitch_joint, .*_elbow_joint, .*_knee_joint, left_hip_pitch_joint, left_shoulder_roll_joint, left_wrist_roll_joint, right_hip_pitch_joint (+3 more)

### Community 90 - "Factory Base Generator"
Cohesion: 0.27
Nodes (4): box(), group(), light(), link()

### Community 91 - "Factory v2 Generator"
Cohesion: 0.24
Nodes (4): beam(), cyl(), worker(), limb()

### Community 94 - "Agent Bridge Docs"
Cohesion: 0.24
Nodes (9): G1 office simulation bridge doc, Agent bridge benchmark (--agent-benchmark), configs/agent_bridge.json limits and event cooldowns, Bridge command set (navigate_to, start_patrol, stop, set_speed, update_room_status, spawn_blocker, clear_blockers), Agent bridge HTTP API (/status, /rooms, /command, /events), Idempotency-Key command retry (2048 keys remembered), Semantic room IDs (Phong_Hop_1..5, Sanh_Chinh, Thang_May), Quick actions (room check, patrol room 1-5, return to elevator, blockers, STOP) (+1 more)

### Community 96 - "Policy Observation Groups"
Cohesion: 0.25
Nodes (3): ObservationsCfg, CriticCfg, PolicyCfg

### Community 97 - "G1 Articulation Docs"
Cohesion: 0.25
Nodes (9): Unitree G1 29-DOF articulation report, 12 added box proxy colliders (45 total), FK-based initial pose (pelvis Z=0.786202 m), Force drives from Unitree RL Lab actuator groups, G1JointTargets.set_joint_targets adapter, Articulation test: robot falls without balance policy, G1 joint indices table, Runtime index <-> SDK index joint mapping (29 joints) (+1 more)

### Community 98 - "Patrol GUI Docs"
Cohesion: 0.22
Nodes (8): G1 PATROL NAVIGATION GUI manual (A/B patrol), Patrol user config save/load (configs/patrol_user.json), RETURN TO A one-way request, RETURN TO ENTRY (completes remaining verified route, no shortcut), Measured braking result (0.460 m/s, 0.115 m post-zero displacement), Navigation test report (2026-11-08), Space camera separation fix (2026-11-10), Key mapping: SPACE = camera Follow only, X = stop/pause, R = reset

### Community 100 - "Office Map v02 Builder"
Cohesion: 0.39
Nodes (4): floor(), W(), X(), Y()

### Community 101 - "Environment Report"
Cohesion: 0.29
Nodes (8): Environment report (Prompt 1), Environment inventory (Win11, RTX 5070 12 GB, Isaac Sim 6.1.0-rc.26, Python 3.12.13), Isaac Lab v3.0.0-EA / Unitree RL Lab compatibility check, Isaac Sim headless smoke test (120 app.update), RTX 5070 12 GB below Isaac Sim 6.1 16 GB minimum, README_factory_current (G1_factory_keyboard snapshot), G1_factory_keyboard snapshot (pre in-place-turn policy), SPACE zeroes target velocity (old binding)

### Community 102 - "Blocker Guidance Path"
Cohesion: 0.39
Nodes (3): guidance_path(), GuidancePathTests, office_nav()

### Community 104 - "G1 Scene Capture"
Cohesion: 0.33
Nodes (3): build_g1_scene(), capture(), capture_wait()

### Community 105 - "Deploy Actions (mjlab)"
Cohesion: 0.29
Nodes (7): actions, JointPositionAction, clip, joint_ids, joint_names, offset, scale

### Community 106 - "Deploy Commands (mjlab)"
Cohesion: 0.29
Nodes (7): ranges, commands, base_velocity, ang_vel_z, heading, lin_vel_x, lin_vel_y

### Community 107 - "Deploy Observations (mjlab)"
Cohesion: 0.29
Nodes (7): observations, velocity_commands, command_name, clip, history_length, params, scale

### Community 108 - "Deploy Actions (v0)"
Cohesion: 0.29
Nodes (7): actions, JointPositionAction, clip, joint_ids, joint_names, offset, scale

### Community 109 - "Deploy Commands (v0)"
Cohesion: 0.29
Nodes (7): ranges, commands, base_velocity, ang_vel_z, heading, lin_vel_x, lin_vel_y

### Community 110 - "Deploy Observations (v0)"
Cohesion: 0.29
Nodes (7): observations, velocity_commands, command_name, clip, history_length, params, scale

### Community 111 - "Actuator W4010-25"
Cohesion: 0.29
Nodes (7): W4010-25, armature, damping, effort_limit_sim, joint_names_expr, stiffness, velocity_limit_sim

### Community 114 - "G1 Scene Capture (backup)"
Cohesion: 0.33
Nodes (3): build_g1_scene(), capture(), capture_wait()

### Community 115 - "Keyboard Integration Test"
Cohesion: 0.62
Nodes (7): integration_tests(), add(), advance(), motion_case(), release(), reset_case(), save()

### Community 116 - "Chat UI Docs"
Cohesion: 0.33
Nodes (6): Agent requirements.txt, requests>=2.32,<3 dependency, Unitree G1 Hybrid AI Control Center (Chat UI) doc, chat_metrics.jsonl per-turn metrics, Hybrid AI Control Center Tk chat UI, Gemini and Ollama (Qwen) OpenAI-compatible providers

### Community 117 - "Deploy Joints (mjlab)"
Cohesion: 0.33
Nodes (5): damping, default_joint_pos, joint_ids_map, step_dt, stiffness

### Community 118 - "Deploy Joints (v0)"
Cohesion: 0.33
Nodes (5): damping, default_joint_pos, joint_ids_map, step_dt, stiffness

### Community 120 - "Greeting Helpers"
Cohesion: 0.33
Nodes (3): mirrored_targets(), _smoothstep(), Meeting-room door arrival greeting (sidestep + bow)

### Community 122 - "Patrol Obstacle Test"
Cohesion: 0.40
Nodes (3): main(), advance(), reset()

### Community 123 - "Factory Scene Export"
Cohesion: 0.50
Nodes (5): Factory export status, USD revision 2 exported; colliders pending, Blender factory scene doc, Factory scene revision 1 layout (10x10 m, machines/tables/shelves), Factory scene revision 2 (263 meshes, workers, roof)

### Community 124 - "Obs Base Ang Vel"
Cohesion: 0.40
Nodes (5): clip, history_length, params, scale, base_ang_vel

### Community 125 - "Obs Joint Pos"
Cohesion: 0.40
Nodes (5): clip, history_length, params, scale, joint_pos_rel

### Community 126 - "Obs Joint Vel"
Cohesion: 0.40
Nodes (5): clip, history_length, params, scale, joint_vel_rel

### Community 127 - "Obs Last Action"
Cohesion: 0.40
Nodes (5): clip, history_length, params, scale, last_action

### Community 128 - "Obs Projected Gravity"
Cohesion: 0.40
Nodes (5): projected_gravity, clip, history_length, params, scale

### Community 129 - "Obs Base Ang Vel (v0)"
Cohesion: 0.40
Nodes (5): clip, history_length, params, scale, base_ang_vel

### Community 130 - "Obs Joint Pos (v0)"
Cohesion: 0.40
Nodes (5): clip, history_length, params, scale, joint_pos_rel

### Community 131 - "Obs Joint Vel (v0)"
Cohesion: 0.40
Nodes (5): clip, history_length, params, scale, joint_vel_rel

### Community 132 - "Obs Last Action (v0)"
Cohesion: 0.40
Nodes (5): clip, history_length, params, scale, last_action

### Community 133 - "Obs Projected Gravity (v0)"
Cohesion: 0.40
Nodes (5): projected_gravity, clip, history_length, params, scale

### Community 135 - "Office Map v03"
Cohesion: 0.80
Nodes (4): floor(), W(), X(), Y()

### Community 136 - "Office Map v04"
Cohesion: 0.80
Nodes (4): floor(), W(), X(), Y()

### Community 137 - "Office Map v05"
Cohesion: 0.80
Nodes (4): floor(), W(), X(), Y()

### Community 138 - "Office Map v06"
Cohesion: 0.80
Nodes (4): floor(), W(), X(), Y()

### Community 139 - "Office Map v07"
Cohesion: 0.80
Nodes (4): floor(), W(), X(), Y()

### Community 140 - "Office Map v08"
Cohesion: 0.80
Nodes (4): floor(), W(), X(), Y()

### Community 141 - "Office Map v09"
Cohesion: 0.80
Nodes (4): floor(), W(), X(), Y()

### Community 142 - "Office Map v10"
Cohesion: 0.80
Nodes (4): floor(), W(), X(), Y()

### Community 143 - "Patrol Test Script"
Cohesion: 0.60
Nodes (5): main(), add(), advance(), reset(), save()

## Knowledge Gaps
- **117 isolated node(s):** `cfg`, `env`, `use_gym_history`, `group_obs_term_cfgs_`, `env` (+112 more)
  These have ≤1 connection - possible missing edges or undocumented components. (Counts symbols only; 1047 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)
- **41 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `MultiRouteController` connect `Multi-Route Controller Core` to `Free-Trip Planning & Safety`, `Isaac Factory Runtime Tests`, `Factory Build Scripts`, `Lane Map & Occupancy Grid`, `Chat UI Workers`, `Patrol Scheduler`, `Route Manager & Free Legs`, `Local Dynamic Avoidance`, `Patrol Controller & Command Adapter`, `Directed Route Graph & Docs`, `Agent Runtime Session`, `Semantic Navigation Tests`, `Local Planner & Safety Supervisor`, `Semantic Zone Map`, `MuJoCo Runtime Loop`, `Return-Turn Tests`, `Autonomy Layer Stack Doc`, `Factory Runtime Camera`, `MuJoCo Manual Drive & Reset`, `Blocker Humans Spawn`?**
  _High betweenness centrality (0.054) - this node is a cross-community bridge._
- **Are the 15 inferred relationships involving `MultiRouteController` (e.g. with `FactoryG1Runtime` and `MujocoRuntime`) actually correct?**
  _`MultiRouteController` has 15 INFERRED edges - model-reasoned connections that need verification._
- **What connects `cfg`, `env`, `use_gym_history` to the rest of the system?**
  _117 weakly-connected nodes found - possible documentation gaps or missing edges._
- **Should `Multi-Route Controller Core` be split into smaller, more focused modules?**
  _Cohesion score 0.05719298245614035 - nodes in this community are weakly interconnected._
- **Why does `gait_phase` connect `Mjlab Observations (C++)` to `Deploy Observations (mjlab)`?**
  _High betweenness centrality (0.045) - this node is a cross-community bridge._
- **Are the 5 inferred relationships involving `FactoryG1Runtime` (e.g. with `AgentSession` and `ControllerSelector`) actually correct?**
  _`FactoryG1Runtime` has 5 INFERRED edges - model-reasoned connections that need verification._
- **Should `Free-Trip Planning & Safety` be split into smaller, more focused modules?**
  _Cohesion score 0.057511737089201875 - nodes in this community are weakly interconnected._