# mecanumbot_leading_behaviour

`py_trees_ros` behaviour-tree package for Mecanumbot leading experiments.

It coordinates Nav2 navigation goals, accessory gestures, and LED service calls to
guide a human subject toward checkpoints. The movement behaviours it is built
out of live in `mecanumbot_movement_behaviours` and the constants loader in
`mecanumbot_bt_config`; what is here is the leading experiment itself.

## Executable nodes

| Executable                | Source file                    | Main behavior                                                                  |
| ------------------------- | ------------------------------ | ------------------------------------------------------------------------------ |
| `control_leading_bt_node` | `tree_nodes/ctrl_tree.py`      | Neutral condition: commutes the route start → end → start, nothing else.      |
| `doglike_leading_bt_node` | `tree_nodes/dog_tree.py`       | Dog-style leading: a look back at every checkpoint, patrol, show at the stop.  |
| `LED_leading_bt_node`     | `tree_nodes/LED_tree.py`       | Commutes between the person and the stop, signalling with LEDs only.           |
| `bottom_up_tree_node`     | `tree_nodes/bottom_up_tree.py` | Baseline sequence combining approach and LED indication.                       |
| `check_route`             | `tools/route_check.py`         | Not a tree: asks Nav2's planner whether the constants file's route can be driven (node `mecanumbot_route_check`; never sends a navigation goal). |

All four trees go through `tree_common.run_tree()`, which calls
`tree_node.setup(node_name="bottom_up_tree_node")`, so under `ros2 run` every tree
registers the same ROS node name regardless of which executable was started. The
launch file's `name=`/`namespace=` remap that to `/mecanumbot/<executable name>`.

## Node interfaces

The ROS interfaces are created inside the BT behaviour classes and used by the
executable tree nodes. Most of them belong to `mecanumbot_movement_behaviours`,
whose README documents them too; they are repeated here because these are the
interfaces a running leading tree has.

### Publishers

| Topic                | Data type                            | Function                                                                                                                    |
| -------------------- | ------------------------------------ | ----------------------------------------------------------------------------------------------------------------------------- |
| `/cmd_vel`           | `geometry_msgs/msg/Twist`            | Every in-place rotation (`TurnToward`, `RelativeTurnPattern`, `GlanceBack`, `ScanSpin`/`FindPeople`/`Spin360`), profiled.   |
| `/cmd_accessory_pos` | `mecanumbot_msgs/msg/AccessMotorCmd` | Neck (camera tilt) and gripper commands: gesture sequences plus the lifted/level head poses.                                |
| `/goal_pose`         | `geometry_msgs/msg/PoseStamped`      | Created by the `Nav2GoalMonitor` every turn holds for `busy()`, but never published on by the leading trees — publishing goal poses stays for the ostensive package's pointing goals. |

### Action clients used

Driving goes through Nav2's actions rather than the `/goal_pose` topic, so a
goal has an identity, a result and a cancel (see *Navigating by action* below).

| Action                    | Type                             | Used by                                                          |
| ------------------------- | -------------------------------- | ------------------------------------------------------------------ |
| `/navigate_to_pose`       | `nav2_msgs/action/NavigateToPose` | `Approach` — one place to drive to.                              |
| `/navigate_through_poses` | `nav2_msgs/action/NavigateThroughPoses` | `FollowRoute` — a leg of route checkpoints in one goal. |

### Subscribers

| Topic                              | Data type                                     | Processing                                                                                                                        |
| ---------------------------------- | --------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------- |
| `/amcl_pose`                       | `geometry_msgs/msg/PoseWithCovarianceStamped` | Tracks robot pose for goal generation and checkpoint selection. Subscribed with `RELIABLE` + `TRANSIENT_LOCAL` QoS to match AMCL. |
| `/mecanumbot/people_fusion`        | `geometry_msgs/msg/PoseArray`                 | Fused people detections — used to find, select and approach the subject and to test target success. The **only** source of the person: `FollowedSubjectTracker`, and the LED panels facing the person read it. The trial start deliberately does not (below). Until 2026-10-21 `/mecanumbot/subject_pose` (DR-SPAAM's nearest detection) was read too, and the LED condition read nothing else — so on the robot, where it was almost never published, `LED_address_person` mostly lit every panel. |
| `/mecanumbot/has_object`           | `std_msgs/msg/Bool`                           | Ball-handover trigger read by `CheckRobotHasBall`.                                                                                |
| `/mecanumbot/cam_people_detections` | `mecanumbot_msgs/msg/CamPersonDetectionArray` | Only until the trial starts: `WaitForTrialStart` starts the trial on a person in it. The camera detector's own output rather than `people_fusion`, which also carries bodies only the LiDAR has seen. |
| `/mecanumbot/scan`                 | `sensor_msgs/msg/LaserScan`                   | Only until the trial starts, and only with `trial_start_lidar: true`: `WaitForTrialStart` compares it with the room's baseline. Sensor-data QoS. |
| `/navigate_to_pose/_action/status` | `action_msgs/msg/GoalStatusArray`             | Only for `Nav2GoalMonitor.busy()` — "is Nav2 driving right now", which is what a turn waits for before it takes `/cmd_vel`.       |
| `/navigate_through_poses/_action/status` | `action_msgs/msg/GoalStatusArray`       | The same question for a waypoint run, so a turn does not take `/cmd_vel` in the middle of one.                                     |

### Services handled

| Service | Type | Behavior                           |
| ------- | ---- | ---------------------------------- |
| None    | -    | Nodes do not provide ROS services. |

### Service clients used

| Service                      | Type                               | Function                                                               |
| ---------------------------- | ---------------------------------- | ---------------------------------------------------------------------- |
| `/mecanumbot/set_led_status` | `mecanumbot_msgs/srv/SetLedStatus` | Sends LED patterns during init, attention cues, and target indication. |

## Behaviour library

The reusable half of what used to live here has moved out, so this package is
the leading *experiment* and nothing else:

| Package | Holds |
| --- | --- |
| `mecanumbot_movement_behaviours` | `Approach`, `FollowRoute`, every turn and scan, the patrol, the Nav2 navigators, the trackers, the geometry and the pacing rules. Its README documents them, including the ROS interfaces listed above. |
| `mecanumbot_bt_config` | Reading a constants YAML onto the blackboard, and spinning a tree on it. |

What is left in `behaviours/` is this experiment:

| Module | Contents |
| --- | --- |
| `keys.py` | `LEADING_KEYS` — that these files call the route `Dog_checkpoints`. |
| `defaults.py` | The four tunables that are about this experiment rather than about moving, the merged `Tunables`, and `REQUIRED`: what a constants file may not leave out. |
| `route_behaviours.py` | The movement behaviours bound to `LEADING_KEYS`, plus the ones that need no binding re-exported. **The trees import their movement from here.** |
| `blackboard_managers.py` | `ConstantParamsToBlackboard`, `ConfiguredTimer`, `DistanceToBlackboard`. |
| `dog_behaviours.py` | The gesture sequence player and the following/check-in/resume decisions. |
| `LED_behaviours.py` | The LED pattern sequence player. |

| Behaviour | Role |
| --- | --- |
| `DogBehaviourSequence` | Plays one timed accessory-gesture sequence from the blackboard. |
| `DogCheckFollowing` | Verifies the subject is within `Dog_following_max_threshold` — asked both after a check-in glance and after a recovery patrol, to decide whether the robot has to go back to them at all. |
| `DogCheckInDue` | SUCCESS when a look back is due — the pacing measured against `pacing.check_in_due()`. Not used by any tree since 2026-12-02: the dog tree looks back at every checkpoint. |
| `DogWaitForCatchUp` | Stands still, head up, while a trailing human catches up; FAILURE after `check_in_catch_up_timeout` sends the robot back to fetch them. Not used by any tree since 2026-12-02. |
| `DogResumeLeading` | After the opening seek and after every search: leads on to the first checkpoint ahead of the robot, or one further when the human is already ahead of it. |
| `LEDBehaviourSequence` | Plays one timed LED pattern sequence from the blackboard. |
| `LEDLeadSignal` | Keeps the lights flowing and filling for as long as a drive lasts; never finishes by itself. |

`LEDBehaviourSequence(name, mode)` and `DogBehaviourSequence(name, mode)` step
through a sequence taken from the blackboard. Supported modes:

| Mode | Blackboard keys used |
| --- | --- |
| `catch_attention` | `LED_catch_attention_seq` / `_times`, `Dog_catch_attention_seq` / `_times` |
| `indicate_target` | `LED_indicate_target_seq` / `_times`, `Dog_indicate_target_seq` / `_times` |
| `indicate_close_target` | `LED_indicate_close_target_seq` / `_times` (LED only) |
| `recognition` | `LED_recognition_seq` / `_times` (LED only): one yellow blink on seeing the person on the way back |
| `thank` | `LED_thank_seq` / `_times`, `Dog_thank_seq` / `_times` |

### `behaviours/blackboard_managers.py`

| Behaviour | Role |
| --- | --- |
| `ConstantParamsToBlackboard` | Loads the YAML constants, reads the checkpoint list as a route, and applies the start LED setting. |
| `ConfiguredTimer` | A `py_trees` timer whose duration is a blackboard key, looked up when the timer starts rather than when the tree is built. |
| `DistanceToBlackboard` | Computes robot-subject, robot-target and subject-target distances plus their threshold flags. |
| `SetRouteCheckpoint` | Points `Dog_current_checkpoint` at one checkpoint; the control tree's commute restarts from 0 with it. |

The loading itself is `mecanumbot_bt_config`'s `ParamsToBlackboard`, which knows
no key names at all — it writes whatever the file declares. What this subclass
adds is the three things a constants file cannot say about itself:

* **what is required.** `defaults.REQUIRED` plus the signalling scripts of the
  condition being run: each tree passes `scripts=` naming the sequences it
  actually plays, so the control condition's file needs no LED sequences while
  the LED condition's would fail without them;
* **what the checkpoint list means.** The first entry becomes `start_position`,
  the last becomes `target_position`, and the rest — the first included — is the
  route in `Dog_checkpoints`, copied to `patrol_checkpoints` for the search,
  with the file's `patrol_detours` put in between (`behaviours/patrol.py`);
* **what is state rather than configuration.** Seeded on every entry (the route
  keys `Dog_current_checkpoint` / `Dog_max_checkpoint` / `patrol_checkpoints`
  when the file is loaded in `setup()`), so nothing has to guess whether a key
  exists yet:

| Key | Meaning |
| --- | --- |
| `Dog_current_checkpoint` / `Dog_max_checkpoint` | Progress along the route the robot leads. |
| `patrol_checkpoints` / `patrol_current_checkpoint` | Separate index used while searching for a lost human. |
| `patrol_direction` | `+1` search forwards along the route, `-1` backwards (set by `WaitForPerson`; seeded `-1`). |
| `patrol_initialized` | `False` makes the next patrol snap to the nearest checkpoint. |
| `search_spin_sign` | Handedness of the last turn made to look at a human; route turns unwind it. |
| `check_in_checkpoints_since` / `check_in_last_time` | Look-back pacing: checkpoints driven and the time since the last check-in (`0.0` = clock not started yet). |
| `last_distance` | Most recent robot-human distance from `DogCheckFollowing`. |

## Launch files

### `launch/launch_wifi_condition_sequence.launch.py`

Functions:

1. Detects active Wi-Fi SSID (`nmcli`, fallback `iwgetid`).
2. Chooses default constants YAML based on SSID (`MecanumNet` → `behaviour_setting_constants.yaml`, `MecanumetoNet` → `Eto_behaviour_setting_constants.yaml`, anything else → `behaviour_setting_constants.yaml`).
3. Declares launch args: `params`, `yaml_path` (both default to that SSID-chosen file), `namespace` (default `mecanumbot`), `condition` (default `Doglike`), `use_perception` (default `true`), `camera_source` (default `direct`: the detector opens the webcam itself, no ROS image topic in the frame path; `topic` reads `/camera/image_raw/compressed`, which is not started), `debug_image` (default `true`: the pose detector's annotated frame on `/mecanumbot/cam_people_detections/debug_image/compressed`), `camera_width` / `camera_height` (default `1280` / `720`), `yolo_imgsz` (default `1280`), `yolo_model` (default `yolo26m-pose`).
4. Exports `YAML_PATH` and `BEHAVIOUR_YAML_PATH` env vars for BT scripts.
5. Includes `mecanumbot_sensorprocess_smart/launch/perception.launch.py` with `detector:=pose` and the camera/model/debug arguments above, unless `use_perception:=false`.
6. Starts exactly one node by `condition`: `Doglike` -> `doglike_leading_bt_node`, `Control` -> `control_leading_bt_node`, `LED` -> `LED_leading_bt_node`.

Each tree resolves its YAML in this order: `--yaml_path` argument, then `YAML_PATH`,
then `BEHAVIOUR_YAML_PATH`, then a packaged fallback. `bottom_up_tree_node` is not
started by the launch file — run it with `ros2 run`.

## Folder structure

| Path                                       | Role                                                                                                                    |
| ------------------------------------------ | ----------------------------------------------------------------------------------------------------------------------- |
| `mecanumbot_leading_behaviour/tree_nodes/` | Top-level BT compositions and executable entry points.                                                                  |
| `mecanumbot_leading_behaviour/behaviours/` | This experiment's leaf behaviours (LED, dog gestures, its constants loader) and its bindings of the shared movement library. |
| `mecanumbot_leading_behaviour/tree_nodes/tree_common.py` | The package and node names, and the shared recovery branch, on top of `mecanumbot_bt_config.tree_runner`. |
| `mecanumbot_leading_behaviour/tools/route_check.py` | `check_route`: plans every hop of the configured route against the live costmap, without running a tree. |
| `launch/`                                  | Runtime launcher with condition-based node selection.                                                                   |
| `config/`                                  | Behaviour constants and sequences in YAML (`behaviour_setting_constants.yaml`, `Eto_behaviour_setting_constants.yaml`). |
| `resource/`                                | ROS package resource marker.                                                                                            |
| `test/`                                    | The package lint tests. |

## Tests

`test_led_signals.py` covers what the LED condition's lights show, and
`test_trial_start.py` when a trial starts: an unchanged, noisy room with dropped beams
and a shifting scan geometry never starts it, somebody walking in does; a single camera
frame with a person does not, a person held in view does; and the waiting head frames a
standing person. Both are pure
Python (`PYTHONPATH=. python3 -m pytest test/`). `test_pacing.py` moved to
`mecanumbot_movement_behaviours` with the rules it covers.

```bash
colcon test --packages-select mecanumbot_leading_behaviour   # lint only
```

## BT logic

### Common pattern

1. Load YAML constants into blackboard (`ConstantParamsToBlackboard`) — always the
   first leaf, because every other behaviour reads its constants during `setup()`.
1. **Hold still until somebody comes in** (`WaitForTrialStart`, `behaviours/start_gate.py`),
   in all four trees. It succeeds once the camera detector (`cam_people_detections`) has
   had a person in every frame for `trial_start_camera_hold` s, a gap of more than
   `trial_start_camera_gap` s starting the count again (`trial_start_camera`). Until
   2026-10-28 it read `people_fusion`, which also holds bodies the LiDAR alone has
   followed, and the LiDAR start below was on as well; between them trials started in
   the ethology lab with nobody in the room. While it waits it holds the head where a
   standing person `trial_start_look_distance` m off is centred in the frame — the tilt
   the body gaze would choose for them, within `body_gaze_min_pos`..`body_gaze_max_pos`
   (n_pos ≈ 5.5 at 3 m) — and leaves it there for the tree's first head command
   (`trial_start_head: false` leaves the head alone). It is not a named pose, so the
   body gaze does not move it during the wait. The control and bottom-up trees never
   command the head, so for them that waiting pose is the head for the whole trial.

   Off by default (`trial_start_lidar`), the LiDAR can start it too, when it sees
   **something new standing in the room**: the nearest return in each
   direction over the first `trial_start_baseline_scans` scans is the room; a return
   `trial_start_min_change` nearer than every room return within
   `trial_start_angle_tolerance_deg` (and within `trial_start_max_range`) is new;
   `trial_start_min_beams` neighbouring new returns are an object; and an object that holds
   its bearing within `trial_start_persist_gate_deg` for `trial_start_persist_scans` scans
   running is somebody walking in. Only things appearing in front of the room count — not
   the room receding, not a lost return. The first version compared 2° bins in both
   directions and started every trial at once in a still room: the LD08's ~203 beams a turn
   are 1.8° apart and shift every revolution, so bins emptied and filled, and every depth
   edge flipped between its near and far surface. Replayed on 373 still scans of the room
   (2026-10-21) this version never saw more than one new beam; a person 1.5–2.5 m out in
   open space is found in 5 scans. Latched, so a root that fails and restarts does not wait
   again. `trial_start_enabled: false` (or both `trial_start_camera` and
   `trial_start_lidar` false) starts at once, as before. The logic is `behaviours/trial_start.py`.
2. Build a sequence/selector/retry structure from movement and signalling behaviours.
3. `tree_common.run_tree()` sets the tree up, ticks it every `tick_period_ms`
   (100 ms by default) and keeps the node alive with `rclpy.spin`.

### Lost-subject recovery

`tree_common.create_recover_lost_sequence()` builds it. Since 2026-12-02 only the LED tree uses it (and only after driving back to the start finds nobody); the dog tree has its own checkpoint patrol, described under `dog_tree.py` below, and the control tree none. It is a parallel
with `SuccessOnOne` policy running `WaitForPerson` against an endless patrol loop of
`Spin360` → `ManageSearchCheckpoint` → `Approach(target_type="patrol")` (since
2026-11-27 with the two guards described below). The robot
therefore scans a full circle, walks to the next checkpoint, scans again, and so on
along the route, reversing at either end. As soon as a person is seen the patrol is
cancelled, and `WaitForPerson` sets `patrol_direction` from which side of the route
the person appeared on.

Which way a patrol *sets off* is decided when it starts: `ManageSearchCheckpoint`
snaps to the checkpoint nearest the robot and points the search at where the human
was last seen — back down the route if they were behind the robot, on up it if they
were ahead. The direction `WaitForPerson` recorded is only the fallback for a human
who was never placed. Until 2026-09-24 that recorded direction was all there was, so
the patrol after losing the human searched the way the *previous find* had pointed:
in that day's run the tree opened by finding the human ahead, lost them behind it,
and patrolled forwards, away from them.

**Detours.** The patrol only looks from places on the route, and somebody behind a
screen off it is hidden from every one of them. `patrol_detours` adds places the
patrol searches from that the robot never leads through:

```yaml
patrol_detours:
  - "{'after': 8, 'x': 0.10, 'y': 2.20}"   # behind the west screens, Etho_test
```

`after` is the route checkpoint it follows; `x`/`y` are lower case so the loader
does not read the entry as a checkpoint. The Etho_test file has the one above
since 2026-11-26, in the pocket south-east of the west screens that the whole
8 → 9 leg and waypoint 9 cannot see into. Which way the patrol sets off is still
judged along the route.

**The last sighting first, and no turn twice on one spot** (2026-11-27). The loop
is now `ScanUnlessJustDone` → `ManageSearchCheckpoint` → `GoToSearchPlace`:

* The patrol's first stop is **where the human was last seen**, when that is at
  least `search_last_seen_min_distance` (1.0 m) from the robot. `ManageSearchCheckpoint`
  writes it to `patrol_last_seen` and `Approach(target_type="last_sighting")` drives
  there, stopping `route_stop_distance` short: it is a place, not a person, and the
  human's `robot_closeness_threshold`, measured along the straight line from the
  robot, would leave the goal on the near side of the screen they were behind. If
  nav2 cannot get there the patrol goes on to the checkpoints. After it, the patrol
  snaps to the nearest checkpoint and carries on in the direction already chosen.
* **Every stop gets a full scan.** A guard that skipped the scan within 0.6 m and
  60 s of the last full turn (`LookedRoundHere`) was added and removed on
  2026-11-27.

Why: in the run of 2026-11-27 08:33 the human stood behind the blue screen at the
start the whole time, south of it, while checkpoints 0 and 1 are north of it. The
robot lost them at checkpoint 2 and turned three full circles there: the look back,
the patrol's opening scan, and a second scan after a 1 cm "drive" to the checkpoint
it already stood on. Then it patrolled 1 → 0 → 1 → 2 → 3 looking at the screen from
the wrong side. These changes are shared by all four leading conditions.

The cancellation is immediate and mid-movement: `WaitForPerson` succeeding makes the
parallel succeed, which invalidates the running search branch, so whichever leaf was
running is stopped on the same tick — a `Spin360` a third of the way round is not
played out to the full revolution (`InPlaceTurn.terminate()` stops the turner and
zeroes `/cmd_vel`), and a drive to the next search checkpoint is not driven to the
end (`Approach.terminate()` cancels the nav2 goal). `Spin360` itself is configured
`stop_on_person=False` precisely because it is not the branch that watches for
people; `WaitForPerson` is, and it sees the same `people_fusion` detections.

Because `WaitForPerson` succeeds on the very first tick when somebody is already
visible, the same branch covers both cases: a human who merely lagged behind is
fetched immediately, and only a real disappearance turns into a patrol.

Which checkpoint the robot resumes from is a separate decision, made by
`DogResumeLeading` and based on `geometry.route_progress()` — the human's position
projected onto the checkpoint polyline as a float index, so `1.4` means "four tenths
of the way from checkpoint 1 to checkpoint 2". The robot leads on to the first
checkpoint ahead of its own progress, or one checkpoint further when the human is
already ahead of it (by more than `resume_passed_margin`, 0.15 of a stretch) --
`geometry.resume_checkpoint_index()`. It never leads back to a checkpoint the pair has
passed: until 2026-09-30 it took the checkpoint *nearest* the robot, which walked a
pair standing just past one back to it, and it did not run after the opening seek at
all, so a human found part-way along the first stretch was walked back to the start.
The same helper backs `path_progress_sign()`, which decides the patrol direction.

### The three conditions (2026-12-02)

Rewritten on 2026-12-02 to Csenge's specification, because the dog tree's head
movements looked wrong and the three conditions had drifted into variants of one
loop. All three start the same way: `WaitForTrialStart`, i.e. when the person first
appears on the camera. Each tree's module docstring has the full logic, and what it
replaced.

| | Doglike | LED | Control (neutral) |
| --- | --- | --- | --- |
| start | walk up to the person, alert (turn to them, wiggle, `catch_attention` gesture) | walk up to the person, `catch_attention` on the LEDs, no turn or wiggle | nothing |
| leading | one checkpoint at a time | the whole route to its last checkpoint, progress pattern on | the route to its last checkpoint and back, forever |
| checking on the person | a look back at every checkpoint | none until the stop | none |
| person lost | patrol, checkpoint by checkpoint | drive back towards the start, then the shared patrol | — |
| at the stop | near: target, show, person, alert, repeat; else find and fetch | near: turn to them, `LEDTargetDirection`, turn to target, `indicate_target`, repeat; else `indicate_target` in place and go back | — |
| ball | grip it and hold it; turn to them (look back, then patrol, if unseen), approach if far, face them, nod `thank` at them; keep trying until it has | turn to them, `thank` on the panels facing them | ignored |
| head | gaze during look backs and the ball reaction | fixed | fixed |
| grabbers | neutral (open) until the ball, then closed and held | closed from loading to the end | neutral |

### `dog_tree.py` logic

1. Load constants (starting the body gaze, and `gaze_only_in_look_backs`), wait for the trial start.
2. **Opening**: walk up to the person (stepped, to `robot_closeness_threshold`) and
   alert them; if they are lost on the way, look back; if that finds nobody, patrol.
   `DogResumeLeading` then picks the first checkpoint ahead of the pair.
3. **The loop**, with the ball first (a selector without memory: the moment
   `has_object` is true, whatever runs is stopped):
   - **ball**: close the grabbers on it (`HoldGrabbers`, `ball_grip_left` /
     `ball_grip_right`) and keep them closed for the rest of the run -- every
     later gesture and head move included (`AccessoryCommander.hold_grip`);
     turn to the person, or a look back if nobody is in view, or the patrol if that
     finds nobody; walk up to them if they are not near; face them; let the body
     gaze frame their head (`DogAimHead`, `thank_gaze_settle`); then `thank`,
     its nod played about that tilt (`neck_from_head`). The head is the gaze's
     (`HEAD_GAZE`) throughout. A failed step starts the search over
     (`FailureIsRunning`), so the robot never goes back to leading with the ball;
     taking the ball out of the grabbers ends the reaction;
   - **at the stop** (`CheckRobotAtLastCheckpoint`): person near
     (`CheckSubjectNearRobot`, `Dog_following_max_threshold`) → turn to the target,
     `indicate_target`, `show_turn_delay`, turn to the person, alert; else look back
     and reach and alert them; else patrol. Each pass of the loop plays it again;
   - **otherwise a leg**: turn to the next checkpoint if the route bends
     (`route_turn_min`), drive to it (`FollowRoute`, one checkpoint since
     `check_in_every_checkpoints: 1`, never cut short for a trailing person), and look
     back there. Found and near → next leg. Found and far → reach, alert,
     `DogResumeLeading`. Not found → patrol, reach, alert, `DogResumeLeading`.

**The look back** is `GlanceBack(head="gaze", look_down=False)`: a slow full turn
(`glance_spin_speed`), set off towards where the person was last seen, stopped by the
first person seen during it, and finished facing them.

**The patrol** (`create_patrol`): `ManageSearchCheckpoint(visit_last_seen=False,
step_first=True)` picks the checkpoint one step from the one the robot stands on,
in the direction the person was last seen along the route; the robot drives there
and looks back with the same turn; it keeps stepping that way and turns round at
either end of the route. `WaitForPerson(look_down=False)` runs beside it, so a
person seen mid-turn or mid-drive stops it at once. A drive nav2 cannot make, or a
look back that finds nobody, moves on to the next checkpoint instead of ending
the search.

#### Where the head looks

Only during a look back (the check at a checkpoint, the patrol's turns, the
opening and stop look backs, the ball look back) does the head move with the LiDAR:
`BodyGaze.steer_only(HEAD_GAZE)` keeps the gaze off every other movement, which
holds `neck_seek_pos` / `neck_level_pos` (equal in both files) or plays a gesture
script. The gaze frames **the head of an adult 1.5–2.0 m tall** — the `standing`
band of `body_profiles` is `1.25–2.0 m` in both files — at the range the LiDAR gives:
the tracked person, else a person-sized LiDAR candidate in view, else the LiDAR
inside a camera detection's wedge, else, for **occlusions**, a head
`body_gaze_occluder_behind` (0.5 m) beyond the nearest return across the camera's
view, i.e. over the top of a screen (`mecanumbot_movement_behaviours/README.md`).
It never nods onto low faces. Before 2026-12-02 the gaze steered the head whenever
it was lifted (every approach, turn and wait) and framed the whole body, and the
look-down nodded it onto faces at the bottom of the frame.

The `seats` mechanism still works, but the band it frames on a seat is the seat's
own profile (chair, bean bag), not a head band; neither file lists any seats now.

### `LED_tree.py` logic

1. Load constants (no body gaze), close the grabbers for the whole run
   (`HoldGrabbers`), wait for the trial start, walk up to the person
   (stepped) and play `catch_attention` — no turn to them, no wiggle. If they cannot
   be reached, the shared patrol first.
2. **Lead**: legs of `FollowRoute(paced=False)` (up to `route_lookahead` checkpoints,
   never cut short) to the last route checkpoint, with `LEDLeadSignal` beside each.
3. **At the stop**, the person is checked first (`CheckSubjectNearRobot`):
   near → turn to them, `LEDTargetDirection`, turn back to the target,
   `indicate_target`, and again each pass; lost or far → `indicate_target` without
   moving, then **go back**: `ReturnAlongRoute` towards checkpoint 0, lights dark,
   beside `WaitForPerson`. The moment somebody is seen: `recognition` (one yellow
   blink), walk up to them, `catch_attention`, `DogResumeLeading`, and lead to the
   stop again. Back at the start with nobody seen: the shared patrol
   (`tree_common.create_recover_lost_sequence`).
4. **The ball**, whenever `has_object`: turn to the person (spin to find them if
   nobody has been seen), `thank` on the panels facing them.

### `ctrl_tree.py` logic

Load constants (no signalling scripts required), wait for the trial start, then
forever: route index to 0, legs of `FollowRoute(paced=False)` until the robot stands
at the last checkpoint, `ReturnAlongRoute` to the start. No person handling, no
LEDs, no ball reaction, no head movement.

`route_condition.py`, which built the LED and Control trees from one function
(2026-11-27 to 2026-12-02), was removed.

### What the LED condition's lights show, and why

Until 2026-10-04 this condition blinked white, drove to the target with the LEDs dark,
and blinked white again — every panel always the same. Against a dog-inspired condition
that signals all the way, that was a comparison the lights could only lose. The
condition now carries the elements the light-signalling literature supports, none of
them borrowed from the dog condition (the robot still never looks back, alternates or
checks whether it is followed):

| Element | What the robot does | Where it is set |
| --- | --- | --- |
| Continuous signal | The lights run for the whole drive. | `LEDLeadSignal` |
| Direction | The light flows ahead — from the rear tip round both sides to the front, which the diagonal strips allow — and towards the destination's side once that is more than `LED_lead_straight_band_deg` off the heading. | `LED_lead_straight` / `_left` / `_right`, `LED_lead_direction` |
| Progress | Each panel fills with `LED_lead_progress_color`, one LED per eighth of the route, measured along the checkpoints from the first to where the robot parks at the last. The fill never goes back, and carries over from one leg to the next: until 2026-12-02 each leg re-measured the straight-line distance from its own start, so the bar emptied at every checkpoint. After the robot goes back for the person, the bar picks up from wherever they resume on the route. | `led_signals.route_fill`, drawn by the Nano firmware |
| Conventional colour | Green for progress and arrival, yellow for attention. | the `*_seq` scripts |
| Addressee | The thank-you lights only the half of the robot facing the person. Asking for attention uses all four panels (it was addressed too until 2026-10-05, when two yellow panels turned out to be indistinguishable from the direction signal). | `LEDBehaviourSequence(addressed=True)`, `LED_address_person` |

`LED_lead_direction: none` keeps the light flowing ahead throughout. The direction is
the bearing of the drive's destination, not of the path nav2 plans, so round an
obstacle the two can differ.

**None of this has been tested on a leading task**: the literature it rests on is
hallway passing, state display and automotive crossing, and the same literature says a
novel light code is read at chance until it has been seen once. Whether participants
read the fill as progress is a pilot question. The three decisions are pure functions
in `behaviours/led_signals.py`, tested in `test/test_led_signals.py`
(`PYTHONPATH=.:$PYTHONPATH python3 -m pytest test/test_led_signals.py`, no ROS).

### `bottom_up_tree.py` logic

1. Load constants and wait delay.
2. Approach subject.
3. Approach target.
4. Indicate target with LED.
5. `ShowUntilSubjectClose` selector: SUCCESS at once when the subject is near the
   target, otherwise the first show step that succeeds ends it — normally
   `TurnTowardSubject`, so the catch-attention, turn-to-target and near-target LED
   steps only run if the turns before them fail. The root then succeeds and is
   ticked again from the top.

## Configuration model

Both `config/*.yaml` files use the same schema. They are nested under
`bottom_up_tree_node: ros__parameters:`, though nothing depends on that name any
more — `mecanumbot_bt_config` reads the root key off the file. Sequence entries
are strings holding Python dict literals, decoded into messages by the keys
inside them.

There are two kinds of key, and they behave differently when one is missing.

### Experiment parameters — required

| Group               | Keys                                                                                                                                                            |
| ------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Timing              | `init_delay`, `visibility_time_threshold`                                                                                                                       |
| Distance thresholds | `robot_closeness_threshold`, `target_reached_threshold`, `robot_approach_distance`                                                                              |
| Dog condition       | `Dog_following_max_threshold`, `Dog_max_wander_allowed`, `Dog_checkpoints`                                                                                      |
| LED scripts         | `LED_start_setting`, `LED_catch_attention_seq`/`_times`, `LED_indicate_target_seq`/`_times`, `LED_indicate_close_target_seq`/`_times`, `LED_thank_seq`/`_times`, `LED_recognition_seq`/`_times` (2026-12-02) |
| LED lead signal (LED tree only) | `LED_lead_straight`, `LED_lead_left`, `LED_lead_right` — one `{fl,fr,bl,br}` setting each |
| Gesture scripts     | `Dog_catch_attention_seq`/`_times`, `Dog_indicate_target_seq`/`_times`, `Dog_thank_seq`/`_times`                                                                |

Each `*_seq` list pairs with a `*_times` list of equal length giving the duration of
each step in seconds. LED entries are `{fl,fr,bl,br}` dicts of `color`/`mode` values;
gesture entries are `{n_pos, gl_pos, gr_pos}` dicts; checkpoints are `{X, Y, Z}` dicts.

These describe the run, so a file that omits one fails to load rather than
having a distance invented for it — they are `defaults.REQUIRED` plus the
signalling scripts of the condition being run, plus `LED_start_setting`, which
every tree requires. Which scripts those are is the tree's `scripts=` argument, so
the control condition needs none of the `*_seq`/`*_times` pairs.

### Tunables — optional, defaulted in Python

Everything the behaviour library used to carry as a constructor default or a
module constant. Declaring one in the YAML changes it everywhere; omitting it
keeps the packaged default, which is what lets a constants file written before a
key existed still load. The shipped files declare all of them, so a run is
described by one file.

The defaults live with the behaviours that read them —
`mecanumbot_movement_behaviours.defaults.MOVEMENT_DEFAULTS` for the movement
ones, `behaviours/defaults.py` for the eight that are about this experiment, and
`mecanumbot_bt_config.tree_runner.RUNTIME_DEFAULTS` for the two the tree runner
settles before the first tick.

| Group             | Keys                                                                                                              | Read by                                          |
| ----------------- | ------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------- |
| Tree runtime      | `tick_period_ms`, `setup_timeout`                                                                                 | `bt_config.tree_runner.run_tree`                 |
| Seeing people     | `sight_timeout`                                                                                                   | every behaviour that watches `people_fusion`     |
| Rotation profile  | `turn_max_speed`, `turn_accel`, `turn_decel_gain`, `turn_min_speed`, `turn_tolerance_deg`, `facing_epsilon_deg`   | `SmoothTurner`, `signed_rotation`                |
| Turning           | `turn_timeout`, `turn_nav2_wait`, `turn_target_timeout`, `turn_corrections`, `attention_turn_step_deg`            | `InPlaceTurn`, `TurnToward`, `RelativeTurnPattern` |
| Scanning          | `scan_spin_speed`, `scan_timeout`; `full_scan_spin_speed`, `full_scan_timeout`, `full_scan_revolutions`           | `FindPeople`; `Spin360`                          |
| Looking back      | `glance_spin_speed`, `glance_timeout`, `glance_revolutions`                                                      | `GlanceBack`                                     |
| Check-in pacing   | `check_in_every_checkpoints`, `check_in_interval`, `check_in_grace`, `check_in_catch_up_timeout`                 | `DogCheckInDue`, `FollowRoute`, `DogWaitForCatchUp` |
| Approaching       | `approach_target_timeout`, `approach_goal_timeout`, `route_step_distance`, `route_stop_distance`, `nav_goal_retries`, `approach_arrive_margin`, `approach_max_steps` | `Approach`                                  |
| Leading a leg     | `route_lookahead`, `checkpoint_reached_distance`, `route_turn_min_deg`                                           | `FollowRoute`, the dog tree's checkpoint turn    |
| Getting them back | `resume_passed_margin`, `recover_retries`                                                                         | `DogResumeLeading`, the dog tree's `Retry`       |
| Pacing            | `thank_delay`, `show_turn_delay`                                                                                  | the dog tree's `ConfiguredTimer`s                |
| Grabbers, ball    | `ball_grip_left`, `ball_grip_right`, `thank_gaze_settle`                                                          | `HoldGrabbers`, `DogAimHead`                     |
| Accessory poses   | `neck_seek_pos`, `neck_level_pos`, `gripper_left_neutral`, `gripper_right_neutral`                                | `AccessoryCommander`                             |
| Looking down      | `look_down_step`, `look_down_hold`, `look_down_cooldown`, `look_down_cue_age`                                    | `HeadLookDown` in `WaitForPerson`, `GlanceBack`  |
| Body gaze (dog)   | `body_gaze_enabled`, `body_gaze_*`, `body_profiles`, `seats`                                                     | `BodyGaze`, started by the dog tree's loader     |

Angles are declared in **degrees** with a `_deg` suffix and reach the blackboard
in **radians** under the name without it — the convention
`mecanumbot_ostensive_behaviour` established. Nothing converts an angle twice.

How a tunable reaches the code:

* behaviours register the keys in `__init__` and read them in `setup()`, through
  their package's `constant()` / `resolve()`. `setup()` runs depth-first in tree
  order and `ConstantParamsToBlackboard` is the first leaf, so the values are on
  the blackboard before anything else asks for them;
* a constructor argument left at `None` means "take the configured value", and
  passing a number still wins — the YAML is the default for every turn in the
  tree, not a ceiling on what one turn may be;
* the handful settled while the tree is still being *built* — `tick_period_ms`,
  `setup_timeout`, `recover_retries` — come from the file through
  `tree_common.build_params()` / `defaults.file_constant()`, because no
  blackboard exists yet. Timer durations avoid this with `ConfiguredTimer`,
  which looks its duration up when it starts.

Angles are the loader's business, not this package's: any key whose name ends in
`_deg` reaches the blackboard in radians under the name without it, so no list
of which keys are angles exists anywhere.

`mecanumbot_ostensive_behaviour` borrows the same scanning and turning behaviours
and declares the subset of the movement keys it uses in its own constants file,
under the same names.

## Run examples

```bash
ros2 launch mecanumbot_leading_behaviour launch_wifi_condition_sequence.launch.py condition:=Doglike
ros2 launch mecanumbot_leading_behaviour launch_wifi_condition_sequence.launch.py condition:=Control
ros2 launch mecanumbot_leading_behaviour launch_wifi_condition_sequence.launch.py condition:=LED
ros2 run mecanumbot_leading_behaviour bottom_up_tree_node
```

Override the parameter file explicitly:

```bash
ros2 launch mecanumbot_leading_behaviour launch_wifi_condition_sequence.launch.py \
  condition:=LED yaml_path:=/absolute/path/to/behaviour_setting_constants.yaml
```

The trees expect Nav2 (with AMCL localized on a map) and — for the LED condition — the
`mecanumbot_led` service node. **The people-detection pipeline is started by this
launch file**, which the base launch no longer does: it includes
`mecanumbot_sensorprocess_smart/launch/perception.launch.py` with the pose detector, so
`/mecanumbot/people_fusion` and `/mecanumbot/cam_people_detections` are there.
`use_perception:=false` when it is already running.

**`camera_source` defaults to `direct`**, as in every behaviour launcher. The
DeepStream detector opens the USB webcam itself (`v4l2src` on `/dev/video0`), so no
camera node runs and no frame passes through ROS 2 on its way to the network. Nothing
needs starting by hand. This is the cheapest path on the Orin Nano.

With `direct` there is no `/camera/image_raw/compressed`. What the robot saw is on the
detector's annotated frame, `/mecanumbot/cam_people_detections/debug_image/compressed`
(`debug_image`, on by default), with the boxes and skeletons drawn on it. **Record that
topic to score a trial afterwards.**

`camera_source:=topic` makes the detector read `/camera/image_raw/compressed`, for an
unannotated recording, at the cost of a camera node, a JPEG encode and a decode per
frame. **This launch file does not start that camera.** Until 2026-09-15 `topic` was
the default here, under the name `use_camera:=true`. Nothing started the publisher, so
the detector got no frames and the leading trees ran on DR-SPAAM alone, with no error.
If you want it, start the camera first:

```bash
ros2 run mecanumbot_cam_optim camera_stream_node --ros-args \
  -p device:=/dev/video0 -p width:=1280 -p height:=720
ros2 launch mecanumbot_leading_behaviour launch_wifi_condition_sequence.launch.py \
  condition:=Doglike camera_source:=topic
```

`mecanumbot_cam_optim`'s `camera_stream_node` is what starts it: the camera package
that used to, `mecanumbot_camera_stream`, was removed on 2026-10-09 along with the
`camera.launch.py` that wrapped it. It has no launch file, hence `ros2 run`.

`mecanumbot_autoslam`'s `use_camera` is retired too, and for the same reason: its
Deep3R client opens the device itself. That launch still accepts the argument, logs
that it did nothing and carries on. The old perception `use_camera` passed *here* still
stops the launch.

```bash
# the default path, with the smaller pose model
ros2 launch mecanumbot_leading_behaviour launch_wifi_condition_sequence.launch.py \
  condition:=Doglike yolo_imgsz:=640
```
