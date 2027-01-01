# Literature notes

Notes from six sources on teleoperation, read in January 2027 for the design of the IMU teleop and for the report. Numbers are as the papers give them. Where a source could only be read in part, that is said.

## Summary of what they mean for this project

| Decision | Supported by |
|---|---|
| Torso IMU as the reference frame, so turning the body does not move the robot | Škulj et al. (torso IMU sets the user frame). Fu et al. assume a fixed shoulder and no torso IMU, which this project improves on |
| Relative hand motion with an enable button (clutch), not absolute position | Škulj et al. (hold to enable, relative change in hand position each cycle). Fu et al. list a clutch as future work |
| No tape measure for the operator | Škulj et al. use short guided poses with a button, no tools. Fu et al. estimate link lengths by touching points on a measured board, about 10 percent error |
| A button for the gripper | Škulj et al. (a dedicated gripper button). GELLO maps the gripper to a value from 0 to 1 |
| Gripper position only, with the gripper angle set by software, because the DOFBOT has 5 joints | Flagged by every source that discusses dissimilar arms. No source gives a method for a 5 joint arm |
| Base from the arm's horizontal direction, the other joints from planar IK in the arm's vertical plane | Wang et al. use the same hybrid: yaw and roll stay in joint space, pitch and elbow come from scaled planar IK |
| Scale human reach down to the robot | Wang et al. scale by robot length over human length. GELLO scales its leader arm by 0.5 |
| Keep a joint to joint mode for comparison | Wang et al. compare the two directly. GELLO argues joint space lets the operator feel limits and reduces self collisions |
| Smoothing, speed caps and a start check | Škulj et al. (moving average, capped change per cycle). GELLO (exponential smoothing, refuses to start if leader and robot differ by more than about 0.8 rad). AnyTeleop (temporal penalty, output low pass filter) |
| Unreachable targets need our own rule | Not covered by any source. Clamp to the nearest reachable point |

## Škulj et al. 2021, wearable IMUs for an industrial robot

G. Škulj, R. Vrabič, P. Podržaj, "A Wearable IMU System for Flexible Teleoperation of a Collaborative Industrial Robot," Sensors 21(17) 5871, 2021. https://doi.org/10.3390/s21175871 (open access). No code.

- Hardware: 5 BNO080 IMUs (torso, both upper arms, both forearms), no hand IMU. 6 buttons, the hand ones on wrist holders. ESP32 over Wi-Fi UDP. IMUs at 50 Hz, UDP at 30 Hz, robot commands at about 10 Hz. Fanuc CR-7iA/L, reach 911 mm.
- Orientation: the IMU's own fusion in Game Rotation Vector mode, which ignores the magnetometer. Stated drift 0.5 deg per minute in heading.
- Calibration, about three button presses and no tools: (1) stand with arms forward, aligned with the robot's X axis, (2) turn the upper body about 30 deg, (3) bow about 30 deg. This gives a correction quaternion per IMU.
- Arm model: each segment is a rotated vector and the hand position is their sum from the torso. Segment lengths are "adjusted for individual operators" with no method given. IMU position on the segment need not be precise.
- Mapping: relative. Each cycle takes the change in hand position, averages the last 3, and scales it by a gain. A button must be held for any motion. Right hand moves the gripper position, left hand rotates it one axis at a time. Torso rotation sets the user frame, so the operator can stand anywhere. The robot controller does the IK.
- Results: microcontroller to PC 2.93 ms, packet loss 0.04 percent. A pick and place task was about 20 percent faster than the teach pendant. No position accuracy and no participant count.
- Limitations: breathing moves the torso IMU, fixed gain, ad hoc mounting, no haptic feedback.

## Fu, Azimi, Kazanzides 2021, wireless wearable sensing of the arm

G. Fu, E. Azimi, P. Kazanzides, "Mobile Teleoperation: Feasibility of Wireless Wearable Sensing of the Operator's Arm Motion," IEEE/RSJ IROS 2021. https://arxiv.org/abs/2103.08119. No code.

- Two LPMS-B2 IMUs on the upper arm and forearm. No torso IMU: the shoulder is assumed fixed. Drove a virtual ring in Unity, not a robot.
- Arm model: shoulder 3 DOF, elbow 2 DOF, wrist ignored. IMU axes are assumed aligned with the limb, which needs careful strapping.
- Link lengths: the operator touches at least 4 of 9 points on a board with measured spacing, and an optimiser fits the upper arm and forearm lengths. Error on a mannequin: upper arm 9.7 percent mean (up to 24.6), forearm 7.8 percent mean (up to 16.4). Repeatability was poor.
- Absolute mapping, no scaling, no clutch (a clutch is future work, because users ran out of range).
- Evaluation: ring on a wire task, 2 participants, 3 trials each. Position error 7 to 21 mm, orientation error 7 to 29 deg, completion time and collision rate. Too small for statistics.
- Point for this project: the operator's visual feedback corrects for drift and length errors, which supports skipping arm measurement.

## Wang, Murphy, Kenney, Ramos 2020, joint space against task space

S. Wang, K. Murphy, D. Kenney, J. Ramos, "A Comparison Between Joint Space and Task Space Mappings for Dynamic Teleoperation of an Anthropomorphic Robotic Arm in Reaction Tests," arXiv:2011.02508. https://arxiv.org/abs/2011.02508. No code. Venue not confirmed.

- 4 DOF arm about 50 to 60 percent of human size, operator in a wearable encoder linkage.
- Joint space: robot angles equal human angles.
- Task space (hybrid): shoulder yaw and roll stay in joint space. Shoulder pitch and elbow come from planar 2 link IK on the human wrist position, scaled by robot length over human length.
- Same 3 Hz first order filter on both mappings.
- 6 participants, counterbalanced order, reaction tests on a 6 target board (sequential, single target, random target). Practice until 10 consecutive trial means converged.
- Results: after adaptation the two mappings gave similar reaction times. Most subjects adapted faster with task space, and 5 of 6 preferred it. Clear order effects. Subjects were slowed by fear of damaging the robot (no safety layer).
- Template for this project's comparison: within subject, counterbalanced, practice to convergence, report trials to convergence, time and errors, plus preference.

## Gao et al. 2021, motion mappings for bilateral teleoperation

X. Gao, J. Silvério, E. Pignat, S. Calinon, M. Li, X. Xiao, "Motion Mappings for Continuous Bilateral Teleoperation," IEEE RA-L 6(3), 2021. https://arxiv.org/abs/2012.06268. No code. The second half of the paper could only be read as a summary.

- Taxonomy: joint space mapping (strong embodiment constraints, fails with different link lengths), task space mapping (handles different arms but not different object layouts), object centred mapping, and their proposed smooth invertible mapping between two workspaces.
- Related work classes useful for the report: scaled position control with clutching, rate control, workspace drift control, and mode switching between them.
- Constraint worth copying: bound how fast the robot may move for a given operator speed.
- Two Franka arms, valve turning task, 10 trials per method. Their mappings took about 100 s against 195 s for direct position mapping.
- Does not handle unreachable targets or 5 DOF arms.

## GELLO 2023, low cost leader arms

P. Wu, Y. Shentu, Z. Yi, X. Lin, P. Abbeel, "GELLO: A General, Low-Cost, and Intuitive Teleoperation Framework for Robot Manipulators," arXiv:2309.13037. https://arxiv.org/abs/2309.13037. Code: https://github.com/wuphilipp/gello_software (MIT), hardware https://github.com/wuphilipp/gello_mechanical.

- A 3D printed replica of the robot at half scale with Dynamixel servos as encoders, under 300 USD. Joint angles are copied directly, no IK.
- Calibration: leader and robot in a known matching pose, then joint offsets and signs are computed once.
- 12 untrained participants, two UR5 arms, 5 tasks with time limits, 5 minute practice per device, randomised order. Average success: GELLO 0.92, VR controllers 0.72, SpaceMouse 0.63. Cartesian devices caused more self collisions, because the operator cannot feel joint limits.
- Code ideas: smoothing of leader readings, ramping leader and robot together at start, refusing to start if any joint differs by more than about 0.8 to 1 rad (like this project's jump guard), gripper scaled to 0 to 1.
- Limitations: no force feedback, one leader design per robot.

## AnyTeleop 2023, vision based teleop

Y. Qin et al., "AnyTeleop: A General Vision-Based Dexterous Robot Arm-Hand Teleoperation System," RSS 2023. https://arxiv.org/abs/2307.04577. Retargeting code: https://github.com/dexsuite/dex-retargeting (MIT). The full system code is not public.

- Cameras track 21 hand keypoints (MediaPipe) and the wrist pose. Wrist pose is sent to the arm at 25 Hz, and a GPU planner (CuRobo) makes collision free joint trajectories at 120 Hz.
- Retargeting is an optimisation with a penalty on change between frames, joint limits, warm start, and a low pass filter on the output.
- Latency per module: hand detection about 26 ms, retargeting about 9 ms, motion generation about 8 ms on a desktop GPU.
- Real robot: 10 tasks, 10 runs each, higher success than the earlier Telekinesis system on 8 of 10.
- States that inertial teleop systems have mostly been limited to parallel grippers and simple pick and place, which is this project's category.

## Evaluation plan drawn from these sources

- 6 to 8 participants, within subject, order counterbalanced (Wang, GELLO).
- Short fixed orientation, then practice until performance settles, recording trials to convergence (Wang).
- Tasks: touch targets on a board, then a simple pick and place, with time limits (Wang, GELLO, Škulj).
- Metrics: completion time on successful trials, success rate, failure type (timeout, safety stop, collision), position error against target, preference and a workload rating such as NASA-TLX.
- Report medians with confidence intervals, and a Wilcoxon signed rank test for paired comparisons given the small sample.
- Give both mappings the same smoothing and speed limits so the comparison is fair (Wang, AnyTeleop).
- Measure end to end latency, which most sources do not report.
