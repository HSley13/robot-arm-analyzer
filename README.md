# Humanoid Arm Load Analyzer

[![CI](https://github.com/HSley13/robot-arm-analyzer/actions/workflows/ci.yml/badge.svg)](https://github.com/HSley13/robot-arm-analyzer/actions/workflows/ci.yml)

**Can this robot hold that weight, in that pose, without overloading a joint, and can it go and pick the object up?**

A humanoid robot on a mobile lift base, simulated in real time. You put objects on the floor and on tables, drag the robot around with the mouse (or **move it with your own arm through the webcam**), and ask it to pick things up. Every joint's load is computed live: by an exact physics engine, or by a **neural network trained to imitate it**.

> **Midterm project, Introduction to Artificial Intelligence**, by **HSley13**

![The robot among furniture and objects](image/01-overview.png)

---

## Highlights

![The warehouse arm running the factory work cell: down onto the part, lift, transfer, place](image/11-work-cell.gif)

- **A factory work cell, sized the way an engineer sizes an arm.** A 2 kg part from an infeed conveyor to a fixture every 5.5 s (655 parts/h). For each joint: peak torque against the motor's peak rating, RMS torque against its continuous rating (the heat it builds up), and the heaviest part that still keeps the cycle time. [More](#a-factory-work-cell)
- **Time-optimal, jerk-limited motion.** Every move holding a load goes as fast as each joint's torque, speed and acceleration limits allow (TOPP-RA: the timing problem solved as a series of tiny linear programs), then its acceleration switches are ramped to keep each joint's jerk limit, as a robot controller's smoothing does. Straight-line approaches at the stations (MoveL), joint moves between them (MoveJ), and clearance from the tables and the floor checked along every path.
- **Rigid-body dynamics written from scratch.** Denavit-Hartenberg kinematics, Jacobian statics and recursive Newton-Euler dynamics on a moving base. Tests check the physics against itself: statics equals dynamics at rest, gravity + inertia + Coriolis add up to the total, the body's motion matches its numerically differentiated path.
- **Reports like factory equipment.** Joint loads, alarms, state and per-cycle reports over MQTT, in a Unified Namespace, to a live dashboard; the broker announces the robot offline if the app dies. [More](#reports-like-factory-equipment-mqtt)
- **AI, measured honestly.** A neural network trained to imitate the physics, with its per-joint error published, and the measurement that the exact closed form is about 7× faster, so the network never makes a safety decision. Webcam teleoperation with shared autonomy that guesses which object you're reaching for. [More](#where-the-ai-is)
- **Built like production code.** A C++17 physics core with no Qt dependency, a Qt Quick 3D app, 472 tests, and CI on Linux and macOS.

![The live cell dashboard: state, health, cycle time against the takt, parts per hour, and each joint's load](image/10-dashboard.png)

---

## Contents

- [What it does](#what-it-does)
- [Where the AI is](#where-the-ai-is)
- [How it works](#how-it-works)
- [Using it](#using-it)
- [Webcam control](#webcam-control)
- [Tech stack](#tech-stack)
- [Building and running](#building-and-running)
- [Tests](#tests)
- [Retraining the neural network](#retraining-the-neural-network)
- [Project structure](#project-structure)

---

## What it does

### Picks things up, planned with the physics

Click an object, choose *Pick up*, and the robot works out how to reach it. It turns its waist toward it, lowers the lift, leans at the hip, and solves the arm's joint angles with the hand kept upright. Among all the poses that work, it prefers the one that loads the joints least. Then it approaches, grasps, lifts, carries, and puts the object down wherever you click. If it can't, it says why, for example *"too heavy - Shoulder would need 112 N·m (plans keep it under 72, 80 % of its 90 limit)"*.

It plans with a safety margin. Holding still, a planned pose uses at most 80 % of any joint's limit; the rest is headroom for moving and for what the model can't know exactly (the real object's weight, where it sits in the hand). Before it moves, every move it will make holding the object is checked **all the way along**, with the full dynamics: a heavy object swung through level is heaviest half-way, and moving it fast adds inertia. Each of those moves is **timed time-optimally**: as fast as it can go without any joint passing 90 % at any instant, or any part passing its top speed or acceleration. A light object moves at the speed limits; a heavy one speeds up and brakes only as hard as its most loaded joint allows. If a pose on the way is too heavy to hold at all, no timing works and it refuses before moving.

![Pick and place in four steps](image/03-pick-and-place.png)

While the robot holds an object, that object's mass is the arm's payload, so every gauge shows what the robot is really carrying.

### Shows when a joint is overloaded

Each joint has a motor with a torque limit. The gauges, the joint housings and the limbs turn **green** (under 60 % of the limit), **amber** (60-90 %) or **red** (90 % and above).

![Arm held straight out with 14 kg: every joint overloaded](image/04-overload.png)

### Exact physics vs. a neural network

The same torque computation runs two ways: the exact physics engine, and a small neural network trained on that engine's output. The *Payload capacity* scan sweeps the arm from stretched out to folded, asks both "how many kg can it hold here?", and plots them on the same chart with their measured running times.

![Payload capacity scan, exact engine vs. AI](image/05-payload-scan.png)

The neural network's curve follows the exact one closely, but it is **not faster**: the exact capacity has a closed form (below), so for 40 poses the exact engine takes 0.036 ms and the network 0.25 ms (optimized build). An earlier version of this project reported the network as 9× faster. That measured a slow search loop around the exact engine, not the physics itself.

### Driven with the mouse

Grab the hand and drag it anywhere. The robot plans a whole-body pose for that point and **moves** there at speeds and accelerations its joints could manage: it turns, crouches and leans, all parts speeding up, slowing down and finishing together, with no jumps. You can also grab the torso, the lift column or the round base to lean, lift or turn the waist yourself.

Picking things up takes no menus: **double-click an object** and the robot picks it up, and double-click a spot to put it down there. Or drag the hand near an object yourself: an amber ring shows what is in reach, and **clicking the hand** grabs it. Within 20 cm, the hand moves in the rest of the way first. Click the hand again to let go.

![Dragging the hand down to the ball: waist turns, lift lowers, torso leans](image/06-drag-the-hand.png)

Click an object or a spot to get a menu:

![Click menus](image/08-click-menus.png)

### Controlled with your own arm, through the webcam

Stand in front of the webcam (it turns on with the app) and the robot copies your arms, both of them. Raise a hand and its hand rises; reach toward the screen and it reaches forward; reach low and it crouches and leans to follow; tip your hand up or down, or turn your palm over, and its hand does the same. Close your hand near an object to grab it, and open it to set the object down on whatever is below. Step out of view and the robot holds still. You don't have to aim exactly: the app guesses which object you're reaching for (an amber ring lights up around it), pulls the hand toward it as it gets sure, and finishes the grab when you close your hand close by. A pre-trained vision network tracks your arms and hands, and the robot's own planner still moves the body, so it stays smooth and the load analysis keeps running on whatever it carries. See [Webcam control](#webcam-control).

### Two working arms

The left arm works too: the same arm and five-finger hand, mirrored onto the left shoulder, with its own joint loads in the **Left arm** card (each joint against its limit, and what it holds). Your left hand drives it through the webcam: it reaches, twists, grabs and carries like the right one, and each hand can hold something at once. The two arms share one body, so the hand you moved last steers it, turning, lifting and leaning the body. The other arm reaches with its own joints. The planner needs no second copy: the robot is mirror-symmetric, so a left-arm problem is the right arm's problem with the scene mirrored (z → −z, the waist turned the other way), solved and mirrored back.

### A five-finger hand, or a warehouse gripper

The hand has 17 joints and closes its fingers to fit each object's size.

![The hand carrying a bottle](image/02-hand.png)

Add or remove a joint (or press *Warehouse*) and the right arm becomes an industrial arm with as many joints as you like and a two-finger gripper. It grasps from above when it can and from the side otherwise. *Humanoid* brings the human arm back.

![Five-joint warehouse arm holding a can it picked from above](image/07-warehouse-arm.png)

### A scene you can build

Ten kinds of objects: bottle, can, mug, box, book, ball, traffic cone, potted plant, dumbbell and kettlebell (its color band follows its weight). Three kinds of furniture: table, low coffee table and kitchen-height counter. Add as many as you like, drag them around (whatever stands on a table moves with it), change any object's mass.

### A factory work cell

![The work cell in the app: the arm setting a part on the fixture, the Work cell card running, every joint's live load](image/09-work-cell.png)

A production cell's pick-and-place job, sized the way an engineer sizes an arm for one. The shipped cell (`config/cells/conveyor_to_fixture.json`) has the warehouse arm take a **2 kg box** from an infeed conveyor (0.92 m high) and set it in a fixture (0.72 m high) a quarter turn away, **one part every 5.5 s** (the line's takt time). It's programmed the way a robot programmer would set it up:

- **At the stations, linear moves (MoveL):** the gripper comes straight down onto the part from 10 cm above, and leaves straight up, the arm alone moving. A joint move between the same two poses would bow the gripper sideways (1.8 cm in an earlier version of this cell, against about 2.3 cm of finger clearance around the box). The joints follow exact inverse kinematics along the line; tests check the gripper stays within half a millimetre of it, in the plan and in the running app.
- **Between the stations, joint moves (MoveJ):** every joint in proportion, the fastest way round.
- **Every move is checked for clearance all the way along**, not just at its ends: the links and gripper as capsules, the carried part as a box, against both stations and the floor. A cell whose moves would come within 1 cm is refused, with the reason.
- **Every move is timed time-optimally** (the solver works on curved paths too), **then jerk-limited** (below), then the whole cycle runs at the speed override that just meets the takt, as a robot controller's override would.

`work_cycle_report` prints what the cycle asks of each joint (simulated, from the model's dynamics):

| Joint | Peak torque / **peak** rating | RMS torque / **continuous** rating | Peak during |
|---|---|---|---|
| Joint 1 | 31.7 / 90 N·m · **35 %** | 20.1 / 30 N·m · **67 %** | lift |
| Joint 2 | 11.8 / 45 N·m · 26 % | 7.6 / 15 N·m · 50 % | lift |
| Joint 3 | 0.5 / 12 N·m · 5 % | 0.2 / 4 N·m · 4 % | transfer |

| Step | Move | Time (full speed) | Closest approach |
|---|---|---|---|
| down to pick / lift | MoveL | 0.56 s each | 75 mm (gripper to the conveyor) |
| transfer / return | MoveJ | 1.17 s each | 105 mm |
| down to place / up from place | MoveL | 0.47 s each | 75 mm (gripper to the fixture) |
| grip / release | hold | 0.30 s each | |

- **Cycle:** fastest 5.00 s (moves 4.40 s + gripper 0.60 s); at the 5.5 s takt it runs at 90 % speed, 655 parts/h. The waist's quarter turn (1.2 s each way) is the longest step: here the motion limits set the pace, not the torques.
- **What smooth motion costs:** bang-bang, the moves would take 3.79 s; ramping every acceleration switch to keep the jerk limits adds 0.61 s a cycle, about 0.1 s a move (the short station moves pay the most, since they flip straight from full acceleration to full braking). That is why the takt is 5.5 s: at 5 s the cycle would need 100 % speed, with no margin at all.
- **Why two ratings per joint:** a motor has a **peak** rating (what the drive can deliver at any instant) and a **continuous** rating (what it can keep up without overheating), and servo drives typically allow about 3× the continuous torque for short peaks. The peak torque is judged against the first; the RMS torque, the steady torque that heats the motor as much as the cycle does, against the second. The shoulder here is comfortable on peaks (35 %) but at 67 % of its continuous rating: heat is the tighter margin. A motor can pass on peak and still overheat over a shift.
- **Heaviest part that keeps the takt:** 4.1 kg. At 5.5 s, time runs out first: heavier, the joints reach 90 % of their peak rating, the moves slow down, and the cycle takes longer than 5.5 s. At an 8 s takt (`--takt 8`) there's time to spare, and the limit becomes heat: 7.8 kg, where the shoulder's RMS reaches its 30 N·m continuous rating.

In the app, the **Work cell** card (or `--cell`) builds the cell and runs it continuously in Dynamic mode, so the gauges show the live loads; a test checks they match the report's peak within 2 %. **Cycle stop** finishes the part in hand; **Stop** stops at once.

### Reports like factory equipment (MQTT)

Started with `--mqtt localhost`, the app publishes its telemetry over **MQTT**, the publish/subscribe protocol connected machines use to report to a plant's monitoring and its Unified Namespace. Topics live under `factory/cell1/robot1` (change it with `--mqtt-topic`); every message is a small JSON object with a millisecond timestamp:

| Topic | When | What |
|---|---|---|
| `…/info` | on connecting, retained | the arm, its joints and their rated torques |
| `…/state` | on change, retained | `RUNNING` / `STOPPING` / `IDLE`, health `OK` / `WARNING` / `FAULT`, the cell and its takt. **`OFFLINE`** is the connection's last will: the broker publishes it itself if the app vanishes |
| `…/joints` | 10 × a second | each joint's angle, torque, rating, load % and level, the payload, static or dynamic |
| `…/cycle` | after each cycle, retained | count, cycle time vs. takt, parts/h, each joint's peak and RMS load over that cycle |
| `…/alarm` | on a level change | a joint raised to `WARNING` (60 % of rated) or `FAULT` (90 %), or `CLEARED`, with 2 points of hysteresis so a load sitting at a threshold doesn't chatter |

A missing or lost broker is retried every 2 s and never stops the robot. `tools/dashboard/index.html` is a small live dashboard for these topics (MQTT over WebSockets, one HTML file): state and health, cycle count and time against the takt, parts per hour, a load bar per joint with the last cycle's peak marked, and the alarm log.

MQTT fits this direction of traffic, one machine reporting to whoever listens. OPC UA, the other industrial standard, is the better fit when a PLC or SCADA system needs to read and write a machine's variables through a structured model; that is a possible next step.

---

## Where the AI is

This project touches several of the main ideas of an introductory AI course.

### 1. The robot as an intelligent agent

| PEAS            | In this project                                                                                                         |
| --------------- | ----------------------------------------------------------------------------------------------------------------------- |
| **Performance** | Reach the goal (grasp the object, put it where asked) without exceeding any joint's torque limit or its range of motion |
| **Environment** | Floor, tables, coffee tables, counters and objects of different shapes and masses, all placed by the user                   |
| **Actuators**   | Waist (turn), lift (up/down), hip (lean), arm joints, 17 finger joints or a gripper                                     |
| **Sensors**     | Object positions and sizes, the robot's own joint angles, the torque each joint must produce, and a webcam watching the person who controls it |

Each request is a **perceive → plan → act** cycle. The robot reads where the object is, plans a sequence of poses, then executes them with smooth motion, limited in speed and acceleration. If the plan fails, it reports the reason instead of acting.

### 2. Supervised learning: a neural network that imitates physics

Computing joint torques exactly means walking the whole arm (kinematics, Jacobians, masses) for every pose. A **neural network** can learn the mapping *pose + payload → torques* and answer in one cheap forward pass.

```mermaid
flowchart LR
    CFG["Arm description<br/>(JSON)"] --> GEN["Data generator (C++)<br/>random poses inside joint limits,<br/>payloads 0-40 kg"]
    GEN -->|"labels from the exact<br/>physics engine"| DATA["30,000 training +<br/>3,000 validation samples"]
    DATA --> TRAIN["PyTorch MLP<br/>MSE loss, Adam"]
    TRAIN --> W["Weights (JSON),<br/>normalization folded in"]
    W --> INF["Hand-written C++<br/>forward pass"]
    INF --> APP["AI mode in the app"]
```

| | Static model | Dynamic model |
| --- | --- | --- |
| Input | 3 joint angles + payload (4) | angles, velocities, accelerations + payload (10) |
| Network | 4 → 32 → 32 → 3, ReLU | 10 → 96 → 96 → 3, ReLU |
| Output | 3 joint torques (N·m) | 3 joint torques (N·m) |
| Validation mean abs. error | **1.12 N·m** (≈1.2 % of the shoulder's 90 N·m limit) | **0.86 N·m** |
| Validation max abs. error | 13.4 N·m | 16.6 N·m |

A single error number hides the safety question, because the joints' limits differ eightfold. Per joint, against its own limit (`python/evaluate_surrogate.py`):

| Joint (limit) | Static: mean / worst error | Dynamic: mean / worst error |
| --- | --- | --- |
| Shoulder (90 N·m) | 1.9 % / 14.9 % | 1.5 % / 18.4 % |
| Elbow (45 N·m) | 2.7 % / 21.4 % | 2.1 % / 20.8 % |
| Wrist (12 N·m) | 3.2 % / **32.5 %** | 2.4 % / 28.1 % |

The network's worst miss at the wrist is a third of that joint's limit. That is why **the network never decides what is safe**: the planner, the "safe now" payload and every pick-up check use the exact engine. AI mode only changes what the gauges display.

- **Labels come from the project's own physics engine**, called from C++, never re-derived in Python, so the network learns exactly the function it replaces.
- **Training:** full-batch Adam (learning rate 10⁻³, step decay) on mean squared error, with inputs and outputs normalized. The normalization is then folded into the first and last layers, so the C++ side is just three matrix multiplies and two ReLUs, with no ML library at runtime.
- **What the network is (and isn't) good for here.** This three-joint arm's exact torques are cheap, and exactly linear in the payload, so imitating them buys no speed. The network is a demonstration of supervised learning on a function we can check exactly, which is also what makes its errors measurable. Learning pays off where no cheap exact model exists, for example how a person reaches (the recorded sessions below are the data for that).
- **Generalization has limits, and the app respects them.** The network was trained for one arm. Change a limb's length or mass, or add a joint, and the training data no longer describes the arm. AI mode then switches off and the exact engine takes over, a concrete case of distribution shift.

### 3. Search

- **Payload capacity: closed form, or a binary search.** Torque is exactly linear in the payload's mass, τ(m) = τ(0) + m·b, so for the exact engine each joint's breakeven is (L − sign(b)·τ(0)) / |b| and the capacity is the smallest of those, from two evaluations. The neural network's output isn't exactly linear, so for it the app binary-searches the largest payload whose torques stay within every limit.
- **Grasp planning is generate-and-test search over body poses.** The candidates are a grid of lift heights × hip leans: every 2 cm × 5° for the humanoid arm, every 5 cm × 7.5° for other joint counts, where each candidate costs a numeric IK solve. For each, the waist yaw and the arm's angles are solved, and the pose is checked against the constraints: joint ranges, the floor, torque limits (with a 20 % margin), and the hand's required orientation. The poses that pass are scored by a cost function: mainly the peak joint load (lightest wins), plus small penalties for leaning, for tilting the hand away from its preferred angle, and for moving the lift far. Grasp *options* are searched in order too: the gripper tries from above before from the side.
- **Reaching for a dragged point is a cost-based choice.** The robot prefers the pose that changes its body least (waist turn, lift, lean and arm all weighted). Past its reach, it picks the posture that gets closest *without* swinging to a very different one from one mouse move to the next.

### 4. Optimization

- **Inverse kinematics** (which joint angles put the hand *here*?) minimizes the distance to the target with **damped least squares**, a Gauss-Newton / Levenberg-Marquardt step: Δq = Jᵀ(JJᵀ + λ²I)⁻¹ e. Joints that hit their limit are frozen and the rest re-solve (an active-set method).
- For the humanoid's three-joint arm with the hand's angle fixed, there is also a **closed-form** solution. The planner uses it because it's exact and instant, and falls back to the numeric solver for any other joint count.

### 5. Perception: computer vision for control

Webcam control uses two **pre-trained convolutional networks** from Google's MediaPipe: a pose landmarker (33 body points, in metres) and a hand landmarker (21 points per hand). No training is needed; the project's work is turning what they see into commands (`tools/webcam_teleop/teleop_math.py`):

- **Retargeting:** your wrist's position relative to your shoulder, scaled by *robot arm / your arm length*, becomes the robot's wrist target. Copying your hand's *position* rather than your joint *angles* lets the robot's planner choose how to bend, so the safety checks still apply.
- **Hand tilt:** the direction from your wrist to your middle knuckle, measured in the vertical plane the robot's arm moves in, sets the angle of the robot's hand on its wrist. The planner matches it as closely as the wrist's travel allows, but always reaches the point first.
- **Palm twist:** the line across your knuckles, from pinky to index, shows how far your palm is turned. The robot's hand turns about its own axis to match, from palm down to palm up (±90°). Anything it holds turns with it.
- **Keeping hold of a turned hand:** the hand tracker has to see a palm to *find* a hand, but not to keep *following* one, so it is set to rarely let go of a hand it already has. If the whole frame misses your hand, it looks again in a zoomed-in crop around where the body tracker places your hand (MediaPipe Holistic finds hands the same way). If that misses too, the body tracker's own rough hand points keep steering the tilt and twist, and the grip stays as it was.
- **Steady waist:** the robot's arm bends in one plane, so its waist turns to face your hand. When your hand is close to your body, the direction to it is mostly tracking noise, so inside 12 cm the waist keeps its last heading instead of spinning.
- **Grip:** two measures averaged. One is how much the finger joints bend (about 0.3 rad straight, about 3 rad in a fist), which stays the same whichever way the hand faces. The other is fingertip-to-wrist distance divided by palm length (about 2 open, about 1 in a fist). Grabbing and releasing use two thresholds (0.7 and 0.3), so a half-closed hand doesn't flicker between them. A threshold only counts once three frames in a row are past it, so a single misread frame can't drop what you're holding.
- **Holding still while you grab:** making a fist shifts the tracked wrist a few centimetres, right when the robot's hand should stay around the object, and so does opening it. While your grip is on its way (between 35% and 65% closed) and for a quarter of a second after it grabs or lets go, the robot's hand holds where it is. It never holds longer than 0.8 s, so a hand left half-closed still steers.
- **Filtering:** tracking jitters by millimetres every frame. A **1€ filter** (a low-pass filter whose cutoff rises with speed) steadies it at rest without lagging when you move fast. Forward and back, which comes from the webcam's depth guess and is by far the noisiest direction, is smoothed harder.

### 6. Shared autonomy: guessing what you're reaching for

A webcam judges depth poorly, so aiming the robot's hand within a few centimetres of an object is hard. The app helps the way assistive robot arms do: it keeps a guess of what you want and helps only as much as it is sure (`core/include/robotarm/intent.hpp`, used by `TaskController::guidedReach`).

- **Guessing:** every camera frame, each object collects evidence. Being close counts (−1 per 15 cm), and so does heading for it: up to +5 when the hand moves straight at it, nothing when it moves sideways, and minus when it moves away. A still hand has no heading. A "none of these" option stands beside them, for just moving around. Each score follows its evidence with a memory of 0.3 s, and the beliefs are their softmax. So the guess builds over a few frames, and when you curve toward a different object mid-gesture it switches within a few more.
- **Helping:** the hand target is pulled toward the guessed object's grasp by a strength that fades in smoothly with confidence (from 45% to 80% sure) and closeness (from 30 cm to 8 cm), up to 85% of the way. An upright object's hand is also turned back toward level and thumb up. The pull is computed from *your* hand, not from where it was pulled to, so moving away always wins: the confidence drops and the help fades.
- **Finishing the grab:** closing your hand within 20 cm of an object the guess is sure about plans the real grasp (the same planner as pick-up), moves there and grabs on arrival. Opening your hand on the way cancels it.
- **Showing it:** an amber ring around the guessed object brightens with the confidence. Mouse drags are never assisted. `--no-assist` (or **a** in the webcam preview) turns the help off.
- **Learning from you (next):** every session is [recorded](#webcam-control) with the hand's path, the guesses and what was actually grabbed, the labelled data for fitting these numbers to you, and later a learned model of how you reach.

### 7. Planning and acting

A pick-up is a short plan of sub-goals: **approach → grasp → lift → carry**. A put-down is **move above → lower → release → retreat → home**. Each step is a target pose; the controller moves between them along a minimum-jerk profile (speed and acceleration start and end at zero), closes the hand or gripper at the right moment, and hands the object's mass to the physics as payload. Some steps are planned only when reached (the home pose is computed from wherever the arm actually ended up), which is a small form of replanning. The moves made holding the object are timed time-optimally instead (below).

**Time-optimal moves (TOPP).** Along a straight move between two poses, every joint's torque from the full dynamics (the arm's own motion, gravity turned by the lean, the moving body pushing on the shoulder) is exactly *A(s)·s̈ + B(s)·ṡ² + C(s)*, where *s* is how far along the move it is. Accelerations enter linearly and speeds as products, so three inverse-dynamics calls per point give A, B and C. With *x = ṡ²*, every limit (torque at 90 %, top speeds, top accelerations) becomes linear in *(s̈, x)*. The solver (`core/src/time_optimal.cpp`) is TOPP-RA (Pham & Pham, 2018):

1. **Backward:** from "stopped at the end", it finds at each of 100 points the range of speeds from which the end can still be reached without breaking a limit. Each range is a two-variable linear program.
2. **Forward:** from rest, it takes the hardest acceleration that keeps the next speed inside its range. That means speeding up as hard as allowed and braking as late as possible, which is what makes it the fastest.

It replaced trying the usual minimum-jerk move at 1×, 1.5×, 2× and 3× its time. A test finds the shortest minimum-jerk move that keeps the same limits, by bisection, and the optimal timing beats it. Moves not holding anything stay minimum-jerk.

**Jerk-limited moves.** The time-optimal timing is bang-bang: it switches from full acceleration to full braking in an instant. Jerk (how fast the acceleration changes) is then unbounded: every switch is a knock through the gearboxes and a shake of the part. Real controllers smooth this out (Fanuc's ACC2, KUKA's jerk limits), and so does this (`jerk_limited_path`). The timing *s(t)* is averaged over a short sliding window. Each abrupt switch becomes a ramp the window long, so jerk is at most (the jump) / (the window), and the move takes one window longer. Each joint may reach full acceleration in 50 ms (200 rad/s³ for the arm joints). The window is the shortest that keeps every joint within that, found in a step or two since jerk falls about as 1/window. Averaging keeps any speed or acceleration limit that is the same all along a straight move. On curved paths (MoveL), or where a joint's torque sets the pace, the averaged accelerations are taken slightly away from where they were allowed. So the result is checked against every limit again, densely, and if it oversteps one, the fastest timing is slowed a few percent (as an override would) and smoothed again. Tests check the jerk, torques, speeds and accelerations from the timing as played, independently of that check.

---

## How it works

```mermaid
flowchart LR
    CAM(["Webcam"]) --> MP["webcam_teleop.py (run by the app)<br/>MediaPipe pose + hand,<br/>retarget · hand tilt / twist ·<br/>grip · 1€ filter"]
    MP -->|"WebSocket, JSON"| BR["SensorBridgeServer"]
    BR --> TC
    U(["Mouse · menus · panels"]) --> UI["Qt Quick 3D / QML interface"]
    UI --> TC["TaskController<br/>scene, body, pick / put-down, dragging,<br/>assist (intent guess)"]
    UI --> AC["ArmController<br/>pose, payload, Exact / AI"]
    UI --> HC["HandController<br/>17-joint hand, gestures"]
    TC --> PLAN["Planner (core/)<br/>grasp search · reach · IK"]
    TC --> AC
    TC --> HC
    AC -->|Exact| PHYS["Physics engine (core/)<br/>kinematics → statics / dynamics"]
    AC -->|AI| NN["Neural network (ml/)<br/>C++ forward pass"]
    PHYS --> RES["Torques · safety · capacity"]
    NN --> RES
    RES --> UI
```

**Physics engine (`core/`, C++17 + Eigen, written from first principles):**

- **Kinematics:** each joint is described with Denavit-Hartenberg parameters; forward kinematics chains the transforms to get every joint's position. The hand is a kinematic *tree*: five finger chains branch off the wrist, each placed in the palm with a URDF-style origin (needed for the off-axis thumb).
- **Statics:** the torque each joint needs to hold the pose, from the weight of every link and the payload, through the arm's Jacobian.
- **Dynamics:** the full Recursive Newton-Euler algorithm, with gravity, inertia and Coriolis terms computed separately (tests check they add up exactly to the total). Dynamic mode computes the motion the robot is actually making, every frame: its joints' speeds and accelerations, and its shoulder's own motion as the body moves. Statics is the same model at rest: both put each link's weight at its center of mass.
- **The body:** turning the waist and raising the lift don't change gravity torques. Leaning at the hip tilts the arm within its own plane, which is the same as rotating gravity in the arm's frame, so the analysis stays exact while the robot crouches and leans. While the body moves, Dynamic mode adds what that motion does to each shoulder: the lift's acceleration, the lean, and the waist's turn (its centrifugal pull, and the push forward or back that turning faster gives a shoulder off the waist's axis).

**The interface (`app/`, Qt 6 Quick 3D):**

- The robot, objects and furniture are built from procedural meshes (rounded shells, tubes) written in C++, and every part is placed from the forward kinematics. Change a limb length and the model follows.
- The C++ controllers are exposed to QML as a QML module (`Humanoid.Backend`, using `QML_ELEMENT` + `QML_SINGLETON`). QML binds to their properties and calls their slots.
- The mouse layer works out what a press grabbed (hand, joint, limb, torso, column, base, object, table or empty space) and turns mouse motion into joint motion through each point's on-screen velocity, so dragging feels right from any camera angle.
- **QML hot reload:** save any `.qml` file and the window reloads in place, keeping the robot's state.

### Robot specification

| Part | Details |
| --- | --- |
| Arm | shoulder / elbow / wrist: 0.30 m upper arm, 0.27 m forearm, 0.09 m hand link; torque ratings 90 / 45 / 12 N·m peak, 30 / 15 / 4 N·m continuous |
| Joint ranges | human-like: the elbow only bends one way, enforced everywhere, including inverse kinematics |
| Hand | 17 joints: wrist roll + deviation, 5 fingers (the thumb on its own opposable base) |
| Body | waist turn ±160°, lift 0.25-0.95 m (hip height), hip lean 0-75° |
| Configs | [`config/humanoid_arm.json`](config/humanoid_arm.json), [`config/humanoid_hand.json`](config/humanoid_hand.json) |

---

## Using it

| Mouse                              | Does                                                    |
| ---------------------------------- | ------------------------------------------------------- |
| Drag the **hand** (cyan circle)    | The whole body follows                                  |
| Drag a **joint** or a **limb**     | Swings that joint                                       |
| Drag the **torso / column / base** (amber handles) | Lean / lift / turn the waist           |
| Drag an **object** or a **table**  | Moves it (a table carries what's on it)                 |
| Double-click an **object**         | Picks it up; double-click a spot to put it down there   |
| Click the **hand**                 | Grabs the object it's near (amber ring), or lets go     |
| Click an **object**                | Pick up · move to x, z · set mass · delete              |
| Click the **floor** or a **table** | Put down here · reach here · add an object or furniture |
| Drag empty space                   | Orbit the camera; right-drag pans; the wheel zooms      |

The side panel switches **Humanoid / Warehouse**, adds or removes joints, and has sliders for the body, a demo payload and hand gestures. Each card in the bottom bar is one joint: its angle, its load gauge, and editable torque limit, length and mass. The bottom-left switches choose **Exact / AI** and **Static / Dynamic**. In Dynamic mode each card's speed and acceleration follow the robot's own motion; while it stands still you can set them by hand to ask "what if".

---

## Webcam control

Webcam control starts with the app: a **Webcam** panel in the top-right corner of the 3D view shows what the camera sees, with your tracked arm drawn on it, and its switch turns it off and on. While it runs, the camera looks over the robot's shoulder (**Behind view**), so your right is the robot's right on screen and reaching toward the screen is its forward. **Free view** puts your own view back. The panel also has the **Assist** switch.

The tracking itself (MediaPipe) is Python, which the app runs for you. Set it up once:

```bash
cd tools/webcam_teleop
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
```

The app uses that `.venv` if it's there, and `python3` from the PATH otherwise. `--no-webcam` keeps it off at launch. The script still runs on its own too (`python3 webcam_teleop.py`, with its own preview window), for example on another computer with `--host`.

- **First run:** the two MediaPipe models (a few MB) download into `tools/webcam_teleop/models/`. On macOS, allow your terminal to use the camera when asked. If pip finds no MediaPipe for your Python version, create the venv with an older Python.
- **Using it:** stand back far enough for the camera to see your shoulders and arms. Your right hand drives the robot's right arm and your left hand its left; the one you moved last steers the body. The preview is a mirror showing your tracked arm, a grip bar and the state of things. Run on its own, the script's window also takes keys: **space** pauses (the robot holds still), **a** turns the assist off and on, and **q** quits.
- **If it mirrors you:** if the robot moves left when you move right, add `--mirror`.
- **Options:** `--no-assist` turns off the app's help reaching for things (see [shared autonomy](#6-shared-autonomy-guessing-what-youre-reaching-for)). `--no-wrist` leaves the robot's wrist tilt and twist alone. `--pose-model lite|full|heavy` trades speed for better depth judgement (default `full`).
- **Without a camera:** `python3 webcam_teleop.py --demo` drives the robot with a scripted arm, to check the connection.

**The protocol** (one JSON object per WebSocket message), so other programs can drive the robot too:

| Message | Effect |
| --- | --- |
| `{"type": "reach", "x": 0.5, "y": 0.9, "z": 0.3}` | Move the hand there (metres, world frame); the body follows smoothly, helped onto the object you seem to be reaching for. An optional `"pitch"` (radians, + up from level) also points the hand that way, and an optional `"roll"` (radians, 0 = thumb up, + palm up) turns it about its own axis |
| `{"type": "grip", "amount": 0.8}` | 0 = open … 1 = closed; closing near an object grabs it, opening sets it down |
| `"hand": "left"` on a reach or grip | For the left hand instead (the default is `"right"`) |
| `{"type": "assist", "on": false}` | Turn that help off (`true`: on again; it starts on) |
| `{"type": "preview", "jpeg": "<base64>"}` | A camera picture for the app's Webcam panel |
| `{"type": "hold"}` | Stop where it is (both arms) |
| `{"type": "ping"}` | Answered with `{"type": "pong"}` |

On connecting, a client first receives `{"type": "hello", "robot": …, "shoulder": [x, y, z], "reach": …, "hand": …}`, which describes the robot so arms can be scaled to it (`hand` is how much of the reach is the hand, past the wrist; `left_shoulder` is there when the robot has a working left arm, else `null`). App flags: `--no-webcam`, `--bridge-port N`, `--bridge-lan` (accept other computers on the network; there's no authentication, so trusted networks only) and `--no-bridge`. The bridge needs the Qt WebSockets module; without it, the app builds without webcam control.

**Recorded sessions.** Every webcam session is written down, to train the assist on later: one [JSON Lines](https://jsonlines.org) file per session in the app's data folder (on macOS `~/Library/Application Support/Humanoid Arm Load Analyzer/sessions/`). A session runs from the first client connecting to the last one leaving. Each line has `t` (seconds since the start) and a `type`:

| Line | Holds |
| --- | --- |
| `start` | The scene: robot kind, objects (id, type, mass, position, grip height), tables, the time and the format `version` |
| `input` | One command as received (`message`), and what the robot made of it: the body `pose` after it (radians, metres), the assist's guess (`intent`: id, confidence, strength) and what is `held` |
| `objects` | The objects again whenever they change, so every grab and release is there |
| `end` | The session is over |

Only the commands are recorded, no camera images. `--record-dir DIR` records somewhere else, and `--no-record` turns it off.

---

## Tech stack

| Technology | Used for |
| --- | --- |
| **C++17** | physics engine, planner, neural-network inference, application |
| **Eigen** | linear algebra (transforms, Jacobians, least squares) |
| **Qt 6 · Qt Quick 3D · QML** | real-time 3D interface, procedural meshes, image-based lighting |
| **PyTorch · NumPy** | training the neural networks |
| **MediaPipe · OpenCV** | webcam control: pose and hand tracking, camera and preview |
| **Qt WebSockets** | the bridge that lets outside programs (the webcam control) drive the robot |
| **Qt MQTT · Mosquitto · MQTT.js** | telemetry to the plant: joint loads, alarms, state and cycle reports, and the live dashboard |
| **nlohmann/json** | robot configs and network weights |
| **GoogleTest · unittest** | 472 unit and integration tests (C++ and Python) |
| **CMake** | build (with `qt_add_qml_module`) |

---

## Building and running

Requires a C++17 compiler, CMake ≥ 3.21, Qt 6.5+ (Quick, Quick 3D, Quick Controls 2, Quick Dialogs 2; optionally WebSockets for webcam control and MQTT for telemetry), Eigen 3 and nlohmann-json.

```bash
cmake -B build -DCMAKE_PREFIX_PATH=/path/to/Qt    # e.g. /usr/local/Qt-6.10.0
cmake --build build
./build/bin/robotarm_app
```

It builds optimized by default (`RelWithDebInfo`): the planner and the tests are many times slower unoptimized. `-DCMAKE_BUILD_TYPE=Debug` gives a debug build. CMake presets do the same:

| Preset | What | Folder |
|---|---|---|
| `default` | app and core, optimized | `build/` |
| `debug` | app and core, unoptimized | `build-debug/` |
| `core` | the physics core, `work_cycle_report` and their tests, **no Qt needed** (`-DROBOTARM_BUILD_APP=OFF`) | `build-core/` |

```bash
cmake --preset core && cmake --build --preset core && ctest --preset core
```

Presets don't know where your Qt is: set `CMAKE_PREFIX_PATH` in the environment, or put it in a `CMakeUserPresets.json` (git-ignored) whose preset inherits `default`.

On macOS with Homebrew this works even if Homebrew also has a different Qt installed, and from folders whose path contains spaces. The build includes workarounds for both.

Optional launch flags, mostly for reproducible scenes and screenshots:

```bash
./build/bin/robotarm_app --pose -35,80,-10 --payload 6                 # arm angles (deg), kg in the hand
./build/bin/robotarm_app --pick 1 --put 0.55,-0.6                      # scripted pick-up and put-down
./build/bin/robotarm_app --industrial 5 --pick 3                       # 5-joint warehouse arm picks the can
./build/bin/robotarm_app --table "counter,-0.55,0.45" --add "plant,-0.55,0.30"
./build/bin/robotarm_app --scan 40 --camera 60,-10,2.4 --screenshot shot.png
./build/bin/robotarm_app --cell                                        # run the factory work cell
```

Live telemetry and the dashboard (needs an MQTT broker, e.g. `brew install mosquitto`):

```bash
mosquitto -c tools/dashboard/mosquitto.conf                            # broker: 1883, and 9001 for browsers
./build/bin/robotarm_app --cell --mqtt localhost                       # run the cell, publish telemetry
open tools/dashboard/index.html                                        # the dashboard
mosquitto_sub -t 'factory/#' -v                                        # or watch the raw messages
```

The work cell's report, without the app (`--json` for machine-readable output):

```bash
./build/bin/work_cycle_report                                          # the shipped cell
./build/bin/work_cycle_report --payload 4 --takt 6                     # what-ifs
```

## Tests

```bash
ctest --test-dir build
```

GitHub Actions runs them on every push to `main` and every pull request: the core and its tests on Linux without Qt, and everything on macOS with Homebrew's Qt (`.github/workflows/ci.yml`).

472 tests (402 C++ in 30 suites, 62 Python) cover every physics module (kinematics, kinematic trees, statics, dynamics, trajectories, time-optimal timing and jerk limiting, linear (MoveL) paths, clearance checks, work-cell cycles, inverse kinematics, payload capacity, grasp and reach planning, the arm-only reach and left-right mirroring, intent guessing, the neural-network surrogates, config parsing). They also cover the application layer, including whole pick-and-place sequences stepped in simulated time with both the hand and the gripper, for every object type, and QML loading the C++ module. The webcam path is covered too: grab and release with either hand, the hand that moved last steering the body, the assist (guessing, switching mid-gesture, pulling a near miss onto the object, finishing and cancelling a grab), session recording, the MQTT telemetry messages (topics, alarms and their hysteresis, cycle peak and RMS), starting the webcam program from the app, the bridge (including a real local WebSocket connection), hand tilt and twist, and the Python retargeting, steady waist, hand twist, grip and its gate, holding still while grabbing, filter, zoomed-in hand search and control rules.

## Retraining the neural network

```bash
python3 -m venv python/.venv && source python/.venv/bin/activate
pip install -r python/requirements.txt
./build/bin/generate_training_data config/humanoid_arm.json python/data/humanoid_arm_train.csv 30000 1 0 -9.81 0 40
./build/bin/generate_training_data config/humanoid_arm.json python/data/humanoid_arm_val.csv 3000 2 0 -9.81 0 40
python3 python/train_surrogate.py --arm-name humanoid_arm --num-joints 3 --hidden-dim 32
```

The generator's arguments are: config, output file, number of samples, random seed, gravity vector, maximum payload in kg. `train_dynamic_surrogate.py` and `generate_dynamic_training_data` do the same for the dynamic model.

## Project structure

```
core/       physics engine: kinematics, kinematic tree, statics, dynamics, IK, payload capacity, planner
ml/         neural-network inference (C++) + trained weights
app/        Qt Quick 3D interface, the C++ controllers, procedural meshes (app/geometry/)
config/     the robot's arm and hand
tools/      training-data generators (call the physics engine), lighting generator,
            webcam_teleop/ (webcam control: MediaPipe tracking -> robot commands)
python/     PyTorch training scripts
tests/      GoogleTest suites
image/      screenshots used in this README
archive/    the project's earlier industrial 3-DOF arm (not used by the app)
```

## Author

**HSley13**

## License

Released under the [MIT License](LICENSE).
