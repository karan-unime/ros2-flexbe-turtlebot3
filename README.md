# ROS 2 FlexBE TurtleBot3 Project

A TurtleBot3 (burger) drives a square in the Gazebo simulator. FlexBE controls it with a state machine, and a human can approve the steps in the FlexBE WebUI. The project also turns robot logs and reinforcement learning (RL) logs into rules with process mining.

It uses Ubuntu 22.04, ROS 2 Humble, FlexBE 4.0.3 and Gazebo 11.

| Folder | What is inside |
|---|---|
| `src/flexbe_behaviors` | The robot states and behaviors. The main behavior is `SquarePatrol`. |
| `process_mining` | The RL training, the rule mining and the script that runs the robot |
| `process_mining/data` | The results |
| `src/my_flexbe_behaviors` | An older package. `SquarePatrol` does not use it. |

## How SquarePatrol works

```
LogStart -> Forward1 -> Turn1 -> Forward2 -> Turn2 -> Forward3 -> Turn3 -> Forward4 -> Turn4 -> StopRobot -> finished
```

- Each side is 3 seconds at 0.2 m/s, about 0.6 m. Each turn is 90 degrees to the left.
- The turns are measured with `/odom`, not timed. Without new `/odom` data the robot stands still.
- The robot ends at its start position and in its start direction.
- **High autonomy:** the robot does everything alone.
- **Low autonomy:** after each forward move the robot stops and waits for an approval, 4 times per run.

## 1. Install

First install ROS 2 Humble: https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html

Then install the other packages:

```bash
sudo apt update
sudo apt install git python3-pip python3-pytest python3-uvicorn python3-colcon-common-extensions ros-humble-desktop ros-humble-gazebo-ros-pkgs ros-humble-turtlebot3 ros-humble-turtlebot3-gazebo ros-humble-nav2-msgs
pip install fastapi==0.109.1 pydantic==2.13.4 PySide6==6.10.2 websockets==10.4
```

Do not use `requires.txt` of the WebUI. It can install a new `setuptools` version that does not fit colcon.

Get this project and FlexBE:

```bash
cd ~
git clone -b gazebo-flexbe-integration https://github.com/karan-unime/ros2-flexbe-turtlebot3.git flexbe_ws
cd ~/flexbe_ws
git clone -b 4.0.3 https://github.com/FlexBE/flexbe_behavior_engine.git src/flexbe_behavior_engine
git clone https://github.com/FlexBE/flexbe_webui.git src/flexbe_webui
git -C src/flexbe_webui checkout 0b210dc
```

## 2. Build

```bash
cd ~/flexbe_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

After a change in a Python file of a state or behavior you do not need to build again, but you must restart FlexBE.

## 3. Start Gazebo and FlexBE

Start only one Gazebo and one FlexBE.

Terminal 1, Gazebo:

```bash
source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.sh
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_gazebo empty_world.launch.py
```

Terminal 2, FlexBE with the WebUI. It writes a log of every run to `~/robot_runs/flexbe_logs`:

```bash
cd ~/flexbe_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch flexbe_webui flexbe_full.launch.py log_enabled:=True log_folder:=~/robot_runs/flexbe_logs
```

The WebUI opens in its own window. You can also open http://localhost:8000 in a browser.

To stop them, press Ctrl+C in each terminal.

## 4. Run SquarePatrol

### By hand in the WebUI

1. Click **Load Behavior** and choose `SquarePatrol`.
2. Open **Runtime Control**.
3. Choose the autonomy level **Low** or **High**.
4. Click **Start Execution**.
5. At Low, click `done` after each forward move, 4 times. The last click starts Turn4.

> **Never click "Save Behavior".** The WebUI then writes the Python file of the behavior again and changes the code.

### With the script

Terminal 3. The script starts the behavior and also sends the approvals. It needs no human.

```bash
cd ~/flexbe_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
```

One run at High:

```bash
python3 process_mining/run_patrols.py high --out ~/robot_runs/runs.csv
```

One run at Low:

```bash
python3 process_mining/run_patrols.py low --out ~/robot_runs/runs.csv
```

Several runs, one after the other:

```bash
python3 process_mining/run_patrols.py high low high low --out ~/robot_runs/runs.csv
```

A High run takes about 45 seconds and a Low run about 67 seconds. The script stops at the first problem. Do not use the WebUI while it works.

Always use `--out`. Without it, the script adds your runs to the results in this repository.

## 5. Mine your own robot runs

You need at least 2 High and 2 Low runs from the script. FlexBE must write its logs to `~/robot_runs/flexbe_logs`, as in step 3.

```bash
cd ~/flexbe_ws
python3 process_mining/mine_robot.py --data ~/robot_runs
```

This writes event logs (`.csv` and `.xes`), rules and times to `~/robot_runs`. Finished runs that you started by hand do not belong in this folder: the script then stops with an error.

To calculate the results in this repository again:

```bash
python3 process_mining/mine_robot.py
```

## 6. Run the RL and rule mining scripts

These scripts need only Python, not ROS or Gazebo.

```bash
cd ~/flexbe_ws/process_mining
python3 rl_traces.py
python3 mine_rl.py
```

- `rl_traces.py` trains Q-learning and SARSA on a 4x12 cliff-walking grid (3 seconds on our PC). It also writes 3 large files that are not in Git.
- `mine_rl.py` mines Declare rules from these files (14 seconds). It needs `rl_traces.py` first.

The random numbers are fixed, so you get exactly the same results as in this repository.

## 7. Run the tests

```bash
source /opt/ros/humble/setup.bash
source ~/flexbe_ws/install/setup.bash
cd ~/flexbe_ws/src/flexbe_behaviors
python3 -m pytest test
cd ~/flexbe_ws/process_mining
python3 -m pytest tests
```

Expected: 49 passed and 1 skipped for the robot code, and 56 passed for process mining. The tests do not need Gazebo. Start them from these folders: from another folder the style test also checks other packages and fails.

## Results

### Task 3: repair of the robot code

The robot now stops while it waits for an approval and when the behavior is paused. `SquarePatrol` finished at Low and at High.

The turns were still timed then. Later they were changed to measured turns, and Turn4 was added. This table compares the two versions:

| | Timed turns (8 runs) | Measured turns (20 runs) |
|---|---|---|
| Average distance from start to end | 0.106 m | 0.006 m |
| Largest distance from start to end | 0.174 m | 0.011 m |
| Largest final direction error | not measured | 0.52 degrees |

With measured turns, all turns in the 20 runs were between 89.9 and 90.1 degrees.

### Task 4: Q-learning and SARSA

Each algorithm was trained 10 times with 3000 episodes. The robot in this grid world must reach a goal next to a cliff.

| | Q-learning | SARSA |
|---|---|---|
| Learned route | 13 steps, directly along the cliff | 15 or 17 steps, away from the cliff |
| Falls per episode after training | 0.354 | 0.036 |
| Average return after training | -52.2 | -21.3 |

Q-learning learns the shortest route, but it falls about 10 times as often. SARSA learns a longer and safer route.

### Task 5: rules from the RL logs

| Episodes after training | Q-learning | SARSA |
|---|---|---|
| Kept rules | 173 | 228 |
| Of these, forced by the map | 34 | 39 |
| Of these, also true for a random robot | 6 | 7 |
| Of these, learned | 133 | 182 |
| Strongest rules for this algorithm | 18 | 29 |

Examples:

- Q-learning: `Absence(MoveEast_TopRow)`. It almost never uses the top row.
- SARSA: `ChainResponse(MoveNorth_Start, MoveNorth_AboveStart)`. It goes straight up, away from the cliff.

All rules are in `process_mining/data/rules`.

### Task 6: rules and times from the robot logs

10 High and 10 Low runs, alternating, without resetting the robot. **A script sent all 40 approvals, not a human.**

| Average per run | High | Low |
|---|---|---|
| Active time | 44.4 s | 44.4 s |
| Waiting for approval | 0 s | 22.3 s |
| Total | 44.4 s | 66.7 s |

- The robot works equally long in both groups. Low is slower only because of the 4 approval waits.
- High and Low give the same 265 rules. **All of them come from the fixed program order.**

All files are in `process_mining/data/robot`. The logs of the old timed turns are in `old_timed_turns`.

## Limitations

**How to read the results**

- A script sent every approval in the Task 6 runs. It waits until the robot stood still for 5 seconds. The waiting times show the script, not how fast a human reacts.
- `SquarePatrol` has no branches, so only one order of steps is possible. The robot rules show that the robot followed the program. They do not show learned behavior.
- RL: "early" means the first 100 training episodes of each run.
- RL: the trained robot still takes a random action in 10% of its steps (epsilon 0.1). Without this, every episode would be the same.
- The RL part is a small grid world. It does not control the TurtleBot3.
- All robot runs were done in the Gazebo simulator, in an empty world.

**Not tested**

- A real TurtleBot3
- A world with obstacles. The robot does not look for obstacles.
- `SquarePatrol` at High, started by hand in the WebUI. High was only started by the script.
- A full Low run with all 4 clicks in the WebUI and the new Turn4. In the only manual run with Turn4, a script sent the last approval.
- The approval times of a human
- The `OperatorDecision` behavior. It also has no manifest file, so the WebUI cannot load it.
- `NavigateToWaypointState`. It needs Nav2, and no behavior uses it.
- The time limit of a turn in the simulator. It is only tested in an automatic test.
- Pausing during a forward move in the simulator. It is only tested in an automatic test.
- The "ROBOT MOVED" stop of `run_patrols.py` with a moving robot
- Opening the XES files in ProM. They do open in pm4py. They were not checked with the official XES schema.
- The `sudo apt` commands in step 1 on a new PC

**Known problems**

- `test_flake8` of the older package `my_flexbe_behaviors` fails.
- The FlexBE mirror once wrote "no state handled outcome" warnings in a manual run. We did not find the reason.
