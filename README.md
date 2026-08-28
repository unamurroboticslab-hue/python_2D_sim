# python_2D_sim

A lightweight 2D multi-robot simulator for e-puck robots, developed at the University of Namur for swarm robotics research and for teaching students how to work with robots and robot swarms.

The simulator models a population of differential-drive e-puck robots in a bounded arena with obstacles. Each robot carries a ring of infrared proximity sensors, a downward-facing floor sensor and a short-range communication device. Experiments are described entirely in JSON, so a new scenario needs no change to the code. Runs can be executed headless in parallel across trials, or watched live in a 3D OpenGL window.

## Requirements

- Python 3.14 or newer (see [Known issues](#known-issues), the code does not currently import on earlier versions)
- numpy
- PyQt6, PyOpenGL and PyOpenGL_accelerate for the graphical mode

## Installation

Create a virtual environment inside the project directory:

```bash
python -m venv venv
```

Activate it.

```bash
source venv/bin/activate      # Linux and macOS
venv\Scripts\activate         # Windows
```

Install the dependencies:

```bash
pip install -r requirements.txt
```

Deactivate with `deactivate` when you are finished.

## Running

Headless, which is the mode to use for batches of trials:

```bash
python main.py -file json_files/experiment_1.json
```

With the graphical viewer:

```bash
python main.py -file json_files/experiment_1.json -viewing true
```

Override the random seed stored in the JSON file:

```bash
python main.py -seed 26265 -file json_files/experiment_1.json
```

Arguments can be abbreviated to `-s`, `-f` and `-v`. Full list with `python main.py -h`.

In headless mode the trials are distributed over a `ProcessPoolExecutor`, so a 30-trial experiment uses as many cores as are available. The graphical mode runs a single trial at a time through the Qt event loop.

## Project layout

```
main.py                 Entry point, argument parsing, headless and graphical dispatch
EXP/experiment.py       Exp class, trial lifecycle and the per-step update loop
WORLD/shapes.py         Geometry primitives, arenas, obstacles, differential-drive base class
WORLD/epuck.py          Epuck_robot, robot dimensions and all robot-world interactions
SENSORS/ir_sensors.py   Ring of infrared proximity sensors and ray-casting against the world
SENSORS/fl_sensors.py   Downward-facing floor colour sensor
SENSORS/communication.py Short-range robot-to-robot communication
CONTROL/fsm.py          Finite state machine controller, correlated random walk with obstacle avoidance
GRAPHICS/interface.py   Qt main window and controls
GRAPHICS/viewer.py      OpenGL viewport and camera
GRAPHICS/engine.py      Render loop
json_files/read_json.py Parsers that turn an experiment JSON file into simulation objects
json_files/experiment_1.json  Worked example experiment
```

### The simulation loop

One iteration of `Exp.engine` does two things, in order. `update_positions` asks each robot's controller for a pair of wheel outputs given its current infrared readings, then applies the differential-drive kinematics. `update_sensors` resets every sensor, then recomputes robot-robot, robot-wall, robot-cylinder and robot-cuboid interactions for each robot in turn.

### The default controller

`CONTROL/fsm.py` implements a correlated random walk. The robot moves forward for a randomised number of steps, then turns on the spot by an angle drawn from a wrapped Cauchy distribution with concentration `rho`. Higher `rho` gives straighter trajectories, `rho` near zero approaches Brownian motion. Any infrared reading below 0.1 on a sensor other than the two rear ones interrupts the walk and triggers a turn away from the obstacle.

To write your own controller, replace the `Fsm` instance constructed in `WORLD/epuck.py` with a class exposing `update(ir_readings) -> [left, right]` and `reset()`.

## Experiment configuration

An experiment file is a JSON object with an `experiment` list of five blocks. **The blocks are read by position, so the order must be preserved**: `duration`, `arena`, `round_obstacle`, `cuboid_obstacle`, `e_pucks`.

| Block | Contents |
| --- | --- |
| `duration` | `num_trials`, `num_iterations`, `seed`, `delta_t(ms)` |
| `arena` | Either a round or a square perimetral wall. Leave the unused one as `[[]]`. Includes floor tile sizes and colour. |
| `round_obstacle` | Cylinders, one row per obstacle: position, radius, height, rotation, colour |
| `cuboid_obstacle` | Boxes, one row per obstacle: position, length, width, height, rotation, colour |
| `e_pucks` | One row per robot: starting position, starting rotation, colour |

The key name in each block spells out the column order, for example `[x,y,z,radius,height,rx,ry,rz,colour]`. All distances are in metres and all angles in radians. The supplied `experiment_1.json` places six robots in a 2 m by 2 m square arena with one cylinder and one cuboid, and runs 30 trials of 2000 iterations at a 100 ms timestep.

## Known issues

These are known and are on the development list. They are documented here so students do not lose time on them.

1. **The code requires Python 3.14.** `SENSORS/communication.py` annotates a parameter with `Cylinder` without importing that name. On Python 3.13 and earlier the annotation is evaluated at import time and raises `NameError`. Python 3.14 defers annotation evaluation, which is why the code runs there.
2. **`-viewing` accepts any value as true.** The flag is parsed with `type=bool`, and `bool("false")` is `True`. Omit the flag entirely to run headless.
3. **PyQt6 is imported even in headless mode.** `main.py` imports Qt at module level, so a compute server without Qt installed cannot run batches.
4. **Collisions are reported, not resolved.** Robot-robot and robot-obstacle overlaps print a message and the simulation continues with the robots interpenetrating.
5. **Communication is incomplete.** `Comm.update_comm` sets an opinion but nothing reads it, and `Comm.reset_comm` takes an argument that no caller supplies.
6. **Experiment blocks are positional.** Reordering the five blocks in a JSON file silently produces the wrong scenario rather than an error.

## Licence

Licensing is still to be decided. Until a licence file is added, all rights are reserved by the authors. Students on the course may use and modify the code for coursework.

## Citation

If this simulator supports work you publish, please cite it. A `CITATION.cff` file will be added once the licence and author list are settled.
