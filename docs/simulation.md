# Starting the simulation

[Back to README](../README.md)

The simulation is `scripts/omnitec_stack_env.py`, run with Isaac Sim's own Python:

```bash
export ISAAC_SIM_DIR=~/IsaacSim-6.2/isaac-sim-standalone-6.2.0-linux-x86_64
$ISAAC_SIM_DIR/python.sh scripts/omnitec_stack_env.py [--scene stack|boxinbox] [--headless] [--namespace NAME] [--depth]
```

## Scenes

The **scene** decides which objects are built, and each task needs a particular scene:

| `--scene` | Objects | For tasks |
|---|---|---|
| `stack` (default) | red and blue 4 cm boxes | `gptgear_stackbox`, `gptgear_stackbox_twohand`, `gptgear_stackbox_wristcam` |
| `boxinbox` | red and green 4 cm boxes and an open-top tray | `gptgear_boxinbox` |

The scene stays the same until the sim stops. To switch to a task from the other scene, stop the sim
and start it again with the other `--scene`. If GPT-GEAR is run with a task whose scene does not match, it stops
at once with an error that names the `--scene` to use. See [tasks.md](tasks.md) for what each task asks.

## Options

| Option | Default | Meaning |
|---|---|---|
| `--scene` | `stack` | objects to build (table above) |
| `--headless` | off (GUI) | no window; slightly faster. Drop it to watch the robot. |
| `--namespace NAME` | `omnitec_bot` (or `$OMNITEC_ROS_NAMESPACE`) | ROS namespace of every topic, for [several sims](running.md#running-several-simulations) |
| `--seed N` | `0` | object layout shown at start-up only. Each episode resets the sim to its own seed over ROS, so you never need to restart the sim to change seeds. |
| `--physics-hz` | `120` | physics rate |
| `--save-usd PATH` | none | also export the built stage as USD |
| `--depth` | off | also publish each camera's depth image on `<camera>/depth` (`sensor_msgs/Image` 32FC1, metres to the image plane). GPT-GEAR does not use it; omni-GEAR's `isaacsim` env needs it. |

## Ready line

Start-up takes a minute or two. The sim is ready when it prints a line like:

```
[stack_env] ready: scene boxinbox, 14 dofs, topics under /omnitec_bot
```

On every reset it also prints the seed and the layout family (`boxes=front|centre|centre_side` for
stacking, `tray=...` for box in box).
