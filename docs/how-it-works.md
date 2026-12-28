# How it works

| File in `sim/` | Job |
| --- | --- |
| `task.py` | The program a real robot would run, a fixed sequence of steps. It gets measurements only. |
| `robot.py` | What stands between that program and the world: commands out, noisy measurements in. |
| `scene.py` | The flat, the robot and the mug as physical bodies. |
| `ways.py`, `arm.py` | Route planning and joint angles. |
| `trial.py`, `evaluate.py` | One random trial; many of them, with a 95% interval and the reasons for failures. |
| `referee.py` | Judges from the true state. Fails a trial for a mug dropped, pressed with over 60 N, tilted over 30° or left overhanging, and for a robot that hits anything with over 5 N. |
| `eyes.py`, `net.py` | The head camera's geometry, and the networks that find five points of the mug and the edge of a worktop. |
| `look_data.py`, `look_train.py`, `edge_look.py` | Make pictures and train the networks on them. |
| `real.py`, `parts.py`, `setup_robot.py` | A driver for the real robot and its step-by-step setup. **Not yet run on real hardware.** |
| `bench.py`, `test_real.py` | Stand-in hardware that answers byte by byte, and the tests of the driver on it. With pictures from the camera, 57 of 60 trials worked this way (seeds 92000 on). |

`flat/` holds the invented flat, the recordings, the tipping calculation (`tip.py`) and the film (`film.js`, `film.mjs`). `robots/xlerobot.json` lists every physical value and sensor error with its range and source, and [robots/sources.md](../robots/sources.md) the facts behind them. Recording a trial and redrawing the light of the flat also need ImageMagick.

## The files of a flat, by hand

The [planner](https://ilniczak.github.io/will-it-carry/planner.html) writes these files for you. `place.json` says where the table, the worktop and the starting point are. `boxes.json` lists everything solid as `[x0, x1, y0, y1, z0, z1]` in metres. The robot comes to the table heading along +x and to the worktop heading along +y, so the worktop's front has to be a quarter turn to the left of the table's. In your own flat the robot is told where the mug is, with an error; finding it with the camera (`--eyes`) also needs a drawing of the flat: see `flat/home.py` and `flat/camera.js`.
