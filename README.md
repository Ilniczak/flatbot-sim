# flatbot-sim

**Could a home robot cope with this flat? A physics simulation that answers before anyone buys the robot.**

[Po polsku](README.pl.md)

[![The robot tips without ballast, then grips the mug and puts it on the island](media/robot.gif)](media/film-en.mp4)

*Click for the film (75 s, no sound). The flat is invented. No real robot has done this yet.*

An [XLeRobot](https://github.com/Vector-Wangel/XLeRobot), two arms on a trolley, has to carry a mug from the dining table to the kitchen island. Motors, friction, gear play and sensor errors are simulated in [MuJoCo](https://mujoco.org). The robot finds the mug and the edges of the worktops in pictures from its own camera, with two small neural networks.

| | Trials that worked |
| --- | --- |
| Arms at their stock height | **0 of 60** |
| Arms 13 cm higher | **59 of 60** (95% interval 91% to 100%) |

What the simulation showed before any money was spent:

- **The arms sit too low.** From the stock height the arm cannot serve both the table (75 cm) and the island (92 cm).
- **Raised arms make it tip.** In a separate calculation the robot falls over when pulled forward with about 0.4 kg of force. With 7 kg of ballast low at the back it takes about 1.6 kg.
- **It needs a laser scanner** that the robot is not sold with, to know where it is.

## See it

- **[Watch the robot in 3D](https://ilniczak.github.io/flatbot-sim/)**: a recorded trial. Watch the whole flat, follow the robot or look through its eyes.
- **[Try your own flat](https://ilniczak.github.io/flatbot-sim/planner.html)**: draw it and see whether the robot fits and reaches.

Both open in the browser, with nothing to install. To run the pages on your own computer you need Git and Node 20.11 or newer:

```bash
git clone https://github.com/Ilniczak/flatbot-sim
cd flatbot-sim
npm start
```

While that command is running, the pages are at `http://localhost:4173` on your computer only.

## Run the simulation

In the same folder (`git clone` above). You need Python 3.13, Node, and ImageMagick if you want to record or redraw the light.

```bash
python3 -m venv .venv && .venv/bin/pip install -r sim/requirements.txt
sh tools/fetch-robot.sh                                   # the robot's shapes, 19 MB, from the XLeRobot repository
npm install && npx playwright install chromium            # draws what the robot's camera sees

npm run trials -- --trials 12 --raise-arms 0.13           # told where the mug is, with an error
npm run trials -- --trials 60 --first 91000 --raise-arms 0.13 --eyes   # the table above; about 15 minutes with 3 jobs
npm test
```

## Try your own flat

Draw it in the **[flat planner](https://ilniczak.github.io/flatbot-sim/planner.html)**: set the room's size, drag the furniture, type exact measurements. The page shows the flat in 3D and says at once whether the robot fits, finds a way and reaches. It uses the same rules as the simulation (`sim/test_rules.py` compares the two). Nothing you draw leaves your browser.

How many trials work is for the simulation to say. Install it as above, download `place.json` and `boxes.json` from the planner into a folder called `my-flat`, and run:

```bash
FLATBOT_PLACE=my-flat/place.json .venv/bin/python sim/evaluate.py --trials 20 --raise-arms 0.13
```

You can also write the files by hand. `place.json` says where the table, the worktop and the starting point are. `boxes.json` lists everything solid as `[x0, x1, y0, y1, z0, z1]` in metres. The robot comes to the table heading along +x and to the worktop heading along +y, so the worktop's front has to be a quarter turn to the left of the table's. In your own flat the robot is told where the mug is, with an error; finding it with the camera (`--eyes`) also needs a drawing of the flat: see `flat/home.py` and `flat/camera.js`.

## How it works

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

`flat/` holds the invented flat, the recordings, the tipping calculation (`tip.py`) and the film (`film.js`, `film.mjs`). `robots/xlerobot.json` lists every physical value and sensor error with its range and source, and [robots/sources.md](robots/sources.md) the facts behind them.

In Polish only: [a shopping and measuring list for the real robot](docs/lista-do-robota.md) and [how to set up the driver](docs/sterownik.md).

## What to be careful about

- **This is a simulation.** Friction between finger and mug, the masses and several sensor errors are estimates. The interval in the table covers chance only, not whether these guesses are right.
- The cart in the trials cannot tip; that was calculated separately in `flat/tip.py`, as one stiff body.
- The 13 cm riser is a plan. Nobody has printed or tested one, and no design for it is included here.
- The robot does not recognise people or animals. If you run the driver on a real machine, keep a hand on a switch that cuts the motors' power.
- The camera pictures are drawn, not taken. The networks in `robots/` were trained on drawn pictures of another flat, with its owner's permission; that flat is not public. The scripts here make their pictures in the invented flat, so training again gives different networks.
- Only seeing is learned. The movements are programmed.

## Licence and credits

Project and simulation: **Dominik Ilnicki / Ilniczak**. The code is under the [MIT licence](LICENSE).

The robot is [XLeRobot](https://github.com/Vector-Wangel/XLeRobot) by its authors, Apache License 2.0, modified here. Work by others and its licences: [THIRD_PARTY.md](THIRD_PARTY.md). Much of the code was written with Claude Code.
