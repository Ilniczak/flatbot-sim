# Will it carry?

**Can a home robot bring your mug to the kitchen? Find out before you buy the robot.**

**[Watch the robot in 3D](https://ilniczak.github.io/will-it-carry/)** · **[Try your own flat](https://ilniczak.github.io/will-it-carry/planner.html)** · [Film](media/film-en.mp4) · [Po polsku](README.pl.md)

[![The robot tips without ballast, then grips the mug and puts it on the island](media/robot.gif)](media/film-en.mp4)

*Click for the film (75 s, no sound). The flat is invented. No real robot has done this yet.*

This is a physics simulation. An [XLeRobot](https://github.com/Vector-Wangel/XLeRobot), two arms on a trolley, has to carry a mug from the dining table to the kitchen island. Motors, friction, gear play and sensor errors are simulated in [MuJoCo](https://mujoco.org). The robot finds the mug and the edges of the worktops in pictures from its own camera, with two small neural networks.

| | Trials that worked |
| --- | --- |
| Arms at their stock height | **0 of 60** |
| Arms 13 cm higher | **59 of 60** (95% interval 91% to 100%) |

What the simulation showed before any money was spent:

- **The arms sit too low.** From the stock height the arm cannot serve both the table (75 cm) and the island (92 cm).
- **Raised arms make it tip.** In a separate calculation the robot falls over when pulled forward with about 0.4 kg of force. With 7 kg of ballast low at the back it takes about 1.6 kg.
- **It needs a laser scanner** that the robot is not sold with, to know where it is.

## Try your own flat

[![The flat planner: a plan with the robot's route, the flat in 3D and the checks](media/planner-en.jpg)](https://ilniczak.github.io/will-it-carry/planner.html)

**[Open the planner](https://ilniczak.github.io/will-it-carry/planner.html)**, set the room's size and drag the furniture. It says at once whether the robot fits, finds a way and reaches. There is nothing to install, and what you draw stays in your browser.

How many trials work is for the simulation to say, and that runs on your computer. [Install it](#run-the-simulation), download `place.json` and `boxes.json` from the planner into a folder called `my-flat`, and run:

```bash
FLATBOT_PLACE=my-flat/place.json .venv/bin/python sim/evaluate.py --trials 20 --raise-arms 0.13
```

## Run the simulation

You need Git, Python 3.13 and Node 20.11 or newer. The commands are for macOS and Linux; on Windows use WSL.

```bash
git clone https://github.com/Ilniczak/will-it-carry
cd will-it-carry
python3 -m venv .venv && .venv/bin/pip install -r sim/requirements.txt
sh tools/fetch-robot.sh
npm run trials -- --trials 12 --raise-arms 0.13
```

`pip` installs the physics engine and `fetch-robot.sh` fetches the robot's shapes (19 MB) from the XLeRobot repository. In these trials the robot is told where the mug is, with an error.

To repeat the table above, where it looks for the mug with its camera (about 15 minutes):

```bash
npm install && npx playwright install chromium
npm run trials -- --trials 60 --first 91000 --raise-arms 0.13 --eyes
```

`npm test` runs the tests. `npm start` shows the web pages from your own copy, at `http://localhost:4173` for as long as it runs.

What each file does: **[how it works](docs/how-it-works.md)**. In Polish only: [a shopping and measuring list for the real robot](docs/lista-do-robota.md) and [how to set up the driver](docs/sterownik.md).

## What to be careful about

- **This is a simulation.** Friction between finger and mug, the masses and several sensor errors are estimates. The interval in the table covers chance only, not whether these guesses are right.
- The cart in the trials cannot tip; that was calculated separately in `flat/tip.py`, as one stiff body.
- The 13 cm riser is a plan. Nobody has printed or tested one, and no design for it is included here.
- The robot does not recognise people or animals. If you run the driver on a real machine, keep a hand on a switch that cuts the motors' power.
- The camera pictures are drawn, not taken. The networks in `robots/` were trained on drawn pictures of another flat, with its owner's permission; that flat is not public. The scripts here make their pictures in the invented flat, so training again gives different networks.
- Only seeing is learned. The movements are programmed.

## The other robot

A vacuum only has to fit. [Will it vacuum?](https://github.com/Ilniczak/will-it-vacuum) is a robot vacuum simulator in the browser: draw your flat, see whether the robot gets everywhere and what to move if it does not.

## Licence and credits

Project and simulation: **Dominik Ilnicki / Ilniczak**. The code is under the [MIT licence](LICENSE).

The robot is [XLeRobot](https://github.com/Vector-Wangel/XLeRobot) by its authors, Apache License 2.0, modified here. Work by others and its licences: [THIRD_PARTY.md](THIRD_PARTY.md). Much of the code was written with Claude Code.
