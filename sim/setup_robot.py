"""Setting up the real robot and starting it, step by step:  .venv/bin/python sim/setup_robot.py <krok>

Each step asks for what it needs, in Polish, and writes what it found to robots/real.json. sterownik.md tells what to do when.
The sums are kept apart from the asking, so that test_real.py can check them against the stand-in hardware.
"""
import json
import math
import os
import re
import sys
import time

import numpy as np

import arm
import eyes
import parts
from basics import BOXES, DT, FOLDED, FRONT, ISLAND, JOINTS, ROOT, TABLE, TICK, turned
from parts import CENTRE, SPEED, STATE, TORQUE, Bus, Fault, Lidar
from real import FILE, Real, load, missing
from task import SIDE, Failed, Fetch
from ways import Ways

# joint: angle and pose at one end, angle and pose at the other, and how far the measured travel may be from the expected one
ENDS = {
    "pan": (-1.92, "obrócone do oporu w lewo (patrząc tak jak robot)", 1.92, "obrócone do oporu w prawo", 0.12),
    "lift": (-0.174, "górna część ramienia opuszczona do przodu, do oporu", 3.32, "górna część ramienia odchylona do tyłu, do oporu", 0.12),
    "elbow": (-0.174, "łokieć wyprostowany do oporu", 3.14, "łokieć zgięty do oporu", 0.12),
    "wrist": (-1.658, "dłoń odgięta w górę do oporu", 1.658, "dłoń zgięta w dół do oporu", 0.12),
    "roll": (0.0, "szczęki otwierają się w pionie, ruchoma jest na górze", math.pi / 2, "szczęki leżą poziomo, ruchoma jest po prawej (patrząc tak jak robot)", 0.2),
    "jaw": (-0.17, "szczęki zamknięte do oporu", 1.75, "szczęki otwarte do oporu", 0.15),
}
HEAD = {
    "head_pan": (0.0, "kamera patrzy prosto przed siebie", math.pi / 2, "kamera patrzy dokładnie w lewo", 0.3),
    "head_tilt": (-math.pi / 4, "kamera patrzy 45 stopni w dół", 0.0, "kamera patrzy poziomo", 0.4),
}


def save(c, file=FILE):
    """One motor to a line, like the file that comes with the project."""
    s = json.dumps(c, indent=1, ensure_ascii=False)
    s = re.sub(r'\{\s+"bus": ("\w+"),\s+"id": (\d+),\s+"sign": (\S+),\s+"zero": (\S+)\s+\}', r'{"bus": \1, "id": \2, "sign": \3, "zero": \4}', s)
    s = re.sub(r"\[\s+([\d.,\s\-e]+?)\s+\]", lambda k: "[" + re.sub(r"\s+", " ", k[1]) + "]", s)
    with open(file + ".new", "w") as f:
        f.write(s + "\n")
    os.replace(file + ".new", file)


# -- the sums ---------------------------------------------------------------------------------------------------------------
def from_ends(low, high, a, b, slack, keep_low=False):
    """Direction and zero (in counts) of a motor that read `low` at angle a and `high` at angle b. None when the travel is not what it should be."""
    span = abs(high - low) * TICK
    if abs(span - (b - a)) > slack * (b - a):
        return None
    sign = 1 if high > low else -1
    at, q = (low, a) if keep_low else ((low + high) / 2, (a + b) / 2)
    return sign, round(at - sign * q / TICK, 1)


def refine(touched, prior=0.04, exact=0.003):
    """Corrections (rad) for pan, lift, elbow and wrist from places the closed finger tips touched.
    touched: [(the four joint angles as read, (x, y, z) from the arm's foot)]. Returns corrections, and the error left over in metres."""
    k = np.zeros(4)
    q, p = np.array([t[0][:4] for t in touched], float), np.array([t[1] for t in touched], float)
    miss = lambda k: np.concatenate([((np.array([arm.forward(a + k)[0] for a in q]) - p) / exact).ravel(), k / prior])
    for _ in range(12):
        e = miss(k)
        J = np.stack([(miss(k + d) - miss(k - d)) / 2e-4 for d in np.eye(4) * 1e-4], 1)
        k = k - np.linalg.solve(J.T @ J, J.T @ e)
    left = miss(k)[:-4].reshape(-1, 3) * exact
    return k, float(np.sqrt((left ** 2).sum(1).mean()))


def fit_camera(views, corners, lens, ahead=0.0):
    """Where the camera sits and how it is turned, from pictures of a chessboard lying on the table.
    views: [(pan, tilt, corners in the picture)]; corners: the same corners in the robot's frame. The board may lie a little askew.
    Returns the "camera" entries for real.json, and the error left over in pixels."""
    first, flat = corners[0].copy(), corners - corners[0]
    from real import Real as R
    cam = lambda k: type("", (), {"c": {"camera": dict(lens=k[:3], ahead_of_neck=ahead, pan=k[3], tilt=k[4], roll=k[5])}})()

    def miss(k):
        c, s, me, out = math.cos(k[7]), math.sin(k[7]), cam(k), []
        world = first + np.stack([c * flat[:, 0] - s * flat[:, 1], s * flat[:, 0] + c * flat[:, 1], flat[:, 2]], 1)
        for pan, tilt, px in views:
            got = eyes.project(world, R.lens(me, pan + k[3]), R.axes(me, pan, tilt))
            out.append(((got - [eyes.W / 2, eyes.H / 2]) * k[6] + [eyes.W / 2, eyes.H / 2] - px).ravel())
        return np.concatenate([*out, (k - start) / [0.1, 0.1, 0.1, 0.5, 0.5, 0.3, 0.2, 0.3]])
    start = np.array([*lens, 0, 0, 0, 1.0, 0], float)
    k = start.copy()
    for _ in range(25):
        e = miss(k)
        J = np.stack([(miss(k + d) - miss(k - d)) / 2e-5 for d in np.eye(8) * 1e-5], 1)
        k = k - np.linalg.solve(J.T @ J + 1e-9 * np.eye(8), J.T @ e)
    left = miss(k)[:-8].reshape(-1, 2)
    out = dict(lens=[round(float(v), 4) for v in k[:3]], pan=round(float(k[3]), 5), tilt=round(float(k[4]), 5), roll=round(float(k[5]), 5), zoom=round(float(k[6]), 4))
    return out, float(np.sqrt((left ** 2).sum(1).mean()))


def in_order(px, across, away):
    """Chessboard corners in one order whichever way OpenCV found them: left to right, and row by row from the robot outwards."""
    g = np.asarray(px, float).reshape(away, across, 2)
    if g[:, -1, 0].mean() < g[:, 0, 0].mean():
        g = g[:, ::-1]
    if g[-1, :, 1].mean() > g[0, :, 1].mean():
        g = g[::-1]
    return g.reshape(-1, 2)


# -- the machine ----------------------------------------------------------------------------------------------------------------
def plain():
    p = json.load(open(os.path.join(ROOT, "robots", "xlerobot.json")))
    return p, {k: p["physics"][k]["value"] for k in ("base_speed", "base_accel", "base_push")}


def flat():
    p, _ = plain()
    return Ways(BOXES, {**p, "height": p["height"] + 0.13})


def buses(c):
    return {b: Bus(parts.open_port(c["ports"][b], 1_000_000, 0.01), b) for b in ("one", "two")}


def connect(c, lidar=True, see=True):
    finder = edges = camera = None
    if see:
        from net import EdgeFinder, Finder
        finder, edges = Finder(), EdgeFinder()
        blank = np.zeros((eyes.H, eyes.W, 3))
        finder(blank), edges(blank)                                     # the first picture takes seconds; better now than on the way
        k = c["camera"]
        camera = parts.Camera(c["ports"]["camera"], k["zoom"], k["delay"], k["focus"])
    r = Real(c, plain()[1], buses(c), Lidar(parts.open_port(c["ports"]["lidar"], 460800, 0)) if lidar else None, camera, finder, edges)
    r.watch()
    return r


def glide(r, side, goal, s=4.0):
    """All joints of an arm to `goal`, gently."""
    start = r.want[side].copy()
    s = max(s, 1.6 * np.abs(np.asarray(goal) - start).max() / 0.8)
    for k in range(1, round(s / DT) + 1):
        u = k * DT / s
        u = min(1.0, u)
        q = start + (np.asarray(goal) - start) * u * u * (3 - 2 * u)
        r.aim(side, q[:5], q[5])
        r.drive(0, 0)
        r.tick()


def rest(r, s):
    for _ in range(round(s / DT)):
        r.drive(0, 0)
        r.tick()


def number(ask, text, key=None):
    while True:
        try:
            return float(ask(text, key).replace(",", "."))
        except ValueError:
            print("  To nie jest liczba. Jeszcze raz.")


# -- the steps ------------------------------------------------------------------------------------------------------------------
def ports(c, ask):
    """porty: znajdź, co jest podłączone do którego gniazda"""
    from serial.tools import list_ports
    for k in list_ports.comports():
        if k.vid is None:
            continue
        try:
            b = Bus(parts.open_port(k.device, 1_000_000, 0.01))
            ids = [i for i in range(1, 13) if b.there(i)]
            volts = parts.state(b.read(ids[0], STATE, 15))["volts"] if ids else 0
            b.port.close()
        except (OSError, Fault):
            ids = []
        if ids:
            which = "one" if 7 in ids and 9 not in ids else "two" if 9 in ids else None
            print(f"{k.device}: serwa {ids}, zasilanie {volts} V" + ("" if which else ". Nie wiem, który to łańcuch: brakuje serw 7-8 (głowa) albo 9-10 (koła)."))
            if which:
                c["ports"][which] = k.device
            continue
        try:
            p = parts.open_port(k.device, 460800, 0.5)
            p.write(Lidar.STOP)
            time.sleep(0.1)
            p.reset_input_buffer()
            p.write(b"\xa5\x52")                                        # how are you?
            if p.read(7)[:2] == b"\xa5\x5a":
                c["ports"]["lidar"] = k.device
                print(f"{k.device}: lidar")
            p.close()
        except OSError:
            pass
    left = [k for k in ("one", "two", "lidar") if not c["ports"][k]]
    print("Brakuje: " + ", ".join({"one": "łańcuch lewego ramienia i głowy", "two": "łańcuch prawego ramienia i kół", "lidar": "lidar"}[k] for k in left) if left else "Jest wszystko.")


def zeros(c, ask, lines=None):
    """zera: kierunki i zera silników, z ruchu od oporu do oporu (silniki są luźne, poruszasz ręką)"""
    lines = lines or buses(c)
    groups = [(f"{s}_{j}", ENDS[j]) for s in ("left", *(["right"] if c["right_arm"] else [])) for j in JOINTS] + list(HEAD.items())
    for k, _ in groups:
        lines[c["motors"][k]["bus"]].write(c["motors"][k]["id"], TORQUE, (0,))
    ask("Podeprzyj ramiona: silniki są teraz luźne. Ustaw każdy przegub mniej więcej w połowie jego ruchu, głowę lekko w lewo i w dół. Enter", ("middle", None))
    for k, _ in groups:
        b, i = lines[c["motors"][k]["bus"]], c["motors"][k]["id"]
        b.write(i, parts.LOCK, (0,))
        b.write(i, TORQUE, (CENTRE,))                                   # so that the count does not run past its end within the travel
        b.write(i, parts.LOCK, (1,))
        if abs(parts.state(b.read(i, STATE, 15))["at"] - 2048) > 40:
            raise Fault(f"{k}: servo {i} did not take its middle")
    name = {"left": "lewe ramię", "right": "prawe ramię", "head": "głowa"}
    for k, (a, low, b, high, slack) in groups:
        m = c["motors"][k]
        at = lambda: parts.state(lines[m["bus"]].read(m["id"], STATE, 15))["at"]
        while True:
            ask(f"{name[k.split('_')[0]]}, serwo {m['id']}: {low}. Enter", (k, a))
            u = at()
            ask(f"{name[k.split('_')[0]]}, serwo {m['id']}: {high}. Enter", (k, b))
            got = from_ends(u, at(), a, b, slack, k.endswith("jaw"))
            if got:
                break
            print(f"  Ruch wyszedł {abs(at() - u) * TICK * 57.3:.0f} stopni, a powinien ok. {(b - a) * 57.3:.0f}. Powtórz ten przegub.")
        m["sign"], m["zero"] = got
    print("Gotowe. Teraz krok „punkty”.")


def touch(c, ask, lines=None):
    """punkty: poprawka zer lewego ramienia, z dotykania palcami zmierzonych punktów"""
    lines = lines or buses(c)
    ms = [c["motors"][f"left_{j}"] for j in JOINTS[:4]]
    for j in JOINTS:
        m = c["motors"][f"left_{j}"]
        lines[m["bus"]].write(m["id"], TORQUE, (0,))
    print("Szczęki zamknięte. Zmierz każdy punkt od osi, wokół której obraca się podstawa lewego ramienia: do przodu, w lewo (w prawo z minusem) i w górę od spodu podstawy (w dół z minusem), w cm.")
    got = []
    for n in range(8):
        p = [number(ask, f"Punkt {n + 1} z 8, {w}, cm: ", ("point", n, i)) / 100 for i, w in enumerate(("do przodu", "w lewo", "w górę"))]
        ask("Dotknij punktu czubkami palców, dłoń za każdym razem inaczej pochylona. Enter", ("touch", n))
        got.append(([(parts.state(lines[m["bus"]].read(m["id"], STATE, 15))["at"] - m["zero"]) * m["sign"] * TICK for m in ms], p))
    k, left = refine(got)
    print(f"Poprawki: {np.round(np.degrees(k), 2).tolist()} stopni, zostaje błąd {left * 1000:.1f} mm.")
    if left > 0.008 or np.abs(k).max() > 0.12:
        print("  To za dużo, nic nie zapisuję. Sprawdź pomiary punktów i zrób krok „zera” od nowa.")
        return "bad"
    for m, d in zip(ms, k):
        m["zero"] = round(m["zero"] - m["sign"] * d / TICK, 1)


def wheels(c, ask, r=None):
    """kola: kierunek kół, długość metra i pełnego obrotu"""
    lines = r.buses if r else buses(c)
    for k, name in (("wheel_left", "LEWE"), ("wheel_right", "PRAWE")):
        m = c["motors"][k]
        b = lines[m["bus"]]
        b.write(m["id"], TORQUE, (0,))
        b.set_for_good(m["id"], parts.MODE, (1,))
        ask(f"Unieś wózek, żeby koła się nie stykały z podłogą. Zakręci się koło {name}. Enter", (k, "go"))
        b.write(m["id"], parts.ACCEL, (20,))
        b.write(m["id"], SPEED, (0, 0))
        b.write(m["id"], TORQUE, (1,))
        b.write(m["id"], SPEED, parts.unsigned(600, 15))
        (r.clock if r else time).sleep(0.8)
        b.write(m["id"], SPEED, (0, 0))
        m["sign"] = 1 if ask("Kręciło się tak, jak do jazdy naprzód? t/n: ", (k, "sign")).strip().lower().startswith("t") else -1
    guess = c["wheels"]["track"] or 0.45
    c["wheels"].update(track=guess, idle_amps=0.0)
    if r is None:
        for b in lines.values():
            b.port.close()
        r = connect(c, lidar=False, see=False)
    else:
        r.wheel = None
    ask("Postaw robota na podłodze, 2 m wolnego miejsca z przodu, i zaznacz przód wózka. Ręka na wyłączniku. Enter", ("floor", None))
    r.wake()
    begin, amps = r.where(), []
    try:
        until = r.time + 15
        while np.hypot(*(r.where() - begin)[:2]) < 1.0:
            if r.time > until or r.push() >= 1:
                raise Failed("koła nie kręcą się tak, jak trzeba")
            r.drive(0.15, 0)
            r.tick()
            amps.append(max(r.s[k]["amps"] for k in ("wheel_left", "wheel_right")))
        rest(r, 1.5)
        went = np.hypot(*(r.where() - begin)[:2])
        far = number(ask, "Ile cm przejechał? ", ("far", None)) / 100
        begin, turn, was = r.where()[2], 0.0, r.where()[2]
        ask("Zaznacz, w którą stronę patrzy. Obróci się w miejscu dwa razy w lewo. Enter", ("mark", None))
        until = r.time + 45
        while turn < 4 * math.pi:
            if r.time > until or r.push() >= 1:
                raise Failed("koła nie kręcą się tak, jak trzeba")
            r.drive(0, 0.6)
            r.tick()
            turn, was = turn + turned(r.where()[2] - was), r.where()[2]
            amps.append(max(r.s[k]["amps"] for k in ("wheel_left", "wheel_right")))
        for _ in range(75):
            r.drive(0, 0)
            r.tick()
            turn, was = turn + turned(r.where()[2] - was), r.where()[2]
        more = number(ask, "O ile stopni minął zaznaczony kierunek (w lewo plus, zabrakło: minus)? ", ("turn", None))
    finally:
        r.halt()
    k = c["wheels"]["radius"] * far / went
    c["wheels"].update(track=round(guess * k / c["wheels"]["radius"] * turn / (4 * math.pi + math.radians(more)), 4), radius=round(k, 5), idle_amps=round(float(np.percentile(amps, 90)), 3))
    print(f"Koło ma promień {k * 100:.2f} cm, rozstaw {c['wheels']['track'] * 100:.1f} cm, prąd przy zwykłej jeździe {c['wheels']['idle_amps']} A.")


def camera(c, ask):
    """kamera: gdzie jest i dokąd patrzy, z szachownicy leżącej na stole"""
    import cv2
    across, away, size = 9, 6, number(ask, "Szachownica 10 na 7 pól, dłuższy bok w poprzek. Bok jednego pola w cm: ") / 100
    c["camera"].update(lens=c["camera"]["lens"] or [0.127, 0.0, 1.301], pan=0.0, tilt=0.0, roll=0.0, zoom=1.0)
    high = number(ask, "Wysokość szachownicy nad podłogą, cm: ") / 100
    x = FRONT + number(ask, "Od przodu wózka do bliższego lewego wewnętrznego rogu, cm: ") / 100
    y = number(ask, "Ten sam róg w lewo od środka wózka (w prawo: minus), cm: ") / 100
    board = np.array([[x + i * size, y - j * size, high] for i in range(away) for j in range(across)])
    r = connect(c, lidar=False)
    views = []
    try:
        r.wake()
        rest(r, 0.5)
        for dx, dy in ((0, 0), (0.1, 0.12), (0.1, -0.12), (-0.08, 0.12), (-0.08, -0.12), (0, 0.15), (0, -0.15)):
            r.turn_head(board.mean(0) + [dx, dy, 0])
            was, raw = r.frame(r.clock.monotonic() + 0.1)
            grey = cv2.cvtColor(raw.astype(np.uint8), cv2.COLOR_RGB2GRAY)
            ok, px = cv2.findChessboardCorners(grey, (across, away))
            if ok:
                px = cv2.cornerSubPix(grey, px, (5, 5), (-1, -1), (3, 30, 0.01))
                views.append((was[3], was[4], in_order(px, across, away)))
    finally:
        r.halt()
        r.camera.close()
    if len(views) < 4:
        print(f"Szachownicę widać tylko na {len(views)} z 7 zdjęć. Popraw światło albo położenie i powtórz.")
        return "bad"
    got, left = fit_camera(views, board, c["camera"]["lens"], c["camera"]["ahead_of_neck"])
    print(f"Kamera: {got}, zostaje błąd {left:.2f} piksela.")
    if left > 2:
        print("  To za dużo, nic nie zapisuję. Sprawdź wymiary i czy szachownica leży płasko.")
        return "bad"
    c["camera"].update(got)


def furniture(c, ask):
    """meble: wysokość stołu i wyspy"""
    for k, name, plan in (("table", "stołu", TABLE["height"]), ("island", "wyspy", ISLAND["height"])):
        h = number(ask, f"Wysokość {name} w cm, z dokładnością do 3 mm (w planie {plan * 100:.1f}): ", (k, None)) / 100
        if abs(h - plan) > 0.06:
            print("  To o ponad 6 cm inaczej niż w planie. Sprawdź jeszcze raz; nie zapisuję.")
            return "bad"
        c["furniture"][k] = round(h, 4)


def found(r, w):
    """Where the scanner says the robot stands, or None: three looks have to agree."""
    got = []
    for _ in range(3):
        rest(r, 0.3)
        got.append(w.place(r.scan(), r.where()))
    if any(g is None for g in got) or np.ptp(np.array(got), 0).max() > 0.05:
        return None
    return np.median(got, 0)


def place(c, ask, r=None, w=None):
    """gdzie: czy lidar rozpoznaje mieszkanie; robot stoi na miejscu startu"""
    r, w = r or connect(c, see=False), w or flat()
    try:
        r.wake()
        rest(r, 3.0)
        at = found(r, w)
    finally:
        r.halt()
    if at is None:
        print("Nie rozpoznaję miejsca. Sprawdź, czy robot stoi na starcie i czy nic nie zasłania lidaru.")
    else:
        d = at - r.where()
        print(f"Robot stoi w x = {at[0]:.2f} m, y = {at[1]:.2f} m, kierunek {math.degrees(at[2]):.0f} stopni. Od zaznaczonego startu: {np.hypot(*d[:2]) * 100:.0f} cm i {abs(math.degrees(turned(d[2]))):.0f} stopni.")
    return at


def mug(c, ask, r=None):
    """kubek: gdzie robot widzi kubek; stoi przy stole i nic nie rusza poza głową"""
    r = r or connect(c, lidar=False)
    try:
        r.wake()
        rest(r, 0.3)
        got = [r.look(np.array([0.6, 0.0, c["furniture"]["table"] + 0.05]), c["furniture"]["table"]) for _ in range(6)]
    finally:
        r.halt()
    got = [g for g in got if g is not None]
    if not got:
        print("Nie widzę kubka.")
        return None
    k = np.median(got, 0)
    print(f"Kubek: {(k[0] - FRONT) * 100:.1f} cm przed wózkiem, {k[1] * 100:+.1f} cm w lewo, wysokość {k[3] * 100:.1f} cm, średnica {k[4] * 200:.1f} cm, ucho w kierunku {math.degrees(k[5]):.0f} stopni.")
    return k


class Hand(Fetch):
    """The grip alone: the cart stays where it is."""

    def stand_right(self, way):
        raise Failed("kubek poza zasięgiem ramienia: przysuń go albo wózek")
        yield

    def run(self):
        self.note("look for mug")
        seen = []
        at = yield from self.see()
        for _ in range(5):
            k = self.r.ahead(self.table["height"], 0.03)
            if k is not None:
                seen.append(k)
            yield
        if not seen:
            raise Failed("nie widzę krawędzi stołu: wózek ma stać na wprost, ok. 3 cm od niej")
        self.edge = np.median(seen) + FRONT
        self.choose_slope(at[0] - self.edge)
        yield from self.ready()
        yield from self.pick()
        self.note("hold")
        yield from self.wait(2.0)
        self.note("put back")
        yield from self.reach_to(self.tip - [0, 0, 0.055], 0.05)
        yield from self.let_go()
        yield from self.reach_to(self.tip + [0, 0, 0.05], 0.08)
        self.note("done")


def ready(r, ask):
    """Both arms folded, with the person's consent."""
    r.wake()
    for s in r.sides:
        if np.abs(r.joints(s) - FOLDED[s])[:5].max() > 0.5:
            r.limp()
            ask("Silniki są luźne. Złóż ramiona: pionowo, nad wózkiem, obrócone na zewnątrz, szczęki zamknięte. Enter", ("fold", s))
            r.read()
            if any(np.abs(r.joints(k) - FOLDED[k])[:5].max() > 0.5 for k in r.sides):
                raise Failed("ramiona nie są złożone")
            r.wake()
            break
    for s in r.sides:
        glide(r, s, FOLDED[s], 2.0)


def go(r, job, limit):
    """Run a job to its end. Returns what went wrong, or None. Whatever happens, the wheels are stopped afterwards."""
    last, begin, said = None, r.time, None
    try:
        for _ in job.run():
            r.tick()
            if job.step != last:
                last = job.step
                print(f"  {r.time - begin:6.1f} s  {last}", flush=True)
            if r.time - begin > limit:
                raise Failed("trwa za długo")
    except (Failed, Fault) as e:
        said = f"{job.step}: {e}"
    except KeyboardInterrupt:
        said = f"{job.step}: zatrzymane z klawiatury"
    finally:
        r.halt()
    return said


def end(r, ask, said):
    print("Udało się." if not said else f"PRZERWANE: {said}")
    ask("Ramiona trzymają dalej. Zabierz kubek, podeprzyj ramiona i naciśnij Enter: silniki się wyłączą.", ("end", None))
    r.limp()
    if r.lidar:
        r.lidar.stop()
    return said


def grip(c, ask, r=None):
    """chwyt: podnieś kubek i odstaw go w to samo miejsce, wózek stoi"""
    r = r or connect(c, lidar=False)
    r.pose[:] = 0
    try:
        ready(r, ask)
        ask("Wózek na wprost stołu, 3 cm od krawędzi, kubek 10-17 cm od krawędzi, na wprost lewego ramienia. Ręka na wyłączniku. Enter", ("grip", None))
    except BaseException:
        r.halt()
        raise
    return end(r, ask, go(r, Hand(r, None, {"edge_x": FRONT + 0.03, "y": r.foot[1], "height": c["furniture"]["table"]}, {**ISLAND, "height": c["furniture"]["island"]}), 150))


def run(c, ask, r=None, w=None):
    """jedz: całe zadanie, kubek ze stołu na wyspę"""
    r, w = r or connect(c), w or flat()
    try:
        ready(r, ask)
        rest(r, 2.5)
        at = found(r, w)
        if at is None or np.hypot(*(at - r.where())[:2]) > 0.3 or abs(turned(at[2] - r.where()[2])) > 0.25:
            raise Failed("lidar nie rozpoznaje miejsca startu. Ustaw robota na znaku i sprawdź krokiem „gdzie”")
        ask("Miejsce rozpoznane. Droga wolna, nikogo obok, ręka na wyłączniku? Enter rusza", ("start", None))
    except (Failed, Fault) as e:
        r.halt()
        return end(r, ask, str(e))
    except BaseException:
        r.halt()
        raise
    r.stand(at - r.where())
    return end(r, ask, go(r, Fetch(r, w, {**TABLE, "height": c["furniture"]["table"]}, {**ISLAND, "height": c["furniture"]["island"]}), 300))


STEPS = {"porty": ports, "zera": zeros, "punkty": touch, "kola": wheels, "meble": furniture, "kamera": camera, "gdzie": place, "kubek": mug, "chwyt": grip, "jedz": run}
WRITES = ("porty", "zera", "punkty", "kola", "meble", "kamera")
NEEDS = {"zera": ("ports.one", "ports.two"), "punkty": ("ports.one", "ports.two", "motors.left"), "kola": ("ports.one", "ports.two", "motors.left", "motors.right", "motors.head"), "kamera": ("ports", "motors", "wheels"), "gdzie": ("ports", "motors", "wheels"),
         "kubek": ("ports", "motors", "camera", "wheels", "furniture"), "chwyt": ("ports", "motors", "camera", "wheels", "furniture"), "jedz": ("",)}


def main(argv):
    if len(argv) != 1 or argv[0] not in STEPS:
        print("Kroki, w tej kolejności:\n" + "\n".join(f"  {f.__doc__}" for f in STEPS.values()))
        return 2
    c, step = load(), argv[0]
    left = [k for k in missing(c) if k.startswith(NEEDS.get(step, ("-",)))]
    if left:
        print("Najpierw wcześniejsze kroki. Brakuje: " + ", ".join(left))
        return 2
    try:
        out = STEPS[step](c, lambda text, key=None: input(text + " "))
    except (Fault, Failed) as e:
        print(f"PRZERWANE: {e}")
        return 1
    except KeyboardInterrupt:
        print("\nPrzerwane, nic nie zapisane.")
        return 1
    if step in WRITES and out != "bad":
        save(c)
        print(f"Zapisane w {os.path.relpath(FILE, ROOT)}.")
    return 0 if step in WRITES or not isinstance(out, str) else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
