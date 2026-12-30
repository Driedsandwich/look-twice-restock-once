# Look Twice Restock Once

Boxes in front of a shelf hide some slots from a fixed camera. This program sends a robot dog to look at those slots from other places. It writes a restock ticket only for a slot that looks empty in a photo. If the program cannot read a slot in any photo, that slot stays `unknown`.

![The result of the demo: A2 is in stock and gets no ticket, A3 is empty and gets a restock ticket, A1 is unknown and is left for a person](docs/result.png)

Video (72 seconds, captions, no sound): https://youtu.be/tUqaosV5rek

## Try it without a robot

You need Python 3.10 or later and Pillow. The check itself does not use an account or a network. Run the commands from this folder, in a virtual environment if you like.

```
pip install pillow
python restock.py examples/three-doubts
```

In this saved run, the fixed camera's photo leaves three slots unread. The result has one ticket. The exit code is 3, because A1 stays `unknown`.

| Slot | Fixed camera | Robot's photo | Result |
|---|---|---|---|
| A1 | blocked | still behind a box in all three | `unknown` |
| A2 | blocked | product is there | no ticket |
| A3 | blocked | empty | restock |

There is a saved run of a second shelf too, with other slots, products and boxes. There the fixed camera's photo leaves four slots unread, and one photo from the robot settles all four. The result has two tickets and the exit code is 0.

```
python restock.py examples/second-shelf
```

| Slot | Fixed camera | Robot's photo | Result |
|---|---|---|---|
| T1 | empty | not needed | restock |
| L2, L3, M2 | blocked | product is there | no ticket |
| M3 | blocked | empty | restock |

The photos in `examples/` come from two runs in Cyberwave MuJoCo simulations. In those runs, this program chose the stops and walked a Unitree Go2 to them. We set the scenes up so that only A3 is empty on the first shelf, and only T1 and M3 on the second.

## Run it in a Cyberwave simulation

You need a Cyberwave account and an environment with no real devices attached. That environment needs a Unitree Go2 named `dog`, a camera named `ceiling-cam`, and your shelf. A simulation uses credits.

The files in `examples/` fit our own two shelves, and their 3D files are not in this repository. Make a folder for your shelf first, as the next section shows. In the command below it is `my-shelf`. `ENVIRONMENT_ID` is the environment's `uuid` in the Cyberwave Python SDK.

```
pip install cyberwave==0.7.8 pillow
read -rs CYBERWAVE_API_KEY && export CYBERWAVE_API_KEY   # paste the key; it is not shown or kept in the history
python simulate.py my-shelf ENVIRONMENT_ID saved-run --spend-credits
```

It prints the result in the same format as `restock.py` and ends the simulation. If it cannot confirm that the simulation has ended, it says so on stderr. Then stop the simulation in Cyberwave, because it may still use credits. `--limit` sets how long each simulation may run. The default is 400 seconds. After a restart, the second simulation gets the same time. Use an environment where no other simulation is running, and run one copy of the script at a time. A new run can give a different result.

The folder `saved-run` holds the photos, `photos.json`, and copies of the three files that describe the shelf. Running `python restock.py saved-run` reads the photos again without the robot. If a run stopped halfway, this can still give a result from the photos saved so far. It needs `photos.json` and at least the fixed camera's photo.

### Your own shelf

Copy `shelf.json` and `stock.json` from `examples/three-doubts` into a new folder, `my-shelf`, and edit them. In `shelf.json`, `slots`, `camera` and `viewpoints` say where the slots, the fixed camera and the stops are, in metres and radians. `robot` says where the robot starts and what its camera can see. `occluders` can stay empty. In `stock.json`, each slot has the name of its product.

Next, take photos of the full shelf and the empty shelf with no boxes in the way, once with the fixed camera and once with the robot at each viewpoint. This repository has no script for taking these photos. `simulate.py` and `live.py` show how to connect to the robot, walk it and get a photo. Then learn the colours from these photos. The code below shows one viewpoint. Add an entry for each of the others.

```python
import json
import look

shelf = json.load(open("my-shelf/shelf.json"))
colours = {
    # The fixed camera does not move, so its aim needs no slack.
    "camera": look.learn(full, empty, shelf["camera"], shelf["slots"], wobble=0),
    # One entry for each viewpoint. The views say where the robot really stood.
    "views": {"left": look.learn(full_left, empty_left, view, shelf["slots"], empty_view)},
}
with open("my-shelf/colours.json", "w") as file:
    json.dump(colours, file)
```

- `full` and `empty` are the fixed camera's photos. `full_left` and `empty_left` are the robot's photos from the viewpoint `left`. Load them as Pillow RGB images.
- `view` and `empty_view` say where the robot's camera was for `full_left` and `empty_left`. Get each one with `live.eye_view(dog.get_pose(), live.GO2_EYE)` when you take the photo. `dog` is the Go2's twin in the Cyberwave Python SDK.

We have done this for two shelves, both our own.

## For scripts and AI agents

- Output: one JSON object on stdout.
- `slots` gives one word for each slot: `present` (the fixed camera saw the product), `hidden` (the fixed camera could not read the slot, but a robot photo shows the product), `empty` (restock it) or `unknown`.
- `restock` holds the tickets. Each ticket has a `slot` and a `sku`, the product's name from `stock.json`.
- `unknown` lists the slots that could not be read in any photo of this run.
- `evidence` names the photo that each answer came from: `camera` or the viewpoint. It is `null` for an `unknown` slot. Each slot is decided by the first photo in which it can be read. Later photos do not change it.
- `visits` lists the stops in order. `arrived` is true if the stop gave a photo. `settled` lists the slots that this photo decided.
- `camera_only_alerts` lists every slot that the fixed camera did not see in stock. `false_alarms_avoided` lists those of them that turned out to be in stock. Neither is a list of tickets.
- Exit code 0 means every slot was read. 3 means some slots are `unknown`. The tickets are valid with both.
- Exit code 2 means the input is wrong. For a problem in the files, the JSON object is `{"error": "..."}`. For wrong arguments, there is no JSON, only the usage and an error message on stderr.
- If `simulate.py` fails during a run, it gives 1 and prints no JSON. If it is ended with SIGTERM during a run, it tries to stop the simulation first and gives 143.
- Do not treat `unknown` as empty. It means the program could not read the slot in any photo.
- `shelf.json` says where the slots are. `stock.json` says what belongs in them. If a slot gets a different product, learn its colours again.

## How it works

1. `look.py` compares the colour of each slot's front with the colours of the full slot and the empty slot. Each sampled point counts for the closer of the two, if it is close enough. The slot is read as full or empty when at least 60% of all the points agree. For a robot photo, the answer must also stay the same if the aim is slightly off. Otherwise, the slot stays unread. A box may be in the way, or the slot may be cut off at the edge of the photo.
2. `stops.py` picks the next stop from the viewpoints listed in `shelf.json`. From the positions in that file, it works out which viewpoint should show the most unread slots. If two are equal, it picks the one nearer to where the robot started or took its last photo. The first example has three viewpoints and the second has two. The program is not told where the boxes are: the list of known obstacles, `occluders`, is empty. If a photo leaves a slot unread, the program can try another viewpoint.
3. `patrol.py` sends the robot to that stop and reads its photo. It stops when every slot is read, when no untried viewpoint is expected to show an unread slot, or after 10 viewpoints. A stop that the robot did not reach counts as tried.
4. `live.py` walks the robot in Cyberwave by turning and stepping while watching the robot's pose. It takes a photo when the robot stands still, and compares the pose before and after. The photo counts only if the robot moved by no more than 2 cm and 1 degree. It uses the pose to find the slots in the photo. Cyberwave numbers its photos and can return an old one, so `live.py` also checks that the numbers go up. If the robot stopped more than 25 cm from the viewpoint, it walks there again. The robot has about 90 seconds to reach each viewpoint and take the photo. In the second half of that time, `live.py` accepts a stop within 50 cm of the viewpoint.
5. `simulate.py` starts the simulation, runs the check, and ends the simulation. If the robot does not stand up, it starts the simulation once more, but only after Cyberwave reports that the first one has ended.

## What the simulation runs showed

### First shelf

We ran the scene in `examples/three-doubts` 27 times in Cyberwave's MuJoCo simulation on 25, 26 and 28 December 2026. We changed the code between groups of runs, so the 27 runs are not one test of one version. The code here is the version of the last five runs, and of all the runs with the second shelf.

- 22 runs finished. Each wrote one ticket for A3, the one slot that was empty.
- 5 runs ended early and printed no result. In one, the robot never stood up. In four, it reached a viewpoint but could not settle in the right direction before the time ran out, so there was no photo from there.
- A1 stayed `unknown` in every finished run. A2 was in stock. It was read in 19 finished runs and stayed `unknown` in three.
- Two of the finished runs needed a restart, because the robot did not stand up the first time.

| Runs | Finished | A2 was read in | What we changed next |
|---|---|---|---|
| first 5 | 4 | 2 | Twice, the robot had stopped 15 and 17 degrees off, so we made it turn more exactly. We also added the restart. |
| next 5 | 5 | 4 | Once, the robot had stopped about 40 cm too close to the shelf, so we made it stop nearer to the viewpoint. |
| next 7 | 6 | 6 | The robot keeps turning for a moment after it is told to stop, and once it swung from side to side until time ran out. We made it end each turn early. |
| next 5 | 2 | 2 | Three of these five runs failed. A standing robot hardly moves for one short turn command, so they got stuck. We made it send at least two turn commands in a row. |
| last 5 | 5 | 5 | |

Between the fourth and fifth run of the third group, we also changed how the program starts and stops the simulation. It now restarts only after the server confirms that the first simulation has ended.

The 27 runs do not include three others. Two stopped early because of a mistake in the separate script we used to film the robot. In the third, we made the program act as if the robot had not stood up, to test the restart. The restart worked.

### Second shelf

On 30 December 2026 we built the scene in `examples/second-shelf` and ran it six times without changing the code. All six runs finished, each with one stop and the same two tickets, for T1 and M3. No slot stayed `unknown`. Between the fifth and sixth run we moved the camera that films the robot, because the boxes hid the robot from it. The program does not use that camera.

We had to change the shelf before these runs. In a first draft, the back of the shelf was cream, close to the colour of cardboard. We tested that draft on our own computer with images from plain MuJoCo, not from Cyberwave. In every one of those tests, the program took the boxes in front of L3 for an empty slot and wrote a wrong ticket. We made the back of the shelf blue-grey. After that, 400 more tests of the same kind gave no wrong ticket, and M3 stayed `unknown` in four of them. The program still has this weakness: see the limits below.

These are two scenes that we made ourselves. They do not say how often the check would be right in a real shop.

## Limits

- Slots are read by colour. If a box in the way has the same colour as the product, the program can read it as the product. A box with the colour of the empty shelf can cause a wrong ticket.
- Each slot holds one kind of product.
- `shelf.json` and the other files are meant to be your own. The program checks them for mistakes, but not for very large sizes, so do not run it on files from people you do not trust.
- The robot walks straight to each stop. It does not plan a way around obstacles. Choose viewpoints with a clear path between them.
- The program has run only in simulation, never on a real robot.
- The program says whether the front of a slot is empty. It does not say how many items are left.

## Licence

The code is under the MIT licence. The photos in `examples/` are pictures from our own simulation runs. Some of them show the Unitree Go2 from Cyberwave's catalogue. Its 3D model is not in this repository and is not ours to license.

## Thanks

[AEGIS](https://github.com/kharo23/aegis-lean-court) by kharo23 is another Cyberwave project. It showed us how to get a Go2 walking in a Cyberwave simulation. We used what it taught us. We did not use its code.

## Tests

```
PYTHONPATH=.:tests python -m unittest discover -s tests
```
