# Auto parts sequencing

A simulated line-side station for the [`viam-labs:isaac-sim`](https://app.viam.com/module/viam-labs/isaac-sim) module.
Interior trims for seven cars have to go from supplier racks into two dollies, in the order the cars are built.

![The station: six supplier racks along an aisle, two dollies and the order screen](docs/img/cell.jpg)

## The task

Seven cars are coming down the line. Each needs a left and a right lower centre-pillar trim in its colour.

1. Read the order: on the screen by the dollies, or with the service's `order` command.
2. Take a trim out of a supplier rack. Each rack holds one part number, and the trims lie flat.
3. Read the code label on the trim's hollow side and book it with `scan`. The reply says whether the order needs the
   part and names the dolly and slot.
4. Stand the trim in that slot, upper end up. Left trims go in the LH dolly, right trims in the RH dolly, slots 1 to 7
   in build order.

Two trims lie in the wrong rack. The label tells what a part really is, so use it where the order needs it, or put it
on the exception shelf or back in any rack slot. A trim that has been on the floor must not go to the line: put it on
the exception shelf and take another.

**Done:** all 14 dolly slots hold the right part number, scanned, never dropped, upper end up and fully inside the
slot, and no other part is on the floor or lying loose. `score` returns this as one `done` value.

What makes it hard: the trim is 0.85 m long, thin and curved with a wide foot. It comes out of a flat slot lying down
and has to be turned upright and steered into a slot with 10 mm to spare on each side.

![Trims lying in a supplier rack](docs/img/rack.jpg)

![Both dollies filled in build order, next to the order screen](docs/img/dollies-filled.jpg)

| | |
|---|---|
| ![The hollow side of a trim, with ribs, clips and the code label](docs/img/label.jpg) | ![The exception shelf](docs/img/exception-shelf.jpg) |
| ![The dollies before the job](docs/img/dollies-empty.jpg) | ![The aisle between the racks](docs/img/aisle.jpg) |

## What is in the scene

- **Six supplier racks** in two rows along an aisle 3 m wide, left trims to the north, right trims to the south, one
  colour each (charcoal, grey, beige). 8 trims to a rack, 48 in all. Three racks have 7 rows, three have 11.
- **Two dollies** with 7 upright slots each, and the **order screen**.
- **The exception shelf** with three boards, at the west end.
- **Surroundings:** a plant hall with pallet racking, guard rails, marked floor and lights.

Racks, dollies and shelf are fixed. Nothing moves on its own.

| Size | Value | |
|---|---|---|
| Trim, length x thickness | 850 x 85 mm, curve included | estimated |
| Trim, width at the upper end / foot | 180 / 430 mm | estimated |
| Trim, mass | 0.8 kg | estimated |
| Rack slot, clear | 920 wide x 135 high x 480 mm deep; lowest shelf 0.25 m, highest 1.80 m | estimated |
| Dolly slot, clear | 105 wide x 1250 high x 560 mm deep; floor of the slots at 0.48 m | estimated |

The sizes are estimates from public footage of this kind of station, within about 20%. Every size is in
[`layout.py`](layout.py).

**Tolerance of the dolly slots,** measured in the sandbox (the 8 mm figures on an early, simplified shape of the part): a trim up to 4 mm off centre and turned up to 3 degrees goes
in, and so does a straight one 8 mm off centre. One that is both 8 mm off and turned 3 degrees jams or stalls (8 of 10
tries), and 15 mm off centre is blocked.

## The `sequencing` service

| Command | Does |
|---|---|
| `{"command": "order"}` | the build order: slot, colour, both part numbers, and what is done |
| `{"command": "scan", "code": "CPL-L-GRY-0305"}` | books a label that you have read; says whether the part is needed, and where |
| `{"command": "status"}` | counts from the last readings, last scan |
| `{"command": "score"}` | reads every part twice, about 9 s, and returns the result with `done` and whatever blocks it |
| `{"command": "new_order", "seed": 7}` | puts all parts back and draws a new order (at most 5 cars of one colour); without `seed` it takes the next one |
| `{"command": "reset"}` | puts all parts back, same order |
| `{"command": "test_fill"}` | test helper: puts the right parts in the empty slots and books them as scanned; `"lines": 13` fills only that many |

A part is judged when it rests: the same pose, within 1 mm and 0.5 degrees, for a second.

| Outcome | Rule | Blocks `done` |
|---|---|---|
| `placed` | right part number for the slot, scanned, never dropped, within 15 degrees of upright, upper end up, standing on the slot floor, not more than 15 mm past the front, alone in the slot. Which way it faces does not matter | |
| `placed_wrong` | in a dolly slot, but one of these is not met; the reasons are listed | yes |
| `set_aside_ok` | on the exception shelf: a dropped part, or one that lay in the wrong rack | |
| `set_aside_wrong` | any other part on the exception shelf | |
| `returned` | back in a rack slot, never dropped | |
| `returned_dropped` | a dropped part in a rack slot | yes |
| `on_floor` | at rest on the floor | yes |
| `loose` | at rest anywhere else | yes |
| `in_transit` | not at rest | yes |

The names of the parts in the world are `trim_00` to `trim_47`. Their poses come from `sim-world`
(`{"command": "get_prop_pose", "prop": "trim_00"}`; its other commands are in the module's own documentation). The cameras `view-*` give fixed views of the station; none of them
can read the labels, so bring a camera of your own.

## Run it

[CLAUDE.md](CLAUDE.md) has the steps for the Viam sim sandbox. In short: create a machine, use the scene File, create
one inline module from `module/sequencing.py` and `layout.py`, set the generated config and start the simulation.

## Limits

- **Reading labels:** the 46 mm label was read in all three colours at up to 0.5 m with a 1280 x 720 camera with a
  69 degree view, square to the label. Some readers need a cropped or turned picture.
- **First picture after a pause:** cameras stop rendering after 0.5 s without a read (`camera_idle_sec`). Once, during
  development, the first picture after a pause showed the scene as it had been before. It did not happen again in 10
  tries, but throw the first picture away where a wrong label would matter.
- **`scan` trusts you:** the service cannot tell a label that was read from one copied out of the config. It refuses
  unknown codes, and parts in a rack slot. It does accept a part that already stands in a dolly.
- **A restart of the service forgets** which parts were scanned or dropped, and goes back to the order of the config.
  Use `reset` after one.
- **Drops can be missed:** a part counts as dropped when it is seen at rest on the floor. One picked up again within
  seconds may go unnoticed.
- **One command per loop:** the world runs at 120 Hz physics and 15 Hz rendering and answers about 15 commands a second.
  The service uses 6 of them, and 12 while it scores.
- **Speed:** real time with one camera read at 2 Hz and one moving jointed component (factor 1.000), a little under with
  two of each (0.965). See [the sandbox test](docs/sandbox-test.md). The trims never fall asleep in the
  physics engine (`sleepThreshold` 0), since a part held still could otherwise hang in the air when it is let go. A
  value of 1e-7 also passed our test (20 of 20 fell) and takes about 13 ms off a 67 ms loop, if you need more room.
- The fabric of racks and dollies is stiff. The sag is only drawn.

## Assets and licence

Apache License 2.0. All geometry, textures and labels are made by the code in `assets/`; no third-party models or
textures are used. See [NOTICE.md](NOTICE.md) for the lettering.
