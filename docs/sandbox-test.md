# Sandbox test

Two fresh Claude sessions, one after the other, were each given only this repository and set the station up on a new
machine in the Viam sim sandbox by following CLAUDE.md. All sandbox checks gave the expected result in both. After the
first, the documents, the colours of the dolly slots, one camera view and the scoring were improved (two parts squeezed
into one slot had counted as done). The second session tested the result from the start.

| | Test 2, the record for this version | Test 1 |
|---|---|---|
| Date (UTC) | 2026-12-29 04:54-05:16 | 2026-12-29 03:58-04:25 |
| Organization | simulation-assets | same |
| Module | `viam-labs:isaac-sim` 0.0.8 | same |
| Scene archive, SHA-256 | `6c067c4d58a69b6eddea96e7598b869b43f2cd3755134718d278c9b1ba455a6b` | `25b30e0eaf741fef1e0adecf935a11f4da7e54187f2c22a07cd8ced488b4a667` |
| Boot | `sim-world` ready after 58 s; no `StreamTerminatedError`, every component ready | about 1 minute, same |

Since test 2 only wording has changed: in CLAUDE.md, in this file and in NOTICE.md. NOTICE.md is packed in the scene
archive, so the archive to publish has a new SHA-256,
`e90c643447f54fb144265f67c285e3dd863424580fc6cd6465ccc97307b43ead`; every other file in it is the one tested. The archives were private working copies of the
scene File. A rebuild gives the same files; the packed bytes of 13 PNG files, and with them the SHA-256, depend on the
zlib library that Pillow uses.

## Checks

| Check | Test 2 | Test 1 |
|---|---|---|
| repository tests | 59 passed | one package missing from `requirements.txt`, since added |
| `score` at the start | 48 `racked`, `done` false, 0 of 14 | same |
| `test_fill`, `score` | 14 `placed`, 34 `racked`, `done` true; a second `test_fill` moves nothing | same, once |
| order screen in the picture against the order | all 7 rows, for seeds 1, 5 and 6, and after `reset` | seeds 1 and 3 |
| `scan` of an unknown code | refused | refused |
| `scan` of a part just taken out | accepted, with a slot, about 3 s after the move | not run |
| two parts side by side in one slot | both `placed_wrong`, `done` false | not run |
| a part from the wrong rack on the exception shelf, all slots filled | `set_aside_ok`, `done` true | not run |
| a part on the floor | `on_floor`, `done` false | same |
| 10 minutes at rest with 14 parts placed | five parts read before and after: moved 0.003 mm at most; `done` still true | three parts, 0.0005 mm at most |
| `reset`, `score` | not scored; the screen was right | 48 `racked` |
| real-time factor at rest | 1.000, 27 ms of work in a 67 ms loop | 1.000, 25 ms |

## Measured on a private development machine in the sandbox

These need something that moves parts by force, which is up to the user of this station. A simple 3-axis test rig was
used. All parts have the same shape in these archives and in the present one, unless noted.

| Check | Result | Scene archive |
|---|---|---|
| parts pulled straight out of a rack | 4 of 4, one of them lying at an angle; the parts next to them moved 0 mm | `25b30e0e...` |
| a part held still for 5 s and let go | fell 5 of 5 | `25b30e0e...` |
| real time, two cameras at 2 Hz and two rigs moving, 92 s | 0.965, worst 5 s 0.957 | `25b30e0e...` |
| real time, one camera at 2 Hz and one rig, 90 s | 1.000, worst 5 s 0.998; another simulation was running in the organization | earlier build |
| parts pushed into a dolly slot, up to 4 mm off and 3 degrees turned | 16 of 16 in | earlier build |
| the same, 15 mm off | blocked 4 of 4 | earlier build |
| 8 mm off, straight / turned 3 degrees | 10 of 10 in / 2 of 10 in | early build, simplified part shape |
| label read with OpenCV at 0.3 and 0.5 m, three colours | 6 of 6; at 0.8 m not on beige | early build |
| outcomes `set_aside_wrong`, `returned`, `returned_dropped`, `loose` | each seen once or more | earlier builds |

The clean machines did not repeat these.

## Not covered

- Loading the published scene File, and loading it from another organization.
- Building the scene and uploading it as an own File, following CLAUDE.md. The build and pack steps were run, the upload
  was not run by the test sessions.
- `in_transit` was only seen in the local tests.
- The whole job from empty dollies to `done` with every part moved physically. `test_fill` sets the parts in place.
- The automatic stop of a simulation in which nothing happens for a long time.
