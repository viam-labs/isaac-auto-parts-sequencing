# CLAUDE.md

Guidance for a Claude session that sets this station up in the Viam sim sandbox. Read README.md for the task.

## The task, short

Trims for seven cars go from six supplier racks into two dollies, slot 1 to 7 in build order, left trims in the LH
dolly and right trims in the RH dolly. Each trim's label is read and booked with `scan` between taking it out and
putting it in. Two trims lie in the wrong rack; dropped trims go on the exception shelf. The `sequencing` service
knows the order and scores the job; `done` is true when all 14 slots are right and nothing is on the floor or loose.

## Set it up (Viam MCP tools)

You need a Viam organization and location, the Viam MCP server and [`uv`](https://docs.astral.sh/uv/). Work in the
root of this repository and prepare the tools first:

```sh
uv venv && uv pip install -r requirements.txt
```

1. **Machine.** `create_machine` in your organization. Note the machine id.
2. **Scene File** `auto-parts-sequencing-scene`, version `0.0.1`. Use the public copy in the organization
   simulation-assets (`5abeed3c-7781-4841-997c-21dacf8f9837`), or build your own:
   ```sh
   .venv/bin/python assets/build_assets.py     # about 10 s; needs the DejaVu fonts (Debian/Ubuntu: fonts-dejavu-core)
   .venv/bin/python scripts/pack_scene.py      # writes dist/auto-parts-sequencing-scene.tar.gz
   ```
   Upload it as a package of type `archive`: `begin_package_upload` with the exact size, PUT the file to the returned
   URL with the returned headers, then `finalize_package_upload`. Your archive can differ from the published one in the compression of a few PNG
   files (it depends on the zlib library); the pictures are the same.
3. **Inline module.** `create_machine_inline_module` with the name `auto-parts-sequencing` and the API
   `rdk:service:generic`, in Python. Note the returned module id (`namespace:name-xxxxxx`) and the model. Read the
   generated source (`read_inline_module_code`) and save two lines of it as `template.py`: the `class` line and the
   `MODEL:` line, without the line numbers but with their indentation. Note `version` (not `latest_version` or
   `module_version`); step 6 needs it.
4. **Config.** Generate it with your ids and put it on the machine:
   ```sh
   .venv/bin/python scripts/build_config.py --compact --scene ORG_ID/auto-parts-sequencing-scene --version 0.0.1 \
       --service NAMESPACE:MODULE_NAME:MODEL_NAME > my-machine.json
   ```
   `ORG_ID` is the organization that holds the File. `--service` is the whole model triple, for example
   `my-org:auto-parts-sequencing-1a2b3c:auto-parts-sequencing`. Set the config with `set_machine_config` (it replaces the whole
   config and needs the part's `revision` from `read_machine_config`, the one that is a time), or paste it into the JSON view of the Viam app, which
   is cheaper: it holds 69 props and is about 17 KB. It also replaces the service and the reload setting that step 3
   added, so the module does not start until step 6. A note that no version fits `latest` is harmless at this point.
5. **Start** with `start_simulation` and wait until `sim-world` answers `{"command": "status"}` with
   `booted: true`: one to two minutes. Before that the call fails with "no resource named sim-world". `sequencing` does
   not start yet; errors about it in the logs ("not registered", "config validation", "error adding modules") are
   normal until step 6, and so are lines about downloading Python at error level.
6. **Service source.** With the machine running, save the source with `update_inline_module_code`, passing the version
   from step 3 as `base_version` **and the machine id**. The machine id deploys it; without it nothing starts. The
   source is about 23 KB and is sent whole. `sequencing` is ready in under a minute: `{"command": "status"}` answers.
   ```sh
   .venv/bin/python scripts/inline_source.py template.py > service.py
   ```
   If you set the config again later, save the source again with a small change.
7. **Check** now, and after every later boot. `booted: true` is not enough: a known start-up fault of the module
   can leave a component unbuilt. Search `read_machine_logs` for `StreamTerminatedError` and check that every
   component is ready (`read_machine_status`). If one is not, stop and start the simulation.

## Check that it works

Commands go to `sequencing` with `run_docommand`; pictures come from `read_machine_api`, method `GetImages`, on the
camera.

| Step | Expect |
|---|---|
| `{"command": "score"}` | 48 `racked`, `done` false, `lines_done` 0 of `lines_total` 14 |
| camera `view-dollies` | empty dollies, the order on the screen as in `{"command": "order"}` |
| `{"command": "test_fill"}`, then `score` | 14 `placed`, 34 `racked`, `done` true |
| camera `view-dollies` again | 14 trims standing in the slots; charcoal and grey are hard to tell apart here, `score` is what counts |
| `{"command": "new_order", "seed": 3}`, then `score` | a new order, 48 `racked`, `done` false |
| `{"command": "scan", "code": "CPL-L-GRY-0000"}` | refused: no part has this code |

The first picture after a boot can fail with "no frame available yet" or show a blurred floor. Read it again.

The simulation is billed while it runs: `stop_simulation` when you are finished, and `read_simulation`
should then say `terminated`. It may also stop by itself after a long time without anything moving; start it again.

## Working on this repository

- `layout.py` holds every size and start pose. Assets, config, service and tests read it.
- `machine.json` is generated with placeholders: `scripts/build_config.py > machine.json`. Do not edit it by hand.
- The strays and the labels depend on `--stray-seed`. Build the scene and the config with the same one.
- Changing the shape of the trim or a slot changes how parts fit. The fit has to be measured again in the sandbox.
- Tests: `.venv/bin/python -m pytest -q`, no simulator needed.
- Do not add third-party meshes or textures unless they may be passed on; list them in NOTICE.md.
