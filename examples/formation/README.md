# Formation demos

Choreo scripts in which the swarm arranges itself into shapes and keeps
them as elements leave and rejoin. A script is data: the same element
firmware runs any of them, chosen at build time by compiling the script
into `choreo_script.h` with `sdk/tools/choreoc.py`.

| Script | What the swarm does |
|---|---|
| [`ring.choreo.toml`](ring.choreo.toml) | Forms a ring and re-forms it with N-1 robots when one is switched off, and with N again when it returns |
| [`form-grid.choreo.toml`](form-grid.choreo.toml) | Forms a grid from wherever the robots start |

Positions are in the abstract `[0, WORLD_SIZE]` world (`WORLD_SIZE` = 100,
`tapestry-os/include/tapestry/csm.h`); each element maps it onto its own
arena.

## Running them

- **Cutebot / Cutebot Pro**: [`element/cutebot`](../element/cutebot/README.md),
  which covers building with a chosen script, flashing, and the demo
  procedure.
- **Webots simulation (Cutebot)**: [`webots-formation`](../webots-formation/README.md)
  runs `ring.choreo.toml`.

For example, to build the Cutebot firmware with the ring script:

```bash
python3 tapestry/sdk/tools/choreoc.py tapestry/examples/formation/ring.choreo.toml \
    -o tapestry/examples/element/cutebot/src/choreo_script.h
west build -b bbc_microbit_v2 tapestry/examples/element/cutebot -p always
```
