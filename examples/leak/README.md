# Leak demos

Choreo scripts in which the swarm finds something on the floor and
cordons it off. In `leak` and `leak-sensor`, whoever learns where the leak
is publishes it as a shared fact (L4), so every robot, including one
switched off and back on later, rings the same spot.

| Script | Who finds the leak | Elements |
|---|---|---|
| [`leak.choreo.toml`](leak.choreo.toml) | The robots search the arena; the first to detect the marker publishes it | Robots only |
| [`spill.choreo.toml`](spill.choreo.toml) | Each robot stops wherever it crosses the edge of a larger, possibly irregular target; nothing is shared, so the cordon takes the target's shape | Robots only |
| [`leak-sensor.choreo.toml`](leak-sensor.choreo.toml) | A stationary sensor reports the leak when its button is pressed; robots ring it, and go home when it is cleared | Robots + one stationary sensor |

As with every script, the same element firmware runs any of them,
chosen at build time by compiling the script into `choreo_script.h` with
`sdk/tools/choreoc.py`.

## Running them

- **Cutebot / Cutebot Pro** (the robots): [`element/cutebot`](../element/cutebot/README.md),
  in particular its sections on the discovery demos and on the stationary
  sensor.
- **The stationary sensor**: [`element/stationary`](../element/stationary/README.md)
  (Apollo330 EVB).

For example, the robots for the search-and-cordon demo:

```bash
python3 tapestry/sdk/tools/choreoc.py tapestry/examples/leak/leak.choreo.toml \
    -o tapestry/examples/element/cutebot/src/choreo_script.h
west build -b bbc_microbit_v2 tapestry/examples/element/cutebot -p always
```
