# CTV hop gain sets

One LQR gain schedule per hop height. **These are the CTV's flight gains**, not hopper's `gains/ctv`. Give the flight computer this whole folder (`--gnc-gains <luna>/sitl/hopper_plant/hops`). It loads every `<name>/gains` here, and the operator picks the hop on the CTV page (`--gnc-hop <name>` sets the one selected at start; the default is the lowest). To add a hop, add a `<name>/gains` folder. The bench package and the plant-time SIL fly one hop at a time (`package_bench.sh --gains`, `GAINS_DIR`). With these and the plants in `../plants`, nothing here needs the hopper repo. `bench/sil_hops.sh` flies them.

| Folder | Apex | t_up = t_down | Hover, terminal | Schedule ends |
|---|---|---|---|---|
| `1m/gains` | 1 m | 3.000 s | 2 s, 2 s | 15.00 s |
| `2m/gains` | 2 m | 4.243 s | 2 s, 2 s | 17.48 s |
| `4m/gains` | 4 m | 6.000 s | 2 s, 2 s | 21.00 s |

They come from hopper ef5c7fb's `export_plant_gains` (controller `lqr_ctv_tuning`), with a scratch override of `inputs/ctv_inputs.m` for each hop: apex h, t_up = t_down = 6*sqrt(h/4) s, so the three hops have the same peak acceleration. `hop.json` holds each hop's trajectory. These are not ef5c7fb's default gains, which fly the 4.5 m profile in hopper's `fsw_bridge/build/gains/ctv`. Their `gains.json` says `git_commit` ef5c7fb, so the bench accepts them only with a plant from that commit, unless `--sim-ignore-plant-commit` is given.

```sh
bench/sil_hops.sh <out-dir>          # on this repo's plants/plant_strut; the suite flies them on plants/plant
```

On ef5c7fb's `plant_strut` (2026-12-02), all three hops land, with no faults and the PASS verdict:

| Hop | Apex | Landing miss | Impact speed | Max tilt |
|---|---|---|---|---|
| 1 m | 1.023 m | 0.050 m | 0.12 m/s | 0.63° |
| 2 m | 2.003 m | 0.054 m | 0.11 m/s | 0.63° |
| 4 m | 4.007 m | 0.104 m | 0.11 m/s | 0.65° |
