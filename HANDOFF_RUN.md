# Handoff: full PnR / signoff run of `conv_accel`

Goal: run the full LibreLane 3.0.14 flow on `main` (commit `d086b1a`, `CLOCK_PERIOD = 13.0`),
check it, simulate the final netlist, and send the results back.
Run everything in **WSL Ubuntu-24.04, from the repository root**. The flow takes hours.

---

## 1. Pre-Flight Check & Repo Sync

### 1.1 Clean tree and `main` at `d086b1a`

```sh
cd ~/vlsi/project                       # your clone
git status --short                      # must print nothing
git fetch origin
git checkout main
git pull --ff-only origin main
git rev-parse --short HEAD              # must print: d086b1a
git log -n 4 --oneline
grep '"CLOCK_PERIOD"' config/config.json   # must show 13.0
```

If WSL git cannot reach GitHub (no credentials, fetch hangs), pull with **Windows git** on the same
folder, from PowerShell (replace `<user>` and the path with yours), then check again in WSL:

```powershell
$env:GIT_TERMINAL_PROMPT = 0
git -C \\wsl.localhost\Ubuntu-24.04\home\<user>\vlsi\project pull --ff-only origin main
```

### 1.2 Disk space (about 15 GB needed)

```sh
df -h ~ /mnt/d                          # need ~15 GB free where the run will live
du -sh config/runs 2>/dev/null          # leftovers from old runs, if any
```

The default run folder is `config/runs/` (git-ignored). If the WSL disk is tight, keep the run on
another drive and point `config/runs` at it with a symlink. The WSL disk is faster, so only do this
if you have to:

```sh
mkdir -p /mnt/d/vlsi_runs
rm -rf config/runs                      # only if it holds nothing you need
ln -sfn /mnt/d/vlsi_runs config/runs
ls -ld config/runs                      # should show -> /mnt/d/vlsi_runs
```

### 1.3 Find LibreLane's `shell.nix`

```sh
find ~ -name shell.nix 2>/dev/null | head      # look for a path ending in librelane/shell.nix
export PATH=$PATH:/nix/var/nix/profiles/default/bin
```

Use that path wherever this file says `<SHELL_NIX>` (on the original machine it is
`/home/eladl/librelane/shell.nix`). Do not run `find /`; it hangs for minutes.

---

## 2. Step-by-Step Execution Order

### Step 1: full PnR and signoff flow

```sh
cd ~/vlsi/project
export PATH=$PATH:/nix/var/nix/profiles/default/bin
nix-shell <SHELL_NIX> --run \
  "librelane config/config.json --run-tag full 2>&1 | tee full_run.log"
```

- The run is written to `config/runs/full/`; the final views end up in `config/runs/full/final/`.
- The KLayout render step is already switched off in `config/config.json` (it crashed the flow earlier).
- Optional: add `-j 4` to the `librelane` command to cap CPU use if the machine is unstable.
- Keep the terminal open and the PC awake. Do not start other heavy jobs.

#### Crash / WSL panic recovery

This machine's WSL has panicked with CPU machine-check errors during detailed routing, and
`/tmp` is wiped each time. If the flow stops, do **not** restart from scratch and do **not** use `--overwrite`:

```sh
ls config/runs/full                      # the highest-numbered folder is where it stopped
tail -20 config/runs/full/flow.log       # last step and error
```

Resume with the same tag from the interrupted step:

```sh
nix-shell <SHELL_NIX> --run \
  "librelane config/config.json --run-tag full --from <STEP_ID> 2>&1 | tee -a full_run.log"
```

- `<STEP_ID>` is the id of the step that was running. `flow.log` records each step as
  `Running '<STEP_ID>' at '<folder>'`, so the id of the interrupted step is on the last such line:

  ```sh
  grep "Running '" config/runs/full/flow.log | tail -2
  ```

  Example: `Running 'OpenROAD.DetailedRouting' at 'config/runs/full/NN-openroad-detailedrouting'`
  gives `--from OpenROAD.DetailedRouting`.
- If unsure, resume from the last step whose folder contains a `state_out.json` (that step finished).
- Windows crash reports from earlier panics are in `%LOCALAPPDATA%\Temp\wsl-crashes\`.

### Step 2: post-PnR gate-level simulation (p1 to p6)

Run after the flow has produced `config/runs/full/final/nl/conv_accel.nl.v`. `p6` is slow
(tens of minutes); the loop below runs all six in parallel.

```sh
cd ~/vlsi/project
PDK=$(ls -d ~/.ciel/ciel/sky130/versions/*/sky130A | head -1)
MACROS="$PDK/libs.ref/sky130_sram_macros/verilog/*.v"
CELLS="$PDK/libs.ref/sky130_fd_sc_hd/verilog"
NL=config/runs/full/final/nl/conv_accel.nl.v

mkdir -p sim/out/gls
cp tests/public/*.in tests/public/*.exp sim/out/gls/
iverilog -g2012 -DFUNCTIONAL -DUNIT_DELAY=#1 -s tb_conv_accel -o sim/out/gls/gls.vvp \
  tb/tb_conv_accel.v $NL $CELLS/primitives.v $CELLS/sky130_fd_sc_hd.v $MACROS

for t in p1 p2 p3 p4 p5 p6; do
  (vvp -n sim/out/gls/gls.vvp +test=sim/out/gls/$t | grep -Ev " (Reading|Writing) " \
     > sim/out/gls/$t.log) &
done
wait

python3 scripts/check.py sim/out/gls | tee sim/out/gls/check.log
```

### Step 3: `metrics.json` summary

Reads the cycle counts from `sim/out/gls/p6.out`, so run Step 2 first.

```sh
cd ~/vlsi/project
python3 - <<'EOF' | tee sim/out/gls/metrics_summary.txt
import json, re
m  = json.load(open('config/runs/full/final/metrics.json'))
T  = json.load(open('config/config.json'))['CLOCK_PERIOD']
tt = 'nom_tt_025C_1v80'
ws = m['timing__setup__ws__corner:' + tt]
hs = m['timing__hold__ws__corner:' + tt]
cyc  = sum(int(x) for x in re.findall(r'cycles (\d+)', open('sim/out/gls/p6.out').read()))
area = (m['design__instance__area__stdcell'] + m['design__instance__area__macros']) / 1e6
t, pw = cyc * (T - ws) * 1e-9, m['power__total']
print(f"CLOCK_PERIOD {T} ns | setup ws {ws:.3f} ns | hold ws {hs:.3f} ns | r2r {m['timing__setup_r2r__ws__corner:' + tt]:.3f} ns")
print(f"period {T - ws:.3f} ns | p6 cycles {cyc} | time {t * 1e3:.4f} ms")
print(f"area {area:.4f} mm2 (stdcell {m['design__instance__area__stdcell']:.0f} + macros {m['design__instance__area__macros']:.0f} um2)")
print(f"power {pw * 1e3:.2f} mW | energy {pw * t * 1e6:.2f} uJ")
for k, v in sorted(m.items()):
    if re.search(r'drc|lvs|antenna|xor', k) and isinstance(v, (int, float)):
        print(f"{k} = {v}")
EOF
```

---

## 3. Verification Checklist (How to Confirm Everything Passed)

| Step | What to check | Expected |
|---|---|---|
| Flow | `tail -3 full_run.log`, then `ls config/runs/full/final/` | No `ERROR`, the flow ran to its last step, and `final/` exists with `gds/`, `nl/`, `lef/`, `def/`, `metrics.json` |
| Setup timing | `setup ws` printed by Step 3 (TT corner) | **>= 0.0 ns** |
| Hold timing | `hold ws` printed by Step 3 (TT corner) | **>= 0.0 ns** |
| Violations | `timing__setup_vio__count*` and `timing__hold_vio__count*` in `metrics.json` at TT | `0` |
| DRC (Magic and KLayout) | the `drc` lines printed by Step 3 | all `0` |
| LVS | the `lvs` lines printed by Step 3 | `0` |
| Antenna | the `antenna` lines printed by Step 3 | `0` violating nets |
| XOR | the `xor` lines printed by Step 3 | `0` |
| Gate-level simulation | last lines of `sim/out/gls/check.log` | `tests passed: 6 of 6` |
| p6 cycles | `p6 cycles` printed by Step 3 | **29002** (job 0 = 5078, job 1 = 23924); the same as RTL simulation |
| No X states | `grep -cE '^[0-9a-fA-F]*[xXzZ][0-9a-fA-FxXzZ]*$' sim/out/gls/p?.out` | `0` for every file; also `grep -c "interface error" sim/out/gls/p6.log` should show 0 errors |

A few notes:

- The 29002 cycles come from RTL simulation. A different count in gate-level simulation points to
  a netlist or testbench problem; do not just record it.
- The flow's own pass/fail does not guarantee clean DRC/LVS/antenna: read the numbers above.
  If a check is not clean, send the report anyway (Section 4); do not rerun blindly.
- If setup slack is much larger than 0, `CLOCK_PERIOD` can be lowered to (period achieved + small
  margin) for a better Time score. That is a separate decision; tell us before changing the config.

---

## 4. Deliverables to Send Back After Completion

Zip these and send them back (paths relative to the repo root):

```sh
cd ~/vlsi/project
R=config/runs/full
zip -r handoff_results.zip \
  $R/final/metrics.json \
  $R/final/gds/conv_accel.gds \
  $R/final/nl/conv_accel.nl.v \
  $R/final/lef/conv_accel.lef \
  $R/final/def/conv_accel.def \
  $R/final/metrics.csv \
  full_run.log \
  sim/out/gls/p6.log sim/out/gls/p6.out sim/out/gls/check.log \
  sim/out/gls/metrics_summary.txt
```

Also add the summary reports. They sit in the step folders, so list them first and add what exists:

```sh
ls -d $R/*stapostpnr*/ $R/*magic-drc*/ $R/*klayout-drc*/ $R/*netgen-lvs*/ $R/*antenna* $R/*xor* 2>/dev/null
zip -r handoff_results.zip \
  $R/*stapostpnr*/nom_tt_025C_1v80/*.rpt \
  $R/*stapostpnr*/*summary*.rpt \
  $R/*magic-drc*/reports $R/*klayout-drc*/reports $R/*netgen-lvs*/reports \
  $R/*/reports/*power* 2>/dev/null
```

| Item | Why |
|---|---|
| `metrics.json`, `metrics.csv` | All scored numbers: slack, area, power, check counts |
| `conv_accel.gds`, `.lef`, `.def`, `nl/conv_accel.nl.v` | Final layout and netlist (also the files for `final/`) |
| TT `max.rpt`, `min.rpt`, power report | Timing and power breakdown |
| DRC, LVS, antenna, XOR reports | Evidence that each check is clean |
| `sim/out/gls/p6.log`, `p6.out`, `check.log` | Gate-level proof: 6 of 6 and the p6 cycle count |
| Terminal output of the Step 3 script | The exact summary line for the design document |
| `full_run.log` | Needed to diagnose any failure |

Also copy the terminal output of the Step 3 script into your reply, in case the zip is lost.
