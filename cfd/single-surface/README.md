# Bird3 · Single-surface wing CFD | Public setup, revision 2

> **The CFD campaign has not finished. This package contains no final CFD results.**
> It contains inputs, source code and a teaching guide. The examples in the guide
> explain one section. They are not the campaign outcome or restart data.

[Illustrated OpenFOAM guide (PDF)](Bird3-OpenFOAM-Guide.pdf) · [Assumptions and sources](INPUTS.md) · [Speed settings](continuation/continuation.json) · [Background watcher](#windows-background-watcher)

![Three section profiles and sleeve details](sections.png)

This is a standalone OpenFOAM v2412 study of three spanwise cuts through one
flapping wing. The fabric is a single thin sheet with air on both sides and an
open underside. The `singleSail` library moves the mesh and updates four sail
coordinates using the air loads during PIMPLE sweeps. These are 2D sections,
not a full-wing flight prediction. No simulator checkout is needed.

## Changes since the first release

- **One start/continue command.** Build an independent local s09-coarse reference once. Keep its accepted pair and checkpoint. New check cases test changes without changing that reference. A clean pause resumes the saved case, not a new start from rest.
- **Guarded speed options.** Try fewer MPI ranks, a capped higher Courant target, strict final pressure convergence only on the last coupling sweep, fewer pressure corrections and small local mesh changes. These are candidates, not promised speedups.
- **Warm start.** Transfer the local coarse velocity, pressure, sail state and phase to the medium mesh. Run new beats to check the result. No checkpoint or fixed time from someone else's simulation is needed.
- **Supervision.** The initial force spike is excluded from the force test through the first 1/128 beat. The prepared inlet is already at full speed at time zero. Other flow and coupling checks remain active. A requested pause writes a checkpoint instead of counting as divergence.
- **Operating tools.** A dark, read-only browser monitor and an optional Windows NVIDIA watcher replace the need to watch the terminal. No task is installed automatically. The 22-page guide is included.

## Prepare a clean working copy

Use a short writable directory without spaces. Run the commands below from its
root. For Windows background use, keep it on a Windows drive accessible to the
**default WSL 2 distribution**. Use Ubuntu 24.04 x86-64, at least two visible
CPU cores and Python 3.11+ with NumPy and SciPy on Linux. Use a normal user.
Keep enough free space for decomposed fields, retained intervals and retries.

The Bash wrapper checks system dependencies and downloads hash-pinned Ubuntu,
MPI and OpenFOAM packages. A missing base dependency must be supplied by the
system administrator. The build needs network access for the matching source
headers, Bash, `curl`, CA certificates, `dpkg-deb`, `lsb_release`, `g++` with
C++17, `lscpu`, `nice` and `ionice`. No OpenFOAM binaries are distributed.

```bash
# Ubuntu or WSL. The first command only reads package files.
python3 -B continue-campaign.py --verify
bash foam.sh install
bash foam.sh bash build.sh
python3 -B continue-campaign.py --prepare
```

The runtime and extension go under `.wsl-openfoam/` and `.local/`. Preparation
copies only inputs into `work/`; it starts no solver. Keep the published inputs
unchanged. Do not transplant a run between releases or change CPU allocation
mid-run. Choose **one** of foreground or background control, not both.

## Foreground start, pause and resume

```bash
python3 -B continue-campaign.py
```

In a second terminal, use `touch work/STOP` for a cooperative pause. Leave the
solver alone. It may need time to reach a safe write. Wait until the command
has returned, `work/active.lock` is absent and `work/progress.json` says
`stopped`. **After checking the stop reason**, resume with:

```bash
python3 -B continue-campaign.py --resume
```

On Windows the equivalent is `py -3 -B .\continue-campaign.py` (append
`--resume` to acknowledge a manual pause). Use `New-Item -ItemType File .\work\STOP` in PowerShell to request the pause. Windows invokes the same
Linux controller. Do not remove a lock, start a second instance or use a
fresh seed as a substitute for a paused run. For a numerical error or an
unexpected exit, retain the whole working directory and inspect the latest
progress, `work/changes.jsonl` and the applicable case history first.

## Dark monitor

Use a separate terminal: `python3 -B monitor.py --port 8765` in Ubuntu or
`py -3 -B .\monitor.py --port 8765` in PowerShell. Visit
[the loopback viewer](http://127.0.0.1:8765/). Omit `--port` to print a free
port. The viewer reads this copy's `work/` only. Closing the viewer does not
stop CFD. The background watcher does not need a browser.

## Windows background watcher

Optional: Windows with Python 3.11+ (`py`, `python.exe`, `pythonw.exe`), WSL 2,
a visible NVIDIA adapter and working Windows GPU Engine counters. First finish
**Prepare a clean working copy** above. Do not also start the foreground command.
Run PowerShell from this folder as your normal user. Review the scripts before
opting in. Do not move the folder while its task is registered.

```powershell
# Optional: do this once if you want your own thresholds or process names.
Copy-Item .\background\settings.json .\background\settings.local.json
# Edit the local copy before starting. Keep it out of version control.
.\background\task.ps1 Install
.\background\task.ps1 Start
.\background\task.ps1 Status
```

Install registers **Bird3 public CFD watcher** for this user's logon, with a
limited interactive token and no idle condition. Start runs it now without a
console. If scheduled tasks are unavailable, use `py -3 -B .\background\watch.py`
interactively instead, not alongside a task. The watcher can wait on battery;
new calculations start only on AC. Changing to battery does not kill a run.
The watcher requests system wakefulness only while supervising CFD. The Linux
wrapper requests low CPU and I/O priority; the Windows launcher is below normal.

| Setting | Default | Meaning |
|---|---:|---|
| `sample_seconds` | 2 | Seconds between samples |
| `pause_above_percent` / `pause_after_seconds` | 30 / 20 | Pause after sustained NVIDIA 3D load above 30% for more than 20 s |
| `resume_below_percent` / `resume_after_seconds` | 10 / 300 | Require five continuous minutes below 10% after the game ends |
| `game_executables` | `[]` | Optional executable **names**, not paths. A match requests a pause immediately. |

The watcher reads `background/settings.local.json` when present at startup,
otherwise `background/settings.json`. Use executable names ending in `.exe`.
It ignores mouse and keyboard input. A brief GPU spike does not qualify, but
any sustained 3D load can qualify, including non-game rendering. An unavailable
sensor prevents a new automatic start. A game-list match does not need high GPU use.

A pause creates `work/STOP`. The supervisor saves the current interval or a
verified partial checkpoint. Only a matching **watcher-created** stop can be
automatically acknowledged. An external marker, an unexpected exit or a failed
check needs review. A finished campaign is not started again. Inspect
`background/status.json`, `background/watcher.log` and `background/campaign.log`
locally for the reason. Do not publish them.

```powershell
.\background\task.ps1 Disable
# Wait for the watcher to stop and the controller lock to clear.
.\background\task.ps1 Status
.\background\task.ps1 Remove
```

Disable leaves `background/watcher.off` in place. Removal does not kill the
solver or erase data. For a manual continuation after removal, confirm a clean
stop and use the foreground `--resume` command. Never clear an unexplained lock.

## What is checked

| Native case | Freestream Re | Cells | Max non-orthogonality | Max skewness | Initial mesh |
|---|---:|---:|---:|---:|---|
| s05-coarse | 102,776 | 9,062 | 42.69° | 1.329 | Pass |
| s05-medium | 102,776 | 20,188 | 53.63° | 1.082 | Pass |
| s09-coarse | 77,724 | 7,041 | 42.68° | 1.330 | Pass |
| s09-medium | 77,724 | 15,899 | 53.49° | 1.081 | Pass |
| s11-coarse | 50,020 | 5,187 | 39.19° | 1.317 | Pass |
| s11-medium | 50,020 | 12,057 | 35.32° | 0.960 | Pass |

The table describes the original **initial meshes**, not solution quality.
The reference uses the baseline supervisor and visible logical CPUs. After it
accepts a pair (beats 2 and 3 in the guide), the continuation uses that local
pair and its end checkpoint. It never assumes a particular absolute time.

| Option | Candidate setting |
|---|---|
| R | Up to six core-bound MPI ranks, one per visible physical core |
| C | Target Courant number 2.5 with an 8 microsecond step cap |
| L | `finalOnLastPimpleIterOnly yes` for the last coupling sweep |
| N | `nNonOrthogonalCorrectors 0` instead of one extra correction |
| M | Enlarge two sleeve-adjacent cells; keep all wall points fixed. Recheck the mesh before use. |

The full candidate set is tried on a **new** s09-coarse case. If it fails, the
controller tries leaving out C, N, L or M individually. If none passes, use
baseline settings. The local reference remains intact. A new medium case
uses a matched-phase transfer: coarse cell values, nearest values on each
named patch, reconstructed moved points and the saved sail state. This is a
fresh numerical history, not a conservative remap or a paused restart.
A pause instead reuses the same grid, rank layout and solver history.

**Acceptance.** Require two adjacent complete beats at the final settings; a control change or rollback resets eligibility. No sample from a straddling beat is included. The fixed phase clock has 360 bins. The relative RMS change in each force channel must be at most 5%, with a 0.02 denominator floor. Absolute mean discrepancies must not exceed 0.02 in lift and 0.01 in thrust. The first harmonic phase difference must stay within 5° when both amplitudes exceed 0.02. Each modal coordinate must also agree to 5% RMS, with a 0.5 mm scale floor. Nonvarying displacement is rejected. The coupling correction must meet 1 µm at p95 and 5 µm maximum over the pair. The controller stops for review if no pair qualifies within the 18-beat motion horizon.

Compare the phase-averaged pairs on both s09 grids. If needed, retry medium
without the numerical and mesh changes. If the grids still disagree, stop for
review. Agreement allows coarse s05 and s11. Generated fields, pair records
and the mesh decision stay under `work/`. This setup ends with the section
runs, not a simulator build or a claim of experimental validation.

## Distribution boundary

The release contains only the setup, meshes, motion and material inputs,
checksums, documentation and public tooling. It excludes the private bundle,
simulator sources, local game names, run histories, saved fields at positive
times and logs. Share only a clean distribution, not a used work directory.
`SHA256SUMS` covers the shipped files except itself and detects accidental
changes. The checksums are not a digital signature.

See [NOTICE](NOTICE), [Apache-2.0](LICENSE) and [GPL-3.0-or-later](COPYING-GPL-3).
OpenFOAM, MPI and system packages remain governed by their own licences.
