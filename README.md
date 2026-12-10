# zen-bot

ur5e drawing japanese zen sand art (*karesansui*), cursive calligraphy, hearts, spirals, and keyboard wasd jogging from a mac over ethernet.

works completely in **manual + local mode** — so even if someone locked automatic mode / remote control behind a password u don't know, this still works fine using the **External Control** URCap. zero external pip packages needed on mac (just python stdlib). on windows, double-click `setup.bat` and it installs the one thing windows is missing for you.

---

## what's in here

- `sand_art.py` — main terminal cli (calibrate 2 corners + z height, jog, ascii preview, draw shapes, write cursive, auto return home)
- `sand_gui.py` — tkinter gui: every cli command as a button, block-style routine builder, jog pad + keyboard jog, io toggles, live console. runs on the simulator by default, or on the real robot with `--ip`
- `sand_view3d.py` + `assets/ur5e/` — solid 3d view of the arm using the official universal robots ur5e meshes (trimesh + pyglet) (bsd-3, see `assets/ur5e/README.md`). drag to orbit, wheel to zoom. falls back to a built-in wireframe view if those aren't installed
- `sand_sim.py` + `ur5e_kinematics.py` — simulator backend (real waypoint queue + timing on the actual command path) and ur5e fk/ik from the official dh parameters
- `sand_patterns.py` — 15 sand art patterns + aspect-ratio-safe 2-corner rectangle mapper + smooth blend-safe waypoint builder
- `cursive_font.py` — continuous-stroke cursive calligraphy generator (`a-z`, `A-Z`, `0-9`, punctuation, multiline wrap)
- `sand_bridge.py` — firewall-friendly `/usr/bin/python3` tcp server (`50002` + `50003`) with a 16-slot urscript ring buffer so curves don't stutter or throw `C204A6`
- `ur5e_wasd.py` + `extctrl_bridge.py` — standalone keyboard wasd + wrist rotation jogger (tkinter gui if ur python has tk 8.6+, otherwise `--cli`)
- `wasd_rtde.script` — backup urscript if u ever want `--mode rtde` without External Control

---

## windows quickstart (one click)

running this on a windows laptop instead of a mac:

1. **double-click `setup.bat`** in this folder. it finds python (or installs python 3.12 for you), then installs `windows-curses` - the only package the code needs, since windows python doesn't ship the `curses` terminal library. safe to double-click again if anything was half-finished.
2. **plug the ur5e into the laptop's ethernet port** and put the laptop on the robot's subnet:
   - open **Control Panel → Network and Sharing Center → Change adapter settings**
   - right-click the ethernet adapter → **Properties** → **Internet Protocol Version 4 (TCP/IPv4)** → **Properties**
   - pick **Use the following IP address**: IP `192.168.1.100`, subnet mask `255.255.255.0` (keep it on the same subnet as the robot ip shown on the pendant under **Settings → System → Network**, e.g. `192.168.1.103`)
   - sanity check: open **Command Prompt** and `ping 192.168.1.103`
3. **do the one-time teach pendant setup** in [section 2](#2-teach-pendant-setup-one-time) below - same steps on any laptop.
4. **run it** from this folder in Command Prompt or PowerShell:
   ```bat
   py -3 sand_art.py
   ```
   (if `py` isn't found, use `python sand_art.py`. want to test without the robot first? `py -3 sand_art.py --dry-run`)
5. the **first time it runs, windows defender firewall pops up** asking about python - click **Allow access** (private networks is enough) so the robot can reach ports `50002`/`50003`. that's the windows version of the mac firewall note in section 3.

everything else (calibrate, preview, draw, jog, wasd) works exactly like the mac steps below. for the wasd keyboard gui (`ur5e_wasd.py`), tkinter comes with the python.org installer - if the gui won't open, use `py -3 ur5e_wasd.py --cli`.

---

## gui + 3d simulator (no robot needed)

want to try everything without the arm plugged in, or watch a solid 3d ur5e mirror what the real arm is doing:

```bat
py -3 -m pip install trimesh "pyglet<2" numpy
py -3 sand_gui.py
```

(on mac: `python3 -m pip install trimesh "pyglet<2" numpy` then `python3 sand_gui.py`.)

the gui opens a control panel with every command from the cli as a button, a block-coding tab for building routines out of steps (draw, write, move, io, loops) that highlights the running step, and a pattern preview that overlays the draw path on the board before you run it, a jog pad (hold the buttons, or use the arrow keys + pgup/pgdn), and a console that runs any typed command. the 3d window shows the official ur5e model doing exactly what the robot would do, including the sand trail as it draws. drag to orbit, scroll to zoom, right-drag to pan.

point it at the real robot instead with `py -3 sand_gui.py --ip 192.168.1.103`. if those aren't installed the gui still works, just with a simple wireframe view instead of the 3d model.

---

## 1. plug it in (mac + ur5e ethernet)

ur5e plugged straight into mac via usb-c to ethernet adapter. ur5e usually has a static ip (mine is `192.168.1.103`).

1. check ur robot ip on the teach pendant: **Settings → System → Network** (e.g. `192.168.1.103`, mask `255.255.255.0`).
2. put your mac's usb ethernet adapter on the same subnet (replace interface name if yours isn't `USB 10/100/1000 LAN`, check with `networksetup -listallhardwareports`):
   ```zsh
   sudo networksetup -setmanual "USB 10/100/1000 LAN" 192.168.1.100 255.255.255.0
   ```
3. sanity check: `ping 192.168.1.103` should reply in <1 ms.

---

## 2. teach pendant setup (one time)

1. if you see `C207A0: Fieldbus input disconnected`, go to **Installation → Fieldbus** and disable unused stuff (`EtherNet/IP`, `PROFINET`, `MODBUS`).
2. go to **Installation → URCaps → External Control**:
   - **Host IP:** `192.168.1.100` (your mac)
   - **Custom port:** `50002` (default)
3. on the **Program** tab, add **URCaps → External Control** to an empty program.
4. make sure speed slider at bottom is at `100%` (manual mode already caps physical speed safely).

---

## 3. run the sand art cli

**important:** always start the python script on your mac *before* hitting Play on the pendant, otherwise the pendant says `Connection refused` on `50002`.

```zsh
python3 sand_art.py
# or custom robot ip:
python3 sand_art.py --ip 192.168.1.103
# or test everything offline without a robot:
python3 sand_art.py --dry-run
```

then on the teach pendant: tap **Stop (■)** (if paused) → **Play (▶)**.  
in the terminal `status` should now say `50002=SENT | 50003=CONNECTED`.

*(why does it spawn `/usr/bin/python3` for `sand_bridge.py`? macOS firewall lets apple's `/usr/bin/python3` accept incoming connections on port 50002/50003, while homebrew/uv python gets silently blocked. handled automatically.)*

---

## 4. calibrate your sand tray (lazy 2-corner setup)

u only need **2 opposite corners** since it's a rectangle (`BL` = bottom-left, `TR` = top-right).

```text
sand> calibrate
```
it gives a menu so u can edit just Corner 1, just Corner 2, both, or Z/lift/margin anytime:
- `[1]` edit Corner 1 (BL) — press `Enter` to capture live TCP, `'j'` to jog there, or type `x y z` in mm
- `[2]` edit Corner 2 (TR)
- `[a]` do both + Z settings in one go
- `[z]` set draw Z height, travel lift height (how high it lifts between strokes), and edge safety margin

or do single tweaks right from the prompt:
```text
sand> set-corner 1          # re-capture or jog corner 1
sand> set-corner 2          # re-capture or jog corner 2
sand> set-z jog             # jog down until stylus touches sand, press Enter
sand> set-z here            # lock draw Z to wherever the stylus is right now
sand> set-z auto            # follow corner Z plane instead of fixed Z
sand> set-z-offset -2       # dig 2mm deeper (or +2 to go higher)
sand> set-lift jog          # jog up to safe travel height, press Enter
sand> set-lift 15           # or just set +15mm clearance
sand> set-margin 10         # stay 10mm away from tray walls
sand> set-speed 45 85       # hardcoded default: draw 45 mm/s, travel 85 mm/s
sand> set-smooth soft       # hardcoded default is already smooth (acc=0.30, blend=6mm, step=9mm)
sand> set-blend 6           # curve blend radius in mm (higher = smoother corners)
sand> set-accel 0.35        # acceleration in m/s² (0.15..1.5, lower = gentler ramps)
sand> board                 # print current corners, dimensions, z, home
```

### home position & custom waypoints (using jog OR hand-guided freedrive!)
anywhere it asks to position the arm (`calibrate`, `set-corner`, `set-z`, `set-lift`, `set-home`, `save-pos`), u can press **`'j'`** to jog OR **`'f'`** for **freedrive** (grab the arm and move it with your hand, press `Enter` to lock & save!).

```text
sand> free                  # turn on freedrive anytime, move robot by hand, Enter to lock
sand> set-home free         # move by hand to home position (or: set-home jog | set-home here)
sand> auto-home on          # automatically lifts clear and returns home when done
sand> home                  # go home manually anytime

sand> save-pos pick free    # save any custom waypoint (uses 'free', 'jog', or 'here')
sand> save-pos park jog
sand> positions             # list all saved waypoints
sand> move pick             # move straight to 'pick' (also works inside routines!)
sand> del-pos pick          # delete a waypoint
```

### built-in jog controls (`jog` or `'j'` in calibration)
defaults to **STEP mode** (`2.0 mm` per tap) so u don't smash into the sand tray:
- `W` / `S` : `+X` / `-X`
- `A` / `D` : `+Y` / `-Y`
- `Q` / `E` : `+Z` / `-Z` (up / down)
- `+` / `-` : change step size (`0.5`, `1`, `2`, `5`, `15 mm`) or speed in hold mode
- `M` : toggle **STEP** vs **HOLD** mode
- `Space` : stop right now
- `Enter` : capture pose & return
- `Esc` : exit jog without capturing

---

## 5. draw stuff & cursive calligraphy

### see all commands / preview first (zero motion)
```text
sand> help              # list every command grouped by category (aliases: commands, ?)
sand> help move         # filter help for a keyword (e.g. help loop, help handshake)
sand> list              # list all patterns, saved routines, and waypoints
sand> preview zen
sand> preview heart
sand> preview write Hello World
```

### draw a pattern
```text
sand> draw zen          # japanese karesansui garden (waves around stone islands)
sand> draw spiral       # unbroken archimedean spiral
sand> draw lotus        # lotus mandala
sand> draw ripples      # 3 water-drop ripple centers
sand> draw waves        # flowing parallel sine waves
sand> draw spirograph   # hypotrochoid weave
sand> draw heart        # nested cursive hearts
sand> draw circles      # concentric zen circles
sand> draw star         # ringed 5-point star
sand> draw infinity     # nested infinity loops
sand> draw flower       # 6-petal sakura blossom
sand> draw sun          # sun + beams
sand> draw butterfly    # parametric butterfly
sand> draw hilbert      # unbroken space-filling labyrinth
sand> draw pitchfork    # asu sun devil pitchfork trident
sand> draw asu          # bold asu monogram + pitchfork underline
sand> draw sundevil     # rising desert sun crest + pitchfork
sand> draw rake         # combs the whole tray flat to erase & start over
```
you can also draw custom normalized `[0..1]` stroke json files (`[[[u0, v0], [u1, v1], ...], ...]`):
```text
sand> draw file:my_art.json
```

### write cursive calligraphy
```text
sand> write
Enter cursive text (use \n for new line): Zen Life
Add underline flourish? (y/N): y
```
or one-liner:
```text
sand> write Hello World
```
- draws each word in one continuous cursive stroke, lifts for `i`/`j` dots and `t`/`f`/`x` crossbars, preserves 1:1 aspect ratio, and auto-wraps lines.
- press **`Ctrl+C`** anytime while drawing to abort immediately (`stopl(1.5)`).

### orientation / mirrored fix
it auto-picks a right-handed basis from your 2 corners so text isn't mirrored. if you rotate the tray or stand on another side of the table:
```text
sand> rotate 90         # 0, 90, 180, 270
sand> mirror on         # on / off
```

---

## 6. routines / multi-drawing playlists + digital i/o handshakes

if u want it to draw multiple things in a row and talk to an arduino/plc/external button over the ur5e control box pins (`DO0-7` / `DI0-7`, or `CO0-7` / `CI0-7`, `TO0-1` / `TI0-1`):

### test pins directly (or use the hardcoded pin-3 handshake!)
```text
sand> io                          # print live DI/DO pin states
sand> handshake                   # sends 500ms done pulse to DO3, then waits for DI3 HIGH (aliases: signal, sync, next)
sand> send-signal 3 pulse 500     # pulse any DO pin HIGH for 500ms then LOW
sand> send-signal 3 high          # set DO3 HIGH (or 'low')
sand> wait-signal 3 high          # pause until DI3 goes HIGH (also: low, rising, falling)
sand> wait 2.5                    # sleep 2.5s
```

### build, save & run a routine (with finite or infinite loops!)
inside any routine u can use `repeat <N> ... end` or `loop ... end` (infinite loop until `Ctrl+C`), even nested:
```text
sand> routine new my_show
add[my_show]> draw rake
add[my_show]> loop
add[my_show]> draw zen
add[my_show]> handshake
add[my_show]> draw pitchfork
add[my_show]> handshake
add[my_show]> end
add[my_show]> save
```
*(inside `add[...]>` you can also use `repeat 3` ... `end`, one-liners like `repeat 3 draw heart` or `loop draw zen`, plus `show`, `del <#>`, `move <from> <to>`, `clear`, `cancel`.)*

u can also loop one command straight from the prompt:
```text
sand> repeat 3 draw heart
sand> loop draw zen
```

run it anytime (saved routines also show up in `list` and work with both `run` and `draw`):
```text
sand> list                        # shows all patterns AND saved routines
sand> routine show my_show
sand> run my_show                 # or: draw my_show
sand> run my_show 3               # repeats 3 times
sand> run my_show loop            # repeats forever until Ctrl+C
```
or from zsh: `python3 sand_art.py --run my_show`

*(note: an `example_handshake` routine is already included in `routines/example_handshake.json` — run `routine show example_handshake` to inspect it.)*

---

## 7. standalone wasd keyboard controller (`ur5e_wasd.py`)

if u just want full 6-dof manual keyboard driving (including wrist orientation `U/O/I/K/J/L`, base/tool frame toggle `T`, hold/step toggle `M`):

```zsh
python3 ur5e_wasd.py --cli
# or with python 3.12+ that has tkinter 8.6 for instant KeyPress/KeyRelease gui:
/path/to/python3.12 ur5e_wasd.py
```
*(note: macOS system python 3.9's tk 8.5 crashes on newer macOS, so use `--cli` or python 3.12+ tk 8.6. also close `ur5e_wasd.py` with `ESC` before running `sand_art.py` since both use port `50002/50003` — or run `reconnect` inside `sand_art.py` after closing it.)*

---

## 8. troubleshooting

- **`Connection refused` on `192.168.1.100:50002`:** start `sand_art.py` first, wait for `listen=YES`, then hit **Stop → Play** on the pendant.
- **Port `50002` busy:** `ur5e_wasd.py` is still open. close it (`ESC`), then run `reconnect` in `sand_art.py`.
- **`C207A0: Fieldbus input disconnected`:** disable unused EtherNet/IP / PROFINET / MODBUS in **Installation → Fieldbus** on the pendant.
- **`C204A6: Blending failed`:** already mitigated via the 16-waypoint urscript ring buffer + chord resampling + `acc >= 1.0`. if u manually lowered `accel_mps2` in `board_config.json`, bump it back to `0.8`+.
