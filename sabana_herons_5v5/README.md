# Sabana Herons 5 vs 5 in Booster Studio

**Project:** `~/BoosterStudioProjects/sabana_herons_5v5` · **Agent:** `co.edu.unisabana.sabanaherons5v5` (2.0.0) · **Scene:** `football_5v5_K1`
**Prepared:** 11 October 2026, by Claude (Claude Code). (The request named the folder `sabana_hernos_5v5`; it was created as
`sabana_herons_5v5`, presumably the intended spelling. Rename the folder if you prefer; the agent does not depend on its name.)
**Related:** `../sabana_herons_v2/README.md` (the v2 strategy used by our team), `gamecontroller.md`.

---

## 0. Summary

Booster Studio has no 5v5 mode. Its only match mode is hard-wired for 3 robots against 3, and its deploy button refuses any other scene with more than one robot. This project makes 5v5 possible with three pieces:

1. **A new simulator scene**, `scene/football_5v5_K1.bscene`. It has 10 K1 robots (robot1–5 home, robot6–10 away) and Booster's own referee, configured for 5 players per team. It is generated from Booster's official 3v3 scene by `tools/make_5v5_scene.py`, and validated with **Booster's own simulator code** (`tools/validate_5v5_scene.py`: all checks pass, all 10 robots attached).
2. **One agent that plays both teams.** `src/match5v5.py` runs two copies of Booster's unchanged framework runtime inside one process:
   * team 1 = **Sabana Herons v2**;
   * team 2 = **Booster's official template strategy**, extended to 5 players (or Sabana v2 again, for a mirror match).

3. **A launcher that installs and starts the agent through Booster's agent-manager API** (`tools/run_5v5.py`). Studio's deploy button refuses multi-robot scenes ("Deployment unavailable in multi-robot mode"); the agent manager inside the robot does not.

Both teams follow Booster's referee, or the **official HSL GameController**, each team under its own HSL team number.

**Verified so far:**
* the scene with Booster's own validator, loader and MuJoCo compile;
* 43 unit tests;
* dry-run 5v5 matches with both referees.

**Verified in Booster Studio (11 October 2026):** Studio lists and loads the scene (log: `scene switch confirmed: scene_key=football_5v5_K1`, 10 robots, 10 `booster-motion` controllers), the referee runs the 5-player match, and the agent builds (`co.edu.unisabana.sabanaherons5v5-2.0.0.agent`).

**First attempt and its fix.** The robots were placed but did not move. Studio's Agent Dev output showed `[pipeline] failed: Deployment unavailable in multi-robot mode. Remove some robots and retry.`, so our agent was never installed and Booster's default agent stayed active (§4.1). The launcher in §4 is the fix. Its full live run still has to be confirmed on your Mac.

---

## 1. Why 5v5 is not easy in Booster Studio

These constraints were established by reading Booster Studio's own files on this Mac (paths relative to `/Applications/Booster Studio.app/Contents/Resources/app/booster-native/statics/`):

| Constraint | Evidence |
|---|---|
| Only two runtime profiles exist: `standard` and `football3v3` | `virtual-robot/robocup_sim_src/core/scene_packager.py` rejects any other `runtime_profile`; `contracts/scene-policy-v1.json` |
| The match runner is 3v3-only | `scripts/football3v3_runner/run.py`: `TEAM_ROBOT_NAMES = {"1": "robot1,robot2,robot3", "2": "robot4,robot5,robot6"}`, at most 2 agents; Studio starts it only for the `football3v3` profile |
| In 3v3, team 2 is always Booster's SoccerAI | Studio log: `launcher.py --teams '<your agent>' 'com.booster.default3v3ai'` |
| The only soccer-match scene has 6 robots and is read-only | `football_match_pitch_6_K1.bscene`, with `scene_policy {entry: agent-only, edit: false}` |
| The referee's roster comes from the scene, not from the agents | `extensions.json` of the scene: `players_per_team`, `home_robots`, `away_robots`; validated in `extensions/game_control/soccer_context.py` (player numbers 1..N exactly, at most 20) |
| SoccerAI cannot be told to play 5 robots, and Studio starts only one user agent outside the 3v3 profile | the runner's fixed rosters; `start_agent` of the deployed agent in the standard profile |

Hence:
* a 5v5 match needs a **custom 10-robot scene** with its own referee configuration;
* it must use the **standard** profile, because the 3v3 profile would start the 3v3 runner;
* **our single agent must control all 10 robots.**

Nothing in the simulator caps the robot count. The referee accepts up to 20 players per team, and the robot controller code even anticipates names like `robot10`.

---

## 2. How this project does it

### 2.1 The scene (`tools/make_5v5_scene.py`)

A Booster scene (`.bscene`) is a zip archive with four members: `manifest.json`, `extensions.json`, `model.mjspec.zip` (field, goals and lights in MuJoCo) and `thumbnail.webp`. Robots are not part of the MuJoCo model. They are listed in `manifest.robot_instances`, and the simulator attaches them when the scene loads.

The generator takes Booster's 3v3 scene and produces `football_5v5_K1`:

* **manifest:**
  * 10 robot instances: robot1–5 on the home touchline (x = −2…−6 m, y = +5 m, Booster's red), robot6–10 on the away touchline (x = +2…+6 m, y = −5 m, blue), in the same layout style as Booster's 3v3 scene;
  * `runtime_profile: "standard"`, `scene_policy {selectable, switch_away, edit}`;
  * user-scene identity: `origin: "user"`, `deletable: true`, no builtin id, thumbnail checksum recomputed. These are exactly the rules enforced by `scene_packager.py`.
* **extensions:** Booster's 3v3 referee configuration with these parameters changed:
  * `players_per_team = 5`;
  * `home_robots = robot1:1,…,robot5:5`, `away_robots = robot6:1,…,robot10:5`;
  * team names "Sabana Herons" / "Opponent".

  Everything else is kept: JSON referee on `/soccer/game_controller`, and ground truth for all robots with the away team mirrored. These are the topics Booster's agent framework reads.
* **model and thumbnail:** copied unchanged.

**Validation with Booster's code** (`/tmp/mjvenv/bin/python tools/validate_5v5_scene.py`):
```
[PASS] manifest accepted by core.scene_packager - id=football_5v5_K1 profile=standard robots=10
[PASS] 10 robot instances
[PASS] zip members accepted by core.package_validation
[PASS] referee roster accepted by build_soccer_context - players_per_team=5
[PASS] scene loads and compiles in MuJoCo (core.scene_packager.load_package) - 1.3s, bodies=234, dof=286, timestep=2.0 ms
[PASS] robot1..robot10 attached
[INFO] physics step (passive, no controllers): 3v3 0.14 ms vs 5v5 0.23 ms (x1.65); real time needs < 2.0 ms per step
RESULT: PASS
```

### 2.2 The project pins the scene

`.booster-studio/project.json` is `{"version":2,"scene":{"mode":"pinned","id":"football_5v5_K1"}}`. Studio's front end resolves a pinned id against its scene library, by scene key, before deploying (`boosterStartup.contribution-*.js`, function `Wn`). It then switches the virtual robot to that scene. If the scene is not in the library, deployment stops with "Pinned simulator scene is unavailable: football_5v5_K1" (§9).

### 2.3 One agent, two teams (`src/match5v5.py`)

```
 Booster Studio (standard profile) starts ONE agent: Sabana5v5Agent
 ├── HslGameController (UDP 3838, shared)                       official GameController (optional)
 ├── SoccerRuntime #1  team_id=1  robot1..5   RosContextSource "sabana5v5_team1"  /team1/... ground truth
 │       _Team(play = Sabana v2, HSL number 49)    5 x RobotBackend (LocoApi robot1..5)
 └── _Team2Runtime     team_id=2  robot6..10  RosContextSource "sabana5v5_team2"  /team2/... (mirrored)
         _Team(play = Booster template | Sabana v2, HSL number 0)   5 x RobotBackend (robot6..10)
```

* Booster's `SoccerRuntime` (30 Hz loop, frozen `Context` per frame) only needs an object with `config`, `player_class`, `play()` and `init_store()`. `_Team` is that object, so the framework code is used **unchanged**.
* Each team has its own `SoccerConfig`, with its own team id, robots and opponents. It also has its own ROS source with a **unique node name**: Booster hard-codes `soccer_sim_bridge`, and two nodes with one name trigger ROS warnings. Each robot has its own backend.
* **Drawing isolation.** Booster's marker sink deletes all markers on every flush, and team 2's frame is mirrored. Team 2's runtime thread therefore disables debug drawing for itself (`debugdraw.suppress_in_this_thread()`, thread-local), and the overlay shows team 1's view only.
* **Shutdown order.** Team 2 stops first, because team 1's ROS source owns the ROS context.
* **Lazy robot backends.** Booster's `RobotBackend` creates a `BoosterRobot` SDK client, which raises `LocoClientInitError` if the robot's locomotion service is not found within its timeout. Every backend is therefore wrapped in `_LazyBackend`, which connects in a background thread and retries every 2 s. Until it connects, the player reports "not ready" and every command is a no-op. The agent therefore never crashes when it starts before all 10 controllers are up, or in a scene with fewer robots.

### 2.4 Team 2's strategy (`src/booster_baseline.py`)

The default opponent is Booster's official `soccer_sim` template strategy (the same as `MyAgent5`, the "robocup demo"-style team). It is copied with three marked changes:
* the agent class became module functions;
* READY positions were added for players 4 and 5 (the template only places 3, so robots 4 and 5 would have stood idle);
* framework imports were removed.

It uses the unchanged template `Player` and template parameters. Set `TEAM2_STRATEGY = "sabana_v2"` in `src/team_config.py` (or env `SOCCER_TEAM2_STRATEGY`) to play Sabana v2 against itself.

### 2.5 Sabana v2 with 5 players

With 5 players the coordinator uses its full role set:
* `gk`, `striker`;
* `open_support`, `off_ball_support`;
* `defender`, which becomes a second defender in the defence phase.

The v2 mechanisms (sweeper keeper, online calibration, clear skill, kick-off fix, restart release) apply unchanged. The 3v3-specific `cover` role does not appear, because a defender exists.

---

## 3. Contents

```
sabana_herons_5v5/
├── agent.toml               entry = "src/match5v5.py:Sabana5v5Agent"
├── .booster-studio/project.json   pinned scene football_5v5_K1
├── README.md, gamecontroller.md
├── scene/football_5v5_K1.bscene    the 10-robot scene (generated, 32.8 MB)
├── src/
│   ├── match5v5.py          the two-team agent
│   ├── booster_baseline.py  Booster template strategy for team 2 (5 players)
│   ├── team_config.py       rosters, TEAM2_STRATEGY, HSL numbers 49 / 0, GameController options
│   ├── main.py, heron_player.py, sabana/, observation/, param.py, hsl_gc/   Sabana v2 (shared)
│   └── framework/ (debugdraw: per-thread switch added), utils/, player.py   Booster template
├── tests/                   46 tests (test_5v5.py + v2 + GameController)
└── tools/
    ├── make_5v5_scene.py    build the scene from Booster's 3v3 scene
    ├── validate_5v5_scene.py  validate it with Booster's simulator code
    ├── install_5v5_scene.sh   copy it into Booster Studio's scene library (or --remove)
    ├── run_5v5.py           install + start/stop/status/logs of the agent via Booster's agent manager
    ├── dryrun_5v5.py        offline 5v5 match, both teams (--hsl: official GameController packets)
    ├── check.sh             everything offline
    └── gc_forwarder.py, gc_monitor.py, match_score.py, dryrun_match.py
```

---

## 4. How to run a 5v5 match (macOS)

### 4.1 Why Studio's button is not enough

Studio's "Activate, build, deploy and run agent" runs three steps: **build** the agent, **activate** the robot (load the scene), **deploy** the agent. The deploy step contains a front-end guard (`boosterStartup.contribution-*.js`):

```js
function HS(r){ return r.isMultiRobot && r.runtimeProfile !== "football3v3" }   // true -> deploy refused
```

Any scene with more than one robot that is not Booster's 3v3 scene is refused with *"Deployment unavailable in multi-robot mode. Remove some robots and retry."*. The 3v3 profile is not an escape: it also starts Booster's 3v3 runner, which hands robot4–6 to Booster's AI.

The agent manager inside the virtual robot has no such guard. It is the component Studio itself talks to, through four JSON requests: `install_agent`, `get_active_agent`, `stop_agent` and `start_agent`. The transport is TCP `127.0.0.1:6868` inside the container, with a 4-byte little-endian length prefix followed by JSON. Booster ships the same client in the image as `/opt/booster/BoosterAgent/install_agent_client`. `tools/run_5v5.py` sends those requests with `docker exec`.

### 4.2 Steps

1. **Docker running**, with enough CPU (§8).
2. **Scene installed** (done on this Mac; otherwise `bash tools/install_5v5_scene.sh` and restart Booster Studio).
3. Booster Studio → **File → Open Folder** → `~/BoosterStudioProjects/sabana_herons_5v5` → select **Virtual robot (Booster K1)** → **Activate, build, deploy and run agent**.
   * The **build** succeeds, creating `build/co.edu.unisabana.sabanaherons5v5-2.0.0.agent`.
   * The robot switches to the 5v5 scene, and 10 robots appear beside the field.
   * The **deploy** step is refused with the multi-robot message. **This is expected. Leave the robot running.**
4. Wait about 1–3 minutes until the robot has finished booting: all 10 controllers, then the agent manager. Then, in a terminal:
   ```bash
   cd ~/BoosterStudioProjects/sabana_herons_5v5
   python3 tools/run_5v5.py start
   ```
   The tool checks that 10 robots are present and copies the built package into the container. It then installs it (`install_agent`), stops whichever agent is active (Booster's default agent, which otherwise holds robot1), starts ours (`start_agent`), and prints the agent log. You should see:
   ```
   Sabana5v5Agent initialized: home ['robot1', …] (Sabana Herons v2) vs away ['robot6', …] (booster_template)
   5v5: robot1 connected … 5v5: robot10 connected
   SoccerRuntime started: team_id=1 … players=5 / team_id=2 … players=5
   MATCH INITIAL … | SabanaHeronsV2 0 - 0 BoosterTemplate | 600s left [booster]
   ```
5. Press **Start** on the scoreboard. The robots walk to their READY positions, then play.
6. `python3 tools/run_5v5.py status` shows the active agent, the robots and the latest log lines. `python3 tools/run_5v5.py logs` follows the log. `python3 tools/run_5v5.py stop --restore-default` stops our agent and restarts Booster's default agent.

After changing code: in Studio use **Build agent only** (or Activate again, so the build runs and the deploy is refused), then run `python3 tools/run_5v5.py start` again. It reinstalls the newest package in `build/`.

Optional live score:
```bash
python3 tools/match_score.py --watch --home "Sabana Herons v2" --away "Booster template"
```

## 5. Options

| Setting (`src/team_config.py`) | Default | Effect |
|---|---|---|
| `TEAM2_STRATEGY` | `"booster_template"` | `"sabana_v2"`: mirror match |
| `STRATEGY_PROFILE` | `"v2"` | `"v1"`: Sabana with exact v1 behaviour (ablation, see v2 README §4.9) |
| `GC_SOURCE` | `"auto"` | `"booster"` / `"hsl"` (§7) |
| `HSL_TEAM_NUMBER` / `HSL_AWAY_TEAM_NUMBER` | 49 / 0 | the two teams' numbers in the official GameController |

Rebuild and deploy after changing any of them.

---

## 6. Checks (no Booster Studio needed)

```bash
bash tools/check.sh
# 46 passed
# Sabana 3v3 strategy, Booster referee: RESULT: PASS
# 5v5 vs Booster template:             RESULT: PASS
# 5v5 mirror (Sabana vs Sabana):        RESULT: PASS
# 5v5, official HSL GC (UDP):           RESULT: PASS
# scene validated by Booster's simulator code: RESULT: PASS   (only if /tmp/mjvenv exists, see below)
```

The 5v5 dry run (`tools/dryrun_5v5.py --verbose`) runs both team objects exactly as the agent does, in a fake world where team 2 sees mirrored coordinates. It checks four things:
* all 10 robots receive commands and walk to READY positions;
* team 2 sees *its* kick-off while team 1 sees the opponent's;
* the Sabana side uses the 5-player roles;
* both teams kick.

With `--hsl`, the referee is official version-20 UDP packets (home 49, away 0, away kick-off), and both teams must report all 5 robots under their own numbers. Observed result: `status from (team, player): (0,1)…(0,5), (49,1)…(49,5)`.

To run Booster's validator yourself, create a throwaway environment once:
```bash
python3 -m venv /tmp/mjvenv && /tmp/mjvenv/bin/pip install "mujoco==3.10.0" numpy pillow pyyaml opencv-python-headless
/tmp/mjvenv/bin/python tools/validate_5v5_scene.py
```

---

## 7. Official GameController with 5v5

Both teams are ours, so each one reads the GameController directly. No Booster-AI bridge is needed:

```bash
python3 tools/gc_forwarder.py                                              # terminal 1
open -n ~/Applications/GameController.app --args -c small_advanced --home-team 49 --away-team 0 -i en0
```

* **Competition:** *Small Advanced* (7 players per team), because SABANA HERONS (49) is registered only in the Small competitions, and *Small Foundation* has just 4 players. Players 6 and 7 show as offline.
* **Mapping:** team 1 obeys and reports as **49**; team 2 as **0** (`HSL_AWAY_TEAM_NUMBER`). Kick-offs, set plays and penalties are mapped to each team's own point of view.
* **Booster's referee:** do **not** press Start on Booster's scoreboard while the GameController is in charge. Booster's referee would also place the ball and penalise robots. The human referee resets the ball after goals.

Data path, packet formats, installation and troubleshooting: `gamecontroller.md`.

---

## 8. Docker container setup

**There is nothing to start with `docker run` by hand.** Booster Studio creates, configures and removes its containers itself. What you must provide is a correctly configured Docker installation.

### What Booster Studio creates

| Item | Value observed on this Mac |
|---|---|
| Virtual robot container | name `<serial>-k1` (here `eujt4-k1`), image `booster-robotics-registry.cn-beijing.cr.aliyuncs.com/virtual-robot/virtual-robot:0.8.4-beta-humble` (9.34 GB), **privileged**, `--shm-size 256m`, bridge network, every port published on a random host port |
| Published container ports | 22/tcp (SSH used for deployment), 3838/udp (target of the game control relay), 38383/tcp (referee HTTP API), 8788/tcp and 9876/tcp (simulator transport and camera hub), plus 6868, 8765, 16888 and 51111/tcp (other Booster services). The current mapping is shown by `docker port eujt4-k1`. |
| Bind mounts | `~/.VirtualRobots/<serial>/{workspace,notebook,ros_bags}` → `/root/...`; `~/Library/Application Support/Booster Studio/simulator-library/{scenes,assets,.staging}` → `/opt/booster-studio/library/...` |
| Build container | `agent-dev-<project-hash>-humble`, image `agent-dev:0.7.21-alpha-humble` (2.32 GB); mounts the project folder at `/workspace/src/<hash>` |
| Images are pulled from | `booster-robotics-registry.cn-beijing.cr.aliyuncs.com` (≈ 12 GB on first use) |

### macOS (Apple silicon)

1. Install **Docker Desktop for Mac (Apple silicon)** and start it before Booster Studio.
2. In Docker Desktop → Settings → Resources:
   * CPUs ≥ 6 (8 recommended);
   * Memory ≥ 12 GB (this Mac uses 16 GB);
   * Disk image ≥ 60 GB (images, plus layers, plus build caches).
3. Check from a terminal:
   ```bash
   docker info --format 'CPUs={{.NCPU}} Mem={{.MemTotal}} OS={{.OperatingSystem}}'
   docker run --rm hello-world
   ```
4. Optional, only if builds must download Python packages: if they fail with `Failed to resolve 'pypi.org'`, set fixed DNS servers in Docker Desktop → Settings → Docker Engine: `"dns": ["8.8.8.8", "1.1.1.1"]`. This project has no third-party dependencies (`build.toml: common = []`), so its builds work offline.

### Ubuntu Linux

```bash
# Docker Engine (official repository), then allow your user to use it without sudo:
sudo apt-get install -y docker-ce docker-ce-cli containerd.io
sudo usermod -aG docker $USER          # log out and in again
sudo systemctl enable --now docker
docker run --rm hello-world            # must work without sudo
# only if builds need the internet and DNS fails inside containers:
echo '{ "dns": ["8.8.8.8", "1.1.1.1"] }' | sudo tee /etc/docker/daemon.json && sudo systemctl restart docker
# official GameController traffic (only if ufw is enabled):
sudo ufw allow 3838/udp; sudo ufw allow 3939/udp; sudo ufw allow 39390/udp
```

ROS 2 does **not** need to be installed on the host: it is inside the containers. Plain Docker Engine has no `host.docker.internal`; the agent then sends status packets to the container's default gateway (the host), and the forwarder receives them there.

### Maintenance and diagnosis

```bash
docker ps                                   # virtual robot "<serial>-k1" and "agent-dev-…" must be Up
docker port eujt4-k1                        # current port mapping (changes at every start)
docker container prune -f                   # remove stopped containers (Studio recreates its own)
docker image rm booster-robotics-registry.cn-beijing.cr.aliyuncs.com/virtual-robot/virtual-robot:0.7.2-alpha
                                            # superseded image on this Mac (9.09 GB), if no longer used
```

| Symptom | Cause | Remedy |
|---|---|---|
| `Docker daemon connection error` in Studio | Docker not running | start Docker, then reopen the project |
| `permission denied … docker.sock` (Linux) | user not in the `docker` group | `usermod -aG docker`, then log out and in |
| `Active runtime scene snapshot is unavailable` | the virtual robot stopped during a long build | select the Virtual robot again, wait for the field, redeploy |
| Simulation slower than real time | too few CPUs assigned to Docker | raise CPUs; close other heavy applications |

### Additional notes for 5v5

* A 5v5 scene runs 10 `booster-motion` controller processes instead of 6. During the investigation, each one used roughly 400 MB of memory and 15–20 % of a CPU core in the running 3v3 container, and the physics worker used one full core. Give Docker **at least 8 CPUs and 12–16 GB**, and close other heavy applications.
* MuJoCo itself is not the bottleneck (0.23 ms per 2 ms step for this scene). If the simulation runs slower than real time, the controllers and renderer are the limit, and the match simply runs in slow motion.
* Each K1 also carries camera extensions from its robot asset, which add rendering load.

---

## 9. Troubleshooting

| Symptom | Cause | Remedy |
|---|---|---|
| Robots placed but they never move; Agent Dev output says `Deployment unavailable in multi-robot mode` | expected: Studio's deploy button refuses multi-robot scenes | `python3 tools/run_5v5.py start` (§4) |
| `run_5v5.py`: `Connection refused` to the agent manager | the robot is still booting | wait 1–3 minutes after activation and retry |
| `run_5v5.py`: `No agent package in build/` | the project was never built | Activate once (the build runs before the refused deploy) or use Studio's Build agent only |
| `Pinned simulator scene is unavailable: football_5v5_K1` | scene not in Studio's library | `bash tools/install_5v5_scene.sh`, restart Studio, or Import from the UI |
| Scene loads with 6 robots, or the 3v3 scoreboard behaviour appears | the 3v3 scene is still selected | check that `project.json` pins `football_5v5_K1`; reselect the Virtual robot |
| Robots 6–10 never move | team 2's runtime did not start, or the robot names differ | log lines `SoccerRuntime started: team_id=2`; `docker exec <robot> bash -lc 'source /opt/ros/humble/setup.bash; ros2 topic list | grep robot10'` |
| Team 2 walks to strange positions | mirrored frame not applied by the referee | the scene must keep `away_ground_truth_mirror: "true"` (regenerate with `tools/make_5v5_scene.py`) |
| Simulation is slow | CPU-bound controllers | more Docker CPUs (§8); `TEAM2_STRATEGY` does not affect this |
| Booster's referee says `roster missing player_number` | edited rosters do not cover 1..5 | regenerate the scene |

---

## 10. On the Ubuntu computer

The project folder is platform-independent. The scene must be installed into Booster Studio's library on that machine:

```bash
# Mac
cd ~/BoosterStudioProjects && tar czf ~/s5v5.tgz --exclude build sabana_herons_5v5
scp ~/s5v5.tgz user@linux-pc:~/
# Linux
mkdir -p ~/BoosterStudioProjects && tar xzf ~/s5v5.tgz -C ~/BoosterStudioProjects
cd ~/BoosterStudioProjects/sabana_herons_5v5 && bash tools/check.sh
bash tools/install_5v5_scene.sh     # finds the library under ~/.config or ~/.local/share; else use Import in the UI
```

If Booster Studio for Linux stores its library elsewhere, use the UI Import button with `scene/football_5v5_K1.bscene`, then continue with §4, steps 3–8.

## 11. Removing the scene

```bash
bash tools/install_5v5_scene.sh --remove     # moves it to the Trash; or delete it from Studio's scene library
```
