> **Applies to `sabana_herons_5v5`, with these differences** (details in README.md, section 7):
> * both teams are ours (one agent process): team 1 obeys and reports as HSL team **49**, team 2 as
>   `HSL_AWAY_TEAM_NUMBER` (default **0**, Invisibles); no Booster-AI bridge is needed (`GC_DRIVE_OPPONENT = False`);
> * start the GameController with a competition that has at least 5 players and lists team 49:
>   `open -n ~/Applications/GameController.app --args -c small_advanced --home-team 49 --away-team 0 -i en0`
>   (Small Advanced, 7 players per team: players 6 and 7 simply show as offline);
> * Booster's referee in the 5v5 scene is configured for 5 players per team; do not press Start on its scoreboard
>   while the official GameController is in charge.
> Everything else (forwarder, relay, packet formats, installation) is identical.

# gamecontroller.md: how Sabana Herons talks to the referee

This explains how the robots learn the game state (INITIAL, READY, SET, PLAYING, kick-offs,
free kicks, penalties, score) in:

* **`SabanaHerons`** (`~/BoosterStudioProjects/SabanaHerons`): Booster's simulator referee only;
* **`sabanaVSbooster`** (this folder): Booster's simulator referee **or** the official HSL
  GameController;

and how to install and run the **official GameController**
(`https://github.com/RoboCup-HumanoidSoccerLeague/GameController`) so it works smoothly with
Booster Studio.

Written 2026-10-11 by Claude (Claude Code). Everything marked **verified** was run on this Mac
that day; everything else is marked as not verified.

**Verified with the real GameController (2026-10-11, 17:43):** GameController v7.0.0-rc.3
(`-c small_foundation --home-team 49 --away-team 0 -i en0`) + `tools/gc_forwarder.py` +
`sabanaVSbooster` deployed in Booster Studio. The agent logged
`HSL GameController: first packet from …: v20 # 0 INITIAL kick=49 … | team 49: 0 - team 0: 0`
and `Referee in charge: official HSL GameController`.

---

## 0. Short version

* In Booster Studio there is already a referee: the **simulator referee** (Booster's
  "GameControl" extension inside the virtual robot). It is automatic: it places the ball, moves
  through READY/SET/PLAYING, detects goals and out-of-bounds, and penalises robots. It talks to the
  agents through the ROS 2 topic **`/soccer/game_controller`** (JSON text). Both teams listen to it.
  This is what `SabanaHerons` uses, and what `sabanaVSbooster` uses by default.
* The **official HSL GameController** is a desktop app operated by a human referee. It sends
  binary UDP packets (`RGme`, version **20**) to port **3838** twice per second. Docker containers
  don't hear that LAN broadcast, but Booster Studio has a hidden **relay**: anything sent to
  `127.0.0.1:3838` on the host is forwarded into the virtual robot. `tools/gc_forwarder.py` moves
  the broadcast onto that relay, and the `sabanaVSbooster` agent listens on 3838 inside the
  container.
* Booster's SoccerAI (team 2) can't listen to the official GameController by itself;
  `sabanaVSbooster` republishes the GameController state on its topic and reports its robots to
  the GameController (section 5, item 0).

---

## 1. The pieces

| Piece | Where it runs | What it sends | To whom |
|---|---|---|---|
| **Booster simulator referee** (`extensions/game_control` in the virtual robot) | inside the `virtual-robot` container | JSON on ROS 2 topic `/soccer/game_controller` (format version 19, ~2 Hz) | all agents (both teams) |
| Booster referee HTTP API | same container, port 38383 (Docker maps it to a random host port) | `GET /status`, `GET /result`, `POST /match/start`, `POST /match/end`, `GET /events` | Studio's scoreboard, `tools/match_score.py` |
| **Booster Studio game control relay** (`game_control_relay.rs` in Studio's native addon) | on the host, UDP `127.0.0.1:3838` | forwards each datagram to the container's UDP 3838 | whatever listens on 3838 in the container |
| **Official HSL GameController** v7 | on the host or any LAN computer | UDP broadcast `RGme` v20 to port 3838 (2 Hz, 5 Hz when stopped) | robots |
| Robot status (`RGrt` v4) | robots | UDP unicast to the GameController's port 3939 | GameController (shows robots online/fallen) |
| `tools/gc_forwarder.py` (this folder) | on the host | GC broadcast → `127.0.0.1:3838`; status `:39390` → GC `:3939` | relay / GameController |

Where to find Booster's code on your Mac:

```
/Applications/Booster Studio.app/Contents/Resources/app/booster-native/statics/
  virtual-robot/robocup_sim_src/extensions/game_control/   the simulator referee (Python)
      service.py                 options: --publish-transport udp|json_string, --json-topic, --udp-port 3838
      game_control_packet.py     its UDP encoder (version 19)
      publishing/http.py         the HTTP API above
      control.py                 the automatic-referee options (place ball, score goals, penalties…)
  scripts/football3v3_runner/    starts team 1 = your agent, team 2 = com.booster.default3v3ai
```

---

## 2. Booster's referee → agents (both projects)

### 2.1 The message

The referee publishes `std_msgs/String` on `/soccer/game_controller`. Real message captured from
the running match (**verified**; players trimmed to 2):

```json
{"version":19,"packetNumber":54,"playersPerTeam":3,"competitionType":"LARGE","stopped":false,
 "gamePhase":"NORMAL","state":"PLAYING","setPlay":"CORNER_KICK","firstHalf":true,"kickingTeam":1,
 "secsRemaining":350,"secondaryTime":45,
 "teams":[
  {"teamNumber":1,"fieldPlayerColour":1,"goalkeeperColour":0,"goalkeeper":1,"score":1,
   "penaltyShot":0,"singleShots":0,"messageBudget":12000,
   "players":[{"penalty":"NONE","secsTillUnpenalised":0,"warnings":0,"cautions":0},
              {"penalty":"ILLEGAL_POSITIONING","secsTillUnpenalised":28,"warnings":0,"cautions":0}]},
  {"teamNumber":2, ... "score":1, ...}]}
```

It is the classic RoboCup GameController packet written as JSON, with team numbers **1 and 2**
(equal to `SOCCER_TEAM_ID`).

### 2.2 How the agent reads it (Booster's framework, unchanged in both projects)

```
/soccer/game_controller (JSON)
   │  src/framework/ros_source.py      subscribes (topic from SOCCER_GAME_CONTROLLER_TOPIC,
   │                                   default /soccer/game_controller)
   ▼
src/framework/game_codec.py            JSON → GameControlState (src/framework/types.py)
   ▼
src/framework/runtime.py               builds Context(game=...) 30 times per second and sets
   │                                   player.context for every robot
   ▼
src/main.py play(context, players, store)
```

### 2.3 What the Sabana Herons strategy does with each field

| Field | Used in | Effect |
|---|---|---|
| `state` READY | `main.get_phase` → `_act_ready` | walk to start positions |
| `state` SET / INITIAL / FINISHED | `get_phase` → STOPPED | stand still |
| `state` PLAYING + `secondaryTime > 0` + `kickingTeam` | `get_phase` → OUR_KICKOFF / OPP_KICKOFF | short kick-off / wall outside the circle |
| `setPlay` + `kickingTeam` | `get_phase` → OUR_SET_PLAY / OPP_SET_PLAY | play normally / keep 1.65 m from the ball |
| `stopped` | `get_phase` | STOPPED |
| `teams[].goalkeeper` | `sabana/coordinator._goalkeeper_id` | which player is keeper |
| `teams[].players[i].penalty` | `Player.is_penalized` (`player.py`) | penalised robots stop and lose their role |
| `teams[].score` | `MatchReporter` (sabanaVSbooster only) | `MATCH` / `GOAL!` log lines |

### 2.4 `SabanaHerons` folder

That's all it does: it **only** follows Booster's referee. It never opens a UDP socket and
ignores the official GameController completely. Booster's SoccerAI on team 2 reads the same
topic, so both teams always agree on the game state.

---

## 3. `sabanaVSbooster`: two referees

### 3.1 Choosing the referee

`src/team_config.py`, `GC_SOURCE` (or env `SOCCER_GC_SOURCE`):

| Value | Our team (Sabana, team 1) follows | Booster AI (team 2) follows |
|---|---|---|
| `"auto"` (default) | official GameController **while its packets arrive** (≤ 2 s old); otherwise Booster's referee | Booster's referee |
| `"booster"` | Booster's referee (exactly like `SabanaHerons`) | Booster's referee |
| `"hsl"` | official GameController only; without packets our robots stand still | Booster's referee |

The yellow label above the field shows `[HSL-GC]` or `[sim-referee]`, and the log says
`Referee in charge: official HSL GameController` / `Booster simulator referee` on every switch.

### 3.2 The data path (verified hop by hop on this Mac)

```
 official GameController (host, interface en0)
      │ UDP broadcast RGme v20 → 192.168.0.255:3838 / 255.255.255.255:3838
      ▼
 tools/gc_forwarder.py  (host, listens on *:3838 next to Studio's relay, ignores 127.* sources)
      │ unicast → 127.0.0.1:3838
      ▼
 Booster Studio game control relay (host 127.0.0.1:3838)
      │ → Docker port mapping (e.g. host 55014 → container 3838/udp)
      ▼
 virtual robot container, UDP 3838
      │  (the team sandboxes only isolate the filesystem, not the network)
      ▼
 sabanaVSbooster agent: src/hsl_gc/receiver.py thread
      │ protocol.parse_control → to_game_control_state:
      │   our HSL team 49 → team 1, the other HSL team → team 2,
      │   kickingTeam 49 → 1, other → 2, 255 stays 255,
      │   penalty codes → framework Penalty enum
      ▼
 main.play(): context = _gc.apply(context); every player.context = context
      → same strategy code as in §2.3

 return path, 1 Hz per robot:
 agent → RGrt v4 (player 1..3, team 49, fallen, pose in mm, ball relative to robot)
      → host.docker.internal:39390 (Linux: the container's default gateway, e.g. 172.17.0.1)
      → tools/gc_forwarder.py → GameController IP:3939 → robots show as connected
```

Why port 39390 and not 3939 directly: on Docker Desktop, packets from a container to
`host.docker.internal` arrive on the host's loopback, while the GameController listens on the
interface you choose (e.g. en0). The forwarder re-sends them from the host to the GameController's
address, which works in every setup.

### 3.3 Message formats (from the official header)

`game_controller_msgs/headers/RoboCupGameControlData.h` in the official repo; our decoder is
`src/hsl_gc/protocol.py` (little-endian, no padding):

| Message | Header | Version | Size | Layout |
|---|---|---|---|---|
| control (GC → robots, :3838) | `RGme` | **20** | **158 B** | 4s, 10×u8 (version, packetNumber, playersPerTeam, competitionType, stopped, gamePhase, state, setPlay, firstHalf, kickingTeam), 2×i16 (secsRemaining, secondaryTime), 2× TeamInfo [6×u8, 2×u16, 20× RobotInfo(penalty, secsTillUnpenalised, cautions)] |
| control, Booster's encoder | `RGme` | 19 | 198 B | same, RobotInfo has a 4th byte `warnings` (we decode it too) |
| status (robot → GC, :3939) | `RGrt` | 4 | 32 B | 4s, 4×u8 (version, playerNum, teamNum, fallen), 6×f32 (pose x,y mm, θ rad, ballAge s, ball x,y mm) |

Penalty codes (v20): 0 none, 1 illegal positioning, 2 motion in set, 3 motion in stop,
4 local game stuck, 5 incapable robot, 6 picked up, 7 ball holding, 8 leaving the field,
9 arms/hands, 10 pushing, 11 cautioned, 12 sent off, 13 substitute. Codes 3 and 11 do not exist
in Booster's framework enum and are mapped to MOTION_IN_SET / PICKED_UP (both "penalised").

`tests/test_hsl_gc.py` checks the sizes, a full round trip, team renumbering, rejection of other
games and of the old version 12, the status packet, the referee switch, and **decodes a packet
produced by Booster's own encoder** (`game_control_packet.py` from the app).

---

## 4. Install and run the official GameController

### 4.1 macOS (already done on this Mac)

Installed **v7.0.0-rc.3** (latest published release, packet version 20, same as `master`) from
the official releases page into `~/Applications/GameController.app` (no admin rights needed):

```bash
curl -L -o /tmp/GC.dmg https://github.com/RoboCup-HumanoidSoccerLeague/GameController/releases/download/v7.0.0-rc.3/GameController-7.0.0-rc.3.dmg
hdiutil attach -nobrowse -mountpoint /tmp/gcdmg /tmp/GC.dmg
mkdir -p ~/Applications && cp -R /tmp/gcdmg/GameController.app ~/Applications/
hdiutil detach /tmp/gcdmg
xattr -cr ~/Applications/GameController.app        # clear the quarantine flag (README advice)
```

Start it pre-filled for our games:

```bash
open -n ~/Applications/GameController.app --args -c small_foundation --home-team 49 --away-team 0 -i en0
```

* `-c small_foundation`: **SABANA HERONS (49)** is registered in the *Small* competitions only
  (`config/small_foundation/teams.yaml`). Small–Foundation has 4 players per team; player 4 simply
  shows as offline in a 3v3 sim game.
* `--away-team 0`: "Invisibles", the placeholder opponent. Booster's AI isn't an HSL team; any
  other number works.
* `-i en0`: the Mac's Wi-Fi/Ethernet interface (`ifconfig` shows yours). It must have a broadcast
  address, so pick a real interface, not `lo0`.
* macOS may ask "Allow incoming network connections?" for GameController and for `python3`
  (forwarder): click **Allow**.

**From source** (the cloned repo is in `~/GameControllerHSL`). Compiling is currently blocked on
this Mac because the Xcode license has not been accepted; every `cargo build` fails at the link step
with *"You have not agreed to the Xcode license agreements"*. Once you run the first line, it works:

```bash
sudo xcodebuild -license accept          # once, needs your password
cd ~/GameControllerHSL/frontend && npm ci && npm run build
cd ~/GameControllerHSL && cargo build -r
cargo run -r -- -c small_foundation --home-team 49 --away-team 0 -i en0
```

(Rust 1.96, Node 26, npm and libclang via Xcode are already installed.)

### 4.2 A match with the official GameController (Booster Studio + sabanaVSbooster)

1. Booster Studio: open `~/BoosterStudioProjects/sabanaVSbooster`, Virtual robot, **Activate,
   build, deploy and run agent**. The log must show
   `HSL GameController: listening on UDP 3838 (source=auto, our HSL team=49, ...)`.
2. Terminal 1:
   ```bash
   cd ~/BoosterStudioProjects/sabanaVSbooster && python3 tools/gc_forwarder.py
   ```
3. Start the GameController (4.1) and press **Start** in its launcher.
4. Within a second the forwarder prints
   `forwarded=… | v20 # … INITIAL … | team 49: 0 - team 0: 0`, the agent logs
   `HSL GameController: first packet from …` and `Referee in charge: official HSL GameController`,
   and the GameController shows our 3 robots as connected (from the status packets).
5. Drive the game from the GameController: **Ready → Set → Play**, set plays, penalties, and
   **Goal** (the GameController can't see the ball; the human referee presses Goal).
6. **Don't** press Start on Booster's scoreboard: Booster's AI follows the GameController
   through our bridge, and the GameController shows Invisibles players 1–3 as connected.

Optional checks:

```bash
python3 tools/gc_monitor.py            # what the GameController is broadcasting
python3 tools/match_score.py --watch   # Booster referee's score (what the simulator counted)
```

### 4.3 Test the chain without the GameController app

```bash
python3 tools/gc_forwarder.py &        # terminal 1
python3 tools/gc_monitor.py --fake     # terminal 2: tiny GameController, 49 vs 0,
                                       # INITIAL 5 s → READY 10 s → SET 5 s → PLAYING
```

Never run `--fake` while a real GameController is running on the same network.

---

## 5. Limits of mixing the official GameController with Booster's simulator

Read this before using the official GameController for full matches:

0. **Booster's AI and the official GameController (added 2026-10-11).** Booster's SoccerAI only
   reads `/soccer/game_controller` (the latest message wins), has no UDP listener and sends no
   status, and Booster's referee can't be driven from outside (its HTTP API is only
   start / end / status). So `sabanaVSbooster` does both jobs for it while the GameController is in
   charge:
   * **show** (`GC_SHOW_OPPONENT`): our agent also sends status packets for the AI's 3 robots as
     the GameController's other team (e.g. Invisibles 0, players 1–3), with their real simulated
     positions turned into their own frame. Their *fallen* flag is unknown and always reported as 0.
   * **obey** (`GC_DRIVE_OPPONENT`, `src/hsl_gc/booster_bridge.py`): our agent publishes the
     GameController state on `/soccer/game_controller` in Booster's JSON format (tagged
     `"source":"hsl-gc"`, teams renumbered 1 = us, 2 = AI) at 10 Hz, and republishes right after
     every message from Booster's referee. Measured in the real container (private test topic,
     10 s): the AI saw Booster's referee state on **1 of 262 ticks (0.38 %)**, a ~33 ms blip about
     every 9 s. The real SoccerAI decoder from the app parses our JSON correctly
     (`tests/test_hsl_gc.py`).
   * **Rules for this mode:** **don't press Start on Booster's scoreboard.** Booster's referee must
     stay idle (INITIAL), otherwise it also places the ball, teleports robots and penalises them
     on its own. As a result nothing resets the ball after goals or out-of-bounds; the human
     referee does that.
   * When the GameController stops sending (> 2 s), the bridge goes quiet and Booster's referee
     is in charge of both teams again within 0.5 s.
   * Not yet verified in a full match with the real GameController (needs a rebuild/deploy of
     this version).
1. **Two referees exist at once.** Booster's referee keeps running inside the simulator: it
   resets the ball after goals and out-of-bounds, penalises robots (and teleports them), and
   it is the only referee Booster's AI (team 2) listens to. The official GameController only
   controls our team.
2. **Keep them in step by hand**, or use the official GameController for what it is good at
   here: practising HSL procedures with our team (kick-off and set-play behaviour, penalties,
   stop/resume, timeouts) while Booster's referee runs the simulation.
3. **Goals and penalties in the official GameController are entered by the operator.** Its
   penalty doesn't remove the robot from the simulated field; our robot just stops (as the rules
   expect), while Booster's referee may penalise it separately.
4. **Side and colours** don't matter: the simulator gives each team coordinates where +x is the
   opponent goal, and colours aren't used by the strategy.
5. **Team messages** (port 10000 + team): our agent doesn't send any, so the message budget
   stays untouched.
6. `firstHalf`, `secsRemaining`, `gamePhase` (penalty shoot-out, timeout) are passed through, but the
   strategy only reacts to the fields in §2.3.

---

## 6. On the Linux computer

* **Agents and Booster's referee:** identical to macOS (all inside Booster's containers).
* **Official GameController on Ubuntu 22.04** (x86_64):
  ```bash
  sudo apt install libwebkit2gtk-4.1-0 libgtk-3-0     # Tauri 2 runtime libraries
  curl -L -o gc.tar.bz2 https://github.com/RoboCup-HumanoidSoccerLeague/GameController/releases/download/v7.0.0-rc.3/game_controller-7.0.0-rc.3-x86_64-unknown-linux-gnu.tar.bz2
  tar xjf gc.tar.bz2 && cd game_controller-7.0.0-rc.3-x86_64-unknown-linux-gnu
  ./game_controller -c small_foundation --home-team 49 --away-team 0 -i <your interface, e.g. enp3s0>
  ```
  (Archive layout checked: `game_controller` launcher script, `target/release/game_controller_app`,
  `config/`. Running it on Ubuntu has **not** been verified.)
* **Forwarder:** `python3 tools/gc_forwarder.py`. Booster Studio for Linux uses the same native
  relay design, but that has **not** been verified on Linux. If the agent never logs
  `first packet`, bypass the relay: `python3 tools/gc_forwarder.py --direct` (sends to the
  container's mapped UDP port found with `docker port`).
* **Status packets:** plain Docker Engine has no `host.docker.internal`; the agent then sends to
  the container's default gateway (the host, usually `172.17.0.1`), where the forwarder listens.
* **Firewall** (if `ufw` is on): `sudo ufw allow 3838/udp; sudo ufw allow 3939/udp; sudo ufw allow 39390/udp`.

---

## 7. Booster's C++ `robocup_demo` and `SabanaHerons2` (ROS 2 path, not used in Studio)

`robocup_demo/src/game_controller` (and the copy in `SabanaHerons2`) is a ROS 2 node that binds
`0.0.0.0:3838`, reads `HlRoboCupGameControlData` and publishes
`/booster_soccer/game_controller` (`game_controller_interface/GameControlData`) for the C++ brain.
It only accepts **`HL_GAMECONTROLLER_STRUCT_VERSION 12`** (the old HL GameController format)
and drops everything else with `packet from … invalid version`. The official GameController v7
sends version **20**, so that stack will **not** follow the official GameController until its
header and `handle_packet` are ported to v20 (the layout in §3.3 is the reference). Booster
Studio's Python agents, including both Sabana projects, don't use that node at all.

---

## 8. Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| forwarder never prints `forwarded=` > 0 | GameController not started / wrong interface / firewall | press Start in the launcher; `-i en0`; allow incoming connections; `python3 tools/gc_monitor.py` must show packets |
| forwarder forwards, agent never logs `first packet` | relay not running (Studio closed / no Virtual robot) or another agent deployed | reopen the project and select the Virtual robot; on Linux try `--direct` |
| agent logs `has teams 0/5, not our team 49; ignored` | GameController set up for other teams | choose SABANA HERONS (49) in the launcher |
| agent logs `cannot listen on UDP 3838` | something else in the container uses 3838 | the agent keeps using Booster's referee; set `GC_UDP_PORT` and forward there |
| GameController shows no robots for Invisibles / Booster AI ignores Ready/Set/Play | agent built before 2026-10-11 18:00, or `GC_SHOW_OPPONENT` / `GC_DRIVE_OPPONENT` off, or forwarder not running | rebuild + deploy `sabanaVSbooster`; log must show `Booster AI bridge ready` and `Booster AI now follows: official HSL GameController` |
| Booster AI and our team disagree / robots teleported | Start was pressed on Booster's scoreboard while using the GameController | press End on Booster's scoreboard; drive the game from the GameController only |
| GameController shows our robots offline | status not reaching it | forwarder must be running; `--gc-ip <GameController IP>`; check `status=` counter |
| our robots stand still in `"hsl"` mode | no fresh packets | GameController running + forwarder, or switch to `"auto"` |
| `cargo build` fails "Xcode license" | license not accepted | `sudo xcodebuild -license accept` |
