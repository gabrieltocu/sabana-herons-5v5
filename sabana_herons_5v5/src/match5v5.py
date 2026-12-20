"""5 vs 5 entry point: ONE Booster Studio agent that runs BOTH teams (agent.toml entry).

Why one process: Booster Studio's two-agent match runner only exists for the 3v3 profile
(scripts/football3v3_runner: hard-coded robot1-3 vs robot4-6 and Booster's AI). In the "standard"
profile of our 10-robot scene, Studio starts exactly one deployed agent, so this agent creates two
Booster framework runtimes, one per team, inside the same process:

  team 1 (home): SoccerConfig(team_id=1, robots robot1..5, opponents robot6..10)
                 strategy: Sabana Herons v2  (src/main.py play/init_store, HeronPlayer)
  team 2 (away): SoccerConfig(team_id=2, robots robot6..10, opponents robot1..5)
                 strategy: team_config.TEAM2_STRATEGY (Booster template or Sabana v2 mirror)

Each runtime is Booster's unchanged SoccerRuntime (30 Hz thread) with its own RosContextSource
(team-relative ground truth from /team{1,2}/..., team 2 mirrored by the referee) and one
RobotBackend per robot (LocoApi of robotN). SoccerRuntime only needs an object with `config`,
`player_class`, `play()` and `init_store()`; `_Team` below is that object.

GameController: one HslGameController (UDP 3838) is shared. Before each team's play() the official
GameController state, if fresh, replaces Booster's referee state with the team's own HSL number
(home 49, away HSL_AWAY_TEAM_NUMBER), and each team reports its five robots (RGrt) under its own number.
"""

from __future__ import annotations

import logging
from types import SimpleNamespace

from . import team_config

team_config.apply_env()

from booster_agent_framework import AgentBase, AgentFeatures  # noqa: E402

from . import booster_baseline  # noqa: E402
from . import main as sabana  # noqa: E402
from .framework import debugdraw  # noqa: E402
from .framework.agent import SoccerAgentMixin  # noqa: E402
from .framework.config import SoccerConfig  # noqa: E402
from .framework.runtime import SoccerRuntime  # noqa: E402
from .heron_player import HeronPlayer  # noqa: E402
from .hsl_gc import HslGameController, MatchReporter  # noqa: E402
from .player import Player  # noqa: E402

_log = logging.getLogger(__name__)


class _Team:
    """The object Booster's SoccerRuntime drives: config + player_class + play() + init_store()."""

    def __init__(self, label: str, config: SoccerConfig, player_class, play_fn, init_fn, hsl_number: int,
                 gc_ref, report: bool, team_name: str, opponent_name: str) -> None:
        self.label = label
        self.config = config
        self.player_class = player_class
        self._play = play_fn
        self._init = init_fn
        self.hsl_number = hsl_number
        self._gc_ref = gc_ref                    # callable returning the shared HslGameController (or None)
        self._reporter = MatchReporter(team_name, opponent_name) if report else None

    def init_store(self, store) -> None:
        _log.info("5v5 %s init_store: team_id=%d robots=%s", self.label, self.config.team_id, list(self.config.robot_names))
        self._init(store)
        if hasattr(store, "reporter"):           # Sabana's own reporter would label the referee wrongly here
            store.reporter = SimpleNamespace(update=lambda *a, **k: None)

    def play(self, context, players, store) -> None:
        gc = self._gc_ref()
        if gc is not None:
            context = gc.apply(context, hsl_team_number=self.hsl_number)
            for p in players:
                p.context = context
            gc.maybe_send_status(context, players, hsl_team_number=self.hsl_number)
        if self._reporter is not None:
            self._reporter.update(context, "hsl" if (gc is not None and gc.active) else "booster")
        self._play(context, players, store)


class _LazyBackend:
    """Robot backend that connects in the background and retries until the robot exists.

    Booster's RobotBackend creates a BoosterRobot SDK client in its constructor, which raises
    LocoClientInitError when the robot's locomotion service is not found within its timeout. The 5v5
    agent can be started while the simulator still shows a 1-robot scene (Booster Studio only deploys
    agents to single-robot scenes, see README section 4) or while robots 2..10 are still booting, so
    every backend is created lazily: until the real one exists the player reports mode None
    ("switching_mode"), is excluded from roles, and every command is a no-op.
    """

    RETRY_S = 2.0

    def __init__(self, player_id: int, robot_name: str, factory) -> None:
        import threading
        self._player_id = player_id
        self._robot_name = robot_name
        self._factory = factory
        self._real = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._connect_loop, name=f"lazy_backend_{robot_name}", daemon=True)
        self._thread.start()

    def _connect_loop(self) -> None:
        attempts = 0
        while not self._stop.is_set() and self._real is None:
            attempts += 1
            try:
                self._real = self._factory(self._player_id, self._robot_name)
                _log.info("5v5: %s connected (attempt %d)", self._robot_name, attempts)
                return
            except Exception as exc:                 # LocoClientInitError while the robot does not exist yet
                if attempts in (1, 5) or attempts % 30 == 0:
                    _log.info("5v5: %s not available yet (attempt %d): %s", self._robot_name, attempts, exc)
            self._stop.wait(self.RETRY_S)

    @property
    def connected(self) -> bool:
        return self._real is not None

    # --- the attributes and methods Booster's Player uses
    @property
    def mode(self):
        return self._real.mode if self._real is not None else None

    @property
    def fall_down_state(self):
        return self._real.fall_down_state if self._real is not None else None

    @property
    def fall_down_recoverable(self) -> bool:
        return bool(self._real.fall_down_recoverable) if self._real is not None else False

    def set_velocity(self, vx: float, vy: float, vyaw: float) -> None:
        if self._real is not None:
            self._real.set_velocity(vx, vy, vyaw)

    def kick(self, direction: float, power: float, ball_x: float, ball_y: float) -> None:
        if self._real is not None:
            self._real.kick(direction, power, ball_x, ball_y)

    def release_kick(self) -> None:
        if self._real is not None:
            self._real.release_kick()

    def request_mode(self, mode: str) -> None:
        if self._real is not None:
            self._real.request_mode(mode)

    def get_up(self) -> None:
        if self._real is not None:
            self._real.get_up()

    def close(self) -> None:
        self._stop.set()
        if self._real is not None:
            self._real.close()


class _Team2Runtime(SoccerRuntime):
    """Team 2's runtime: identical loop, but debug drawing is off in its thread.

    Booster's marker sink deletes every marker on each flush and team 2's frame is mirrored, so
    letting both runtimes draw would make the overlay flicker and show team 2 in the wrong place.
    """

    def _loop(self) -> None:
        debugdraw.suppress_in_this_thread()
        super()._loop()


def build_teams(gc_ref) -> tuple[_Team, _Team]:
    """Both team objects (no ROS needed: also used by tools/dryrun_5v5.py)."""
    hz = team_config.CONTROL_HZ
    c1 = SoccerConfig(team_id=1, robot_names=team_config.HOME_ROBOTS,
                      opponent_robot_names=team_config.AWAY_ROBOTS, control_hz=hz)
    c2 = SoccerConfig(team_id=2, robot_names=team_config.AWAY_ROBOTS,
                      opponent_robot_names=team_config.HOME_ROBOTS, control_hz=hz)
    home_hsl = int(team_config.gc_settings()["hsl_team_number"])
    away_hsl = team_config.hsl_away_team_number()
    strategy = team_config.team2_strategy()
    away_name = "SabanaMirror" if strategy == "sabana_v2" else team_config.OPPONENT_NAME
    team1 = _Team("home", c1, HeronPlayer, sabana.SabanaHeronsAgent.play, sabana.init_store, home_hsl,
                  gc_ref, True, team_config.TEAM_NAME, away_name)
    if strategy == "sabana_v2":
        team2 = _Team("away", c2, HeronPlayer, sabana.SabanaHeronsAgent.play, sabana.init_store, away_hsl,
                      gc_ref, False, away_name, team_config.TEAM_NAME)
    else:
        team2 = _Team("away", c2, Player, booster_baseline.play, booster_baseline.init_store, away_hsl,
                      gc_ref, False, away_name, team_config.TEAM_NAME)
    return team1, team2


class Sabana5v5Agent(AgentBase):
    """Booster Studio agent class (agent.toml: entry = "src/match5v5.py:Sabana5v5Agent")."""

    def __init__(self) -> None:
        super().__init__(AgentFeatures())
        SoccerAgentMixin._setup_logging(self)     # Booster's logging bridge, reused as is
        self._gc: HslGameController | None = None
        self.team1, self.team2 = build_teams(lambda: self._gc)

        from .framework.robot_backend import RobotBackend   # Docker-only imports (rclpy, SDK)
        from .framework.ros_source import RosContextSource

        def named_source(config, node_name):
            """Booster's RosContextSource, but with a unique node name per team.

            Same body as RosContextSource._create_node except the name (Booster hard-codes
            "soccer_sim_bridge"; two nodes with one name in a process trigger ROS warnings).
            """
            src = RosContextSource(config)

            def _create_node():
                import rclpy
                context = rclpy.get_default_context()
                src._ros_context = context
                if not rclpy.ok(context=context):
                    context.init(args=None, initialize_logging=False)
                    src._owns_context = True
                return rclpy.create_node(node_name, context=context)
            src._create_node = _create_node
            return src

        self.runtimes = [
            SoccerRuntime(self.team1, context_source=named_source(self.team1.config, "sabana5v5_team1")),
            _Team2Runtime(self.team2, context_source=named_source(self.team2.config, "sabana5v5_team2")),
        ]
        for rt, team in zip(self.runtimes, (self.team1, self.team2)):
            for player in rt._players:
                player._backend = _LazyBackend(player.id, team.config.robot_names[player.id - 1], RobotBackend)
        _log.info("Sabana5v5Agent initialized: home %s (%s) vs away %s (%s)",
                  list(self.team1.config.robot_names), "Sabana Herons v2",
                  list(self.team2.config.robot_names), team_config.team2_strategy())

    def on_agent_activated(self) -> None:
        _log.info("Sabana5v5Agent activated")
        if self._gc is None:
            self._gc = HslGameController(**team_config.gc_settings())
            self._gc.start()
            sabana._gc_display = self._gc
        for rt in self.runtimes:
            rt.start()

    def on_agent_close(self) -> None:
        _log.info("Sabana5v5Agent closing")
        for rt in reversed(self.runtimes):          # team 2 first: team 1's source owns the ROS context
            rt.stop()
        if self._gc is not None:
            self._gc.stop()
            self._gc = None
            sabana._gc_display = None
