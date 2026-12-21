"""Window-independent complete-session persistence boundary regression."""
from pathlib import Path
import tempfile

from application.game_session import GameSession
from application.session_persistence import SessionPersistence
from model.block import BlockManager
from model.dispatch import TrainDispatcher
from model.plan_dispatch import PlanDispatcher
from model.poi import POITable, StationTable
from model.rail_network import RailNetwork
from model.signal import SignalTable
from model.vec3 import Vec3


root = Path(tempfile.mkdtemp(prefix="railway-session-persistence-"))
source = root / "source.geojson"
network = RailNetwork()
a = network.add_node(Vec3(0.0, 0.0, 0.0))
b = network.add_node(Vec3(100.0, 0.0, 0.0))
network.add_edge(a, b)
from model.geojson_writer import write_geojson
write_geojson(network, source)

persistence = SessionPersistence(root / "slot.geojson")
loaded = persistence.load(source)
assert len(loaded.network.edges) == 1
assert loaded.trains == []

blocks = BlockManager()
session = GameSession(
    network=loaded.network,
    signals=loaded.signals,
    pois=loaded.pois,
    stations=loaded.stations,
    trains=loaded.trains,
    block_manager=blocks,
    dispatcher=TrainDispatcher(loaded.network, loaded.signals, blocks),
    plan_dispatcher=PlanDispatcher(
        loaded.network,
        pois=loaded.pois,
        stations=loaded.stations,
        passable_fn=loaded.signals.passable_topology_only,
    ),
)
saved = persistence.save(session)
assert saved == str(root / "slot.geojson")
reloaded = persistence.load()
assert len(reloaded.network.edges) == 1
assert reloaded.trains == []
assert persistence.save(session, "named") == str(root / "named.geojson")
assert (root / "named.geojson").exists()
assert persistence.save_name == "named.geojson"
assert persistence.save(session) == str(root / "named.geojson")
print("✅ 无窗口 SessionPersistence：默认槽位、几何回退、原子保存和命名保存通过")
