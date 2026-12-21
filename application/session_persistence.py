"""Window-independent persistence boundary for a complete game session.

The file format remains the existing GeoJSON document.  This adapter only
assembles the runtime world and delegates atomic file handling to SaveService;
it does not introduce a second save format or own UI state.
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING

from model.geojson_loader import (
    load_geojson,
    network_from_document,
    pois_from_document,
    signals_from_document,
    stations_from_document,
)
from model.geojson_writer import write_geojson
from model.save_service import SaveService
from model.session import deserialize_trains, rebuild_couple_partners, rebuild_split_siblings

if TYPE_CHECKING:
    from application.game_session import GameSession
    from model.poi import POITable, StationTable
    from model.rail_network import RailNetwork
    from model.signal import SignalTable
    from model.train_entity import TrainEntity


@dataclass(frozen=True)
class LoadedWorld:
    """All runtime objects needed to construct or replace a GameSession."""

    network: RailNetwork
    signals: SignalTable
    pois: POITable
    stations: StationTable
    trains: list[TrainEntity]


class SessionPersistence:
    """Load and save complete sessions without depending on pygame/controller."""

    def __init__(self, default_path: str | Path) -> None:
        path = Path(default_path)
        self.save_service = SaveService(path.parent)
        self.save_name = path.name

    def load(self, fallback_geo_path: str | Path | None = None) -> LoadedWorld:
        """Load the configured save, or a geometry-only fallback when absent."""
        path = self.save_service.path_for(self.save_name)
        if not path.exists() and fallback_geo_path is not None:
            from model.poi import POITable, StationTable
            from model.signal import SignalTable

            network = load_geojson(fallback_geo_path)
            return LoadedWorld(network, SignalTable(), POITable(), StationTable(), [])

        # One read, one version check, one object graph.  Separate file reads
        # could combine different save revisions after an external replacement.
        document = self.save_service.open_document(self.save_name)
        network = network_from_document(document)
        signals = signals_from_document(document, network)
        pois = pois_from_document(document, network)
        stations = stations_from_document(document, pois)
        trains = deserialize_trains(document.get("trains", []), network)
        rebuild_split_siblings(trains)
        rebuild_couple_partners(trains, network)
        return LoadedWorld(network, signals, pois, stations, trains)

    def save(self, session: GameSession, name: str | None = None) -> str:
        """Atomically write the complete current session and return its path."""
        save_name = name or self.save_name
        self.save_service.atomic_write(
            save_name,
            lambda path: write_geojson(
                session.network,
                path,
                signals=session.signals,
                trains=session.trains,
                pois=session.pois,
                stations=session.stations,
            ),
        )
        # A failed write must preserve both the previous file and selected slot.
        self.save_name = self.save_service.path_for(save_name).name
        return str(self.save_service.path_for(save_name))
