"""Typed commands that cross the UI/application boundary."""
from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from model.plan import PlanItem
    from model.train_entity import TrainEntity
    from model.wagon import Consist, Wagon


@dataclass(frozen=True)
class ToggleTrainControl:
    """Toggle pause/resume for the selected train's assigned plan."""

    train: "TrainEntity"


@dataclass(frozen=True)
class TrainControlResult:
    """Application result consumed by UI adapters."""

    action: str
    cruise_speed: float
    message: str


@dataclass(frozen=True)
class AppendPlanItem:
    train: "TrainEntity"
    owner: "Wagon"
    item: "PlanItem"
    requires_closed_cycle: bool | None = None


@dataclass(frozen=True)
class RemovePlanItem:
    train: "TrainEntity"
    owner: "Wagon"
    index: int | None = None


@dataclass(frozen=True)
class MovePlanItem:
    train: "TrainEntity"
    owner: "Wagon"
    index: int
    delta: int


@dataclass(frozen=True)
class ClearPlan:
    train: "TrainEntity"
    owner: "Wagon"


@dataclass(frozen=True)
class TogglePlanRepeat:
    train: "TrainEntity"
    owner: "Wagon"


@dataclass(frozen=True)
class FinalizePlan:
    train: "TrainEntity"
    owner: "Wagon"


@dataclass(frozen=True)
class PlanEditResult:
    ok: bool
    action: str
    message: str
    paused: bool = False
    item_count: int = 0
    item_index: int | None = None
    item_label: str | None = None


@dataclass(frozen=True)
class SpawnTrainAtDepot:
    depot_id: str
    consist: "Consist"
    direction: int = 1


@dataclass(frozen=True)
class DepotStatus:
    available: bool
    message: str
    depot_name: str = ""
    length_m: float = 0.0


@dataclass(frozen=True)
class SpawnTrainResult:
    ok: bool
    message: str
    train: "TrainEntity | None" = None
    train_index: int | None = None
