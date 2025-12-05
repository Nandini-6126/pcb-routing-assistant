# FILE: eda_router.py
from pydantic import BaseModel, Field
from typing import List, Dict, Any, Optional

# --- Pydantic Schemas ---
class RoutingRules(BaseModel):
    # Expanded rules list matching the new UI/A* engine parameters
    grid_step: float = Field(0.1, description="Grid step size (mm)")
    clearance: float = Field(0.2, description="Default trace clearance (mm)")
    trace_width: float = Field(0.2, description="Default trace width (mm)")
    via_size: float = Field(0.6, description="Default via pad diameter (mm)")
    via_drill: float = Field(0.3, description="Default via drill size (mm)")
    via_cost: float = Field(20.0, description="Cost factor for vias in A* search")
    board_clearance: float = Field(0.4, description="Clearance from board edges (mm)")
    via_clearance_extra: float = Field(0.1, description="Extra halo around vias (mm)")
    pad_clearance_extra: float = Field(0.1, description="Extra halo around pads (mm)")
    pad_opener_safety: float = Field(0.05, description="Safety margin for pad access (mm)")
    trace_clearance_extra: float = Field(0.1, description="Extra halo around traces (mm)")

class RoutingResult(BaseModel):
    segments_count: int
    via_count: int
    total_trace_length_mm: float
    status: str
    drc_violations: List[str] = []

# --- Real A* Engine Imports ---
# These functions and classes are imported from astar_engine_full.py
# and are essential for the core logic in pcb_assistant_core.py.
from astar_engine_full import (
    Grid,
    route_net_on_grid,
    rasterize_obstacles,
    enforce_board_edge_clearance,
    compute_coords_extent,
    expand_boundary_to_include,
    rules_for_net
)