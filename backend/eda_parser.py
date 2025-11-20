import re
import json
import math
from typing import Dict, List, Any
from pydantic import BaseModel

# --- Schemas moved from eda_router.py for better dependency ---
class BoardMetadata(BaseModel):
    """Metadata extracted from the KiCad PCB file."""
    footprint_count: int
    nets_count: int
    signal_layers: List[str]
    max_dimensions_mm: List[float]

class KiCadParser:
    def __init__(self, data):
        self.data = data
        self.max_coord = 0.0

    # -------------------------
    # Board & layers
    # -------------------------
    def parse_boundary(self):
        """Extract board boundary from gr_rect in Edge.Cuts."""
        boundary = []
        for m in re.finditer(
            r'\(gr_rect\s*\(start\s+([\d\.\-]+)\s+([\d\.\-]+)\)\s*\(end\s+([\d\.\-]+)\s+([\d\.\-]+)\)[\s\S]*?\((layer\s+"Edge\.Cuts")\)',
            self.data, re.I
        ):
            x1, y1, x2, y2 = map(float, m.groups()[:4])
            boundary.append([min(x1, x2), min(y1, y2), max(x1, x2), max(y1, y2)])

        if not boundary:
            coords = re.findall(r'\(at\s+([\d\.\-]+)\s+([\d\.\-]+)', self.data)
            if coords:
                all_x = [float(x) for x, y in coords]
                all_y = [float(y) for x, y in coords]
                min_x, max_x = min(all_x), max(all_x)
                min_y, max_y = min(all_y), max(all_y)
                self.max_coord = max(max_x - min_x, max_y - min_y)
                return [[min_x, min_y], [max_x, min_y], [max_x, max_y], [min_x, max_y]]
            
            return [[0,0], [50, 0], [50, 50], [0, 50]] 

        min_x = min(b[0] for b in boundary)
        min_y = min(b[1] for b in boundary)
        max_x = max(b[2] for b in boundary)
        max_y = max(b[3] for b in boundary)
        self.max_coord = max(max_x - min_x, max_y - min_y)
        return [[min_x, min_y], [max_x, min_y], [max_x, max_y], [min_x, max_y]]

    def parse_layers(self):
        """Extract only signal layers."""
        layers = []
        for m in re.finditer(r'\(\s*(\d+)\s+"([^"]+)"\s+signal', self.data):
            layers.append(m.group(2))
        return layers

    # -------------------------
    # Nets & netclasses
    # -------------------------
    def parse_nets(self):
        """Extract nets (id -> name)."""
        nets = {}
        for m in re.finditer(r'\(net (\d+) "([^"]+)"\)', self.data):
            nets[int(m.group(1))] = m.group(2)
        return nets

    def classify_net(self, net_name: str) -> str:
        up = (net_name or "").upper()
        if up in {"GND", "PGND", "AGND", "DGND"}: return "POWER"
        if up in {"VCC", "VDD", "VBAT", "VIN", "5V", "3V3", "1V8", "2V5"}: return "POWER"
        if up.startswith("SW") or "SWITCH" in up or "OUT" in up: return "SWITCH"
        if "FB" in up or "FEEDBACK" in up: return "FEEDBACK"
        return "Default"

    def build_netclasses(self, board_layers, nets_dict):
        netclasses = {
            "Default": { "trace_width": 0.2, "clearance": 0.20, "via_size": 0.6, "via_drill": 0.3, "via_cost": 10, "min_via_from_pads": 0.2, "reuse_same_net_via": False },
            "POWER":   { "trace_width": 0.5, "clearance": 0.30, "via_size": 0.8, "via_drill": 0.4, "via_cost":  5, "min_via_from_pads": 0.2, "reuse_same_net_via": True },
            "SWITCH":  { "trace_width": 0.5, "clearance": 0.30, "via_size": 0.8, "via_drill": 0.4, "via_cost": 10, "min_via_from_pads": 0.2, "reuse_same_net_via": False},
            "FEEDBACK":{ "trace_width": 0.2, "clearance": 0.20, "via_cost": 15, "min_via_from_pads": 0.2, "reuse_same_net_via": False }
        }
        layer_set = set(board_layers or [])
        for cls_name, cls_rules in netclasses.items():
            if "allowed_layers" in cls_rules:
                cls_rules["allowed_layers"] = [L for L in cls_rules["allowed_layers"] if L in layer_set]
                if not cls_rules["allowed_layers"]:
                    cls_rules.pop("allowed_layers", None)
        net_to_class = {}
        for nid, nname in (nets_dict or {}).items():
            cls = self.classify_net(nname)
            net_to_class[nname] = cls
            net_to_class[str(nid)] = cls
        return netclasses, net_to_class

    # -------------------------
    # Footprints / pads / segments
    # -------------------------
    def extract_footprint_blocks(self):
        data = self.data
        footprints = []
        pattern = re.compile(r'\(footprint\s+"([^"]+)"')
        for m in pattern.finditer(data):
            start = m.start()
            count = 0
            end = None
            for i in range(start, len(data)):
                if data[i] == '(': count += 1
                elif data[i] == ')':
                    count -= 1
                    if count == 0:
                        end = i + 1
                        break
            if end is None: continue
            block_text = data[start:end]
            at_match = re.search(r'\(at\s+([\d\.\-]+)\s+([\d\.\-]+)(?:\s+([\d\.\-]+))?\)', block_text)
            if at_match:
                fx = float(at_match.group(1))
                fy = float(at_match.group(2))
                frot = float(at_match.group(3)) if at_match.group(3) else 0.0
                footprints.append((m.group(1), fx, fy, frot, block_text))
        return footprints

    def parse_footprints_and_pads(self):
        pads = []
        footprints = self.extract_footprint_blocks()
        for fp_name, fx, fy, frot, fp_block in footprints:
            theta = -math.radians(frot)
            ct, st = math.cos(theta), math.sin(theta)
            pos = 0
            while True:
                i = fp_block.find('(pad', pos)
                if i == -1: break
                count = 0
                end = None
                for j in range(i, len(fp_block)):
                    if fp_block[j] == '(': count += 1
                    elif fp_block[j] == ')':
                        count -= 1
                        if count == 0:
                            end = j + 1
                            break
                if end is None: break
                pad_block = fp_block[i:end]
                pos = end

                h = re.search(r'\(pad\s+"?([^"\s]+)"?\s+([^\s]+)\s+([^\s]+)', pad_block)
                if not h: continue
                pad_name, pad_type, pad_shape = h.group(1), h.group(2).lower(), h.group(3).lower()
                
                at_m = re.search(r'\(at\s+([^\)]+)\)', pad_block)
                px_local, py_local, pad_rot = 0.0, 0.0, 0.0
                if at_m:
                    parts = at_m.group(1).split()
                    px_local = float(parts[0])
                    py_local = float(parts[1]) if len(parts) > 1 else 0.0
                    pad_rot = float(parts[2]) if len(parts) > 2 else 0.0

                size_m = re.search(r'\(size\s+([\d\.\-]+)\s+([\d\.\-]+)\)', pad_block)
                size_x, size_y = (float(size_m.group(1)), float(size_m.group(2))) if size_m else (0.0, 0.0)
                
                drill_m = re.search(r'\(drill\s+([\d\.\-]+)\)', pad_block)
                drill = float(drill_m.group(1)) if drill_m else None
                
                layers_m = re.search(r'\(layers\s+([^\)]+)\)', pad_block)
                layer = layers_m.group(1).split()[0].replace('"', '') if layers_m else None
                
                net_m = re.search(r'\(net\s+(\d+)\s+"([^"]+)"\)', pad_block)
                net_id, net_name = (int(net_m.group(1)), net_m.group(2)) if net_m else (None, None)

                px_rot, py_rot = px_local * ct - py_local * st, px_local * st + py_local * ct
                abs_x, abs_y = fx + px_rot, fy + py_rot
                
                is_tht = bool(layers_m and '*.Cu' in layers_m.group(1))
                abs_rot = (float(pad_rot if pad_rot is not None else frot) % 360.0) if is_tht else (float((frot + (pad_rot or 0.0)) % 360.0))
                
                pads.append({
                    "type": "pad", "pad_name": pad_name, "x": abs_x, "y": abs_y, "layer": layer,
                    "net_id": net_id, "net": net_name, "size_x": size_x, "size_y": size_y,
                    "shape": pad_shape, "pad_rotation": pad_rot, "abs_rotation": abs_rot,
                    "clearance": 0.20, "drill": drill
                })
        return pads

    def parse_segments(self):
        segments = []
        for m in re.finditer(
            r'\(segment\s+\(start ([\d\.\-]+) ([\d\.\-]+)\)\s+\(end ([\d\.\-]+) ([\d\.\-]+)\)\s+\(width ([\d\.]+)\)\s+\(layer "([^"]+)"\)',
            self.data
        ):
            segments.append({
                "type": "segment", "layer": m.group(6), # Corrected index
                "start": [float(m.group(1)), float(m.group(2))],
                "end":   [float(m.group(3)), float(m.group(4))],
                "width": float(m.group(5)), "clearance": 0.2
            })
        return segments

    # -------------------------
    # Tasks
    # -------------------------
    def parse_tasks(self, pads):
        """Generate routing tasks using pre-parsed pads."""
        tasks = []
        net_to_pads = {}
        for pad in pads:
            net_id = pad["net_id"]
            if net_id is None or net_id == 0: # Ignore net 0
                continue
            net_to_pads.setdefault(net_id, []).append(pad)

        # Connect all pads in a net to the first pad found (star topology)
        for net_id, pads_in_net in net_to_pads.items():
            if len(pads_in_net) >= 2:
                start_pad = pads_in_net[0]
                for i in range(1, len(pads_in_net)):
                    goal_pad = pads_in_net[i]
                    tasks.append({
                        "net": start_pad["net"],
                        "net_id": net_id,
                        "start": {"x": start_pad["x"], "y": start_pad["y"], "layer": start_pad["layer"], "_pad_obj": start_pad},
                        "goal":  {"x": goal_pad["x"], "y": goal_pad["y"], "layer": goal_pad["layer"], "_pad_obj": goal_pad}
                    })
        return tasks

    # -------------------------
    # Aggregate
    # -------------------------
    def parse_all(self):
        """Parse all components and return a dict for the A* router input."""
        layers = self.parse_layers()
        nets_dict = self.parse_nets()
        netclasses, net_to_class = self.build_netclasses(layers, nets_dict)
        
        pads = self.parse_footprints_and_pads()
        segments = self.parse_segments()
        tasks = self.parse_tasks(pads)
        boundary = self.parse_boundary()

        # Update metadata to be accurate
        min_x = min(p[0] for p in boundary) if boundary else 0
        max_x = max(p[0] for p in boundary) if boundary else 50
        min_y = min(p[1] for p in boundary) if boundary else 0
        max_y = max(p[1] for p in boundary) if boundary else 40

        board_meta = BoardMetadata(
            footprint_count=len(self.extract_footprint_blocks()),
            nets_count=len(tasks), # Count actual tasks
            signal_layers=layers,
            max_dimensions_mm=[round(max_x - min_x, 2), round(max_y - min_y, 2)]
        )
        
        # This is the final object required by the A* router
        return {
            "board": {
                "boundary": boundary,
                "layers": layers
            },
            "rules": {
                "grid_step": 0.1, "clearance": 0.20, "trace_width": 0.20, "via_size": 0.6,
                "via_drill": 0.3, "via_cost": 20, "board_clearance": 0.4, "via_clearance_extra": 0.1,
                "pad_clearance_extra": 0.1, "pad_opener_safety": 0.05, "trace_clearance_extra": 0.1,
                "default_netclass": "Default",
                "netclasses": netclasses, "net_to_class": net_to_class
            },
            "obstacles": pads + segments,
            "tasks": tasks,
            "metadata": board_meta # Include the metadata for the API
        }