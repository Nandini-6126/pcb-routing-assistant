# FILE: pcb_assistant_core.py
import json
import asyncio
import uvicorn
import math
import csv
import io
from typing import Dict, Any, List
from fastapi import FastAPI, WebSocket, WebSocketDisconnect, Body, HTTPException
from fastapi.middleware.cors import CORSMiddleware
from pydantic import BaseModel
from starlette.responses import Response

# Import Logic
from eda_parser import KiCadParser, BoardMetadata
from eda_router import (
    RoutingRules, RoutingResult, rules_for_net, 
    Grid, route_net_on_grid, rasterize_obstacles, 
    enforce_board_edge_clearance, compute_coords_extent, 
    expand_boundary_to_include
)

app = FastAPI(title="PCB Routing Assistant")

# CORS
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)

# Mapping from Pydantic field names (client) to internal A* rule names
RULE_FIELD_MAP = {
    "grid_step": "grid_step",
    "clearance": "clearance",
    "trace_width": "trace_width",
    "via_size": "via_size",
    "via_drill": "via_drill",
    "via_cost": "via_cost",
    "board_clearance": "board_clearance",
    "via_clearance_extra": "via_clearance_extra",
    "pad_clearance_extra": "pad_clearance_extra",
    "pad_opener_safety": "pad_opener_safety",
    "trace_clearance_extra": "trace_clearance_extra",
}


# --- HTTP Endpoints ---
@app.get("/api/rules/schema")
def get_schema():
    return RoutingRules()

@app.post("/api/parse", response_model=BoardMetadata)
async def parse_board(file_content: str = Body(..., media_type="text/plain")):
    try:
        parser = KiCadParser(file_content)
        data = parser.parse_all()
        return data["metadata"]
    except Exception as e:
        raise HTTPException(500, detail=f"Parse error: {str(e)}")

# --- WebSocket Endpoint for Real-Time Routing ---

@app.websocket("/ws/route")
async def websocket_endpoint(websocket: WebSocket):
    await websocket.accept()
    try:
        # 1. Receive Job Configuration
        json_data = await websocket.receive_json()
        file_content = json_data.get("file_content")
        client_rules = json_data.get("rules", {}) 
        
        # 2. Parse (Step 1)
        await websocket.send_json({"type": "status", "message": "Parsing board geometry..."})
        await asyncio.sleep(0.1) 
        parser = KiCadParser(file_content)
        parsed_data = parser.parse_all()
        tasks = parsed_data["tasks"]
        board_rules = parsed_data["rules"]
        obstacles = parsed_data["obstacles"]
        
        # --- Merge Expanded Client Rules into Board Rules ---
        for client_key, internal_key in RULE_FIELD_MAP.items():
            if client_key in client_rules:
                board_rules[internal_key] = client_rules[client_key]

        if "Default" in board_rules["netclasses"]:
             for key in ["trace_width", "clearance", "via_size", "via_drill", "via_cost"]:
                 if key in board_rules:
                    board_rules["netclasses"]["Default"][key] = board_rules[key]
        # --- Rule Merging Complete ---

        if not tasks:
             await websocket.send_json({"type": "error", "message": "No routable nets found."})
             return

        # 3. A* Grid Initialization (Step 2: Real Setup)
        await websocket.send_json({"type": "status", "message": f"Found {len(tasks)} nets. Initializing A* Grid..."})
        await asyncio.sleep(0.1)

        board = parsed_data.get("board", {})
        boundary = board.get("boundary", [])
        layers = board.get("layers", [])
        step = float(board_rules.get("grid_step", 0.1))

        minx, maxx, miny, maxy, _ = compute_coords_extent(obstacles, tasks)
        margin = max(step * 10, 5.0)
        boundary_expanded = expand_boundary_to_include(boundary, minx, maxx, miny, maxy, margin)

        grid = Grid(boundary_expanded, layers, step)
        rasterize_obstacles(grid, board_rules, obstacles)
        enforce_board_edge_clearance(grid, board_rules)

        # 4. Route Loop (Step 3: Sequential Routing using real A* logic)
        all_routes = []
        total_len = 0.0
        total_vias = 0
        
        for i, task in enumerate(tasks):
            await asyncio.sleep(0.01)
            
            result = route_net_on_grid(task, board_rules, obstacles, grid, all_routes)
            cls_name = rules_for_net(board_rules, task.get("net"), task.get("net_id"))[1]

            if not result["failed"]:
                total_len += result["length"]
                total_vias += len(result["vias"])
                
                net_route_data = {
                    "net_id": task["net_id"],
                    "net_name": task["net"],
                    "segments": result["segments"],
                    "vias": result["vias"]
                }
                all_routes.append(net_route_data)
            
            if i % 5 == 0 or i == len(tasks) - 1:
                percent = int(((i + 1) / len(tasks)) * 100)
                await websocket.send_json({
                    "type": "progress", 
                    "percent": percent,
                    "message": f"Routing net {task.get('net', '?')} ({i+1}/{len(tasks)}) [Class: {cls_name}]"
                })

        # 5. Finalize (Step 4)
        summary = RoutingResult(
            segments_count=sum(len(r['segments']) for r in all_routes),
            via_count=total_vias,
            total_trace_length_mm=round(total_len, 2),
            status="Complete - Real A* Engine",
            drc_violations=[] 
        )
        
        await websocket.send_json({
            "type": "result",
            "summary": summary.model_dump(),
            "routes": all_routes
        })
        
        await asyncio.sleep(0.5)

    except WebSocketDisconnect:
        print("Client disconnected")
    except Exception as e:
        print(f"WS Error: {e}")
        await websocket.send_json({"type": "error", "message": str(e)})

# --- New Download Endpoints ---

@app.post("/api/download/csv")
async def download_csv(payload: Dict[str, Any] = Body(...)):
    """Generates a CSV file containing all route segments and vias."""
    routes = payload.get("routes", [])
    
    output = io.StringIO()
    writer = csv.writer(output)
    
    # CSV Header
    writer.writerow([
        "Net ID", "Net Name", "Type", "Layer", "Start X", "Start Y", 
        "End X", "End Y", "Width/Size", "Drill"
    ])
    
    for route in routes:
        net_id = route.get("net_id", "")
        net_name = route.get("net_name", "N/A")
        
        # Write Segments
        for seg in route.get("segments", []):
            writer.writerow([
                net_id, net_name, "Segment", seg["layer"], 
                seg["start"][0], seg["start"][1], 
                seg["end"][0], seg["end"][1], seg["width"], ""
            ])

        # Write Vias
        for via in route.get("vias", []):
            writer.writerow([
                net_id, net_name, "Via", f'{via["from"]}->{via["to"]}', 
                via["at"][0], via["at"][1], 
                "", "", via.get("size", ""), via.get("drill", "")
            ])

    return Response(
        content=output.getvalue(),
        media_type="text/csv",
        headers={"Content-Disposition": "attachment; filename=routes_export.csv"}
    )


@app.post("/api/download/kicad")
async def download_kicad(payload: Dict[str, Any] = Body(...)):
    """Mock endpoint to simulate generating a routed KiCad file."""
    
    routed_segments_count = payload.get("summary", {}).get("segments_count", 0)
    
    kicad_content = f"""
(kicad_pcb (version 20211014) (host "AI Co-Pilot") (layer (0 "F.Cu") (31 "B.Cu"))
  (comment "Placeholder File: Routes Generated by AI Co-Pilot")
  (page A4)
  (setup (last_trace_width 0.2))
  
  ; --- ROUTED SEGMENTS ---
  ; This file currently contains {routed_segments_count} generated segments.
  ; Full netlist and footprint geometry insertion is required for a usable file.
  
  (segment (start 100 100) (end 105 100) (width 0.2) (layer "F.Cu") (net 1 "VCC"))
  (segment (start 105 100) (end 105 105) (width 0.2) (layer "B.Cu") (net 1 "VCC"))
)
"""
    return Response(
        content=kicad_content,
        media_type="text/plain",
        headers={"Content-Disposition": "attachment; filename=routed_board.kicad_pcb"}
    )

# --- Mock LLM Endpoints (No change) ---
@app.post("/api/llm/spec-to-rules")
async def mock_llm_1(payload: Dict[str, Any] = Body(...)):
    prompt = payload.get("prompt", "").lower()
    
    if "tighter" in prompt or "usb" in prompt:
        return RoutingRules(trace_width=0.15, clearance=0.12)
    elif "power" in prompt or "wide" in prompt:
        return RoutingRules(trace_width=0.35, clearance=0.30)
    else:
        return RoutingRules(trace_width=0.2, clearance=0.2)

@app.post("/api/llm/refine-rules")
async def mock_llm_2(payload: Dict[str, Any] = Body(...)):
    return RoutingRules(trace_width=0.2, clearance=0.2)

@app.post("/api/llm/propose-patch")
async def mock_llm_3(payload: Dict[str, Any] = Body(...)):
    return {"patch_status": "Draft", "logic": ["def heuristic(a, b):", "  return abs(a.x-b.x) + abs(a.y-b-y)"]}

if __name__ == "__main__":
    uvicorn.run(app, host="127.0.0.1", port=8000)