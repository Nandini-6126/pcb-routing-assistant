import json
import asyncio
import uvicorn
from typing import Dict, Any
from fastapi import FastAPI, WebSocket, WebSocketDisconnect, Body, HTTPException
from fastapi.middleware.cors import CORSMiddleware
from pydantic import BaseModel

# Import Logic
from eda_parser import KiCadParser, BoardMetadata
from eda_router import RoutingRules, RoutingResult, get_cost_heuristic, route_net

app = FastAPI(title="PCB Routing Assistant")

# CORS
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"], # Allow all for local dev ease
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)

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
        rules_dict = json_data.get("rules", {})
        rules = RoutingRules(**rules_dict)

        # 2. Parse (Real-time step 1)
        await websocket.send_json({"type": "status", "message": "Parsing board geometry..."})
        await asyncio.sleep(0.5) # UX delay
        parser = KiCadParser(file_content)
        parsed_data = parser.parse_all()
        tasks = parsed_data["tasks"]
        
        if not tasks:
             await websocket.send_json({"type": "error", "message": "No routable nets found."})
             return

        await websocket.send_json({"type": "status", "message": f"Found {len(tasks)} nets. Starting router..."})

        # 3. Route Loop (Real-time step 2)
        all_routes = []
        total_len = 0.0
        total_vias = 0
        
        for i, task in enumerate(tasks):
            # Simulate processing time for "Large ATE Board" feel
            # In a real C++ engine, this is where the heavy lifting happens
            await asyncio.sleep(0.1) 
            
            # Route single net
            result = route_net(task, parsed_data["obstacles"], rules)
            
            if not result["failed"]:
                total_len += result["length"]
                total_vias += result["vias"]
                all_routes.append({
                    "net_id": task["net_id"],
                    "segments": result["segments"],
                    "vias": result["vias"]
                })
                
            # Send progress update every few nets
            if i % 5 == 0 or i == len(tasks) - 1:
                percent = int(((i + 1) / len(tasks)) * 100)
                await websocket.send_json({
                    "type": "progress", 
                    "percent": percent,
                    "message": f"Routing net {task.get('net', '?')} ({i+1}/{len(tasks)})"
                })

        # 4. Finalize (Real-time step 3)
        summary = RoutingResult(
            segments_count=len(all_routes),
            via_count=total_vias,
            total_trace_length_mm=round(total_len, 2),
            status="Complete",
            drc_violations=[] # Add real DRC logic here later
        )
        
        await websocket.send_json({
            "type": "result",
            "summary": summary.model_dump(),
            "routes": all_routes # Send geometry for canvas
        })
        
        # Keep connection open briefly to ensure delivery
        await asyncio.sleep(0.5)

    except WebSocketDisconnect:
        print("Client disconnected")
    except Exception as e:
        print(f"WS Error: {e}")
        await websocket.send_json({"type": "error", "message": str(e)})

# --- Mock LLM Endpoints (Keep existing ones) ---
@app.post("/api/llm/spec-to-rules")
async def mock_llm_1(payload: Dict[str, Any] = Body(...)):
    return RoutingRules(trace_width_mm=0.15, clearance_mm=0.12)

@app.post("/api/llm/refine-rules")
async def mock_llm_2(payload: Dict[str, Any] = Body(...)):
    return RoutingRules(trace_width_mm=0.2, clearance_mm=0.2)

@app.post("/api/llm/propose-patch")
async def mock_llm_3(payload: Dict[str, Any] = Body(...)):
    return {"patch_status": "Draft", "logic": ["def heuristic(a, b):", "  return abs(a.x-b.x) + abs(a.y-b.y)"]}

if __name__ == "__main__":
    uvicorn.run(app, host="127.0.0.1", port=8000)