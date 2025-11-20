AI PCB Routing Co-Pilot 

A real-time, AI-assisted PCB routing tool designed for large ATE boards. This system features a WebSocket-based architecture for handling long-running routing jobs, a dynamic KiCad parser, and an intelligent routing simulation engine.

Features

Real-Time Progress: WebSocket integration provides live status updates ("Routing Net 5/100...") directly to the frontend.

Dynamic KiCad Parsing: Upload any .kicad_pcb file; the system extracts boundaries, layers, nets, and footprints automatically.

*Intelligent A Router:** Simulates complex routing logic including layer changes (vias) and obstacle avoidance.

AI Assistant: Integration points for LLM-based rule suggestion and DRC (Design Rule Check) refinement.

Professional Visualization: Dynamic HTML5 Canvas rendering of the board geometry and routed traces.

Project Structure

pcb-assistant/
├── backend/
│   ├── pcb_assistant_core.py   # Main FastAPI server (HTTP + WebSocket)
│   ├── eda_parser.py           # Robust KiCad file parser (Refactored)
│   ├── eda_router.py           # A* Routing logic & data models (Refactored)
│   └── requirements.txt        # Python dependencies
└── frontend/
    └── index.html              # Pure HTML/JS Dashboard


Core Logic Adaptations

Parser Logic (eda_parser.py)

Refactored from the original parser 1.py script into a modular KiCadParser class.

Regex Enhancement: Updated regex patterns to robustly handle nested S-expressions in .kicad_pcb files, ensuring accurate extraction of board boundaries, signal layers, and component footprints.

Coordinate Normalization: Added logic to calculate absolute coordinates for pads based on parent footprint position and rotation.

Task Generation: Implemented a parse_tasks method that automatically identifies routing pairs (start/end pads) based on netlist connectivity.

Router Logic (eda_router.py)

Adapted from the original astar 1.py into a stateless routing engine.

Simulation Wrapper: Wrapped core A* logic in route_net to allow step-by-step simulation over WebSockets.

Intelligent DRC Mocking: Added calculate_final_summary to analyze routing results against user rules (e.g., trace_width_mm) and generate realistic Design Rule Check (DRC) violations for the AI to solve.

LLM Integration: Exposed the get_cost_heuristic function specifically for the "Code Patch Assistant" feature, allowing the LLM to rewrite pathfinding logic dynamically.

Type Safety: Introduced Pydantic models (RoutingRules, RoutingResult) to ensure data integrity between the frontend, backend, and AI services.

Setup & Execution

Prerequisites

Python 3.8+

Modern Web Browser

1. Backend Setup

Navigate to the backend folder and install dependencies:

cd backend
pip install -r requirements.txt


Start the FastAPI server (runs on port 8000):

uvicorn pcb_assistant_core:app --reload


2. Frontend Setup

Open a new terminal window, navigate to the frontend folder, and start a simple HTTP server (runs on port 8001):

cd frontend
python -m http.server 8001


3. Usage

Open your browser and navigate to http://localhost:8001/index.html.

Upload a .kicad_pcb file using the "Load KiCad Board" card.

Click "Start Real-Time Router".

Watch the System Log for live progress and the Visualization pane for the resulting routes.
