# ALICA App Designer

> **Status:** editor usable (M1/M2 done); engine debug module compiles but is untested; live debugging not wired yet. See [docs/MILESTONES.md](docs/MILESTONES.md#current-status-2026-12-14).

A web-native application for visualizing, editing, and interactively debugging ALICA state machines.

## Overview

The ALICA App Designer is a standalone browser application that provides:

- **Plan Visualization**: Interactive graph canvas showing states, transitions, entry points, and sub-plan references
- **Plan Editing**: Create, modify, and delete states, transitions, blackboard entries, and key mappings
- **Cross-Plan Navigation**: Click-through from state wrappers to child plans/behaviours and back
- **Blackboard Editor**: Visual editing of blackboard blueprints, key mappings (input/output), and value mappings
- **Interactive Debugging**: Attach to a running ALICA engine, set breakpoints on state entries and transition conditions, pause/resume/step execution, inspect and mutate blackboard values, and force transitions

## Architecture

```
┌─────────────────────────────────────────────────┐
│                 Browser (React/TS)               │
│  ┌───────────┬───────────┬────────────────────┐  │
│  │ Plan Graph│ Inspector │  Debug Console      │  │
│  │  Canvas   │  Panel    │  (breakpoints,      │  │
│  │ (ReactFlow│ (props,   │   blackboard,       │  │
│  │  graph)   │  BB edit) │   controls)         │  │
│  └───────────┴───────────┴────────────────────┘  │
│            ↕ REST + WebSocket                    │
├─────────────────────────────────────────────────┤
│            Backend API (Python/FastAPI)           │
│  ┌───────────┬───────────┬────────────────────┐  │
│  │ Model I/O │ Validator │  Debug Proxy        │  │
│  │ (parse/   │ (referent.│  (rosbridge →       │  │
│  │  serialize│  integrity│   engine debug API) │  │
│  │  .pml etc)│  checks)  │                     │  │
│  └───────────┴───────────┴────────────────────┘  │
│            ↕ File System / ROS                   │
├─────────────────────────────────────────────────┤
│   ALICA Engine (C++ core + debug module)         │
│  ┌───────────────────────────────────────────┐   │
│  │ DebugAPI: pause/resume/step/breakpoints/  │   │
│  │ snapshot/blackboard read-write/force      │   │
│  │ transition                                │   │
│  └───────────────────────────────────────────┘   │
└─────────────────────────────────────────────────┘
```

## Repository Structure

```
alica_app_designer/
├── docs/                    # Specification and design documents
│   ├── ARCHITECTURE.md      # Detailed architecture decisions
│   ├── MODEL_CONTRACT.md    # ALICA model format specification
│   ├── API_CONTRACT.md      # Backend REST/WS API specification
│   ├── ENGINE_DEBUG_API.md  # Core engine debug API specification
│   ├── MILESTONES.md        # Delivery milestones, acceptance criteria and CURRENT STATUS
│   └── plans/               # Design plans written during development
├── frontend/                # React/TypeScript browser application
│   ├── src/
│   │   ├── components/      # UI components (graph, inspector, debug)
│   │   ├── services/        # API clients
│   │   ├── stores/          # State management (Zustand)
│   │   ├── models/          # TypeScript types for ALICA model
│   │   └── utils/           # Parsers, validators, helpers
│   ├── package.json
│   └── tsconfig.json
├── backend/                 # Python FastAPI backend service
│   ├── src/
│   │   ├── api/             # REST endpoints
│   │   ├── model/           # ALICA model parser/serializer
│   │   ├── validator/       # Referential integrity checks
│   │   └── debug_proxy/     # ROS/rosbridge debug proxy
│   ├── tests/
│   └── pyproject.toml
└── README.md
```

## Quick Start

One command (backend + frontend):

```bash
./start_designer.sh /path/to/your_alica_app/etc   # default: ../alica_turtlesim/etc
```

Or set `ALICA_ROOT=/path/to/etc` and start each part manually:

### Frontend
```bash
cd frontend
npm install
npm run dev
```

### Backend
```bash
cd backend
uv sync
uv run uvicorn src.main:app --reload --port 8090
```

### Connect to ALICA Debug
1. Start rosbridge: `roslaunch rosbridge_server rosbridge_websocket.launch`
2. Start ALICA engine with debug enabled (see docs/ENGINE_DEBUG_API.md)
3. Open browser to http://localhost:5173
4. Click "Debug → Attach" to connect

## V1 Scope

- Single-robot behaviour only (team coordination deferred)
- Model files: `.pml` (plans), `.beh` (behaviours), `.cnd` (conditions), `.tsk` (tasks), `.rst` (roles)
- Breakpoint types: state-entry, transition-condition
- Debug: pause, resume, single-step, force transition, blackboard inspect/mutate
