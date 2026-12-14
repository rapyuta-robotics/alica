# ALICA App Designer — Architecture

## 1. Product Scope

A web-native application for authoring, visualizing, and interactively debugging ALICA plans.
V1 targets single-robot behaviour only (no team/role allocation UI).

### Capabilities

| Category | Feature |
|----------|---------|
| **View** | Render plan as directed graph (states, transitions, entry points) |
| **View** | Display blackboard blueprint per plan/behaviour/condition |
| **View** | Show key-mapping overlay on transitions and state wrappers |
| **Navigate** | Click state wrapper → open child plan/behaviour; breadcrumb back |
| **Edit** | CRUD states, transitions, entry points, blackboard entries, key mappings |
| **Edit** | Drag-to-reposition states (updates `positionWeb`) |
| **Edit** | Create new plan / behaviour / condition / task files |
| **Debug** | Attach to running ALICA engine via rosbridge |
| **Debug** | Set breakpoints on state-entry and transition-condition evaluation |
| **Debug** | Pause / resume / single-step engine tick |
| **Debug** | Inspect and mutate blackboard values at any RunningPlan node |
| **Debug** | Force a specific transition to fire |

---

## 2. Component Architecture

```
┌──────────────────────────────────────────────────────────────────┐
│                    Browser — React 18 + TypeScript                │
│                                                                  │
│  ┌──────────────────────┐  ┌──────────────┐  ┌───────────────┐  │
│  │  PlanGraphCanvas      │  │  Inspector   │  │ Debug Console │  │
│  │  (React Flow)         │  │  Panel       │  │               │  │
│  │                       │  │  - props     │  │ - breakpoints │  │
│  │  nodes = states +     │  │  - blackboard│  │ - controls    │  │
│  │    entryPoints        │  │  - keyMapping│  │ - BB inspect  │  │
│  │  edges = transitions  │  │              │  │ - call stack  │  │
│  └──────────────────────┘  └──────────────┘  └───────────────┘  │
│                                                                  │
│  ┌──────────────────────────────────────────────────────────────┐│
│  │ PlanNavigationBar (breadcrumb) + FileBrowser (tree sidebar)  ││
│  └──────────────────────────────────────────────────────────────┘│
│            ↕  REST (model CRUD)  +  WebSocket (debug stream)     │
├──────────────────────────────────────────────────────────────────┤
│                    Backend — Python / FastAPI                     │
│                                                                  │
│  /api/plans    GET/PUT/POST/DELETE  ← model file I/O             │
│  /api/behaviours                                                 │
│  /api/conditions                                                 │
│  /api/tasks                                                      │
│  /api/roles                                                      │
│  /api/validate POST  ← referential integrity checker             │
│  /ws/debug     WebSocket  ← real-time debug session              │
│                                                                  │
│  ModelIO: read/write JSON files on disk                          │
│  Validator: cross-file reference checks                          │
│  DebugProxy: rosbridge client → engine debug topics/services     │
├──────────────────────────────────────────────────────────────────┤
│                    ALICA Engine — C++17                           │
│                                                                  │
│  alica_engine/include/engine/debug/                              │
│    DebugContext.h    — top-level debug session manager            │
│    BreakpointManager.h — state-entry + transition-cond BPs       │
│    SnapshotBuilder.h   — serialise RunningPlan tree to JSON-like │
│                                                                  │
│  Exposed via ROS services/topics:                                │
│    /alica_debug/attach          (service)                        │
│    /alica_debug/detach          (service)                        │
│    /alica_debug/pause           (service)                        │
│    /alica_debug/resume          (service)                        │
│    /alica_debug/step            (service)                        │
│    /alica_debug/set_breakpoint  (service)                        │
│    /alica_debug/clear_breakpoint(service)                        │
│    /alica_debug/force_transition(service)                        │
│    /alica_debug/read_blackboard (service)                        │
│    /alica_debug/write_blackboard(service)                        │
│    /alica_debug/snapshot        (topic — published each tick)    │
│    /alica_debug/breakpoint_hit  (topic — published on pause)     │
└──────────────────────────────────────────────────────────────────┘
```

---

## 3. Technology Choices

| Layer | Technology | Rationale |
|-------|-----------|-----------|
| Frontend framework | React 18 + TypeScript | Matches oks_station_ui_frontend, team familiarity |
| Graph rendering | React Flow (xyflow) | MIT-licensed, handles directed graphs with custom nodes/edges, built-in drag |
| State management | Zustand | Lightweight, TS-friendly, simpler than Redux for this scope |
| API client | TanStack Query | Caching, optimistic updates, WebSocket integration |
| Styling | Tailwind CSS + shadcn/ui | Rapid UI development, consistent design system |
| Build tool | Vite | Fast HMR, ESM-native, simpler config than CRA/craco |
| Backend framework | FastAPI (Python) | Async, auto OpenAPI docs, quick to develop |
| Backend file I/O | pathlib + orjson | Fast JSON serialization preserving key order |
| Debug proxy | roslibpy | Pure-Python rosbridge client for topic/service proxying |
| Engine debug | C++17 in alica_engine | Direct access to RunningPlan, Blackboard, PlanBase |

---

## 4. Key Design Decisions

### 4.1 Model is source-of-truth
Files on disk (`.pml`, `.beh`, `.cnd`, `.tsk`, `.rst`) are the single source of truth.
The backend reads/writes them directly. No database.

### 4.2 IDs are int64
ALICA uses 64-bit integer IDs. In JSON they are numbers. In TypeScript they are represented
as `string` (to avoid JS number precision loss) and parsed via BigInt-aware JSON parser.

### 4.3 Cross-file references
Transitions reference conditions via `"condition": "conditions.cnd#<id>"`.
States reference child plans via `"abstractPlan": "ChildPlan.pml#<id>"`.
The validator must resolve these cross-file refs and flag dangling ones.

### 4.4 Debug session is opt-in
The engine debug module is compiled in but dormant. A client must call `/alica_debug/attach`
to activate it. When no client is attached, zero overhead on the engine tick loop.

### 4.5 Breakpoint semantics
- **State-entry breakpoint**: Engine pauses *after* `moveState()` completes but *before*
  the next tick processes the new state's behaviours.
- **Transition-condition breakpoint**: Engine pauses *after* the condition evaluates to true
  but *before* `moveState()` is called — allows inspection and optional force-override.

### 4.6 Repo split policy
- Frontend + backend + docs live in `alica_app_designer/` inside `rr_oks`.
- Engine debug C++ code lives in `alica/alica_engine/` (upstream rapyuta-robotics/alica).
- ROS message definitions for debug go in `alica/alica_msgs/` or a new `alica_debug_msgs/` package.

---

## 5. Data Flow

### 5.1 Model Editing

```
User edits graph → React state update → PUT /api/plans/{id}
  → Backend: validate referential integrity
  → Backend: write .pml file to disk
  → Response 200 with updated model
  → Frontend: invalidate query cache → re-render graph
```

### 5.2 Debug Session

```
User clicks "Attach" → WS connect /ws/debug → Backend: roslibpy call /alica_debug/attach
Engine: activates debug hooks
  → Each tick: publish snapshot on /alica_debug/snapshot
  → Backend: relay snapshot over WS → Frontend: overlay active states on graph

User sets breakpoint → WS message → Backend: call /alica_debug/set_breakpoint
Engine: registers breakpoint in BreakpointManager
  → On hit: pause engine, publish /alica_debug/breakpoint_hit
  → Backend: relay over WS → Frontend: highlight paused state, show BB values

User clicks "Step" → WS message → Backend: call /alica_debug/step
Engine: single tick, re-pause, publish new snapshot
```

---

## 6. Security Model

V1 runs on a trusted local network (warehouse server). No authentication layer.
Backend binds to `127.0.0.1` by default. CORS configured for the frontend dev server.

---

## 7. Future Considerations (post-V1)

- Multi-robot team view: show per-agent plan trees side by side
- Role allocation visualizer
- Git integration: commit model changes from the UI
- Collaborative editing: CRDT-based multi-user
- Plan templates / library browser
- Condition code editor with C++ syntax highlighting
- Plan diff viewer
