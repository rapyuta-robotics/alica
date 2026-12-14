# Milestones

## Current status (2026-12-14)

Legend: `[x]` done · `[~]` partial · `[ ]` not started.

| Milestone | Status | Notes |
|---|---|---|
| M0 Specification | Done | `docs/*.md`, design plans in `docs/plans/` |
| M1 Static viewer | Done | Loads oks_alica (27 plans, 59 behaviours, 83 conditions) and alica_turtlesim |
| M2 Model editor | Done | Plus extras below |
| M3 Engine debug module | Partial | Compiles (`libalica_engine.so`, Release, standalone CMake); no unit tests; no transition-eval hook; benchmarks not run |
| M4 Debug frontend | Partial (stubs) | `DebugPanel.tsx`, `debug-client.ts`, `api/debug_ws.py` exist; `alica_debug_bridge` ROS package not written, so nothing to attach to end to end |
| M5 Polish | Not started | Ctrl+S exists; no dark mode, no CI |

Implemented beyond the original M1/M2 scope (2026-02-27 → 2026-03-10):

- Graph/FSM rule enforcement (P0 constraints) + Warnings tab across the whole project; click a warning to open the model; reachability check from every entry point
- Edit-time blocking of invalid edits (e.g. transitions out of terminal states, duplicate same-direction transitions)
- Success / Failure terminal states only (generic terminal state removed)
- Properties panel for plan, behaviour, entry point (non-editable ids)
- Movable icon palette; drag a plan or behaviour onto a state with automatic blackboard-mapping popup
- Layout persisted in `.pml` (`positionWeb`), re-layout button (dagre, left-to-right, fewer crossings), fit-to-screen
- Undo/redo across saves; unsaved-changes prompt on tab close
- Right-click delete in Files panel with "used by" check
- Rapyuta red/black/white theme; distinct icons for plan, behaviour and condition
- `start_designer.sh [ALICA_ROOT]` launcher with confirmation before killing stale instances

History: the original working copy (`rr_oks/alica_app_designer`, never committed) was lost; this
branch was rebuilt on 2026-12-14 from VS Code Local History and Copilot edit snapshots. Lost and
recreated: `package-lock.json` (regenerated, so dependency versions may differ from the originals)
and four empty `__init__.py` files.

### Known gaps / next steps

1. M3: unit tests for `DebugContext`, `BreakpointManager`, `SnapshotBuilder`; transition-eval hook; overhead check with the debugger detached.
2. M4: `alica_debug_bridge` (ROS services/topics wrapping `DebugContext`), then wire `debug_ws.py` to it.
3. Backend tests (`backend/tests`) need `httpx` and pytest ≥ 8; not run since the recovery.
4. Running `/api/validate` against oks_alica reports real issues (e.g. orphan state `FailureDecider` in `GoHome.pml`); worth triaging.

## M0 — Specification (this document set)
- [x] Architecture document
- [x] Model contract (JSON schema for all file types)
- [x] Backend API contract (REST + WebSocket)
- [x] Engine debug API specification
- [x] Milestone definitions

## M1 — Static Viewer
**Goal**: Open any ALICA plan and view it as an interactive graph.

- [x] Frontend scaffold (Vite + React + TypeScript + React Flow)
- [x] TypeScript model types matching MODEL_CONTRACT.md
- [x] Backend scaffold (FastAPI) with plan/behaviour/condition/task CRUD
- [x] Backend model parser (read JSON, serve via REST)
- [x] Plan graph canvas: states as nodes, transitions as edges, entry points
- [x] State node shows name, type badge, child plan/behaviour names
- [x] Transition edge shows condition name (resolved from .cnd cross-ref)
- [x] File browser sidebar (tree view of etc/ directory)
- [x] Click state → Inspector panel shows properties + blackboard + key mappings
- [x] Breadcrumb navigation: click child plan wrapper → open child plan; back button

**Acceptance**: Load Master.pml, see all 10 states and 15 transitions rendered correctly.
Click "DoBinAction" state → see BinTask.pml reference. Click it → navigate to BinTask.pml graph.

## M2 — Model Editor
**Goal**: Create and modify plans entirely from the browser.

- [x] Drag states to reposition (persists positionWeb)
- [x] Add/remove states, transitions, entry points via toolbar
- [x] Inline edit state name, comment
- [x] Blackboard entry editor (add/remove/edit key, type, access, default)
- [x] Key mapping editor on state wrappers and transitions
- [x] Condition picker (dropdown of conditions from .cnd)
- [x] Create new plan / behaviour file
- [x] Delete plan / behaviour (with reference check)
- [x] Backend validation on save with error highlighting
- [x] Undo/redo (frontend state history)

**Acceptance**: Create a new plan with 3 states and 2 transitions. Save. Reload page.
Plan renders correctly. Delete a state. Validation catches orphaned transition references.

## M3 — Debug: Engine Module
**Goal**: The C++ debug module compiles and passes unit tests.

- [x] DebugContext, BreakpointManager, SnapshotBuilder implemented in alica_engine
- [~] Hook points added to PlanBase::run(), RunningPlan::moveState(), transition eval — tick + state-entry hooks only; no transition-eval hook
- [ ] Unit tests: snapshot builder produces correct tree for test plans
- [ ] Unit tests: breakpoint manager add/remove/check
- [ ] Unit tests: debug context attach/detach/pause/resume/step
- [x] AlicaContext::enableDebug() lazy init — implemented as `AlicaContext::getDebugContext()`
- [ ] Zero-overhead verified: no regression in engine benchmarks without debug attached

**Acceptance**: `catkin-do.sh test alica_engine` passes. Step-mode test: attach, set state-entry
breakpoint, run plan, engine pauses at correct state.

## M4 — Debug: Frontend Integration
**Goal**: Attach to a running engine and debug interactively from the browser.

- [ ] ROS bridge layer (services + topics) in alica_debug_bridge package
- [~] Backend debug proxy: WebSocket ↔ rosbridge relay
- [~] Debug console UI: attach/detach, pause/resume/step buttons
- [ ] Live overlay: active states highlighted green on plan graph
- [ ] Breakpoint UI: click state/transition to toggle breakpoint (red dot)
- [ ] Breakpoint hit: graph zooms to paused state, shows hit info
- [ ] Blackboard inspector: tree view of BB values at selected RunningPlan node
- [ ] Blackboard mutator: edit value, send write command
- [ ] Force transition: right-click transition → "Force fire"
- [ ] Plan tree view: hierarchical view of RunningPlan tree with expand/collapse

**Acceptance**: Start ALICA test scenario. Attach from browser. Set breakpoint on "Decider" state.
Engine pauses when entering Decider. Inspect blackboard. Mutate a value. Force transition to
"DoBinAction". Step once. Verify state changes on graph.

## M5 — Polish & Documentation
**Goal**: Production-ready release.

- [ ] Error handling: graceful disconnection, reconnect, timeout handling
- [ ] Performance: handle plans with 50+ states smoothly
- [ ] Keyboard shortcuts (Ctrl+S save, F5 continue, F10 step, F9 toggle breakpoint)
- [ ] Dark mode
- [ ] User documentation (in-app help + docs/ guide)
- [ ] Developer setup guide
- [ ] CI: build + lint + test for frontend, backend, and engine module
