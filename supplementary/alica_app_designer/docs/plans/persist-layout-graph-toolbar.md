## Plan: Persist Layout & Graph Toolbar

**TL;DR**: Implement drag-to-reposition persistence (writing back to `positionWeb` in `.pml` files via `updateDraft()`), add an auto-relayout capability using `@dagrejs/dagre`, and augment the existing React Flow `<Controls>` panel with an auto-relayout button. Fit-to-screen already exists in the built-in Controls. Each drag-stop and each auto-relayout become individual undo points via the existing full-snapshot undo system.

**Steps**

### 1. Add `onNodeDragStop` handler in [PlanGraphCanvasInner](alica_app_designer/frontend/src/components/graph/PlanGraphCanvas.tsx#L225)

- Add a `useCallback` handler named `onNodeDragStop` that receives `(event, node, nodes)` — in React Flow v12's API, the third argument `nodes` is the array of *all* dragged nodes (handles multi-select).
- For each dragged node in `nodes`:
  - Parse the node ID prefix: `"state-{id}"` → find matching `State` in `plan.states`, `"ep-{id}"` → find matching `EntryPoint` in `plan.entryPoints`.
  - Read the node's current `position` (from React Flow's internal state, which reflects the final drag destination).
  - Round `x`/`y` to integers (matching existing data convention in `.pml` files).
- Deep-clone the current `plan` draft, apply all updated `positionWeb` values, call `updateDraft(tab.id, updatedPlan)`. This creates **one undo point** for the entire multi-node drag.
- Wire the handler to `<ReactFlow onNodeDragStop={onNodeDragStop}>` at [L830](alica_app_designer/frontend/src/components/graph/PlanGraphCanvas.tsx#L830).

### 2. Fix the `useMemo`-as-side-effect sync pattern at [L330–L334](alica_app_designer/frontend/src/components/graph/PlanGraphCanvas.tsx#L330-L334)

- Currently `setNodes(initialNodes)` runs inside a `useMemo`, which is a side-effect abuse. Convert this to a proper `useEffect` with `[initialNodes, initialEdges]` as dependencies. This is a prerequisite — without it, the position flow (model → React Flow → model on drag) will have race conditions.

### 3. Install `@dagrejs/dagre` and create layout utility

- Add `@dagrejs/dagre` to [package.json](alica_app_designer/frontend/package.json) as a runtime dependency. This is the maintained fork of dagre — most popular choice for React Flow, lightweight (~14 kB), well-suited for directed acyclic/state-machine graphs.
- Create a new file `alica_app_designer/frontend/src/utils/auto-layout.ts` that:
  - Exports `autoLayoutPlan(plan: Plan): Plan` — takes a Plan, returns a deep-cloned Plan with updated `positionWeb` on all states and entry points.
  - Creates a dagre `graphlib.Graph`, sets `rankdir: 'LR'` (left-to-right; suits state machines), configures node dimensions (estimate from existing `StateNode` rendered size or use constants like `width: 250, height: 120` for states, `width: 100, height: 40` for entry points).
  - Adds nodes for each state and entry point, adds edges for each transition plus EP → initial-state links.
  - Runs `dagre.layout(graph)`.
  - Reads back computed `(x, y)` for each node, writes to `positionWeb`.
  - Clears `pointsWeb` on all transitions (reset to `[]`) since the relayout makes old control points invalid.

### 4. Augment `<Controls>` with an auto-relayout button

- In [PlanGraphCanvasInner's render](alica_app_designer/frontend/src/components/graph/PlanGraphCanvas.tsx#L849), add a `<ControlButton>` child inside `<Controls>` (React Flow supports this pattern directly):
  - **Auto-relayout** button: icon from `lucide-react` (e.g., `LayoutGrid` or `Waypoints`), tooltip "Auto-arrange layout". On click:
    1. Call `autoLayoutPlan(plan)` to get the relaid-out plan.
    2. Call `updateDraft(tab.id, relaidOutPlan)` — creates one undo point so the user can revert with Ctrl+Z.
    3. After the React Flow re-renders with new positions, call `reactFlowInstance.fitView({ padding: 0.2 })` to zoom-to-fit the new layout.
- The existing built-in fit-to-screen button in `<Controls>` already works (it calls `fitView` internally). Add a tooltip/title to make it more discoverable if needed.

### 5. Undo-redo integration — verify correct behavior

No structural changes to [editor-store.ts](alica_app_designer/frontend/src/stores/editor-store.ts) needed, but verify:

| Action | Undo behavior | Notes |
|--------|---------------|-------|
| Drag node(s) to reposition | One undo point per drag-stop; Ctrl+Z restores all nodes to pre-drag positions | `updateDraft()` in `onNodeDragStop` handles this |
| Auto-relayout | One undo point; Ctrl+Z restores the entire previous layout | `updateDraft()` in the relayout button handler |
| Fit to screen | **No undo entry** — purely a viewport transform (zoom/pan), no model data changes | Correct by default — `fitView()` doesn't touch the plan |

- **Edge case**: if a user drags nodes, then triggers auto-relayout, then undoes — they get back to the manually-dragged layout (not the original one). This is correct: each action is a distinct undo point.
- **Ring buffer (max 10)**: frequent fine-tuning drags could fill the buffer. This is acceptable given the user's chosen granularity.

### 6. Prevent `fitView` from overriding drag positions on re-render

- The current `fitView` prop on `<ReactFlow>` ([L842](alica_app_designer/frontend/src/components/graph/PlanGraphCanvas.tsx#L842)) runs on mount. After the Step 2 fix (useMemo → useEffect), verify that `setNodes()` updates don't re-trigger `fitView`. If they do, remove the `fitView` prop and instead call `reactFlowInstance.fitView()` explicitly only on initial load (via a `useEffect` with a mounted ref) and after auto-relayout. This prevents the viewport from jumping when the user is manually repositioning nodes.

### 7. Type the `@dagrejs/dagre` dependency

- Check if `@types/dagre` is compatible. If not, add a local declaration file `alica_app_designer/frontend/src/types/dagre.d.ts` with minimal type declarations for the `dagre` module.

**Verification**

1. **Drag persistence**: Open a plan → drag a state node → check that the Inspector shows updated positionWeb. Save → verify the `.pml` file on disk has the new coordinates. Reload → positions match.
2. **Multi-node drag**: Select multiple nodes → drag → undo → all revert.
3. **Auto-relayout**: Open a plan with messy/overlapping nodes → click auto-arrange → nodes should arrange in a clean left-to-right DAG. Ctrl+Z restores the old layout.
4. **Fit to screen**: Zoom in on one corner → click fit-to-screen in Controls → entire graph becomes visible.
5. **Undo chain**: Drag → drag → auto-relayout → undo → undo → undo → should walk back through all three states.
6. **Dirty indicator**: After a drag, the tab should show the dirty dot. After save, it clears.

**Decisions**

- **Layout library**: `@dagrejs/dagre` — maintained dagre fork; lightweight, widespread React Flow integration, good for directed state-machine graphs. Preferred over elkjs (too heavy at 150 kB WASM for this use case) and d3-force (requires more manual wiring).
- **Toolbar approach**: Augment existing `<Controls>` with `<ControlButton>` children rather than replacing it, keeping React Flow's built-in zoom/fit/lock buttons intact.
- **Layout direction**: `rankdir: 'LR'` (left-to-right) as default, matching typical state machine reading direction. Can be made configurable later.
- **Position rounding**: Round to integers to match existing `.pml` convention and avoid floating-point noise in diffs.

---
_Source: VS Code Copilot chat session `431ce8c0`._
