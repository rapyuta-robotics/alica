## Plan: ALICA Editor Authoring Upgrade (DRAFT)

This plan adds full editing workflows for plans/behaviours with tabbed documents, explicit save, local draft restore, undo/redo (10), transition-condition management, palette-based graph authoring (states/transitions/entry points), child plan/behaviour drag-drop onto states, and always-on blackboard-mapping popup. It keeps backend persistence explicit (save only on button), stores unsaved drafts in browser, and uses cross-plan usage checks before deleting condition definitions. Existing backend APIs already cover most persistence; the main work is restructuring editor state in the frontend store and wiring UI actions to model mutations safely.

**Steps**
1. Define editor document model and persistence strategy in [alica_app_designer/frontend/src/stores/plan-store.ts](alica_app_designer/frontend/src/stores/plan-store.ts): replace single `currentPlan` state with tabbed documents (`plan`/`behaviour`), per-tab dirty flags, per-tab history ring buffer (undo/redo max 10), active tab selection, and localStorage draft serialization keyed by workspace+model filename.
2. Extend API client surface in [alica_app_designer/frontend/src/services/api-client.ts](alica_app_designer/frontend/src/services/api-client.ts) for missing edit ops needed by UI flow (behaviour create/delete wrappers if absent, condition entry create/delete wrappers), while keeping explicit save semantics for plan/behaviour docs.
3. Add top-level tab bar + explicit save/undo/redo controls in [alica_app_designer/frontend/src/App.tsx](alica_app_designer/frontend/src/App.tsx) and navigation integration in [alica_app_designer/frontend/src/components/navigation/Breadcrumb.tsx](alica_app_designer/frontend/src/components/navigation/Breadcrumb.tsx): open clicked files into tabs, switch tabs without discarding edits, show per-tab dirty marker, and save only active tab on button click.
4. Upgrade file opening behaviors in [alica_app_designer/frontend/src/components/sidebar/FileBrowser.tsx](alica_app_designer/frontend/src/components/sidebar/FileBrowser.tsx): open plans and behaviours in tabs (no immediate overwrite of current document), preload repositories as today, and route plan/behaviour files to the corresponding editor tab type.
5. Refactor graph conversion/types in [alica_app_designer/frontend/src/utils/plan-to-graph.ts](alica_app_designer/frontend/src/utils/plan-to-graph.ts) and [alica_app_designer/frontend/src/components/graph/StateNode.tsx](alica_app_designer/frontend/src/components/graph/StateNode.tsx) so state nodes carry structured child wrapper metadata (filename/model type/ref id) and support click targets for child navigation.
6. Implement graph authoring palette and creation flows in [alica_app_designer/frontend/src/components/graph/PlanGraphCanvas.tsx](alica_app_designer/frontend/src/components/graph/PlanGraphCanvas.tsx): add palette for state/transition/entry-point creation plus draggable plan/behaviour items; support dropping plan/behaviour onto state to append wrapper and emit mapping flow.
7. Add blackboard mapping modal (always shown on child drop) in a new focused component under [alica_app_designer/frontend/src/components/inspector](alica_app_designer/frontend/src/components/inspector/index.ts): prefill auto-suggestions, require confirmation, write `keyMapping` into wrapper, and push edit snapshot into undo history.
8. Enable transition condition add/remove/edit in [alica_app_designer/frontend/src/components/inspector/InspectorPanel.tsx](alica_app_designer/frontend/src/components/inspector/InspectorPanel.tsx): condition selector for assignment/unassignment, plus optional delete action that removes the condition definition only when unused across all plans.
9. Implement cross-plan usage check for condition deletion via frontend scan: load plan index, fetch/scan transitions for condition refs before delete; if still referenced anywhere, block delete with clear message; if unreferenced, call condition delete API.
10. Complete child navigation behavior: in [alica_app_designer/frontend/src/components/inspector/InspectorPanel.tsx](alica_app_designer/frontend/src/components/inspector/InspectorPanel.tsx), clicking child plan opens/navigates to child plan tab; clicking behaviour opens behaviour tab. Keep plan-child breadcrumb behavior for plan-to-plan navigation within active plan tab.
11. Update shared store exports/types in [alica_app_designer/frontend/src/stores/index.ts](alica_app_designer/frontend/src/stores/index.ts) and any impacted component imports to align with new tab/document APIs.
12. Add focused docs update for new authoring UX in [alica_app_designer/README.md](alica_app_designer/README.md): tabs, explicit save model, undo/redo limits, draft restore behavior, and condition-delete safety rule.

**Verification**
- Type check: run `npx tsc --noEmit` in `alica_app_designer/frontend`.
- Runtime checks in `npm run dev`:
  - Open multiple plan/behaviour tabs, edit both, switch tabs, reload page, confirm draft restore.
  - Create state/transition/entry-point from palette; verify graph and inspector updates.
  - Drag plan/behaviour onto state, confirm mapping popup always appears and mappings are persisted in tab draft.
  - Click child plan in state and verify navigation to child plan tab.
  - Edit transition condition, unassign it, then attempt delete with/without remaining references across plans.
  - Perform >10 edits and verify undo/redo caps at 10 snapshots.
  - Save button persists only when clicked; unsaved indicator clears post-save.

**Decisions**
- Transition condition remove behavior: unassign from transition; condition definition deletion is allowed only when unreferenced.
- Condition usage check scope: across all plans (not just current plan).
- Palette scope: includes states, transitions, and entry points.
- Blackboard mapping popup: always shown after dropping child plan/behaviour.
- Tabs and retention: plans + behaviours with browser local draft restore.

---
_Source: VS Code Copilot chat session `78641089`._
