## Plan: Web ALICA Designer + Core Engine Debug APIs (DRAFT v2)

This plan is updated to treat [oks_alica](oks_alica) as an application integration layer, with primary interactive-debug capability implemented in the upstream core engine (rapyuta-robotics/alica). The single combined spec is maintained in this repository under [alica_app_designer](alica_app_designer), and it defines both tracks: (1) web-native designer/debugger artifacts in this workspace and (2) concrete engine/API changes to implement in the ALICA core repo. V1 scope remains single-robot only, with visualization/editing of state machines, blackboard/key mappings, cross-plan navigation, and interactive debug using state-entry and transition-condition breakpoints.

**Steps**
1. Create a consolidated architecture/spec package in [alica_app_designer](alica_app_designer) covering product scope, UX flows, API contracts, and repo split policy (core changes in upstream alica; app artifacts local here).
2. Define model support contract using existing artifacts from [oks_alica/oks_alica/etc](oks_alica/oks_alica/etc), including plans and mappings seen in [oks_alica/oks_alica/etc/plans/Master.pml](oks_alica/oks_alica/etc/plans/Master.pml), plus repositories in [oks_alica/oks_alica/etc/tasks/TaskRepository.tsk](oks_alica/oks_alica/etc/tasks/TaskRepository.tsk), [oks_alica/oks_alica/etc/conditions/conditions.cnd](oks_alica/oks_alica/etc/conditions/conditions.cnd), and [oks_alica/oks_alica/etc/roles/RoleSet.rst](oks_alica/oks_alica/etc/roles/RoleSet.rst).
3. Design frontend architecture in [alica_app_designer](alica_app_designer) as a standalone browser app with modules for graph canvas, inspector, blackboard/key-mapping editor, plan jump navigation, and debug session panel; reuse proven app patterns from [oks_station_ui_frontend/src/index.tsx](oks_station_ui_frontend/src/index.tsx) and [oks_station_ui_frontend/src/services/api.ts](oks_station_ui_frontend/src/services/api.ts).
4. Specify lightweight backend APIs (hosted with the app) for file graph indexing, safe writes, semantic validation, and debug-session proxying, with deterministic round-trip behavior for .pml/.beh/.cnd/.tsk/.rst.
5. Define upstream ALICA engine change set around stepping and runtime tree access points: AlicaContext::stepEngine and AlicaEngine::stepNotify from upstream files AlicaContext.cpp and AlicaEngine.cpp, plus PlanBase loop/wait control in PlanBase.cpp and runtime tree access through RunningPlan/PlanBase APIs.
6. Add core debug APIs in upstream alica for: session attach/release, pause/resume, single-step, running-plan tree snapshot, active-state path, transition-condition evaluation snapshot, blackboard read/write, and force transition; align with existing model/runtime structures (RunningPlan, PlanRepository, Blackboard, KeyMapping, ModelManager).
7. Implement v1 breakpoint model in upstream alica: state-entry breakpoints and transition-condition breakpoints, with stop-reason events and deterministic resume semantics; exclude line-level code breakpoints from v1.
8. Define compatibility and integration contract for [oks_alica](oks_alica): minimal adapter changes only for exposing new core debug channels; avoid behavior-model logic changes unless required for transport wiring.
9. Add delivery artifacts under [alica_app_designer](alica_app_designer): phased milestone plan (viewer → editor → mapping editor → interactive debug), risk register, API schemas, and acceptance criteria linked to upstream change tickets.

**Verification**
- Contract verification: round-trip parse/edit/save for representative models in [oks_alica/oks_alica/etc](oks_alica/oks_alica/etc) without ID/reference drift.
- Navigation verification: open master plan, traverse nested wrappers/plans/behaviours, and jump back reliably.
- Debug verification: attach session, set state-entry and transition-condition breakpoints, pause at stop reasons, inspect/mutate blackboard, force transition, resume/step.
- Integration verification: confirm [oks_alica](oks_alica) runs unchanged behaviorally except for consuming new debug interfaces.
- Spec completeness verification: every UI capability maps to a backend endpoint and a corresponding upstream engine capability.

**Decisions**
- Combined planning spec stays in this repository under [alica_app_designer](alica_app_designer).
- Core interactive-debug functionality is planned in rapyuta-robotics/alica, not in [oks_alica](oks_alica).
- V1 breakpoint baseline is state-entry plus transition-condition breakpoints.
- Fork-maintenance risk is de-emphasized per your ownership of upstream.

---
_Source: VS Code Copilot chat session `78641089`._
