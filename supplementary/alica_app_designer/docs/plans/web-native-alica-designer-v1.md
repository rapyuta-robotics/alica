## Plan: Web-Native ALICA Designer V1 (DRAFT)

Build a standalone browser app in [alica_app_designer](alica_app_designer) using a React+TypeScript frontend plus a lightweight backend API for workspace file I/O, model validation, and debug-session brokering. Reuse proven OKS frontend patterns from [oks_station_ui_frontend](oks_station_ui_frontend), and integrate with existing ALICA runtime seams in [oks_alica](oks_alica) rather than replacing execution flow. V1 targets single-robot behavior only, with three core outcomes: graph visualization/editing of plans, blackboard/key-mapping editing, and interactive debug controls (pause/resume/step/trigger/mutate) via new runtime debug surfaces. Because upstream ALICA lacks first-class breakpoint sessions, this plan includes explicit engine/runtime extension points and a compatibility layer to reduce long-term fork risk.

**Steps**
1. Define product and technical spec artifacts in [alica_app_designer](alica_app_designer): UX scope, supported model files (.pml/.beh/.cnd/.tsk/.rst), single-robot constraints, and debug capability matrix mapped to runtime gaps discovered from [oks_alica/oks_alica/robot/src/RosInterface.cpp](oks_alica/oks_alica/robot/src/RosInterface.cpp) and [oks_alica/base_node/src/base.cpp](oks_alica/base_node/src/base.cpp).
2. Design frontend architecture in [alica_app_designer](alica_app_designer) reusing provider/state/API patterns from [oks_station_ui_frontend/src/index.tsx](oks_station_ui_frontend/src/index.tsx), [oks_station_ui_frontend/src/services/api.ts](oks_station_ui_frontend/src/services/api.ts), and ROS connectivity ideas from [oks_station_ui_frontend/src/providers/ROSSocket](oks_station_ui_frontend/src/providers/ROSSocket); define modules for graph canvas, inspector, cross-plan navigation, blackboard editor, and debug console.
3. Design backend API contract (inside [alica_app_designer](alica_app_designer)) for import/export/save/validate and runtime debug RPC proxy: file graph indexing, referential integrity checks, stable ID handling, and transactional writes against [oks_alica/oks_alica/etc](oks_alica/oks_alica/etc).
4. Specify ALICA model layer: parser/serializer rules for plan graph entities and blackboard mappings based on [oks_alica/oks_alica/etc/plans/Master.pml](oks_alica/oks_alica/etc/plans/Master.pml), task/role/condition repositories from [oks_alica/oks_alica/etc/tasks/TaskRepository.tsk](oks_alica/oks_alica/etc/tasks/TaskRepository.tsk), [oks_alica/oks_alica/etc/roles/RoleSet.rst](oks_alica/oks_alica/etc/roles/RoleSet.rst), and [oks_alica/oks_alica/etc/conditions/conditions.cnd](oks_alica/oks_alica/etc/conditions/conditions.cnd).
5. Plan runtime debug extensions in OKS ALICA stack: add debug session/state snapshot/control seams at [oks_alica/base_node/include/base_node/base.hpp](oks_alica/base_node/include/base_node/base.hpp), [oks_alica/base_node/src/base.cpp](oks_alica/base_node/src/base.cpp), [oks_alica/oks_alica/robot/include/oks_alica/RosInterface.hpp](oks_alica/oks_alica/robot/include/oks_alica/RosInterface.hpp), and [oks_alica/oks_alica/robot/src/RosInterface.cpp](oks_alica/oks_alica/robot/src/RosInterface.cpp); define new message/service contracts in [oks_msgs/msg](oks_msgs/msg) for pause/resume/step/force-transition/blackboard-set/breakpoint events.
6. Define breakpoint strategy as phased engine change: Phase A runtime pause+step+snapshots using existing step primitives; Phase B add breakpoint registry and stop-reason events near engine integration boundary to avoid deep upstream divergence; document upstream-touch policy against https://github.com/rapyuta-robotics/alica.
7. Plan UI-debug integration path with existing server tooling touchpoints in [oks_bringup_server/src/oks_debug_ui/frame_ros.py](oks_bringup_server/src/oks_debug_ui/frame_ros.py): coexistence mode first, then optional migration of debug actions into the new designer.
8. Define delivery milestones under [alica_app_designer](alica_app_designer): M1 model viewer/navigation, M2 structural editing + save/validate, M3 blackboard/key-mapping editor, M4 interactive debug controls, M5 hardening and operator docs.
9. Add documentation artifacts in [alica_app_designer](alica_app_designer): architecture decision record, API contract, model format constraints, and runbook for connecting to local ROS/rosbridge/debug runtime.

**Verification**
- Spec completeness checks: every v1 feature maps to concrete module and API.
- Contract tests for parser/serializer against fixtures from [oks_alica/oks_alica/etc](oks_alica/oks_alica/etc).
- End-to-end workflow test: open Master plan, jump across referenced plans, edit mapping, validate, save, reload unchanged semantics.
- Debug integration test: attach session, pause/resume, single-step, trigger transition, mutate blackboard key, verify reflected runtime state.
- Regression checks for existing status streams via [oks_edge_broadcaster/src/edge_broadcaster.cpp](oks_edge_broadcaster/src/edge_broadcaster.cpp).

**Decisions**
- Chose standalone app under [alica_app_designer](alica_app_designer) for fastest independent delivery.
- Chose lightweight backend API over frontend-only to support safe workspace writes and validation.
- Chose full interactive debug target with planned ALICA runtime/engine extensions, delivered in phases to control upstream-fork risk.
- Scoped v1 to single-robot behavior; team-level coordination/debugging deferred.

---
_Source: VS Code Copilot chat session `78641089`._
