## Plan: Rapyuta Theme Makeover (DRAFT)

This plan applies a full light-brand refresh to the Alica App Designer frontend using a predominantly white UI, rapyuta-like red/black accents, and preserved semantic status colors for readability. The safest approach is token-first: update global design tokens once, then replace hardcoded colors in high-impact components (graph, shell, modals, navigation) so the look is consistent without rewriting component structure. Based on your decisions, the plan assumes inferred website styling (not official brand hexes), rapyuta-like typography via system-safe sans stack only, and complete coverage across the frontend app.

**Steps**
1. Define brand-light token set and typography in [alica_app_designer/frontend/src/index.css](alica_app_designer/frontend/src/index.css), including white-first backgrounds, dark text, red accent, and neutral borders/surfaces.
2. Ensure Tailwind semantic mapping remains aligned (or minimally adjusted) in [alica_app_designer/frontend/tailwind.config.js](alica_app_designer/frontend/tailwind.config.js) so existing utility classes consume the new tokens.
3. Refactor hardcoded color usages to semantic tokens in core shell/navigation/modals: [alica_app_designer/frontend/src/App.tsx](alica_app_designer/frontend/src/App.tsx), [alica_app_designer/frontend/src/components/navigation/TabBar.tsx](alica_app_designer/frontend/src/components/navigation/TabBar.tsx), [alica_app_designer/frontend/src/components/modals/CreateItemModal.tsx](alica_app_designer/frontend/src/components/modals/CreateItemModal.tsx), [alica_app_designer/frontend/src/components/modals/BlackboardMappingModal.tsx](alica_app_designer/frontend/src/components/modals/BlackboardMappingModal.tsx).
4. Apply the same tokenization to graph visuals and semantic highlights: [alica_app_designer/frontend/src/utils/plan-to-graph.ts](alica_app_designer/frontend/src/utils/plan-to-graph.ts), [alica_app_designer/frontend/src/components/graph/PlanGraphCanvas.tsx](alica_app_designer/frontend/src/components/graph/PlanGraphCanvas.tsx), [alica_app_designer/frontend/src/components/graph/StateNode.tsx](alica_app_designer/frontend/src/components/graph/StateNode.tsx), [alica_app_designer/frontend/src/components/graph/TransitionEdge.tsx](alica_app_designer/frontend/src/components/graph/TransitionEdge.tsx), [alica_app_designer/frontend/src/components/graph/EntryPointNode.tsx](alica_app_designer/frontend/src/components/graph/EntryPointNode.tsx), [alica_app_designer/frontend/src/components/palette/Palette.tsx](alica_app_designer/frontend/src/components/palette/Palette.tsx).
5. Run consistency sweep for secondary panes to avoid old dark remnants: [alica_app_designer/frontend/src/components/sidebar/FileBrowser.tsx](alica_app_designer/frontend/src/components/sidebar/FileBrowser.tsx), [alica_app_designer/frontend/src/components/inspector/InspectorPanel.tsx](alica_app_designer/frontend/src/components/inspector/InspectorPanel.tsx), [alica_app_designer/frontend/src/components/inspector/DocumentEditor.tsx](alica_app_designer/frontend/src/components/inspector/DocumentEditor.tsx), [alica_app_designer/frontend/src/components/warnings/WarningsPanel.tsx](alica_app_designer/frontend/src/components/warnings/WarningsPanel.tsx), [alica_app_designer/frontend/src/components/debug/DebugPanel.tsx](alica_app_designer/frontend/src/components/debug/DebugPanel.tsx).
6. Do final polish pass for contrast/accessibility and interaction states (hover/focus/active/disabled), prioritizing red-on-white readability and non-color-only status signaling.

**Verification**
- Build check: run npm build in alica_app_designer/frontend.
- Lint check: run npm run lint in alica_app_designer/frontend.
- Visual QA in dev mode: run npm run dev and validate shell, graph canvas, nodes/edges, modals, sidebar, inspector, warnings, and debug panels against white-first/red-black styling.
- Contrast QA: verify body text, muted text, borders, and red action states remain legible on white backgrounds.

**Decisions**
- Theme direction: red/black/white with predominantly white background.
- Scope: full frontend UI, including graph canvas and secondary panels.
- Semantics: keep success/warning/error distinct.
- Brand fidelity: infer style from website (no official token file provided).
- Typography: rapyuta-like feel using system-safe font stack only.

---
_Source: VS Code Copilot chat session `e59415cc`._
