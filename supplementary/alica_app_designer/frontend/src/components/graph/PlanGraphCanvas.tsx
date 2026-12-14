/**
 * PlanGraphCanvas — the main React Flow graph component.
 *
 * v2 — supports palette drops (state/entry-point creation, plan/behaviour
 * wrapper attachment), transition creation mode, and blackboard mapping modal.
 */
import { useCallback, useMemo, useState, useRef, useEffect } from 'react';
import {
  ReactFlow,
  Background,
  Controls,
  ControlButton,
  MiniMap,
  useNodesState,
  useEdgesState,
  useReactFlow,
  ReactFlowProvider,
  ConnectionMode,
  type NodeTypes,
  type EdgeTypes,
  type NodeMouseHandler,
  type EdgeMouseHandler,
  type Connection,
  type OnConnectStart,
  type Node,
  BackgroundVariant,
} from '@xyflow/react';
import '@xyflow/react/dist/style.css';

import { useEditorStore, type EditorTab } from '@/stores/editor-store';
import { useDebugStore, usePlanStore } from '@/stores';
import { planToReactFlow } from '@/utils';
import { autoLayoutPlan } from '@/utils/auto-layout';
import { Waypoints } from 'lucide-react';
import { StateNode } from './StateNode';
import { EntryPointNode } from './EntryPointNode';
import { TransitionEdge } from './TransitionEdge';
import { BlackboardMappingModal } from '@/components/modals';
import { generateAlicaId, getPlan, getBehaviour, listConditionEntries } from '@/services';
import type {
  Plan,
  State,
  EntryPoint,
  Transition,
  StateType,
  ConfAbstractPlanWrapper,
  KeyMapping,
  PreCondition,
  BlackboardEntry,
} from '@/models';
import { buildCrossFileRef } from '@/models';
import type { PaletteDragData } from '@/components/palette';

const nodeTypes: NodeTypes = {
  alicaState: StateNode,
  entryPoint: EntryPointNode,
};

const edgeTypes: EdgeTypes = {
  alicaTransition: TransitionEdge,
};

const MIME = 'application/alica-palette';

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------
function emptyPreCondition(): PreCondition {
  return {
    comment: '',
    conditionString: '',
    enabled: true,
    id: generateAlicaId(),
    name: '',
    quantifiers: [],
    variables: [],
  };
}

function createState(type: StateType, planId: string, x: number, y: number): State {
  return {
    comment: '',
    confAbstractPlanWrappers: [],
    entryPoint: null,
    id: generateAlicaId(),
    inTransitions: [],
    name: `New${type}`,
    outTransitions: [],
    parentPlan: planId,
    positionWeb: { x, y },
    type,
    variableBindings: [],
  };
}

function createEntryPoint(planId: string, stateId: string, x: number, y: number): EntryPoint {
  return {
    comment: '',
    id: generateAlicaId(),
    maxCardinality: 2147483647,
    minCardinality: 0,
    name: 'NewEntryPoint',
    plan: planId,
    positionWeb: { x, y },
    state: stateId,
    successRequired: false,
    task: '',
  };
}

function createTransition(_planId: string, fromStateId: string, toStateId: string): Transition {
  const id = generateAlicaId();
  return {
    comment: '',
    condition: '',
    id,
    inState: fromStateId,
    keyMapping: { input: [], output: [] },
    name: '',
    outState: toStateId,
    pointsWeb: [],
    preCondition: emptyPreCondition(),
    synchronisation: null,
  };
}

// ---------------------------------------------------------------------------
// Design-time constraint guards
// ---------------------------------------------------------------------------
function isTerminalState(state: State | undefined): boolean {
  if (!state) return false;
  return state.type === 'TerminalState' || state.type === 'SuccessState' || state.type === 'FailureState';
}

/**
 * Check whether a transition between two states is allowed by P0 rules.
 * Returns null if allowed, or a human-readable reason string if blocked.
 */
function canCreateTransition(plan: Plan, fromStateId: string, toStateId: string): string | null {
  // P0-002: No self-loops
  if (fromStateId === toStateId) {
    return 'Self-loop transitions are not allowed.';
  }
  const fromState = plan.states.find((s) => s.id === fromStateId);
  const toState = plan.states.find((s) => s.id === toStateId);
  // P0-006: Terminal states cannot have outgoing transitions
  if (isTerminalState(fromState)) {
    return `Cannot create outgoing transition from terminal state "${fromState!.name}".`;
  }
  // P0-003: Max one transition per direction between a state pair
  const duplicate = plan.transitions.some((t) => t.inState === fromStateId && t.outState === toStateId);
  if (duplicate) {
    return `A transition from "${fromState?.name ?? fromStateId}" → "${toState?.name ?? toStateId}" already exists.`;
  }
  return null;
}

/**
 * Check whether dropping a plan/behaviour onto a state is allowed.
 * Terminal states must remain empty (P0-005).
 */
function canDropOntoState(state: State | undefined): string | null {
  if (!state) return 'No target state found.';
  if (isTerminalState(state)) {
    return `Cannot add child plans/behaviours to terminal state "${state.name}".`;
  }
  return null;
}

/** Brief toast-style notification (non-blocking) */
function showConstraintToast(message: string) {
  // Create a floating toast that auto-removes — uses inline styles because
  // dynamically created DOM elements are outside Tailwind's scan scope.
  const el = document.createElement('div');
  Object.assign(el.style, {
    position: 'fixed',
    top: '48px',
    left: '50%',
    transform: 'translateX(-50%)',
    zIndex: '9999',
    background: 'var(--color-error)',
    color: '#ffffff',
    fontSize: '12px',
    padding: '8px 16px',
    borderRadius: '8px',
    boxShadow: '0 4px 12px rgba(0,0,0,0.25)',
    pointerEvents: 'none',
    opacity: '1',
    transition: 'opacity 0.3s',
    maxWidth: '480px',
    textAlign: 'center',
  } as CSSStyleDeclaration);
  el.textContent = message;
  document.body.appendChild(el);
  setTimeout(() => {
    el.style.opacity = '0';
    setTimeout(() => el.remove(), 300);
  }, 2500);
}

// ---------------------------------------------------------------------------
// Mapping modal state
// ---------------------------------------------------------------------------
interface WrapperMappingRequest {
  type: 'wrapper';
  stateId: string;
  wrapper: ConfAbstractPlanWrapper;
  parentBlackboard: BlackboardEntry[];
  childBlackboard: BlackboardEntry[];
  childName: string;
}

interface ConditionMappingRequest {
  type: 'condition';
  transitionId: string;
  conditionRef: string;
  parentBlackboard: BlackboardEntry[];
  childBlackboard: BlackboardEntry[];
  childName: string;
}

type MappingRequest = WrapperMappingRequest | ConditionMappingRequest;

// ---------------------------------------------------------------------------
// Inner component (needs ReactFlowProvider above it)
// ---------------------------------------------------------------------------
function PlanGraphCanvasInner({
  tab,
  transitionMode,
  setTransitionMode,
}: {
  tab: EditorTab;
  transitionMode: boolean;
  setTransitionMode: (v: boolean) => void;
}) {
  const plan = tab.draft as Plan;
  const selectState = useEditorStore((s) => s.selectState);
  const selectTransition = useEditorStore((s) => s.selectTransition);
  const selectEntryPoint = useEditorStore((s) => s.selectEntryPoint);
  const updateDraft = useEditorStore((s) => s.updateDraft);

  const debugSnapshot = useDebugStore((s) => s.currentSnapshot);
  const breakpoints = useDebugStore((s) => s.breakpoints);
  const condRepo = usePlanStore((s) => s.conditionRepository);

  const reactFlowInstance = useReactFlow();
  const reactFlowWrapper = useRef<HTMLDivElement>(null);

  // Mapping modal
  const [mappingReq, setMappingReq] = useState<MappingRequest | null>(null);

  // Transition-creation source
  const [transitionSource, setTransitionSource] = useState<string | null>(null);

  // Track connection-start node for handle-drag direction (ConnectionMode.Loose
  // can swap source/target when the user grabs a target-type handle)
  const connectSourceNodeRef = useRef<string | null>(null);

  // ─── Edit mapping from child hover button ──────────────
  useEffect(() => {
    const wrapper = reactFlowWrapper.current;
    if (!wrapper) return;
    const handler = async (e: Event) => {
      const { stateId, wrapperId } = (e as CustomEvent).detail;
      const latestPlan = (useEditorStore.getState().tabs.find((t) => t.id === tab.id)?.draft ?? plan) as Plan;
      const state = latestPlan.states.find((s) => s.id === stateId);
      if (!state) return;
      const wrapperObj = state.confAbstractPlanWrappers.find((w) => w.id === wrapperId);
      if (!wrapperObj) return;

      const ref = wrapperObj.abstractPlan;
      const hashIdx = ref.lastIndexOf('#');
      const filename = hashIdx >= 0 ? ref.substring(0, hashIdx) : ref;

      let childBB: BlackboardEntry[] = [];
      let childName = filename;
      try {
        if (filename.endsWith('.pml')) {
          const childPlan = await getPlan(filename);
          childBB = childPlan.blackboard ?? [];
          childName = childPlan.name;
        } else if (filename.endsWith('.beh')) {
          const childBeh = await getBehaviour(filename);
          childBB = childBeh.blackboard ?? [];
          childName = childBeh.name;
        }
      } catch {
        // proceed without child BB
      }

      setMappingReq({
        type: 'wrapper',
        stateId,
        wrapper: wrapperObj,
        parentBlackboard: latestPlan.blackboard ?? [],
        childBlackboard: childBB,
        childName,
      });
    };
    wrapper.addEventListener('alica-edit-mapping', handler);
    return () => wrapper.removeEventListener('alica-edit-mapping', handler);
  }, [tab.id, plan]);

  // Active/breakpoint sets from debug
  const activeStateIds = useMemo(() => {
    const ids = new Set<string>();
    if (!debugSnapshot?.root) return ids;
    const walk = (node: typeof debugSnapshot.root) => {
      if (node.stateId) ids.add(node.stateId);
      node.children.forEach(walk);
    };
    walk(debugSnapshot.root);
    return ids;
  }, [debugSnapshot]);

  const breakpointStateIds = useMemo(
    () => new Set(breakpoints.filter((b) => b.type === 'state_entry').map((b) => b.targetId)),
    [breakpoints],
  );
  const breakpointTransitionIds = useMemo(
    () => new Set(breakpoints.filter((b) => b.type === 'transition_condition').map((b) => b.targetId)),
    [breakpoints],
  );

  // Convert draft plan → React‑Flow graph
  const { initialNodes, initialEdges } = useMemo(() => {
    const { nodes, edges } = planToReactFlow(plan, condRepo, activeStateIds, breakpointStateIds, breakpointTransitionIds);
    return { initialNodes: nodes, initialEdges: edges };
  }, [plan, condRepo, activeStateIds, breakpointStateIds, breakpointTransitionIds]);

  const [nodes, setNodes, onNodesChange] = useNodesState(initialNodes);
  const [edges, setEdges, onEdgesChange] = useEdgesState(initialEdges);

  // Sync React Flow state when the plan model changes (undo/redo, save, etc.)
  useEffect(() => {
    setNodes(initialNodes);
    setEdges(initialEdges);
  }, [initialNodes, initialEdges, setNodes, setEdges]);

  // Track whether we've done the initial fitView so we don't re-trigger on
  // every model-driven node sync (which would reset the user's viewport).
  const hasFittedRef = useRef(false);
  useEffect(() => {
    if (!hasFittedRef.current && initialNodes.length > 0) {
      // Delay slightly so React Flow has measured nodes before fitting
      requestAnimationFrame(() => reactFlowInstance.fitView({ padding: 0.2 }));
      hasFittedRef.current = true;
    }
  }, [initialNodes, reactFlowInstance]);

  // ─── Persist node positions on drag stop ────────────────────
  const onNodeDragStop = useCallback(
    (_event: MouseEvent | TouchEvent | React.MouseEvent, _node: Node, draggedNodes: Node[]) => {
      // Build a map of id → new position from all dragged nodes
      const posUpdates = new Map<string, { x: number; y: number }>();
      for (const n of draggedNodes) {
        posUpdates.set(n.id, {
          x: Math.round(n.position.x),
          y: Math.round(n.position.y),
        });
      }

      // Check if any position actually changed before creating an undo point
      let changed = false;
      const newPlan: Plan = {
        ...plan,
        states: plan.states.map((s) => {
          const update = posUpdates.get(`state-${s.id}`);
          if (update && (update.x !== s.positionWeb.x || update.y !== s.positionWeb.y)) {
            changed = true;
            return { ...s, positionWeb: update };
          }
          return s;
        }),
        entryPoints: plan.entryPoints.map((ep) => {
          const update = posUpdates.get(`ep-${ep.id}`);
          if (update && (update.x !== ep.positionWeb.x || update.y !== ep.positionWeb.y)) {
            changed = true;
            return { ...ep, positionWeb: update };
          }
          return ep;
        }),
      };

      if (changed) {
        // Invalidate edge routing waypoints — they were computed for the
        // previous node positions and are no longer correct after a drag.
        const planWithClearedRoutes: Plan = {
          ...newPlan,
          transitions: newPlan.transitions.map((t) =>
            t.pointsWeb.length > 0 ? { ...t, pointsWeb: [] } : t,
          ),
        };
        updateDraft(tab.id, planWithClearedRoutes);
      }
    },
    [plan, tab.id, updateDraft],
  );

  // ─── Auto-relayout handler ─────────────────────────────────
  const handleAutoLayout = useCallback(() => {
    const relaidOut = autoLayoutPlan(plan);
    updateDraft(tab.id, relaidOut);
    // Fit the view to the new layout after React Flow re-renders
    requestAnimationFrame(() => reactFlowInstance.fitView({ padding: 0.2 }));
  }, [plan, tab.id, updateDraft, reactFlowInstance]);

  // ─── Delete key handler ─────────────────────────────────
  useEffect(() => {
    const handleKeyDown = (e: KeyboardEvent) => {
      if (e.key !== 'Delete' && e.key !== 'Backspace') return;
      // Don't intercept when typing in an input/textarea
      const tag = (e.target as HTMLElement)?.tagName;
      if (tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT') return;

      const editorState = useEditorStore.getState();
      const selectedStateId = editorState.selectedStateId;
      const selectedTransitionId = editorState.selectedTransitionId;
      const selectedEntryPointId = editorState.selectedEntryPointId;
      if (!selectedStateId && !selectedTransitionId && !selectedEntryPointId) return;

      e.preventDefault();
      const latestPlan = (editorState.tabs.find((t) => t.id === tab.id)?.draft ?? plan) as Plan;

      if (selectedTransitionId) {
        // Delete the selected transition
        const newPlan: Plan = {
          ...latestPlan,
          transitions: latestPlan.transitions.filter((t) => t.id !== selectedTransitionId),
          states: latestPlan.states.map((s) => ({
            ...s,
            inTransitions: s.inTransitions.filter((id) => id !== selectedTransitionId),
            outTransitions: s.outTransitions.filter((id) => id !== selectedTransitionId),
          })),
        };
        updateDraft(tab.id, newPlan);
        selectTransition(null);
      } else if (selectedStateId) {
        // Collect transitions connected to this state
        const connectedTransIds = new Set(
          latestPlan.transitions
            .filter((t) => t.inState === selectedStateId || t.outState === selectedStateId)
            .map((t) => t.id),
        );
        // Remove entrypoints targeting this state
        const newPlan: Plan = {
          ...latestPlan,
          states: latestPlan.states
            .filter((s) => s.id !== selectedStateId)
            .map((s) => ({
              ...s,
              inTransitions: s.inTransitions.filter((id) => !connectedTransIds.has(id)),
              outTransitions: s.outTransitions.filter((id) => !connectedTransIds.has(id)),
            })),
          transitions: latestPlan.transitions.filter((t) => !connectedTransIds.has(t.id)),
          entryPoints: latestPlan.entryPoints.filter((ep) => ep.state !== selectedStateId),
        };
        updateDraft(tab.id, newPlan);
        selectState(null);
      } else if (selectedEntryPointId) {
        // Delete the selected entry point
        const newPlan: Plan = {
          ...latestPlan,
          entryPoints: latestPlan.entryPoints.filter((ep) => ep.id !== selectedEntryPointId),
          // Clear the entryPoint reference on the state that was linked
          states: latestPlan.states.map((s) => {
            const ep = latestPlan.entryPoints.find((e) => e.id === selectedEntryPointId);
            if (ep && s.id === ep.state) {
              return { ...s, entryPoint: null };
            }
            return s;
          }),
        };
        updateDraft(tab.id, newPlan);
        selectEntryPoint(null);
      }
    };
    window.addEventListener('keydown', handleKeyDown);
    return () => window.removeEventListener('keydown', handleKeyDown);
  }, [tab.id, plan, updateDraft, selectState, selectTransition, selectEntryPoint]);

  // ─── Node / edge click ─────────────────────────────────
  const onNodeClick: NodeMouseHandler = useCallback(
    (_event, node) => {
      if (transitionMode) {
        const stateId = (node.data as Record<string, unknown>).stateId as string | undefined;
        if (!stateId) return;
        if (!transitionSource) {
          // Guard: don't allow picking a terminal state as source (P0-006)
          const latestPlan = (useEditorStore.getState().tabs.find((t) => t.id === tab.id)?.draft ?? plan) as Plan;
          const srcState = latestPlan.states.find((s) => s.id === stateId);
          if (isTerminalState(srcState)) {
            showConstraintToast(`Cannot create outgoing transition from terminal state "${srcState!.name}".`);
            setTransitionSource(null);
            setTransitionMode(false);
            return;
          }
          setTransitionSource(stateId);
          return;
        }
        // Second click: create transition — use latest plan from store
        const latestPlan = (useEditorStore.getState().tabs.find((t) => t.id === tab.id)?.draft ?? plan) as Plan;
        const blocked = canCreateTransition(latestPlan, transitionSource, stateId);
        if (blocked) {
          showConstraintToast(blocked);
          setTransitionSource(null);
          setTransitionMode(false);
          return;
        }
        const newTrans = createTransition(latestPlan.id, transitionSource, stateId);
        const newPlan: Plan = {
          ...latestPlan,
          transitions: [...latestPlan.transitions, newTrans],
          states: latestPlan.states.map((s) => {
            if (s.id === transitionSource) return { ...s, outTransitions: [...s.outTransitions, newTrans.id] };
            if (s.id === stateId) return { ...s, inTransitions: [...s.inTransitions, newTrans.id] };
            return s;
          }),
        };
        updateDraft(tab.id, newPlan);
        setTransitionSource(null);
        setTransitionMode(false);
        return;
      }
      if (node.type === 'alicaState') {
        const stateId = (node.data as Record<string, unknown>).stateId as string;
        selectState(stateId);
      } else if (node.type === 'entryPoint') {
        const epId = (node.data as Record<string, unknown>).entryPointId as string;
        selectEntryPoint(epId);
      }
    },
    [selectState, selectEntryPoint, transitionMode, transitionSource, plan, tab.id, updateDraft, setTransitionMode],
  );

  const onEdgeClick: EdgeMouseHandler = useCallback(
    (_event, edge) => {
      if (edge.type === 'alicaTransition') {
        const transId = (edge.data as Record<string, unknown>).transitionId as string;
        selectTransition(transId);
      }
    },
    [selectTransition],
  );

  // ─── Pane click (empty area) → deselect state/transition ──
  const onPaneClick = useCallback(() => {
    selectState(null);
    selectTransition(null);
    selectEntryPoint(null);
  }, [selectState, selectTransition, selectEntryPoint]);

  // ─── React Flow connect-start (track drag origin) ──────
  const onConnectStart: OnConnectStart = useCallback((_event, params) => {
    connectSourceNodeRef.current = params.nodeId ?? null;
  }, []);

  // ─── React Flow connect (transition via handles) ───────
  const onConnect = useCallback(
    (connection: Connection) => {
      // With ConnectionMode.Loose, ReactFlow may flip source/target when the
      // user starts dragging from a "target" type handle.  We recorded the
      // actual drag-origin node in onConnectStart, so use that as the true
      // source and derive the destination from the other end.
      const rawSource = connection.source?.replace(/^state-/, '') ?? '';
      const rawTarget = connection.target?.replace(/^state-/, '') ?? '';
      const dragOrigin = connectSourceNodeRef.current?.replace(/^state-/, '') ?? '';
      connectSourceNodeRef.current = null;

      let fromId: string;
      let toId: string;
      if (dragOrigin && (dragOrigin === rawSource || dragOrigin === rawTarget)) {
        fromId = dragOrigin;
        toId = dragOrigin === rawSource ? rawTarget : rawSource;
      } else {
        fromId = rawSource;
        toId = rawTarget;
      }
      if (!fromId || !toId) return;

      // Use latest plan from store to avoid stale closure when creating multiple transitions rapidly
      const latestPlan = (useEditorStore.getState().tabs.find((t) => t.id === tab.id)?.draft ?? plan) as Plan;

      // Enforce P0 constraints
      const blocked = canCreateTransition(latestPlan, fromId, toId);
      if (blocked) {
        showConstraintToast(blocked);
        return;
      }

      const newTrans = createTransition(latestPlan.id, fromId, toId);
      const newPlan: Plan = {
        ...latestPlan,
        transitions: [...latestPlan.transitions, newTrans],
        states: latestPlan.states.map((s) => {
          if (s.id === fromId) return { ...s, outTransitions: [...s.outTransitions, newTrans.id] };
          if (s.id === toId) return { ...s, inTransitions: [...s.inTransitions, newTrans.id] };
          return s;
        }),
      };
      updateDraft(tab.id, newPlan);
    },
    [plan, tab.id, updateDraft],
  );

  // ─── Palette drop ──────────────────────────────────────
  const onDragOver = useCallback((e: React.DragEvent) => {
    e.preventDefault();
    e.dataTransfer.dropEffect = 'copy';
  }, []);

  const onDrop = useCallback(
    async (e: React.DragEvent) => {
      e.preventDefault();
      const raw = e.dataTransfer.getData(MIME);
      if (!raw) return;

      const dragData: PaletteDragData = JSON.parse(raw);
      if (!reactFlowWrapper.current) return;
      const position = reactFlowInstance.screenToFlowPosition({
        x: e.clientX,
        y: e.clientY,
      });

      // ── State / SuccessState / FailureState / TerminalState ──
      if (['State', 'SuccessState', 'FailureState', 'TerminalState'].includes(dragData.kind)) {
        const newState = createState(dragData.kind as StateType, plan.id, position.x, position.y);
        const newPlan: Plan = { ...plan, states: [...plan.states, newState] };
        updateDraft(tab.id, newPlan);
        selectState(newState.id);
        return;
      }

      // ── EntryPoint ──
      if (dragData.kind === 'EntryPoint') {
        // Find nearest non-terminal state to the drop point (entry must connect to a state)
        const latestPlan = (useEditorStore.getState().tabs.find((t) => t.id === tab.id)?.draft ?? plan) as Plan;
        const nonTerminalStates = latestPlan.states.filter((s) => !isTerminalState(s));
        if (nonTerminalStates.length === 0) {
          showConstraintToast('No non-terminal states available. Add a normal state first.');
          return;
        }
        // Find the state already used by existing entrypoints to avoid duplicates (P0-007)
        const usedStateIds = new Set(latestPlan.entryPoints.map((ep) => ep.state));
        let targetState = nonTerminalStates.find((s) => !usedStateIds.has(s.id));
        if (!targetState) {
          showConstraintToast('All non-terminal states already have an entrypoint. Each entrypoint must target a unique state.');
          return;
        }
        // Pick nearest non-terminal, non-used state
        let minDist = Infinity;
        for (const s of nonTerminalStates) {
          if (usedStateIds.has(s.id)) continue;
          const dx = s.positionWeb.x - position.x;
          const dy = s.positionWeb.y - position.y;
          const d = dx * dx + dy * dy;
          if (d < minDist) { minDist = d; targetState = s; }
        }
        const ep = createEntryPoint(latestPlan.id, targetState!.id, position.x, position.y);
        const newPlan: Plan = { ...latestPlan, entryPoints: [...latestPlan.entryPoints, ep] };
        updateDraft(tab.id, newPlan);
        return;
      }

      // ── Plan / Behaviour drop onto canvas → find state under cursor ──
      if (dragData.kind === 'plan' || dragData.kind === 'behaviour') {
        const filename = dragData.filename;
        if (!filename) return;

        // Find the state node under the drop point by checking rendered React Flow nodes
        let targetStateId: string | null = null;
        const rfNodes = reactFlowInstance.getNodes();
        for (const n of rfNodes) {
          if (n.type !== 'alicaState') continue;
          const nw = n.measured?.width ?? n.width ?? 140;
          const nh = n.measured?.height ?? n.height ?? 60;
          if (
            position.x >= n.position.x &&
            position.x <= n.position.x + nw &&
            position.y >= n.position.y &&
            position.y <= n.position.y + nh
          ) {
            targetStateId = (n.data as Record<string, unknown>).stateId as string;
            break;
          }
        }

        // Fallback: find nearest state within a generous radius
        if (!targetStateId) {
          let minDist = Infinity;
          for (const s of plan.states) {
            const dx = s.positionWeb.x + 70 - position.x; // approx center
            const dy = s.positionWeb.y + 30 - position.y;
            const dist = Math.sqrt(dx * dx + dy * dy);
            if (dist < minDist && dist < 120) {
              minDist = dist;
              targetStateId = s.id;
            }
          }
        }

        if (!targetStateId) return; // no state found — ignore drop

        // P0-005: Block drops onto terminal states
        const targetState = plan.states.find((s) => s.id === targetStateId);
        const dropBlocked = canDropOntoState(targetState);
        if (dropBlocked) {
          showConstraintToast(dropBlocked);
          return;
        }

        // Load child blackboard for mapping
        let childBB: BlackboardEntry[] = [];
        let childName = filename;
        try {
          if (dragData.kind === 'plan') {
            const childPlan = await getPlan(filename);
            childBB = childPlan.blackboard ?? [];
            childName = childPlan.name;
          } else {
            const childBeh = await getBehaviour(filename);
            childBB = childBeh.blackboard ?? [];
            childName = childBeh.name;
          }
        } catch {
          // proceed without mapping
        }

        // Build wrapper
        const wrapperId = generateAlicaId();
        const wrapper: ConfAbstractPlanWrapper = {
          abstractPlan: `${filename}#${wrapperId}`,
          comment: '',
          configuration: null,
          id: wrapperId,
          keyMapping: { input: [], output: [] },
          name: dragData.label ?? filename,
        };

        // Always show mapping modal
        const currentPlanState = useEditorStore.getState().tabs.find((t) => t.id === tab.id)?.draft as Plan | undefined;
        const latestPlan = currentPlanState ?? plan;

        setMappingReq({
          type: 'wrapper',
          stateId: targetStateId,
          wrapper,
          parentBlackboard: latestPlan.blackboard ?? [],
          childBlackboard: childBB,
          childName,
        });
        return;
      }

      // ── Condition drop → assign to nearest transition & show BB mapping popup ──
      if (dragData.kind === 'condition') {
        const condId = dragData.conditionId;
        if (!condId) return;

        // Find nearest transition by midpoint of source/target states
        let bestTransIdx = -1;
        let bestDist = Infinity;
        for (let i = 0; i < plan.transitions.length; i++) {
          const t = plan.transitions[i];
          const srcState = plan.states.find((s) => s.id === t.inState);
          const dstState = plan.states.find((s) => s.id === t.outState);
          if (!srcState || !dstState) continue;
          const mx = (srcState.positionWeb.x + dstState.positionWeb.x) / 2;
          const my = (srcState.positionWeb.y + dstState.positionWeb.y) / 2;
          const d = Math.sqrt((mx - position.x) ** 2 + (my - position.y) ** 2);
          if (d < bestDist) {
            bestDist = d;
            bestTransIdx = i;
          }
        }

        // Also check if there's a selected transition — prefer it
        const selectedTransId = useEditorStore.getState().selectedTransitionId;
        if (selectedTransId) {
          const idx = plan.transitions.findIndex((t) => t.id === selectedTransId);
          if (idx >= 0) bestTransIdx = idx;
        }

        if (bestTransIdx < 0) return;
        const targetTrans = plan.transitions[bestTransIdx];

        // Build cross-file ref
        const condRef = buildCrossFileRef('conditions.cnd', condId);

        // Get condition blackboard entries for the mapping popup
        let condBB: BlackboardEntry[] = [];
        try {
          const entries = await listConditionEntries();
          const condEntry = entries.find((c) => String(c.id) === String(condId));
          condBB = condEntry?.blackboard ?? [];
        } catch {
          // proceed without mapping
        }

        if (condBB.length > 0) {
          // Show mapping popup for condition BB → plan BB
          const currentPlanState = useEditorStore.getState().tabs.find((t) => t.id === tab.id)?.draft as Plan | undefined;
          const latestPlanForCond = currentPlanState ?? plan;
          setMappingReq({
            type: 'condition',
            transitionId: targetTrans.id,
            conditionRef: condRef,
            parentBlackboard: latestPlanForCond.blackboard ?? [],
            childBlackboard: condBB,
            childName: dragData.label ?? 'Condition',
          });
        } else {
          // No BB to map — just assign condition directly
          const currentPlanState = useEditorStore.getState().tabs.find((t) => t.id === tab.id)?.draft as Plan | undefined;
          const latestPlanForCond = currentPlanState ?? plan;
          const newPlan: Plan = {
            ...latestPlanForCond,
            transitions: latestPlanForCond.transitions.map((t) =>
              t.id === targetTrans.id ? { ...t, condition: condRef } : t,
            ),
          };
          updateDraft(tab.id, newPlan);
          selectTransition(targetTrans.id);
        }
        return;
      }
    },
    [plan, tab.id, updateDraft, selectState, reactFlowInstance],
  );

  // ─── Mapping confirmed ─────────────────────────────────
  const handleMappingConfirm = useCallback(
    (mapping: KeyMapping) => {
      if (!mappingReq) return;
      const latestPlan = (useEditorStore.getState().tabs.find((t) => t.id === tab.id)?.draft ?? plan) as Plan;

      if (mappingReq.type === 'wrapper') {
        const wrapper = { ...mappingReq.wrapper, keyMapping: mapping };
        // Check if wrapper already exists in state (edit case) or is new (add case)
        const state = latestPlan.states.find((s) => s.id === mappingReq.stateId);
        const existingIdx = state?.confAbstractPlanWrappers.findIndex((w) => w.id === wrapper.id) ?? -1;
        const newPlan: Plan = {
          ...latestPlan,
          states: latestPlan.states.map((s) => {
            if (s.id !== mappingReq.stateId) return s;
            if (existingIdx >= 0) {
              // Update existing wrapper
              return {
                ...s,
                confAbstractPlanWrappers: s.confAbstractPlanWrappers.map((w) =>
                  w.id === wrapper.id ? wrapper : w,
                ),
              };
            }
            // Add new wrapper
            return { ...s, confAbstractPlanWrappers: [...s.confAbstractPlanWrappers, wrapper] };
          }),
        };
        updateDraft(tab.id, newPlan);
      } else if (mappingReq.type === 'condition') {
        // Assign condition to transition and set keyMapping
        const newPlan: Plan = {
          ...latestPlan,
          transitions: latestPlan.transitions.map((t) =>
            t.id === mappingReq.transitionId
              ? { ...t, condition: mappingReq.conditionRef, keyMapping: mapping }
              : t,
          ),
        };
        updateDraft(tab.id, newPlan);
        selectTransition(mappingReq.transitionId);
      }
      setMappingReq(null);
    },
    [mappingReq, plan, tab.id, updateDraft, selectTransition],
  );

  const handleMappingCancel = useCallback(() => {
    setMappingReq(null);
  }, []);

  return (
    <div className="w-full h-full" ref={reactFlowWrapper}>
      {/* Transition mode indicator */}
      {transitionMode && (
        <div className="absolute top-2 left-1/2 -translate-x-1/2 z-10 bg-accent/20 text-accent text-xs px-3 py-1 rounded-full">
          {transitionSource ? 'Click target state…' : 'Click source state…'}
        </div>
      )}

      {/* SVG marker definitions */}
      <svg style={{ position: 'absolute', width: 0, height: 0 }}>
        <defs>
          <marker id="arrow" viewBox="0 0 10 10" refX="10" refY="5" markerWidth="8" markerHeight="8" orient="auto-start-reverse">
            <path d="M 0 0 L 10 5 L 0 10 z" fill="var(--color-text-muted)" />
          </marker>
        </defs>
      </svg>

      <ReactFlow
        nodes={nodes}
        edges={edges}
        onNodesChange={onNodesChange}
        onEdgesChange={onEdgesChange}
        onNodeClick={onNodeClick}
        onEdgeClick={onEdgeClick}
        onNodeDragStop={onNodeDragStop}
        onConnect={onConnect}
        onConnectStart={onConnectStart}
        onPaneClick={onPaneClick}
        onDragOver={onDragOver}
        onDrop={onDrop}
        nodeTypes={nodeTypes}
        edgeTypes={edgeTypes}
        connectionMode={ConnectionMode.Loose}
        minZoom={0.1}
        maxZoom={2}
        defaultEdgeOptions={{ type: 'alicaTransition' }}
        deleteKeyCode={null}
        proOptions={{ hideAttribution: true }}
      >
        <Background variant={BackgroundVariant.Dots} gap={20} size={1} color="var(--color-border)" />
        <Controls className="!bg-surface !border-border !shadow-md">
          <ControlButton onClick={handleAutoLayout} title="Auto-arrange layout">
            <Waypoints className="w-3.5 h-3.5" />
          </ControlButton>
        </Controls>
        <MiniMap
          className="!bg-surface !border-border"
          nodeColor={(node) => {
            if (node.type === 'entryPoint') return 'var(--color-entrypoint)';
            const data = node.data as Record<string, unknown>;
            if (data.isActive) return 'var(--color-active-state)';
            return 'var(--color-text-muted)';
          }}
        />
      </ReactFlow>

      {/* Blackboard mapping modal */}
      {mappingReq && (
        <BlackboardMappingModal
          parentBlackboard={mappingReq.parentBlackboard}
          childBlackboard={mappingReq.childBlackboard}
          childName={mappingReq.childName}
          initialMapping={
            mappingReq.type === 'wrapper' ? mappingReq.wrapper.keyMapping : undefined
          }
          onConfirm={handleMappingConfirm}
          onCancel={handleMappingCancel}
        />
      )}
    </div>
  );
}

// ---------------------------------------------------------------------------
// Outer wrapper — provides ReactFlowProvider and handles "no plan" state
// ---------------------------------------------------------------------------
export function PlanGraphCanvas({
  transitionMode,
  setTransitionMode,
}: {
  transitionMode: boolean;
  setTransitionMode: (v: boolean) => void;
}) {
  const activeTab = useEditorStore((s) => s.getActiveTab());

  if (!activeTab || activeTab.kind !== 'plan') {
    if (activeTab?.kind === 'behaviour') {
      return (
        <div className="flex items-center justify-center h-full text-text-muted">
          <div className="text-center">
            <div className="text-4xl mb-4">⚙</div>
            <div className="text-lg font-medium">{activeTab.label}</div>
            <div className="text-sm mt-1">Behaviour editing — use Inspector panel</div>
          </div>
        </div>
      );
    }
    return (
      <div className="flex items-center justify-center h-full text-text-muted">
        <div className="text-center">
          <div className="text-4xl mb-4">📋</div>
          <div className="text-lg font-medium">No plan loaded</div>
          <div className="text-sm mt-1">Select a plan from the file browser or palette</div>
        </div>
      </div>
    );
  }

  return (
    <ReactFlowProvider>
      <PlanGraphCanvasInner tab={activeTab} transitionMode={transitionMode} setTransitionMode={setTransitionMode} />
    </ReactFlowProvider>
  );
}
