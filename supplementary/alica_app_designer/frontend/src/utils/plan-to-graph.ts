/**
 * Converts an ALICA Plan model to React Flow nodes and edges.
 *
 * v2 — enriched state node data carries structured child references
 * (filename, modelType, wrapperId) for click‑to‑navigate and wrapper editing.
 */
import type { Node, Edge } from '@xyflow/react';
import type { Plan, State, ConditionRepository, ConfAbstractPlanWrapper, KeyMapping } from '@/models';
import { parseCrossFileRef } from '@/models';

// ---------------------------------------------------------------------------
// Node / edge data types
// ---------------------------------------------------------------------------

export interface ChildRef {
  wrapperId: string;
  filename: string;
  modelType: 'plan' | 'behaviour' | 'unknown';
  displayName: string;
  keyMapping: KeyMapping;
}

export interface StateNodeData {
  label: string;
  stateType: string;
  /** Structured child references for click navigation */
  children: ChildRef[];
  /** Legacy flat list kept for quick display */
  childPlans: string[];
  isEntryState: boolean;
  hasBreakpoint: boolean;
  isActive: boolean;
  stateId: string;
  [key: string]: unknown;
}

export interface EntryPointNodeData {
  label: string;
  taskName: string;
  entryPointId: string;
  [key: string]: unknown;
}

export interface TransitionEdgeData {
  conditionName: string;
  conditionRef: string;
  transitionId: string;
  hasBreakpoint: boolean;
  isActive: boolean;
  /** Index among sibling edges sharing the same source→target or target→source pair (for label offset). */
  siblingIndex: number;
  /** Total number of edges sharing the same undirected state pair. */
  siblingCount: number;
  /** Intermediate routing waypoints (from auto-layout).  When non-empty the
   *  TransitionEdge renders a smooth spline through these points instead of a
   *  simple bezier curve, keeping edges from clipping through nodes. */
  pointsWeb: Array<{ x: number; y: number }>;
  [key: string]: unknown;
}

/**
 * Resolve a condition cross-file reference to a condition name.
 */
function resolveConditionName(
  condRef: string,
  conditionRepo: ConditionRepository | null,
): string {
  if (!condRef || !conditionRepo) return '';
  try {
    const parsed = parseCrossFileRef(condRef);
    const cond = conditionRepo.conditions.find((c) => String(c.id) === String(parsed.id));
    return cond?.name ?? '?';
  } catch {
    return '?';
  }
}

function wrapperToChildRef(w: ConfAbstractPlanWrapper): ChildRef {
  const ref = w.abstractPlan;
  const hashIdx = ref.lastIndexOf('#');
  const filename = hashIdx >= 0 ? ref.substring(0, hashIdx) : ref;
  const dotIdx = filename.lastIndexOf('.');
  const ext = dotIdx >= 0 ? filename.substring(dotIdx) : '';
  const displayName = dotIdx >= 0 ? filename.substring(0, dotIdx) : filename;
  let modelType: ChildRef['modelType'] = 'unknown';
  if (ext === '.pml') modelType = 'plan';
  else if (ext === '.beh') modelType = 'behaviour';
  return { wrapperId: w.id, filename, modelType, displayName, keyMapping: w.keyMapping };
}

/**
 * Extract child plan/behaviour display names from a state's wrappers.
 */
function getChildPlanNames(state: State): string[] {
  return state.confAbstractPlanWrappers.map((w) => {
    const ref = w.abstractPlan;
    const hashIdx = ref.lastIndexOf('#');
    const filename = hashIdx >= 0 ? ref.substring(0, hashIdx) : ref;
    // Strip extension for display
    const dotIdx = filename.lastIndexOf('.');
    return dotIdx >= 0 ? filename.substring(0, dotIdx) : filename;
  });
}

/**
 * Pick the best source/target handle pair based on relative positions of two states.
 * Returns handle IDs matching the Handle id= props on StateNode.
 */
function pickHandlePair(
  srcPos: { x: number; y: number },
  dstPos: { x: number; y: number },
): { sourceHandle: string; targetHandle: string } {
  const dx = dstPos.x - srcPos.x;
  const dy = dstPos.y - srcPos.y;

  if (Math.abs(dx) >= Math.abs(dy)) {
    // Primarily horizontal
    if (dx >= 0) return { sourceHandle: 'source-right', targetHandle: 'target-left' };
    return { sourceHandle: 'source-left', targetHandle: 'target-right' };
  } else {
    // Primarily vertical
    if (dy >= 0) return { sourceHandle: 'source-bottom', targetHandle: 'target-top' };
    return { sourceHandle: 'source-top', targetHandle: 'target-bottom' };
  }
}

/**
 * Return a perpendicular handle pair to avoid visual overlap with the primary.
 * Horizontal primary → vertical alternate, and vice versa.
 */
function perpendicularHandles(
  primary: { sourceHandle: string; targetHandle: string },
): { sourceHandle: string; targetHandle: string } {
  const isHorizontal = primary.sourceHandle.includes('right') || primary.sourceHandle.includes('left');
  if (isHorizontal) {
    return { sourceHandle: 'source-bottom', targetHandle: 'target-top' };
  }
  return { sourceHandle: 'source-right', targetHandle: 'target-left' };
}

export function planToReactFlow(
  plan: Plan,
  conditionRepo: ConditionRepository | null,
  activeStateIds: Set<string> = new Set(),
  breakpointStateIds: Set<string> = new Set(),
  breakpointTransitionIds: Set<string> = new Set(),
): { nodes: Node[]; edges: Edge[] } {
  const nodes: Node[] = [];
  const edges: Edge[] = [];

  // Find entry-point initial state IDs
  const entryStateIds = new Set(plan.entryPoints.map((ep) => ep.state));

  // Entry point nodes
  for (const ep of plan.entryPoints) {
    const taskRef = ep.task;
    let taskName = 'DefaultTask';
    try {
      const parsed = parseCrossFileRef(taskRef);
      taskName = `Task#${parsed.id.slice(-6)}`;
    } catch {
      // keep default
    }

    nodes.push({
      id: `ep-${ep.id}`,
      type: 'entryPoint',
      position: ep.positionWeb,
      data: {
        label: ep.name || 'Entry',
        taskName,
        entryPointId: ep.id,
      } satisfies EntryPointNodeData,
    });

    // Edge from entry point to initial state
    edges.push({
      id: `ep-edge-${ep.id}`,
      source: `ep-${ep.id}`,
      target: `state-${ep.state}`,
      type: 'default',
      animated: false,
      style: { stroke: 'var(--color-entrypoint)', strokeWidth: 2, strokeDasharray: '6 3' },
    });
  }

  // State nodes
  for (const state of plan.states) {
    const childPlans = getChildPlanNames(state);
    const children = state.confAbstractPlanWrappers.map(wrapperToChildRef);

    nodes.push({
      id: `state-${state.id}`,
      type: 'alicaState',
      position: state.positionWeb,
      data: {
        label: state.name,
        stateType: state.type,
        childPlans,
        children,
        isEntryState: entryStateIds.has(state.id),
        hasBreakpoint: breakpointStateIds.has(state.id),
        isActive: activeStateIds.has(state.id),
        stateId: state.id,
      } satisfies StateNodeData,
    });
  }

  // Transition edges
  // Track state pairs so reverse transitions get different handle pairs to avoid visual overlap
  const pairHandleSet = new Set<string>(); // "stateA|stateB" or "stateB|stateA"

  // Pre-compute sibling counts for transitions sharing the same undirected state pair
  const pairCountMap = new Map<string, number>();
  const pairIndexMap = new Map<string, number>();
  for (const trans of plan.transitions) {
    const undirectedKey = [trans.inState, trans.outState].sort().join('|');
    pairCountMap.set(undirectedKey, (pairCountMap.get(undirectedKey) ?? 0) + 1);
  }

  for (const trans of plan.transitions) {
    const conditionName = resolveConditionName(trans.condition, conditionRepo);
    const srcState = plan.states.find((s) => s.id === trans.inState);
    const dstState = plan.states.find((s) => s.id === trans.outState);

    // Determine handle pair: check if reverse pair already exists
    const pairKey = `${trans.inState}|${trans.outState}`;
    const reverseKey = `${trans.outState}|${trans.inState}`;
    const isReverse = pairHandleSet.has(reverseKey);
    pairHandleSet.add(pairKey);

    let handles: { sourceHandle: string; targetHandle: string };
    if (!srcState || !dstState) {
      handles = { sourceHandle: 'source-right', targetHandle: 'target-left' };
    } else if (isReverse) {
      // Route reverse transition through perpendicular handles
      const primary = pickHandlePair(srcState.positionWeb, dstState.positionWeb);
      handles = perpendicularHandles(primary);
    } else {
      handles = pickHandlePair(srcState.positionWeb, dstState.positionWeb);
    }

    // Compute sibling index for this edge within its undirected pair
    const undirectedKey = [trans.inState, trans.outState].sort().join('|');
    const siblingIndex = pairIndexMap.get(undirectedKey) ?? 0;
    const siblingCount = pairCountMap.get(undirectedKey) ?? 1;
    pairIndexMap.set(undirectedKey, siblingIndex + 1);

    edges.push({
      id: `trans-${trans.id}`,
      source: `state-${trans.inState}`,
      sourceHandle: handles.sourceHandle,
      target: `state-${trans.outState}`,
      targetHandle: handles.targetHandle,
      type: 'alicaTransition',
      data: {
        conditionName,
        conditionRef: trans.condition,
        transitionId: trans.id,
        hasBreakpoint: breakpointTransitionIds.has(trans.id),
        isActive: false,
        siblingIndex,
        siblingCount,
        pointsWeb: trans.pointsWeb ?? [],
      } satisfies TransitionEdgeData,
      animated: false,
    });
  }

  return { nodes, edges };
}
