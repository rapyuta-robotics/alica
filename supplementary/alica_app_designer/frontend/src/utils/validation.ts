/**
 * P0 Graph / FSM Validation Rules for ALICA Plans and Behaviours.
 *
 * Each rule function returns an array of ValidationWarning objects.
 * All rules are pure — they depend only on the model data passed in.
 */
import type {
  Plan,
  Behaviour,
  State,
  Transition,
  EntryPoint,
  ConfAbstractPlanWrapper,
  BlackboardEntry,
} from '@/models';

// ---------------------------------------------------------------------------
// Public types
// ---------------------------------------------------------------------------

export type WarningSeverity = 'error' | 'warning';

export interface ValidationWarning {
  /** Unique rule identifier, e.g. "P0-001" */
  ruleId: string;
  /** Human-readable rule title */
  ruleTitle: string;
  severity: WarningSeverity;
  /** File that owns this warning */
  filename: string;
  /** Human-readable message with specifics */
  message: string;
  /** Optional element ID to highlight / select when clicked */
  elementId?: string;
  /** Optional element kind for navigation */
  elementKind?: 'state' | 'transition' | 'entryPoint';
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

/** Build a directed adjacency list (outgoing edges only) from transitions. */
function buildDirectedAdj(states: State[], transitions: Transition[]): Map<string, Set<string>> {
  const adj = new Map<string, Set<string>>();
  for (const s of states) {
    adj.set(s.id, new Set());
  }
  for (const t of transitions) {
    adj.get(t.inState)?.add(t.outState);
  }
  return adj;
}

/**
 * BFS from multiple start nodes simultaneously, returning all reachable node IDs.
 */
function bfsMulti(adj: Map<string, Set<string>>, starts: string[]): Set<string> {
  const visited = new Set<string>();
  const queue: string[] = [];
  for (const s of starts) {
    if (adj.has(s) && !visited.has(s)) {
      visited.add(s);
      queue.push(s);
    }
  }
  while (queue.length > 0) {
    const curr = queue.shift()!;
    for (const nbr of adj.get(curr) ?? []) {
      if (!visited.has(nbr)) {
        visited.add(nbr);
        queue.push(nbr);
      }
    }
  }
  return visited;
}

function isTerminal(s: State): boolean {
  return s.type === 'TerminalState' || s.type === 'SuccessState' || s.type === 'FailureState';
}

// ---------------------------------------------------------------------------
// Rule: P0-001 — All states must be reachable from an entrypoint
// ---------------------------------------------------------------------------
/**
 * Every state in the plan must be reachable via directed transitions from at
 * least one entrypoint's initial state.  We run a single multi-source BFS
 * from every entrypoint's initial state following outgoing transitions. Any
 * state not visited is unreachable and should be removed.
 */
function ruleReachableFromEntrypoints(plan: Plan, filename: string): ValidationWarning[] {
  if (plan.states.length === 0) return [];

  // Collect entrypoint initial-state IDs (skip entrypoints without a valid state ref)
  const initialStateIds = plan.entryPoints
    .map((ep) => ep.state)
    .filter((sid): sid is string => !!sid);

  // If no entrypoints have an initial state, P0-007 already covers that — skip here.
  if (initialStateIds.length === 0) return [];

  const adj = buildDirectedAdj(plan.states, plan.transitions);
  const reachable = bfsMulti(adj, initialStateIds);

  if (reachable.size === plan.states.length) return [];

  const unreached = plan.states.filter((s) => !reachable.has(s.id));
  return unreached.map((s) => ({
    ruleId: 'P0-001',
    ruleTitle: 'State unreachable from entrypoint',
    severity: 'error' as WarningSeverity,
    filename,
    message: `State "${s.name}" is not reachable from any entrypoint's initial state and should be removed.`,
    elementId: s.id,
    elementKind: 'state' as const,
  }));
}

// ---------------------------------------------------------------------------
// Rule: P0-002 — No self-loop transitions
// ---------------------------------------------------------------------------
function ruleSelfLoops(plan: Plan, filename: string): ValidationWarning[] {
  return plan.transitions
    .filter((t) => t.inState === t.outState)
    .map((t) => {
      const state = plan.states.find((s) => s.id === t.inState);
      return {
        ruleId: 'P0-002',
        ruleTitle: 'No self-loop transitions',
        severity: 'error' as WarningSeverity,
        filename,
        message: `Transition on state "${state?.name ?? t.inState}" is a self-loop (source = target).`,
        elementId: t.id,
        elementKind: 'transition' as const,
      };
    });
}

// ---------------------------------------------------------------------------
// Rule: P0-003 — Max one transition per direction between a state pair
// ---------------------------------------------------------------------------
function ruleDuplicateTransitions(plan: Plan, filename: string): ValidationWarning[] {
  const seen = new Map<string, Transition>();
  const warnings: ValidationWarning[] = [];
  for (const t of plan.transitions) {
    const key = `${t.inState}->${t.outState}`;
    if (seen.has(key)) {
      const fromState = plan.states.find((s) => s.id === t.inState);
      const toState = plan.states.find((s) => s.id === t.outState);
      warnings.push({
        ruleId: 'P0-003',
        ruleTitle: 'Duplicate transition between state pair',
        severity: 'error',
        filename,
        message: `Multiple transitions from "${fromState?.name ?? t.inState}" → "${toState?.name ?? t.outState}". Remove one.`,
        elementId: t.id,
        elementKind: 'transition',
      });
    } else {
      seen.set(key, t);
    }
  }
  return warnings;
}

// ---------------------------------------------------------------------------
// Rule: P0-004 — Every transition must have a precondition (condition ref)
// ---------------------------------------------------------------------------
function ruleTransitionPrecondition(plan: Plan, filename: string): ValidationWarning[] {
  return plan.transitions
    .filter((t) => !t.condition || t.condition.trim() === '')
    .map((t) => {
      const fromState = plan.states.find((s) => s.id === t.inState);
      const toState = plan.states.find((s) => s.id === t.outState);
      return {
        ruleId: 'P0-004',
        ruleTitle: 'Transition must have a precondition',
        severity: 'error' as WarningSeverity,
        filename,
        message: `Transition "${fromState?.name ?? t.inState}" → "${toState?.name ?? t.outState}" has no condition assigned.`,
        elementId: t.id,
        elementKind: 'transition' as const,
      };
    });
}

// ---------------------------------------------------------------------------
// Rule: P0-005 — Terminal states must be empty (no child wrappers)
// ---------------------------------------------------------------------------
function ruleTerminalStatesEmpty(plan: Plan, filename: string): ValidationWarning[] {
  return plan.states
    .filter((s) => isTerminal(s) && s.confAbstractPlanWrappers.length > 0)
    .map((s) => ({
      ruleId: 'P0-005',
      ruleTitle: 'Terminal states must be empty',
      severity: 'error' as WarningSeverity,
      filename,
      message: `Terminal state "${s.name}" has ${s.confAbstractPlanWrappers.length} child plan(s)/behaviour(s). Terminal states must be empty.`,
      elementId: s.id,
      elementKind: 'state' as const,
    }));
}

// ---------------------------------------------------------------------------
// Rule: P0-006 — Terminal states must have no outgoing transitions
// ---------------------------------------------------------------------------
function ruleTerminalNoOutgoing(plan: Plan, filename: string): ValidationWarning[] {
  return plan.states
    .filter((s) => isTerminal(s) && s.outTransitions.length > 0)
    .map((s) => ({
      ruleId: 'P0-006',
      ruleTitle: 'Terminal states must have no outgoing transitions',
      severity: 'error' as WarningSeverity,
      filename,
      message: `Terminal state "${s.name}" has ${s.outTransitions.length} outgoing transition(s). Remove them.`,
      elementId: s.id,
      elementKind: 'state' as const,
    }));
}

// ---------------------------------------------------------------------------
// Rule: P0-007 — Exactly one initial state per entrypoint, no two
//                entrypoints may share the same initial state
// ---------------------------------------------------------------------------
function ruleEntryPoints(plan: Plan, filename: string): ValidationWarning[] {
  const warnings: ValidationWarning[] = [];

  // Must have at least one entry point
  if (plan.entryPoints.length === 0 && plan.states.length > 0) {
    warnings.push({
      ruleId: 'P0-007',
      ruleTitle: 'Plan must have at least one entrypoint',
      severity: 'error',
      filename,
      message: 'Plan has no entrypoints. Every plan needs at least one entrypoint identifying an initial state.',
    });
    return warnings;
  }

  // Each entry point must reference a valid, non-terminal state
  for (const ep of plan.entryPoints) {
    const target = plan.states.find((s) => s.id === ep.state);
    if (!target) {
      warnings.push({
        ruleId: 'P0-007',
        ruleTitle: 'Entrypoint references invalid state',
        severity: 'error',
        filename,
        message: `Entrypoint "${ep.name}" references state ID "${ep.state}" which does not exist in this plan.`,
        elementId: ep.id,
        elementKind: 'entryPoint',
      });
    } else if (isTerminal(target)) {
      warnings.push({
        ruleId: 'P0-007',
        ruleTitle: 'Entrypoint must connect to a non-terminal state',
        severity: 'error',
        filename,
        message: `Entrypoint "${ep.name}" is connected to terminal state "${target.name}". Entry states must be normal (non-terminal) states.`,
        elementId: ep.id,
        elementKind: 'entryPoint',
      });
    }
  }

  // No two entry points may share the same initial state
  const stateToEps = new Map<string, EntryPoint[]>();
  for (const ep of plan.entryPoints) {
    const list = stateToEps.get(ep.state) ?? [];
    list.push(ep);
    stateToEps.set(ep.state, list);
  }
  for (const [stateId, eps] of stateToEps) {
    if (eps.length > 1) {
      const stateName = plan.states.find((s) => s.id === stateId)?.name ?? stateId;
      for (const ep of eps) {
        warnings.push({
          ruleId: 'P0-007',
          ruleTitle: 'Duplicate entrypoints to same initial state',
          severity: 'error',
          filename,
          message: `Entrypoint "${ep.name}" shares initial state "${stateName}" with ${eps.length - 1} other entrypoint(s). Each entrypoint must target a unique initial state.`,
          elementId: ep.id,
          elementKind: 'entryPoint',
        });
      }
    }
  }

  return warnings;
}

// ---------------------------------------------------------------------------
// Rule: P0-008 — Every input blackboard entry of a child must be mapped to a
//                parent blackboard entry or to a constant, unless it has a
//                non-null default value.
// ---------------------------------------------------------------------------

/**
 * Checks a single wrapper's input mapping against the child blackboard.
 * @param childBB The blackboard of the child plan/behaviour.
 */
function checkInputMapping(
  wrapper: ConfAbstractPlanWrapper,
  childBB: BlackboardEntry[],
  stateName: string,
  filename: string,
): ValidationWarning[] {
  const warnings: ValidationWarning[] = [];
  const inputEntries = childBB.filter((e) => e.access === 'input');

  for (const entry of inputEntries) {
    // Check if child has a non-null default value — that makes mapping optional
    if (entry.defaultValue !== null && entry.defaultValue !== undefined && entry.defaultValue !== '') {
      continue;
    }

    const mapping = wrapper.keyMapping.input.find((m) => m.childKey === entry.key);
    if (!mapping) {
      warnings.push({
        ruleId: 'P0-008',
        ruleTitle: 'Unmapped input blackboard entry',
        severity: 'error',
        filename,
        message: `State "${stateName}": child "${wrapper.name}" input key "${entry.key}" is not mapped to a parent key or constant and has no default value.`,
        elementKind: 'state',
      });
      continue;
    }

    // Mapping exists but must have either parentKey or value
    if (
      (mapping.parentKey === null || mapping.parentKey === '') &&
      (mapping.value === null || mapping.value === undefined || mapping.value === '')
    ) {
      warnings.push({
        ruleId: 'P0-008',
        ruleTitle: 'Unmapped input blackboard entry',
        severity: 'error',
        filename,
        message: `State "${stateName}": child "${wrapper.name}" input key "${entry.key}" has a mapping entry but neither parentKey nor constant value is set.`,
        elementKind: 'state',
      });
    }
  }
  return warnings;
}

// ---------------------------------------------------------------------------
// Public: validate a single Plan
// ---------------------------------------------------------------------------

/**
 * Validate a Plan against all P0 structural rules.
 *
 * @param childBlackboards — map from child filename (e.g. "Foo.beh") to its blackboard entries.
 *   Used for P0-008. If not available, P0-008 is skipped for that wrapper.
 */
export function validatePlan(
  plan: Plan,
  filename: string,
  childBlackboards?: Map<string, BlackboardEntry[]>,
): ValidationWarning[] {
  const warnings: ValidationWarning[] = [
    ...ruleReachableFromEntrypoints(plan, filename),
    ...ruleSelfLoops(plan, filename),
    ...ruleDuplicateTransitions(plan, filename),
    ...ruleTransitionPrecondition(plan, filename),
    ...ruleTerminalStatesEmpty(plan, filename),
    ...ruleTerminalNoOutgoing(plan, filename),
    ...ruleEntryPoints(plan, filename),
  ];

  // P0-008: input blackboard mapping
  if (childBlackboards) {
    for (const state of plan.states) {
      for (const wrapper of state.confAbstractPlanWrappers) {
        const ref = wrapper.abstractPlan;
        const hashIdx = ref.lastIndexOf('#');
        const childFilename = hashIdx >= 0 ? ref.substring(0, hashIdx) : ref;
        const childBB = childBlackboards.get(childFilename);
        if (childBB) {
          warnings.push(...checkInputMapping(wrapper, childBB, state.name, filename));
        }
      }
    }
  }

  return warnings;
}

// ---------------------------------------------------------------------------
// Public: validate a single Behaviour (limited rules apply)
// ---------------------------------------------------------------------------

/**
 * Behaviours don't have FSM graphs, but we can check blackboard-level rules.
 * Currently no graph rules apply — returns empty. Reserved for future use.
 */
export function validateBehaviour(
  _behaviour: Behaviour,
  _filename: string,
): ValidationWarning[] {
  // Behaviours have no FSM graph. No P0 graph rules apply.
  return [];
}

// ---------------------------------------------------------------------------
// Public: validate all open documents
// ---------------------------------------------------------------------------

export interface ProjectValidationInput {
  plans: { filename: string; plan: Plan }[];
  behaviours: { filename: string; behaviour: Behaviour }[];
}

/**
 * Run all P0 validations across the full project.
 * Builds the child blackboard map from all loaded plans/behaviours.
 */
export function validateProject(input: ProjectValidationInput): ValidationWarning[] {
  // Build child blackboard lookup
  const childBBMap = new Map<string, BlackboardEntry[]>();
  for (const { filename, plan } of input.plans) {
    childBBMap.set(filename, plan.blackboard);
  }
  for (const { filename, behaviour } of input.behaviours) {
    childBBMap.set(filename, behaviour.blackboard);
  }

  const warnings: ValidationWarning[] = [];
  for (const { filename, plan } of input.plans) {
    warnings.push(...validatePlan(plan, filename, childBBMap));
  }
  for (const { filename, behaviour } of input.behaviours) {
    warnings.push(...validateBehaviour(behaviour, filename));
  }
  return warnings;
}

/**
 * Check whether a plan has any P0 errors (used to block save).
 */
export function planHasErrors(
  plan: Plan,
  filename: string,
  childBlackboards?: Map<string, BlackboardEntry[]>,
): boolean {
  return validatePlan(plan, filename, childBlackboards).some((w) => w.severity === 'error');
}

/**
 * Get only errors for a specific file (used to show save-blocking message).
 */
export function getErrorsForFile(
  warnings: ValidationWarning[],
  filename: string,
): ValidationWarning[] {
  return warnings.filter((w) => w.filename === filename && w.severity === 'error');
}
