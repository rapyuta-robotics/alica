/**
 * ALICA Model Types
 *
 * TypeScript definitions for all ALICA JSON model file formats.
 * IDs are represented as strings to preserve 64-bit integer precision.
 *
 * @see docs/MODEL_CONTRACT.md for the full specification.
 */

// ─── Primitives ──────────────────────────────────────────────

/** 64-bit integer ID, serialized as string to avoid JS precision loss */
export type AlicaId = string;

/** 2D position for graph layout */
export interface Position {
  x: number;
  y: number;
}

/**
 * Cross-file reference format: "filename.ext#id"
 * e.g. "conditions.cnd#424757251442572858"
 */
export type CrossFileRef = string;

// ─── Blackboard ──────────────────────────────────────────────

export type BlackboardAccess = 'input' | 'output' | 'protected';

export interface BlackboardEntry {
  access: BlackboardAccess;
  comment: string;
  defaultValue: unknown | null;
  id: AlicaId;
  key: string;
  type: string; // C++ type: "std::string", "int64", "bool", "std::any", etc.
}

// ─── Key Mapping ─────────────────────────────────────────────

export interface KeyMappingEntry {
  childKey: string;
  parentKey: string | null;
  value: unknown | null;
}

export interface KeyMapping {
  input: KeyMappingEntry[];
  output: KeyMappingEntry[];
}

// ─── Conditions ──────────────────────────────────────────────

export interface Quantifier {
  comment: string;
  id: AlicaId;
  name: string;
  scope: AlicaId;
  sorts: string[];
}

export interface PreCondition {
  comment: string;
  conditionString: string;
  enabled: boolean;
  id: AlicaId;
  name: string;
  quantifiers: Quantifier[];
  variables: AlicaId[];
}

export type RuntimeCondition = PreCondition;
export type PostCondition = PreCondition;

// ─── Variable ────────────────────────────────────────────────

export interface Variable {
  comment: string;
  id: AlicaId;
  name: string;
  variableType: string;
}

// ─── Variable Binding ────────────────────────────────────────

export interface VariableBinding {
  comment: string;
  id: AlicaId;
  name: string;
  subPlan: CrossFileRef;
  subVariable: AlicaId;
  variable: AlicaId;
}

// ─── Configuration ───────────────────────────────────────────

export interface Configuration {
  comment: string;
  id: AlicaId;
  name: string;
  parameters: Record<string, unknown>;
}

// ─── Plan ────────────────────────────────────────────────────

export type StateType = 'State' | 'TerminalState' | 'SuccessState' | 'FailureState';

export interface ConfAbstractPlanWrapper {
  abstractPlan: CrossFileRef;
  comment: string;
  configuration: Configuration | null;
  id: AlicaId;
  keyMapping: KeyMapping;
  name: string;
}

export interface State {
  comment: string;
  confAbstractPlanWrappers: ConfAbstractPlanWrapper[];
  entryPoint: AlicaId | null;
  id: AlicaId;
  inTransitions: AlicaId[];
  name: string;
  outTransitions: AlicaId[];
  parentPlan: AlicaId;
  positionWeb: Position;
  type: StateType;
  variableBindings: VariableBinding[];
}

export interface EntryPoint {
  comment: string;
  id: AlicaId;
  maxCardinality: number;
  minCardinality: number;
  name: string;
  plan: AlicaId;
  positionWeb: Position;
  state: AlicaId;
  successRequired: boolean;
  task: CrossFileRef;
}

export interface Transition {
  comment: string;
  condition: CrossFileRef;
  id: AlicaId;
  inState: AlicaId;
  keyMapping: KeyMapping;
  name: string;
  outState: AlicaId;
  pointsWeb: Position[];
  preCondition: PreCondition;
  synchronisation: AlicaId | null;
}

export interface Synchronisation {
  comment: string;
  failOnSyncTimeout: boolean;
  id: AlicaId;
  name: string;
  plan: AlicaId;
  syncTimeout: number;
  syncdTransitions: AlicaId[];
}

export interface Plan {
  blackboard: BlackboardEntry[];
  comment: string;
  entryPoints: EntryPoint[];
  frequency: number;
  id: AlicaId;
  implementationName: string;
  libraryName: string;
  masterPlan: boolean;
  name: string;
  namespace: string;
  preCondition: PreCondition | null;
  runtimeCondition: RuntimeCondition | null;
  states: State[];
  synchronisations: Synchronisation[];
  transitions: Transition[];
  utilityThreshold: number;
  variables: Variable[];
}

// ─── Behaviour ───────────────────────────────────────────────

export interface Behaviour {
  blackboard: BlackboardEntry[];
  comment: string;
  deferring: number;
  eventDriven: boolean;
  frequency: number;
  id: AlicaId;
  implementationName: string;
  libraryName: string;
  name: string;
  namespace: string;
  postCondition: PostCondition | null;
  preCondition: PreCondition | null;
  runtimeCondition: RuntimeCondition | null;
  variables: Variable[];
}

// ─── Condition Repository ────────────────────────────────────

export interface Condition {
  blackboard: BlackboardEntry[];
  comment: string;
  conditionRepository: number;
  id: AlicaId;
  libraryName: string;
  name: string;
}

export interface ConditionRepository {
  blackboard: BlackboardEntry[];
  comment: string;
  conditions: Condition[];
  id: AlicaId;
  name: string;
  namespace: string;
}

// ─── Task Repository ─────────────────────────────────────────

export interface Task {
  comment: string;
  id: AlicaId;
  name: string;
  taskRepository: AlicaId;
}

export interface TaskRepository {
  blackboard: BlackboardEntry[];
  comment: string;
  id: AlicaId;
  name: string;
  namespace: string;
  tasks: Task[];
}

// ─── Role Set ────────────────────────────────────────────────

export interface TaskPriority {
  id: AlicaId;
  key: AlicaId;
  value: number;
}

export interface Role {
  comment: string;
  id: AlicaId;
  name: string;
  roleSet: AlicaId;
  taskPriorities: TaskPriority[];
}

export interface RoleSet {
  blackboard: BlackboardEntry[];
  comment: string;
  defaultPriority: number;
  id: AlicaId;
  name: string;
  namespace: string;
  roles: Role[];
  usableWithPlanId: AlicaId;
}

// ─── Model Union Types ──────────────────────────────────────

export type AlicaModel = Plan | Behaviour | ConditionRepository | TaskRepository | RoleSet;

export type ModelFileType = 'plan' | 'behaviour' | 'condition' | 'task' | 'role';

export function getModelFileType(filename: string): ModelFileType | null {
  if (filename.endsWith('.pml')) return 'plan';
  if (filename.endsWith('.beh')) return 'behaviour';
  if (filename.endsWith('.cnd')) return 'condition';
  if (filename.endsWith('.tsk')) return 'task';
  if (filename.endsWith('.rst')) return 'role';
  return null;
}

// ─── Cross-file reference helpers ────────────────────────────

export interface ParsedCrossFileRef {
  filename: string;
  id: AlicaId;
}

export function parseCrossFileRef(ref: CrossFileRef): ParsedCrossFileRef {
  const hashIdx = ref.lastIndexOf('#');
  if (hashIdx === -1) {
    throw new Error(`Invalid cross-file reference: ${ref}`);
  }
  return {
    filename: ref.substring(0, hashIdx),
    id: ref.substring(hashIdx + 1),
  };
}

export function buildCrossFileRef(filename: string, id: AlicaId): CrossFileRef {
  return `${filename}#${id}`;
}
