/**
 * REST API client for the ALICA backend.
 */
import type {
  Plan,
  Behaviour,
  ConditionRepository,
  TaskRepository,
  RoleSet,
  BlackboardEntry,
} from '@/models';

const BASE_URL = '/api';

async function fetchJson<T>(url: string, init?: RequestInit): Promise<T> {
  const res = await fetch(`${BASE_URL}${url}`, {
    headers: { 'Content-Type': 'application/json' },
    ...init,
  });
  if (!res.ok) {
    const body = await res.json().catch(() => ({ detail: res.statusText }));
    throw new Error(body.detail || `HTTP ${res.status}`);
  }
  if (res.status === 204) return undefined as unknown as T;
  return res.json();
}

// ─── File Tree ───────────────────────────────────────────────

export interface FileTreeNode {
  name: string;
  type: 'file' | 'directory';
  modelType?: string;
  conditionId?: string;
  cndFile?: string;
  children?: FileTreeNode[];
}

export function getFileTree(): Promise<FileTreeNode> {
  return fetchJson('/files');
}

// ─── Plans ───────────────────────────────────────────────────

export interface PlanSummary {
  id: string;
  name: string;
  filename: string;
  masterPlan: boolean;
}

export function listPlans(): Promise<PlanSummary[]> {
  return fetchJson('/plans');
}

export function getPlan(filename: string): Promise<Plan> {
  return fetchJson(`/plans/${encodeURIComponent(filename)}`);
}

export function updatePlan(filename: string, plan: Plan): Promise<Plan> {
  return fetchJson(`/plans/${encodeURIComponent(filename)}`, {
    method: 'PUT',
    body: JSON.stringify(plan),
  });
}

export function createPlan(name: string, masterPlan: boolean = false): Promise<Plan> {
  return fetchJson('/plans', {
    method: 'POST',
    body: JSON.stringify({ name, masterPlan }),
  });
}

export function deletePlan(filename: string, force: boolean = false): Promise<void> {
  const qs = force ? '?force=true' : '';
  return fetchJson(`/plans/${encodeURIComponent(filename)}${qs}`, { method: 'DELETE' });
}

export function getPlanUsages(filename: string): Promise<string[]> {
  return fetchJson(`/plans/${encodeURIComponent(filename)}/usages`);
}

// ─── Behaviours ──────────────────────────────────────────────

export function listBehaviours(): Promise<PlanSummary[]> {
  return fetchJson('/behaviours');
}

export function getBehaviour(filename: string): Promise<Behaviour> {
  return fetchJson(`/behaviours/${encodeURIComponent(filename)}`);
}

export function updateBehaviour(filename: string, behaviour: Behaviour): Promise<Behaviour> {
  return fetchJson(`/behaviours/${encodeURIComponent(filename)}`, {
    method: 'PUT',
    body: JSON.stringify(behaviour),
  });
}

export function createBehaviour(name: string): Promise<Behaviour> {
  return fetchJson('/behaviours', {
    method: 'POST',
    body: JSON.stringify({ name }),
  });
}

export function deleteBehaviour(filename: string, force: boolean = false): Promise<void> {
  const qs = force ? '?force=true' : '';
  return fetchJson(`/behaviours/${encodeURIComponent(filename)}${qs}`, { method: 'DELETE' });
}

export function getBehaviourUsages(filename: string): Promise<string[]> {
  return fetchJson(`/behaviours/${encodeURIComponent(filename)}/usages`);
}

// ─── Conditions ──────────────────────────────────────────────

export function getConditions(): Promise<ConditionRepository> {
  return fetchJson('/conditions');
}

export function updateConditions(repo: ConditionRepository): Promise<ConditionRepository> {
  return fetchJson('/conditions', {
    method: 'PUT',
    body: JSON.stringify(repo),
  });
}

export interface ConditionSummary {
  id: string;
  name: string;
  filename: string;
  blackboard: BlackboardEntry[];
  libraryName: string;
}

export function listConditionEntries(): Promise<ConditionSummary[]> {
  return fetchJson('/conditions/entries');
}

export function deleteConditionEntry(conditionId: string): Promise<void> {
  return fetchJson(`/conditions/entries/${encodeURIComponent(conditionId)}`, { method: 'DELETE' });
}

export function getConditionEntryUsages(conditionId: string): Promise<string[]> {
  return fetchJson(`/conditions/entries/${encodeURIComponent(conditionId)}/usages`);
}

// ─── Tasks ───────────────────────────────────────────────────

export function getTasks(): Promise<TaskRepository> {
  return fetchJson('/tasks');
}

// ─── Roles ───────────────────────────────────────────────────

export function getRoles(): Promise<RoleSet> {
  return fetchJson('/roles');
}

// ─── Validation ──────────────────────────────────────────────

export interface ValidationResult {
  valid: boolean;
  errors: ValidationError[];
}

export interface ValidationError {
  severity: 'error' | 'warning';
  file: string;
  path: string;
  message: string;
  rule: string;
}

export function validate(
  scope: 'all' | 'plan' | 'behaviour' = 'all',
  target?: string,
): Promise<ValidationResult> {
  return fetchJson('/validate', {
    method: 'POST',
    body: JSON.stringify({ scope, target }),
  });
}

// ─── ID Generation ───────────────────────────────────────────

/** Generate a pseudo‐random 64‐bit ALICA ID as a string. */
export function generateAlicaId(): string {
  const hi = Math.floor(Math.random() * 0x7fffffff);
  const lo = Math.floor(Math.random() * 0xffffffff);
  // Combine as unsigned 63‑bit string (always positive)
  return String(BigInt(hi) * BigInt(0x100000000) + BigInt(lo >>> 0));
}

// ─── Cross‑plan condition usage check ────────────────────────

/**
 * Check whether a condition ID is referenced by any transition in any plan.
 * Returns list of plan filenames that reference the condition.
 */
export async function findConditionUsages(conditionId: string): Promise<string[]> {
  const plans = await listPlans();
  const usages: string[] = [];
  for (const summary of plans) {
    try {
      const plan = await getPlan(summary.filename);
      const used = plan.transitions.some((t) => {
        if (!t.condition) return false;
        const hashIdx = t.condition.lastIndexOf('#');
        const refId = hashIdx >= 0 ? t.condition.substring(hashIdx + 1) : '';
        return refId === conditionId;
      });
      if (used) usages.push(summary.filename);
    } catch {
      // skip unreadable plans
    }
  }
  return usages;
}
