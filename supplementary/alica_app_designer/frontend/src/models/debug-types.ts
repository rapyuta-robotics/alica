/**
 * Debug session types for ALICA engine debug protocol.
 *
 * @see docs/ENGINE_DEBUG_API.md
 * @see docs/API_CONTRACT.md §9 (Debug WebSocket)
 */

// ─── Breakpoint Types ────────────────────────────────────────

export type BreakpointType = 'state_entry' | 'transition_condition';

export interface Breakpoint {
  id: string;
  type: BreakpointType;
  targetId: string;
  enabled: boolean;
}

// ─── Running Plan Snapshot ───────────────────────────────────

export type RunningPlanStatus = 'running' | 'success' | 'failure';

export interface RunningPlanSnapshot {
  id: string;
  planId: string;
  planName: string;
  stateId: string | null;
  stateName: string | null;
  status: RunningPlanStatus;
  isBehaviour: boolean;
  children: RunningPlanSnapshot[];
}

export interface EngineSnapshot {
  root: RunningPlanSnapshot;
  tick: number;
  timestamp: string;
}

// ─── Blackboard Values ──────────────────────────────────────

export interface BlackboardValue {
  key: string;
  type: string;
  value: unknown;
}

// ─── Breakpoint Hit ──────────────────────────────────────────

export interface BreakpointHitInfo {
  breakpointId: string;
  type: BreakpointType;
  targetId: string;
  planId: string;
  stateId: string;
}

// ─── Debug Session State ─────────────────────────────────────

export type DebugSessionStatus = 'disconnected' | 'connecting' | 'attached' | 'paused';

export interface DebugSessionState {
  status: DebugSessionStatus;
  breakpoints: Breakpoint[];
  currentSnapshot: EngineSnapshot | null;
  lastBreakpointHit: BreakpointHitInfo | null;
  selectedRunningPlanId: string | null;
  blackboardValues: BlackboardValue[] | null;
}

// ─── WebSocket Messages ──────────────────────────────────────

// Client → Server
export type DebugClientMessage =
  | { type: 'attach' }
  | { type: 'detach' }
  | { type: 'pause' }
  | { type: 'resume' }
  | { type: 'step' }
  | { type: 'set_breakpoint'; payload: { type: BreakpointType; targetId: string } }
  | { type: 'clear_breakpoint'; payload: { breakpointId: string } }
  | { type: 'read_blackboard'; payload: { runningPlanId: string } }
  | { type: 'write_blackboard'; payload: { runningPlanId: string; key: string; value: unknown } }
  | { type: 'force_transition'; payload: { transitionId: string } };

// Server → Client
export type DebugServerMessage =
  | { type: 'attached'; payload: { engineVersion: string } }
  | { type: 'detached' }
  | { type: 'snapshot'; payload: EngineSnapshot }
  | { type: 'breakpoint_hit'; payload: BreakpointHitInfo }
  | { type: 'blackboard_values'; payload: { runningPlanId: string; entries: BlackboardValue[] } }
  | { type: 'error'; payload: { message: string } }
  | { type: 'paused' }
  | { type: 'resumed' }
  | { type: 'stepped' };
