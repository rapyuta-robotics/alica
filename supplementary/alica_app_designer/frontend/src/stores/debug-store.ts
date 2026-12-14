/**
 * Debug Store — manages debug session state, breakpoints, snapshots.
 */
import { create } from 'zustand';
import type {
  Breakpoint,
  BreakpointType,
  DebugSessionStatus,
  EngineSnapshot,
  BreakpointHitInfo,
  BlackboardValue,
} from '@/models';

interface DebugStoreState {
  // Connection
  status: DebugSessionStatus;
  engineVersion: string | null;

  // Runtime data
  currentSnapshot: EngineSnapshot | null;
  lastBreakpointHit: BreakpointHitInfo | null;

  // Breakpoints
  breakpoints: Breakpoint[];

  // Inspection
  selectedRunningPlanId: string | null;
  blackboardValues: BlackboardValue[] | null;

  // Actions
  setStatus: (status: DebugSessionStatus) => void;
  setEngineVersion: (version: string) => void;
  setSnapshot: (snapshot: EngineSnapshot) => void;
  setBreakpointHit: (hit: BreakpointHitInfo) => void;
  addBreakpoint: (id: string, type: BreakpointType, targetId: string) => void;
  removeBreakpoint: (id: string) => void;
  toggleBreakpoint: (targetId: string, type: BreakpointType) => string | null;
  clearAllBreakpoints: () => void;
  selectRunningPlan: (id: string | null) => void;
  setBlackboardValues: (values: BlackboardValue[] | null) => void;
  reset: () => void;
}

export const useDebugStore = create<DebugStoreState>((set, get) => ({
  status: 'disconnected',
  engineVersion: null,
  currentSnapshot: null,
  lastBreakpointHit: null,
  breakpoints: [],
  selectedRunningPlanId: null,
  blackboardValues: null,

  setStatus: (status) => set({ status }),
  setEngineVersion: (version) => set({ engineVersion: version }),
  setSnapshot: (snapshot) => set({ currentSnapshot: snapshot }),
  setBreakpointHit: (hit) => set({ lastBreakpointHit: hit, status: 'paused' }),

  addBreakpoint: (id, type, targetId) =>
    set((state) => ({
      breakpoints: [...state.breakpoints, { id, type, targetId, enabled: true }],
    })),

  removeBreakpoint: (id) =>
    set((state) => ({
      breakpoints: state.breakpoints.filter((bp) => bp.id !== id),
    })),

  toggleBreakpoint: (targetId, type) => {
    const state = get();
    const existing = state.breakpoints.find(
      (bp) => bp.targetId === targetId && bp.type === type,
    );
    if (existing) {
      set({
        breakpoints: state.breakpoints.filter((bp) => bp.id !== existing.id),
      });
      return existing.id; // Return ID so caller can send clear_breakpoint
    }
    // Return null — caller should send set_breakpoint and then call addBreakpoint
    return null;
  },

  clearAllBreakpoints: () => set({ breakpoints: [] }),
  selectRunningPlan: (id) => set({ selectedRunningPlanId: id, blackboardValues: null }),
  setBlackboardValues: (values) => set({ blackboardValues: values }),

  reset: () =>
    set({
      status: 'disconnected',
      engineVersion: null,
      currentSnapshot: null,
      lastBreakpointHit: null,
      breakpoints: [],
      selectedRunningPlanId: null,
      blackboardValues: null,
    }),
}));
