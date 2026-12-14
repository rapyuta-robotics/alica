/**
 * Editor Store — multi‐tab document model with undo/redo and localStorage drafts.
 *
 * Each tab represents an open plan or behaviour. Edits are local‐only until the
 * user explicitly saves. Unsaved drafts survive page reloads via localStorage.
 *
 * Undo/redo: per‐tab ring buffer capped at MAX_HISTORY (10).
 */
import { create } from 'zustand';
import type { Plan, Behaviour } from '@/models';

// ---------------------------------------------------------------------------
// Types
// ---------------------------------------------------------------------------
export type DocKind = 'plan' | 'behaviour';

export interface EditorTab {
  /** Unique key — filename is unique within the ALICA tree */
  id: string;
  kind: DocKind;
  filename: string;
  label: string;
  /** The working copy (may diverge from disk until saved) */
  draft: Plan | Behaviour;
  /** Snapshot loaded from disk (last saved version) */
  saved: Plan | Behaviour;
  /** True when draft !== saved */
  dirty: boolean;
  /** Undo stack — most recent at end (max MAX_HISTORY) */
  undoStack: (Plan | Behaviour)[];
  /** Redo stack — most recent at end (max MAX_HISTORY) */
  redoStack: (Plan | Behaviour)[];
}

const MAX_HISTORY = 10;

// ---------------------------------------------------------------------------
// localStorage helpers
// ---------------------------------------------------------------------------
const LS_KEY = '__alica_designer_drafts__';

function saveDraftsToLocalStorage(tabs: EditorTab[]) {
  try {
    const payload = tabs
      .filter((t) => t.dirty)
      .map((t) => ({ id: t.id, kind: t.kind, filename: t.filename, label: t.label, draft: t.draft, saved: t.saved }));
    localStorage.setItem(LS_KEY, JSON.stringify(payload));
  } catch {
    // quota exceeded or private mode — silently ignore
  }
}

interface DraftEntry {
  id: string;
  kind: DocKind;
  filename: string;
  label: string;
  draft: Plan | Behaviour;
  saved: Plan | Behaviour;
}

export function loadDraftsFromLocalStorage(): DraftEntry[] {
  try {
    const raw = localStorage.getItem(LS_KEY);
    if (!raw) return [];
    return JSON.parse(raw) as DraftEntry[];
  } catch {
    return [];
  }
}

export function clearDraftsFromLocalStorage() {
  localStorage.removeItem(LS_KEY);
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------
function pushHistory(stack: (Plan | Behaviour)[], item: Plan | Behaviour): (Plan | Behaviour)[] {
  const next = [...stack, item];
  if (next.length > MAX_HISTORY) next.shift();
  return next;
}

function deepClone<T>(obj: T): T {
  return JSON.parse(JSON.stringify(obj));
}

function isDirty(draft: Plan | Behaviour, saved: Plan | Behaviour): boolean {
  return JSON.stringify(draft) !== JSON.stringify(saved);
}

// ---------------------------------------------------------------------------
// Store state
// ---------------------------------------------------------------------------
interface EditorStoreState {
  tabs: EditorTab[];
  activeTabId: string | null;

  // Selection within the active tab
  selectedStateId: string | null;
  selectedTransitionId: string | null;
  selectedEntryPointId: string | null;

  // Actions
  openTab: (kind: DocKind, filename: string, label: string, data: Plan | Behaviour) => void;
  closeTab: (id: string) => void;
  setActiveTab: (id: string) => void;
  /** Push a new draft version (records undo snapshot, clears redo) */
  updateDraft: (id: string, draft: Plan | Behaviour) => void;
  /** After successful backend save — promote draft → saved, clear dirty */
  markSaved: (id: string, savedData: Plan | Behaviour) => void;
  undo: (id: string) => void;
  redo: (id: string) => void;

  // Selection
  selectState: (stateId: string | null) => void;
  selectTransition: (transitionId: string | null) => void;
  selectEntryPoint: (entryPointId: string | null) => void;

  // Restore drafts from localStorage on app boot
  restoreDrafts: () => void;

  // Convenience: get active document
  getActiveTab: () => EditorTab | null;
  getActivePlan: () => Plan | null;
}

export const useEditorStore = create<EditorStoreState>((set, get) => ({
  tabs: [],
  activeTabId: null,
  selectedStateId: null,
  selectedTransitionId: null,
  selectedEntryPointId: null,

  openTab: (kind, filename, label, data) => {
    const state = get();
    const existing = state.tabs.find((t) => t.id === filename);
    if (existing) {
      // Already open — just activate
      set({ activeTabId: filename, selectedStateId: null, selectedTransitionId: null, selectedEntryPointId: null });
      return;
    }
    const tab: EditorTab = {
      id: filename,
      kind,
      filename,
      label,
      draft: deepClone(data),
      saved: deepClone(data),
      dirty: false,
      undoStack: [],
      redoStack: [],
    };
    const newTabs = [...state.tabs, tab];
    set({ tabs: newTabs, activeTabId: filename, selectedStateId: null, selectedTransitionId: null, selectedEntryPointId: null });
    saveDraftsToLocalStorage(newTabs);
  },

  closeTab: (id) => {
    const state = get();
    const newTabs = state.tabs.filter((t) => t.id !== id);
    let newActive = state.activeTabId;
    if (newActive === id) {
      const idx = state.tabs.findIndex((t) => t.id === id);
      newActive = newTabs[Math.min(idx, newTabs.length - 1)]?.id ?? null;
    }
    set({ tabs: newTabs, activeTabId: newActive, selectedStateId: null, selectedTransitionId: null, selectedEntryPointId: null });
    saveDraftsToLocalStorage(newTabs);
  },

  setActiveTab: (id) => set({ activeTabId: id, selectedStateId: null, selectedTransitionId: null, selectedEntryPointId: null }),

  updateDraft: (id, draft) => {
    const state = get();
    const newTabs = state.tabs.map((t) => {
      if (t.id !== id) return t;
      return {
        ...t,
        undoStack: pushHistory(t.undoStack, deepClone(t.draft)),
        redoStack: [] as (Plan | Behaviour)[],
        draft: deepClone(draft),
        dirty: isDirty(draft, t.saved),
      };
    });
    set({ tabs: newTabs });
    saveDraftsToLocalStorage(newTabs);
  },

  markSaved: (id, savedData) => {
    const newTabs = get().tabs.map((t) => {
      if (t.id !== id) return t;
      // Preserve undo/redo stacks across saves so the user can undo past a save point
      return { ...t, saved: deepClone(savedData), draft: deepClone(savedData), dirty: false };
    });
    set({ tabs: newTabs });
    saveDraftsToLocalStorage(newTabs);
  },

  undo: (id) => {
    const state = get();
    const newTabs = state.tabs.map((t) => {
      if (t.id !== id || t.undoStack.length === 0) return t;
      const undoCopy = [...t.undoStack];
      const prev = undoCopy.pop()!;
      return {
        ...t,
        redoStack: pushHistory(t.redoStack, deepClone(t.draft)),
        draft: deepClone(prev),
        undoStack: undoCopy,
        dirty: isDirty(prev, t.saved),
      };
    });
    set({ tabs: newTabs });
    saveDraftsToLocalStorage(newTabs);
  },

  redo: (id) => {
    const state = get();
    const newTabs = state.tabs.map((t) => {
      if (t.id !== id || t.redoStack.length === 0) return t;
      const redoCopy = [...t.redoStack];
      const next = redoCopy.pop()!;
      return {
        ...t,
        undoStack: pushHistory(t.undoStack, deepClone(t.draft)),
        draft: deepClone(next),
        redoStack: redoCopy,
        dirty: isDirty(next, t.saved),
      };
    });
    set({ tabs: newTabs });
    saveDraftsToLocalStorage(newTabs);
  },

  selectState: (stateId) => set({ selectedStateId: stateId, selectedTransitionId: null, selectedEntryPointId: null }),
  selectTransition: (transitionId) => set({ selectedTransitionId: transitionId, selectedStateId: null, selectedEntryPointId: null }),
  selectEntryPoint: (entryPointId) => set({ selectedEntryPointId: entryPointId, selectedStateId: null, selectedTransitionId: null }),

  restoreDrafts: () => {
    const entries = loadDraftsFromLocalStorage();
    if (entries.length === 0) return;
    const tabs: EditorTab[] = entries.map((e) => ({
      id: e.id,
      kind: e.kind,
      filename: e.filename,
      label: e.label,
      draft: e.draft,
      saved: e.saved,
      dirty: isDirty(e.draft, e.saved),
      undoStack: [],
      redoStack: [],
    }));
    set({ tabs, activeTabId: tabs[0]?.id ?? null });
  },

  getActiveTab: () => {
    const s = get();
    return s.tabs.find((t) => t.id === s.activeTabId) ?? null;
  },

  getActivePlan: () => {
    const tab = get().getActiveTab();
    if (!tab || tab.kind !== 'plan') return null;
    return tab.draft as Plan;
  },
}));
