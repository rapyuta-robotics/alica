/**
 * Validation Store — runs P0 validation across ALL project plans/behaviours,
 * using open-tab drafts where available and on-disk versions for everything else.
 *
 * Consumers subscribe to `warnings` for the full list, or use selectors
 * like `getWarningsForFile` for scoped views.
 */
import { create } from 'zustand';
import type { Plan, Behaviour, BlackboardEntry } from '@/models';
import { validatePlan, validateBehaviour } from '@/utils/validation';
import type { ValidationWarning } from '@/utils/validation';
import { listPlans, listBehaviours, getPlan, getBehaviour } from '@/services';

// ---------------------------------------------------------------------------
// Types
// ---------------------------------------------------------------------------
interface DocEntry {
  filename: string;
  kind: 'plan' | 'behaviour';
  draft: Plan | Behaviour;
}

// ---------------------------------------------------------------------------
// Store state
// ---------------------------------------------------------------------------
interface ValidationStoreState {
  /** All current warnings across the project */
  warnings: ValidationWarning[];

  /** Whether the initial project-wide load has completed */
  projectLoaded: boolean;

  /** Cached project documents (disk versions) */
  projectDocs: DocEntry[];

  /** Child blackboard map used for P0-008 checking */
  childBlackboards: Map<string, BlackboardEntry[]>;

  // Actions
  /** Load ALL plans/behaviours from backend and run validation */
  loadAndValidateProject: () => Promise<void>;

  /** Re-run validation merging open-tab drafts with project docs */
  runValidation: (
    openDocs: { filename: string; kind: 'plan' | 'behaviour'; draft: Plan | Behaviour }[],
  ) => void;

  /** Update the child-blackboard cache */
  registerChildBlackboard: (filename: string, bb: BlackboardEntry[]) => void;

  /** Get warnings filtered for a specific file */
  getWarningsForFile: (filename: string) => ValidationWarning[];

  /** Get error-level warnings for a specific file (used to block save) */
  getErrorsForFile: (filename: string) => ValidationWarning[];

  /** Check if a file has any blocking errors */
  fileHasErrors: (filename: string) => boolean;
}

function runAllValidation(
  docs: DocEntry[],
  existingBBMap: Map<string, BlackboardEntry[]>,
): { warnings: ValidationWarning[]; childBlackboards: Map<string, BlackboardEntry[]> } {
  const newBBMap = new Map(existingBBMap);
  for (const doc of docs) {
    const bb = (doc.draft as Plan | Behaviour).blackboard ?? [];
    newBBMap.set(doc.filename, bb);
  }

  const allWarnings: ValidationWarning[] = [];
  for (const doc of docs) {
    if (doc.kind === 'plan') {
      allWarnings.push(...validatePlan(doc.draft as Plan, doc.filename, newBBMap));
    } else {
      allWarnings.push(...validateBehaviour(doc.draft as Behaviour, doc.filename));
    }
  }
  return { warnings: allWarnings, childBlackboards: newBBMap };
}

export const useValidationStore = create<ValidationStoreState>((set, get) => ({
  warnings: [],
  projectLoaded: false,
  projectDocs: [],
  childBlackboards: new Map(),

  loadAndValidateProject: async () => {
    try {
      const [planSummaries, behSummaries] = await Promise.all([
        listPlans(),
        listBehaviours(),
      ]);

      // Fetch all documents in parallel
      const planPromises = planSummaries.map(async (s): Promise<DocEntry | null> => {
        try {
          const plan = await getPlan(s.filename);
          return { filename: s.filename, kind: 'plan', draft: plan };
        } catch { return null; }
      });
      const behPromises = behSummaries.map(async (s): Promise<DocEntry | null> => {
        try {
          const beh = await getBehaviour(s.filename);
          return { filename: s.filename, kind: 'behaviour', draft: beh };
        } catch { return null; }
      });

      const results = await Promise.all([...planPromises, ...behPromises]);
      const projectDocs = results.filter((d): d is DocEntry => d !== null);

      const { warnings, childBlackboards } = runAllValidation(projectDocs, new Map());
      set({ projectDocs, projectLoaded: true, warnings, childBlackboards });
    } catch (err) {
      console.error('Failed to load project for validation:', err);
    }
  },

  runValidation: (openDocs) => {
    const { projectDocs, childBlackboards } = get();

    // Merge: open-tab drafts override project docs for the same filename
    const openFilenames = new Set(openDocs.map((d) => d.filename));
    const merged: DocEntry[] = [
      ...projectDocs.filter((d) => !openFilenames.has(d.filename)),
      ...openDocs,
    ];

    const result = runAllValidation(merged, childBlackboards);
    set({ warnings: result.warnings, childBlackboards: result.childBlackboards });
  },

  registerChildBlackboard: (filename, bb) => {
    const { childBlackboards } = get();
    const newMap = new Map(childBlackboards);
    newMap.set(filename, bb);
    set({ childBlackboards: newMap });
  },

  getWarningsForFile: (filename) => {
    return get().warnings.filter((w) => w.filename === filename);
  },

  getErrorsForFile: (filename) => {
    return get().warnings.filter((w) => w.filename === filename && w.severity === 'error');
  },

  fileHasErrors: (filename) => {
    return get().warnings.some((w) => w.filename === filename && w.severity === 'error');
  },
}));
