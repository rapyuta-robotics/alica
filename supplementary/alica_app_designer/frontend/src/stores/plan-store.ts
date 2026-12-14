/**
 * Plan Store — manages the currently open plan, navigation stack, and edit state.
 */
import { create } from 'zustand';
import type { Plan, Behaviour, ConditionRepository, TaskRepository } from '@/models';

export interface PlanNavigationEntry {
  filename: string;
  planName: string;
}

interface PlanStoreState {
  // Current model
  currentPlan: Plan | null;
  currentFilename: string | null;

  // Navigation breadcrumb
  navigationStack: PlanNavigationEntry[];

  // Resolved reference caches
  conditionRepository: ConditionRepository | null;
  taskRepository: TaskRepository | null;
  behaviourCache: Record<string, Behaviour>;

  // Selection
  selectedStateId: string | null;
  selectedTransitionId: string | null;

  // Dirty tracking
  isDirty: boolean;

  // Actions
  openPlan: (filename: string, plan: Plan) => void;
  navigateToChild: (filename: string, plan: Plan) => void;
  navigateBack: () => Plan | null;
  setConditionRepository: (repo: ConditionRepository) => void;
  setTaskRepository: (repo: TaskRepository) => void;
  cacheBehaviour: (filename: string, behaviour: Behaviour) => void;
  selectState: (stateId: string | null) => void;
  selectTransition: (transitionId: string | null) => void;
  updatePlan: (plan: Plan) => void;
  markClean: () => void;
}

export const usePlanStore = create<PlanStoreState>((set, get) => ({
  currentPlan: null,
  currentFilename: null,
  navigationStack: [],
  conditionRepository: null,
  taskRepository: null,
  behaviourCache: {},
  selectedStateId: null,
  selectedTransitionId: null,
  isDirty: false,

  openPlan: (filename, plan) =>
    set({
      currentPlan: plan,
      currentFilename: filename,
      navigationStack: [{ filename, planName: plan.name }],
      selectedStateId: null,
      selectedTransitionId: null,
      isDirty: false,
    }),

  navigateToChild: (filename, plan) => {
    const current = get();
    const newStack = [...current.navigationStack, { filename, planName: plan.name }];
    set({
      currentPlan: plan,
      currentFilename: filename,
      navigationStack: newStack,
      selectedStateId: null,
      selectedTransitionId: null,
      isDirty: false,
    });
  },

  navigateBack: () => {
    const current = get();
    if (current.navigationStack.length <= 1) return null;
    const newStack = current.navigationStack.slice(0, -1);
    set({
      navigationStack: newStack,
      selectedStateId: null,
      selectedTransitionId: null,
    });
    // Caller must re-fetch the parent plan and call openPlan or set currentPlan
    return null;
  },

  setConditionRepository: (repo) => set({ conditionRepository: repo }),
  setTaskRepository: (repo) => set({ taskRepository: repo }),
  cacheBehaviour: (filename, behaviour) =>
    set((state) => ({
      behaviourCache: { ...state.behaviourCache, [filename]: behaviour },
    })),

  selectState: (stateId) =>
    set({ selectedStateId: stateId, selectedTransitionId: null }),
  selectTransition: (transitionId) =>
    set({ selectedTransitionId: transitionId, selectedStateId: null }),

  updatePlan: (plan) => set({ currentPlan: plan, isDirty: true }),
  markClean: () => set({ isDirty: false }),
}));
