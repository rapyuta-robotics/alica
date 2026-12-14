/**
 * Inspector Panel — shows and edits details of the selected state or transition.
 *
 * v2 — uses useEditorStore; adds ConditionPicker for transition condition
 * editing, clickable child wrappers for navigation, and wrapper removal.
 */
import { useCallback, useState } from 'react';
import { Trash2, ExternalLink } from 'lucide-react';
import { useEditorStore } from '@/stores/editor-store';
import { usePlanStore } from '@/stores';
import type {
  State,
  Transition,
  ConfAbstractPlanWrapper,
  Plan,
  EntryPoint,
  AlicaId,
} from '@/models';
import { parseCrossFileRef } from '@/models';
import { getPlan, getBehaviour } from '@/services';
import { ConditionPicker } from './ConditionPicker';
import { DocumentEditor } from './DocumentEditor';

// ─── WrapperList — clickable child refs + remove button ──────

function WrapperList({
  wrappers,
  stateId,
}: {
  wrappers: ConfAbstractPlanWrapper[];
  stateId: string;
}) {
  const openTab = useEditorStore((s) => s.openTab);
  const updateDraft = useEditorStore((s) => s.updateDraft);
  const getActiveTab = useEditorStore((s) => s.getActiveTab);

  const handleNavigate = useCallback(
    async (wrapper: ConfAbstractPlanWrapper) => {
      const ref = wrapper.abstractPlan;
      let filename: string;
      try {
        const parsed = parseCrossFileRef(ref);
        filename = parsed.filename;
      } catch {
        const hashIdx = ref.lastIndexOf('#');
        filename = hashIdx >= 0 ? ref.substring(0, hashIdx) : ref;
      }
      try {
        if (filename.endsWith('.pml')) {
          const plan = await getPlan(filename);
          openTab('plan', filename, plan.name, plan);
        } else if (filename.endsWith('.beh')) {
          const beh = await getBehaviour(filename);
          openTab('behaviour', filename, beh.name, beh);
        }
      } catch (err) {
        console.error('Failed to navigate to child:', err);
      }
    },
    [openTab],
  );

  const handleRemove = useCallback(
    (wrapperId: string) => {
      const tab = getActiveTab();
      if (!tab || tab.kind !== 'plan') return;
      const plan = tab.draft as Plan;
      const newPlan: Plan = {
        ...plan,
        states: plan.states.map((s) => {
          if (s.id !== stateId) return s;
          return {
            ...s,
            confAbstractPlanWrappers: s.confAbstractPlanWrappers.filter((w) => w.id !== wrapperId),
          };
        }),
      };
      updateDraft(tab.id, newPlan);
    },
    [getActiveTab, updateDraft, stateId],
  );

  return (
    <div className="space-y-1">
      {wrappers.map((w) => {
        const ref = w.abstractPlan;
        const hashIdx = ref.lastIndexOf('#');
        const filename = hashIdx >= 0 ? ref.substring(0, hashIdx) : ref;
        const isPlan = filename.endsWith('.pml');
        const isBeh = filename.endsWith('.beh');

        return (
          <div key={w.id} className="flex items-center gap-1">
            <button
              className={`text-xs px-1.5 py-0.5 rounded flex items-center gap-0.5 ${
                isPlan || isBeh
                  ? 'text-accent hover:bg-accent/20 cursor-pointer'
                  : 'text-text-muted cursor-default'
              }`}
              onClick={() => handleNavigate(w)}
            >
              <ExternalLink className="w-3 h-3" />
              {filename}
            </button>
            {w.keyMapping.input.length > 0 && (
              <span className="text-[10px] text-text-muted">
                ({w.keyMapping.input.length} in)
              </span>
            )}
            <button
              className="ml-auto p-0.5 text-text-muted hover:text-error hover:bg-error/10 rounded transition-colors"
              onClick={() => handleRemove(w.id)}
              title="Remove wrapper"
            >
              <Trash2 className="w-3 h-3" />
            </button>
          </div>
        );
      })}
    </div>
  );
}

// ─── StateInspector ──────────────────────────────────────────

function StateInspector({ state }: { state: State }) {
  return (
    <div className="space-y-4">
      <div>
        <h3 className="text-sm font-semibold text-text mb-1">{state.name}</h3>
        <div className="flex gap-2">
          <span className="text-xs px-1.5 py-0.5 rounded bg-accent/20 text-accent">
            {state.type}
          </span>
          {state.entryPoint && (
            <span className="text-xs px-1.5 py-0.5 rounded bg-success/20 text-success">
              Entry State
            </span>
          )}
        </div>
      </div>

      {state.comment && (
        <div>
          <h4 className="text-xs font-semibold text-text-muted mb-1">Comment</h4>
          <p className="text-xs text-text">{state.comment}</p>
        </div>
      )}

      <div>
        <h4 className="text-xs font-semibold text-text-muted mb-1">
          Child Plans / Behaviours ({state.confAbstractPlanWrappers.length})
        </h4>
        {state.confAbstractPlanWrappers.length > 0 ? (
          <WrapperList wrappers={state.confAbstractPlanWrappers} stateId={state.id} />
        ) : (
          <div className="text-xs text-text-muted italic">Drag a plan or behaviour from the palette</div>
        )}
      </div>

      <div>
        <h4 className="text-xs font-semibold text-text-muted mb-1">Connections</h4>
        <div className="text-xs text-text-muted">
          In: {state.inTransitions.length} · Out: {state.outTransitions.length}
        </div>
      </div>
    </div>
  );
}

// ─── TransitionInspector — with ConditionPicker ──────────────

function TransitionInspector({ transition }: { transition: Transition }) {
  const conditionRepo = usePlanStore((s) => s.conditionRepository);
  const tab = useEditorStore((s) => s.getActiveTab());
  const updateDraft = useEditorStore((s) => s.updateDraft);
  const plan = tab?.kind === 'plan' ? (tab.draft as Plan) : null;

  // Resolve from/to state names
  const fromState = plan?.states.find((s) => s.id === transition.inState);
  const toState = plan?.states.find((s) => s.id === transition.outState);

  let conditionName = '(none)';
  try {
    if (transition.condition) {
      const parsed = parseCrossFileRef(transition.condition);
      const cond = conditionRepo?.conditions.find((c) => String(c.id) === String(parsed.id));
      conditionName = cond?.name ?? `#${parsed.id.slice(-8)}`;
    }
  } catch {
    // ignore
  }

  const handleConditionAssign = useCallback(
    (conditionRef: string) => {
      if (!tab || tab.kind !== 'plan') return;
      const plan = tab.draft as Plan;
      const newPlan: Plan = {
        ...plan,
        transitions: plan.transitions.map((t) =>
          t.id === transition.id ? { ...t, condition: conditionRef } : t,
        ),
      };
      updateDraft(tab.id, newPlan);
    },
    [tab, transition.id, updateDraft],
  );

  const handleConditionUnassign = useCallback(() => {
    if (!tab || tab.kind !== 'plan') return;
    const plan = tab.draft as Plan;
    const newPlan: Plan = {
      ...plan,
      transitions: plan.transitions.map((t) =>
        t.id === transition.id ? { ...t, condition: '' } : t,
      ),
    };
    updateDraft(tab.id, newPlan);
  }, [tab, transition.id, updateDraft]);

  const handleConditionDeleted = useCallback(
    (_condId: AlicaId) => {
      // After global delete, unassign from this transition too
      handleConditionUnassign();
    },
    [handleConditionUnassign],
  );

  const handleDeleteTransition = useCallback(() => {
    if (!tab || tab.kind !== 'plan') return;
    const plan = tab.draft as Plan;
    const newPlan: Plan = {
      ...plan,
      transitions: plan.transitions.filter((t) => t.id !== transition.id),
      states: plan.states.map((s) => ({
        ...s,
        inTransitions: s.inTransitions.filter((id) => id !== transition.id),
        outTransitions: s.outTransitions.filter((id) => id !== transition.id),
      })),
    };
    updateDraft(tab.id, newPlan);
  }, [tab, transition.id, updateDraft]);

  return (
    <div className="space-y-4">
      <div>
        <h3 className="text-sm font-semibold text-text mb-1">Transition</h3>
        <div className="text-[10px] font-mono text-text-muted mb-1">ID: {transition.id}</div>
        <div className="text-xs text-text mb-1">
          <span className="text-text-muted">From:</span> {fromState?.name ?? transition.inState}
          <span className="text-text-muted"> → To:</span> {toState?.name ?? transition.outState}
        </div>
        <div className="text-xs text-accent">{conditionName}</div>
      </div>

      {/* Condition picker */}
      <ConditionPicker
        currentConditionRef={transition.condition}
        conditionRepository={conditionRepo}
        onAssign={handleConditionAssign}
        onUnassign={handleConditionUnassign}
        onConditionDeleted={handleConditionDeleted}
      />

      {transition.keyMapping.input.length > 0 && (
        <div>
          <h4 className="text-xs font-semibold text-text-muted mb-1">Input Key Mappings</h4>
          <div className="space-y-0.5">
            {transition.keyMapping.input.map((km, i) => (
              <div key={i} className="text-xs text-text">
                <span className="font-mono text-accent">{km.childKey}</span>
                <span className="text-text-muted"> ← </span>
                {km.parentKey ? (
                  <span className="font-mono">{km.parentKey}</span>
                ) : (
                  <span className="text-warning">{JSON.stringify(km.value)}</span>
                )}
              </div>
            ))}
          </div>
        </div>
      )}

      <div>
        <h4 className="text-xs font-semibold text-text-muted mb-1">PreCondition</h4>
        <div className="text-xs text-text-muted">
          Enabled: {transition.preCondition.enabled ? 'Yes' : 'No'}
        </div>
      </div>

      <button
        className="flex items-center gap-1 px-2 py-1 text-xs text-error bg-error/10 rounded hover:bg-error/20 transition-colors"
        onClick={handleDeleteTransition}
      >
        <Trash2 className="w-3 h-3" /> Delete Transition
      </button>
    </div>
  );
}

// ─── EntryPointInspector ─────────────────────────────────────

function EntryPointInspector({ entryPoint }: { entryPoint: EntryPoint }) {
  const tab = useEditorStore((s) => s.getActiveTab());
  const updateDraft = useEditorStore((s) => s.updateDraft);
  const selectEntryPoint = useEditorStore((s) => s.selectEntryPoint);
  const [nameInput, setNameInput] = useState(entryPoint.name);

  const handleNameBlur = useCallback(() => {
    const trimmed = nameInput.trim();
    if (!trimmed || trimmed === entryPoint.name) return;
    if (!tab || tab.kind !== 'plan') return;
    const plan = tab.draft as Plan;
    const newPlan: Plan = {
      ...plan,
      entryPoints: plan.entryPoints.map((ep) =>
        ep.id === entryPoint.id ? { ...ep, name: trimmed } : ep,
      ),
    };
    updateDraft(tab.id, newPlan);
  }, [nameInput, entryPoint, tab, updateDraft]);

  const handleNameKeyDown = useCallback(
    (e: React.KeyboardEvent) => {
      if (e.key === 'Enter') handleNameBlur();
    },
    [handleNameBlur],
  );

  const handleDelete = useCallback(() => {
    if (!tab || tab.kind !== 'plan') return;
    const plan = tab.draft as Plan;
    const newPlan: Plan = {
      ...plan,
      entryPoints: plan.entryPoints.filter((ep) => ep.id !== entryPoint.id),
      states: plan.states.map((s) =>
        s.id === entryPoint.state ? { ...s, entryPoint: null } : s,
      ),
    };
    updateDraft(tab.id, newPlan);
    selectEntryPoint(null);
  }, [tab, entryPoint, updateDraft, selectEntryPoint]);

  return (
    <div className="space-y-4">
      <div className="flex items-center gap-2">
        <span className="text-xs font-semibold text-text-muted uppercase">
          Entry Point
        </span>
      </div>

      {/* Name (editable) */}
      <div>
        <label className="text-xs font-semibold text-text-muted block mb-1">Name</label>
        <input
          type="text"
          value={nameInput}
          onChange={(e) => setNameInput(e.target.value)}
          onBlur={handleNameBlur}
          onKeyDown={handleNameKeyDown}
          className="w-full text-sm bg-transparent border border-border rounded px-2 py-1 text-text focus:outline-none focus:border-accent"
        />
      </div>

      {/* ID (read-only) */}
      <div>
        <label className="text-xs font-semibold text-text-muted block mb-1">ID</label>
        <div className="text-xs font-mono text-text-muted select-all">{entryPoint.id}</div>
      </div>

      <button
        className="flex items-center gap-1 px-2 py-1 text-xs text-error bg-error/10 rounded hover:bg-error/20 transition-colors"
        onClick={handleDelete}
      >
        <Trash2 className="w-3 h-3" /> Delete Entry Point
      </button>
    </div>
  );
}

// ─── Main panel ──────────────────────────────────────────────

export function InspectorPanel() {
  const selectedStateId = useEditorStore((s) => s.selectedStateId);
  const selectedTransitionId = useEditorStore((s) => s.selectedTransitionId);
  const selectedEntryPointId = useEditorStore((s) => s.selectedEntryPointId);
  const tab = useEditorStore((s) => s.getActiveTab());
  const plan = tab?.kind === 'plan' ? (tab.draft as Plan) : null;

  const selectedState = plan?.states.find((s) => s.id === selectedStateId) ?? null;
  const selectedTransition = plan?.transitions.find((t) => t.id === selectedTransitionId) ?? null;
  const selectedEntryPoint = plan?.entryPoints.find((ep) => ep.id === selectedEntryPointId) ?? null;

  return (
    <div className="h-full flex flex-col bg-surface border-l border-border">
      <div className="px-3 py-2 border-b border-border">
        <h2 className="text-xs font-semibold text-text-muted uppercase tracking-wider">
          Inspector
        </h2>
      </div>
      <div className="flex-1 overflow-y-auto p-3">
        {selectedState && <StateInspector state={selectedState} />}
        {selectedTransition && <TransitionInspector transition={selectedTransition} />}
        {selectedEntryPoint && <EntryPointInspector entryPoint={selectedEntryPoint} />}
        {!selectedState && !selectedTransition && !selectedEntryPoint && tab && (
          <DocumentEditor tab={tab} />
        )}
        {!selectedState && !selectedTransition && !selectedEntryPoint && !tab && (
          <div className="text-xs text-text-muted italic">
            Open a plan or behaviour to edit it
          </div>
        )}
      </div>
    </div>
  );
}
