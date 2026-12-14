/**
 * DeleteConfirmModal — confirms deletion of a plan, behaviour, or condition.
 *
 * Shows usage list when the item is referenced by other plans.
 * Provides "Force Delete" for plans/behaviours (removes refs from parent plans).
 */
import { useState, useEffect, useCallback } from 'react';
import { Network, Puzzle, Zap, AlertTriangle, Trash2, ExternalLink, Loader2 } from 'lucide-react';
import {
  getPlanUsages,
  getBehaviourUsages,
  getConditionEntryUsages,
  deletePlan,
  deleteBehaviour,
  deleteConditionEntry,
  getPlan,
} from '@/services';
import { useEditorStore } from '@/stores/editor-store';
import type { ModelFileType } from '@/models';

export interface DeleteTarget {
  /** Display name */
  name: string;
  /** Model file name (e.g. "MyPlan.pml") */
  filename: string;
  /** Type of entity */
  modelType: ModelFileType;
  /** Condition ID (only for conditions) */
  conditionId?: string;
}

export interface DeleteConfirmModalProps {
  target: DeleteTarget;
  onDeleted: () => void;
  onCancel: () => void;
}

type Phase = 'checking' | 'confirm' | 'has-usages' | 'deleting' | 'error';

export function DeleteConfirmModal({ target, onDeleted, onCancel }: DeleteConfirmModalProps) {
  const [phase, setPhase] = useState<Phase>('checking');
  const [usages, setUsages] = useState<string[]>([]);
  const [error, setError] = useState<string | null>(null);

  const openTab = useEditorStore((s) => s.openTab);

  // Check usages on mount
  useEffect(() => {
    let cancelled = false;
    (async () => {
      try {
        let result: string[] = [];
        if (target.modelType === 'plan') {
          result = await getPlanUsages(target.filename);
        } else if (target.modelType === 'behaviour') {
          result = await getBehaviourUsages(target.filename);
        } else if (target.modelType === 'condition' && target.conditionId) {
          result = await getConditionEntryUsages(target.conditionId);
        }
        if (cancelled) return;
        setUsages(result);
        setPhase(result.length > 0 ? 'has-usages' : 'confirm');
      } catch (err) {
        if (cancelled) return;
        setError(err instanceof Error ? err.message : 'Failed to check usages');
        setPhase('error');
      }
    })();
    return () => { cancelled = true; };
  }, [target]);

  const handleDelete = useCallback(async (force: boolean = false) => {
    setPhase('deleting');
    try {
      if (target.modelType === 'plan') {
        await deletePlan(target.filename, force);
      } else if (target.modelType === 'behaviour') {
        await deleteBehaviour(target.filename, force);
      } else if (target.modelType === 'condition' && target.conditionId) {
        await deleteConditionEntry(target.conditionId);
      }
      onDeleted();
    } catch (err) {
      setError(err instanceof Error ? err.message : 'Delete failed');
      setPhase('error');
    }
  }, [target, onDeleted]);

  const handleOpenPlan = useCallback(async (planFilename: string) => {
    try {
      const plan = await getPlan(planFilename);
      openTab('plan', planFilename, plan.name, plan);
      onCancel(); // Close the modal so user can edit the plan
    } catch (err) {
      console.error('Failed to open plan:', err);
    }
  }, [openTab, onCancel]);

  const supportsForceDelete = target.modelType === 'plan' || target.modelType === 'behaviour';
  const typeLabel = target.modelType === 'plan' ? 'Plan' : target.modelType === 'behaviour' ? 'Behaviour' : 'Condition';

  const TypeIcon = target.modelType === 'plan'
    ? Network
    : target.modelType === 'behaviour'
      ? Puzzle
      : Zap;

  const typeColor = target.modelType === 'plan'
    ? 'text-accent'
    : target.modelType === 'behaviour'
      ? 'text-entrypoint'
      : 'text-warning';

  return (
    <div className="fixed inset-0 z-50 flex items-center justify-center bg-black/50">
      <div className="bg-surface border border-border rounded-lg shadow-xl w-[440px] flex flex-col max-h-[80vh]">

        {/* Header */}
        <div className="px-4 py-3 border-b border-border flex items-center gap-2">
          <Trash2 className="w-4 h-4 text-error" />
          <h3 className="text-sm font-semibold text-text">
            Delete {typeLabel}
          </h3>
        </div>

        {/* Body */}
        <div className="p-4 space-y-3 overflow-y-auto">

          {/* Target info */}
          <div className="flex items-center gap-2 px-3 py-2 bg-bg rounded border border-border">
            <TypeIcon className={`w-4 h-4 shrink-0 ${typeColor} ${target.modelType === 'plan' ? 'rotate-90' : ''}`} />
            <span className="text-sm font-medium text-text truncate">{target.name}</span>
            <span className="text-xs text-text-muted ml-auto">{target.filename}</span>
          </div>

          {/* Checking spinner */}
          {phase === 'checking' && (
            <div className="flex items-center gap-2 text-sm text-text-muted">
              <Loader2 className="w-4 h-4 animate-spin" />
              Checking for usages...
            </div>
          )}

          {/* Simple confirm */}
          {phase === 'confirm' && (
            <p className="text-sm text-text-muted">
              This {typeLabel.toLowerCase()} is not referenced by any plan. Are you sure you want to delete it? This action cannot be undone.
            </p>
          )}

          {/* Has usages */}
          {phase === 'has-usages' && (
            <>
              <div className="flex items-start gap-2 px-3 py-2 bg-warning/10 rounded border border-warning/30">
                <AlertTriangle className="w-4 h-4 text-warning shrink-0 mt-0.5" />
                <div className="text-sm text-text">
                  <p className="font-medium">This {typeLabel.toLowerCase()} is used by {usages.length} plan{usages.length > 1 ? 's' : ''}.</p>
                  <p className="text-text-muted mt-1">
                    {supportsForceDelete
                      ? 'Remove usages manually or force-delete to remove all references automatically.'
                      : 'You must remove usages from these plans before deleting this condition.'}
                  </p>
                </div>
              </div>

              <div className="border border-border rounded overflow-hidden">
                <div className="px-3 py-1.5 bg-surface-hover text-xs font-semibold text-text-muted uppercase tracking-wider">
                  Used in Plans
                </div>
                <div className="max-h-[200px] overflow-y-auto">
                  {usages.map((planFile) => (
                    <button
                      key={planFile}
                      className="w-full flex items-center gap-2 px-3 py-1.5 text-sm text-text hover:bg-surface-hover transition-colors"
                      onClick={() => handleOpenPlan(planFile)}
                      title={`Open ${planFile} to remove usage`}
                    >
                      <Network className="w-3.5 h-3.5 text-accent rotate-90 shrink-0" />
                      <span className="truncate">{planFile.replace(/\.pml$/, '')}</span>
                      <ExternalLink className="w-3 h-3 text-text-muted ml-auto shrink-0" />
                    </button>
                  ))}
                </div>
              </div>
            </>
          )}

          {/* Deleting spinner */}
          {phase === 'deleting' && (
            <div className="flex items-center gap-2 text-sm text-text-muted">
              <Loader2 className="w-4 h-4 animate-spin" />
              Deleting...
            </div>
          )}

          {/* Error */}
          {phase === 'error' && (
            <div className="text-xs text-error">{error}</div>
          )}
        </div>

        {/* Footer */}
        <div className="flex items-center justify-end gap-2 px-4 py-3 border-t border-border">
          <button
            type="button"
            className="px-3 py-1 text-xs text-text-muted hover:text-text rounded hover:bg-surface-hover transition-colors"
            onClick={onCancel}
            disabled={phase === 'deleting'}
          >
            Cancel
          </button>

          {/* Force Delete — only for plan and behaviour, only when there are usages */}
          {phase === 'has-usages' && supportsForceDelete && (
            <button
              type="button"
              className="px-3 py-1 text-xs bg-error/20 text-error rounded hover:bg-error/30 transition-colors"
              onClick={() => handleDelete(true)}
            >
              Force Delete
            </button>
          )}

          {/* Normal Delete */}
          {(phase === 'confirm') && (
            <button
              type="button"
              className="px-3 py-1 text-xs bg-error/20 text-error rounded hover:bg-error/30 transition-colors"
              onClick={() => handleDelete(false)}
            >
              Delete
            </button>
          )}
        </div>
      </div>
    </div>
  );
}
