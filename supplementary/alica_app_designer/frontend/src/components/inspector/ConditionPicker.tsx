/**
 * ConditionPicker — dropdown to assign, unassign, or delete a transition condition.
 *
 * - Assign: select condition from repository → sets transition.condition cross‑ref.
 * - Unassign: clears the condition ref from the transition.
 * - Delete: only enabled when the condition is unreferenced across all plans.
 */
import { useState } from 'react';
import { Trash2, Unlink, Link } from 'lucide-react';
import type { Condition, ConditionRepository, AlicaId } from '@/models';
import { buildCrossFileRef, parseCrossFileRef } from '@/models';
import { findConditionUsages, updateConditions } from '@/services';

export interface ConditionPickerProps {
  /** Current condition cross-file ref (may be empty) */
  currentConditionRef: string;
  conditionRepository: ConditionRepository | null;
  /** Called with new cross‑ref string when user changes assignment */
  onAssign: (conditionRef: string) => void;
  /** Called when user unassigns condition from transition */
  onUnassign: () => void;
  /** Called when the condition definition is deleted from repository */
  onConditionDeleted: (condId: AlicaId) => void;
}

export function ConditionPicker({
  currentConditionRef,
  conditionRepository,
  onAssign,
  onUnassign,
  onConditionDeleted,
}: ConditionPickerProps) {
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState<string | null>(null);

  const conditions = conditionRepository?.conditions ?? [];

  // Parse current
  let currentCondId: string | null = null;
  let currentCondName = '(none)';
  try {
    if (currentConditionRef) {
      const parsed = parseCrossFileRef(currentConditionRef);
      currentCondId = parsed.id;
      const cond = conditions.find((c) => String(c.id) === String(parsed.id));
      currentCondName = cond?.name ?? `#${parsed.id.slice(-8)}`;
    }
  } catch {
    // bad ref
  }

  const handleSelect = (condId: string) => {
    if (!conditionRepository) return;
    // Build cross-file ref: "conditions.cnd#<id>"
    // Cross-ref format must match plan files: "conditions.cnd#<id>" (no directory prefix)
    const condFilename = 'conditions.cnd';
    const ref = buildCrossFileRef(condFilename, condId);
    onAssign(ref);
    setError(null);
  };

  const handleUnassign = () => {
    onUnassign();
    setError(null);
  };

  const handleDelete = async () => {
    if (!currentCondId || !conditionRepository) return;
    setBusy(true);
    setError(null);
    try {
      const usages = await findConditionUsages(currentCondId);
      if (usages.length > 0) {
        setError(`Cannot delete — used in: ${usages.join(', ')}`);
        return;
      }
      // Safe to delete — remove from repo and save
      const newRepo = {
        ...conditionRepository,
        conditions: conditionRepository.conditions.filter((c) => String(c.id) !== String(currentCondId)),
      };
      await updateConditions(newRepo);
      onConditionDeleted(currentCondId);
    } catch (err) {
      setError(String(err));
    } finally {
      setBusy(false);
    }
  };

  return (
    <div className="space-y-2">
      <h4 className="text-xs font-semibold text-text-muted">Condition</h4>

      {/* Current */}
      <div className="flex items-center gap-1 text-xs">
        <span className="text-text font-mono">{currentCondName}</span>
        {currentConditionRef && (
          <button
            className="p-0.5 rounded hover:bg-warning/20 text-warning transition-colors"
            onClick={handleUnassign}
            title="Unassign condition"
          >
            <Unlink className="w-3 h-3" />
          </button>
        )}
        {currentConditionRef && (
          <button
            className="p-0.5 rounded hover:bg-error/20 text-error transition-colors disabled:opacity-30"
            onClick={handleDelete}
            disabled={busy}
            title="Delete condition (if unused globally)"
          >
            <Trash2 className="w-3 h-3" />
          </button>
        )}
      </div>

      {/* Selector */}
      <div className="flex items-center gap-1">
        <Link className="w-3 h-3 text-text-muted shrink-0" />
        <select
          className="flex-1 bg-bg border border-border rounded px-1.5 py-1 text-xs text-text"
          value={currentCondId ?? ''}
          onChange={(e) => {
            const val = e.target.value;
            if (val) handleSelect(val);
          }}
        >
          <option value="">— select condition —</option>
          {conditions.map((c: Condition) => (
            <option key={c.id} value={c.id}>
              {c.name}
            </option>
          ))}
        </select>
      </div>

      {error && <div className="text-[10px] text-error">{error}</div>}
    </div>
  );
}
