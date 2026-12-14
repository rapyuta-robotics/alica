/**
 * CreateItemModal — dialog for creating a new plan or behaviour.
 */
import { useState } from 'react';

export interface CreateItemModalProps {
  kind: 'plan' | 'behaviour';
  onConfirm: (name: string, masterPlan?: boolean) => void;
  onCancel: () => void;
}

export function CreateItemModal({ kind, onConfirm, onCancel }: CreateItemModalProps) {
  const [name, setName] = useState('');
  const [masterPlan, setMasterPlan] = useState(false);
  const [error, setError] = useState<string | null>(null);

  const handleSubmit = (e: React.FormEvent) => {
    e.preventDefault();
    const trimmed = name.trim();
    if (!trimmed) {
      setError('Name is required');
      return;
    }
    if (!/^[A-Za-z][A-Za-z0-9_]*$/.test(trimmed)) {
      setError('Name must start with a letter and contain only letters, digits, and underscores');
      return;
    }
    onConfirm(trimmed, kind === 'plan' ? masterPlan : undefined);
  };

  return (
    <div className="fixed inset-0 z-50 flex items-center justify-center bg-black/50">
      <form
        className="bg-surface border border-border rounded-lg shadow-xl w-[380px] flex flex-col"
        onSubmit={handleSubmit}
      >
        <div className="px-4 py-3 border-b border-border">
          <h3 className="text-sm font-semibold text-text">
            Create New {kind === 'plan' ? 'Plan' : 'Behaviour'}
          </h3>
        </div>

        <div className="p-4 space-y-3">
          <div>
            <label className="text-xs text-text-muted block mb-1">Name</label>
            <input
              className="w-full bg-bg border border-border rounded px-2 py-1.5 text-sm text-text focus:border-accent focus:outline-none"
              type="text"
              placeholder={kind === 'plan' ? 'MyNewPlan' : 'MyNewBehaviour'}
              value={name}
              onChange={(e) => { setName(e.target.value); setError(null); }}
              autoFocus
            />
          </div>

          {kind === 'plan' && (
            <label className="flex items-center gap-2 text-xs text-text cursor-pointer">
              <input
                type="checkbox"
                checked={masterPlan}
                onChange={(e) => setMasterPlan(e.target.checked)}
                className="rounded border-border"
              />
              Master Plan
            </label>
          )}

          {error && <div className="text-xs text-error">{error}</div>}
        </div>

        <div className="flex items-center justify-end gap-2 px-4 py-3 border-t border-border">
          <button
            type="button"
            className="px-3 py-1 text-xs text-text-muted hover:text-text rounded hover:bg-surface-hover transition-colors"
            onClick={onCancel}
          >
            Cancel
          </button>
          <button
            type="submit"
            className="px-3 py-1 text-xs bg-accent/20 text-accent rounded hover:bg-accent/30 transition-colors"
          >
            Create
          </button>
        </div>
      </form>
    </div>
  );
}
