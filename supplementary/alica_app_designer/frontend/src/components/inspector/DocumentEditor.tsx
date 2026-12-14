/**
 * DocumentEditor — right-panel editor for the active plan or behaviour.
 *
 * Features:
 * - Rename the document
 * - Edit blackboard entries: add, remove, change key / type / access / defaultValue
 *
 * All changes go through useEditorStore.updateDraft so they participate in the
 * normal undo/redo and dirty-tracking flow.
 */
import { useState, useCallback } from 'react';
import { Plus, Trash2, FileText, Code } from 'lucide-react';
import { useEditorStore } from '@/stores/editor-store';
import type { EditorTab } from '@/stores/editor-store';
import type { Plan, Behaviour, BlackboardEntry, BlackboardAccess } from '@/models';
import { generateAlicaId } from '@/services';

// Common ALICA types for quick selection
const COMMON_TYPES = [
  'std::any',
  'std::string',
  'int64',
  'uint64',
  'double',
  'bool',
];

const ACCESS_OPTIONS: BlackboardAccess[] = ['input', 'output', 'protected'];

// ─── Blackboard Entry Row ────────────────────────────────────

function BlackboardEntryRow({
  entry,
  onChange,
  onRemove,
}: {
  entry: BlackboardEntry;
  onChange: (updated: BlackboardEntry) => void;
  onRemove: () => void;
}) {
  return (
    <tr className="border-b border-border/50 group">
      <td className="py-1 pr-1">
        <div className="text-[10px] font-mono text-text-muted truncate" title={entry.id}>
          {entry.id.slice(-8)}
        </div>
      </td>
      <td className="py-1 pr-1">
        <input
          type="text"
          value={entry.key}
          onChange={(e) => onChange({ ...entry, key: e.target.value })}
          className="w-full text-xs font-mono bg-transparent border border-border/50 rounded px-1 py-0.5 text-accent focus:outline-none focus:border-accent"
          placeholder="key"
        />
      </td>
      <td className="py-1 pr-1">
        <select
          value={COMMON_TYPES.includes(entry.type) ? entry.type : '__custom__'}
          onChange={(e) => {
            if (e.target.value === '__custom__') return;
            onChange({ ...entry, type: e.target.value });
          }}
          className="w-full text-xs bg-surface border border-border/50 rounded px-0.5 py-0.5 text-text-muted focus:outline-none focus:border-accent"
        >
          {COMMON_TYPES.map((t) => (
            <option key={t} value={t}>{t}</option>
          ))}
          {!COMMON_TYPES.includes(entry.type) && (
            <option value={entry.type}>{entry.type}</option>
          )}
          <option value="__custom__">Custom…</option>
        </select>
        {!COMMON_TYPES.includes(entry.type) && (
          <input
            type="text"
            value={entry.type}
            onChange={(e) => onChange({ ...entry, type: e.target.value })}
            className="w-full mt-0.5 text-xs font-mono bg-transparent border border-border/50 rounded px-1 py-0.5 text-text focus:outline-none focus:border-accent"
            placeholder="custom type"
          />
        )}
      </td>
      <td className="py-1 pr-1">
        <select
          value={entry.access}
          onChange={(e) =>
            onChange({ ...entry, access: e.target.value as BlackboardAccess })
          }
          className="w-full text-xs bg-surface border border-border/50 rounded px-0.5 py-0.5 text-text-muted focus:outline-none focus:border-accent"
        >
          {ACCESS_OPTIONS.map((a) => (
            <option key={a} value={a}>{a}</option>
          ))}
        </select>
      </td>
      <td className="py-1 pr-1">
        <input
          type="text"
          value={entry.comment}
          onChange={(e) => onChange({ ...entry, comment: e.target.value })}
          className="w-full text-xs bg-transparent border border-border/50 rounded px-1 py-0.5 text-text-muted focus:outline-none focus:border-accent"
          placeholder="comment"
        />
      </td>
      <td className="py-1 pr-1">
        <input
          type="text"
          value={entry.defaultValue !== null ? String(entry.defaultValue) : ''}
          onChange={(e) =>
            onChange({
              ...entry,
              defaultValue: e.target.value === '' ? null : e.target.value,
            })
          }
          className="w-full text-xs bg-transparent border border-border/50 rounded px-1 py-0.5 text-text-muted focus:outline-none focus:border-accent"
          placeholder="null"
        />
      </td>
      <td className="py-1 text-right">
        <button
          className="p-0.5 text-text-muted hover:text-error hover:bg-error/10 rounded opacity-0 group-hover:opacity-100 transition-all"
          onClick={onRemove}
          title="Remove entry"
        >
          <Trash2 className="w-3 h-3" />
        </button>
      </td>
    </tr>
  );
}

// ─── Main Component ──────────────────────────────────────────

export function DocumentEditor({ tab }: { tab: EditorTab }) {
  const updateDraft = useEditorStore((s) => s.updateDraft);
  const [nameInput, setNameInput] = useState(
    tab.kind === 'plan'
      ? (tab.draft as Plan).name
      : (tab.draft as Behaviour).name,
  );

  const doc = tab.draft as Plan | Behaviour;
  const isPlan = tab.kind === 'plan';

  // ── Name change ──

  const handleNameBlur = useCallback(() => {
    const trimmed = nameInput.trim();
    if (!trimmed || trimmed === doc.name) return;

    if (isPlan) {
      const plan = doc as Plan;
      updateDraft(tab.id, { ...plan, name: trimmed });
    } else {
      const beh = doc as Behaviour;
      updateDraft(tab.id, { ...beh, name: trimmed });
    }
  }, [nameInput, doc, isPlan, tab.id, updateDraft]);

  const handleNameKeyDown = useCallback(
    (e: React.KeyboardEvent) => {
      if (e.key === 'Enter') handleNameBlur();
    },
    [handleNameBlur],
  );

  // ── Blackboard editing ──

  const updateBlackboard = useCallback(
    (newBb: BlackboardEntry[]) => {
      if (isPlan) {
        const plan = doc as Plan;
        updateDraft(tab.id, { ...plan, blackboard: newBb });
      } else {
        const beh = doc as Behaviour;
        updateDraft(tab.id, { ...beh, blackboard: newBb });
      }
    },
    [doc, isPlan, tab.id, updateDraft],
  );

  const handleEntryChange = useCallback(
    (idx: number, updated: BlackboardEntry) => {
      const newBb = [...doc.blackboard];
      newBb[idx] = updated;
      updateBlackboard(newBb);
    },
    [doc.blackboard, updateBlackboard],
  );

  const handleEntryRemove = useCallback(
    (idx: number) => {
      const newBb = doc.blackboard.filter((_, i) => i !== idx);
      updateBlackboard(newBb);
    },
    [doc.blackboard, updateBlackboard],
  );

  const handleAddEntry = useCallback(() => {
    const newEntry: BlackboardEntry = {
      id: generateAlicaId(),
      key: '',
      type: 'std::any',
      access: 'input',
      comment: '',
      defaultValue: null,
    };
    updateBlackboard([...doc.blackboard, newEntry]);
  }, [doc.blackboard, updateBlackboard]);

  // ── Render ──

  return (
    <div className="space-y-4">
      {/* Header */}
      <div className="flex items-center gap-2">
        {isPlan ? (
          <FileText className="w-4 h-4 text-accent" />
        ) : (
          <Code className="w-4 h-4 text-success" />
        )}
        <span className="text-xs font-semibold text-text-muted uppercase">
          {isPlan ? 'Plan' : 'Behaviour'}
        </span>
        {tab.dirty && (
          <span className="text-[10px] px-1 py-0.5 rounded bg-warning/20 text-warning">
            Unsaved
          </span>
        )}
      </div>

      {/* Name */}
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
        <div className="text-xs font-mono text-text-muted select-all">{doc.id}</div>
      </div>

      {/* Comment */}
      <div>
        <label className="text-xs font-semibold text-text-muted block mb-1">Comment</label>
        <textarea
          value={doc.comment}
          onChange={(e) => {
            if (isPlan) {
              updateDraft(tab.id, { ...(doc as Plan), comment: e.target.value });
            } else {
              updateDraft(tab.id, { ...(doc as Behaviour), comment: e.target.value });
            }
          }}
          className="w-full text-xs bg-transparent border border-border rounded px-2 py-1 text-text focus:outline-none focus:border-accent resize-y min-h-[40px]"
          rows={2}
          placeholder="Add a comment…"
        />
      </div>

      {/* Plan-specific: masterPlan checkbox */}
      {isPlan && (
        <div className="flex items-center gap-2">
          <input
            type="checkbox"
            checked={(doc as Plan).masterPlan}
            onChange={(e) => {
              const plan = doc as Plan;
              updateDraft(tab.id, { ...plan, masterPlan: e.target.checked });
            }}
            className="accent-accent"
            id="masterPlan"
          />
          <label htmlFor="masterPlan" className="text-xs text-text">
            Master Plan
          </label>
        </div>
      )}

      {/* Frequency */}
      <div>
        <label className="text-xs font-semibold text-text-muted block mb-1">Frequency</label>
        <input
          type="number"
          value={doc.frequency}
          onChange={(e) => {
            const val = Number(e.target.value);
            if (isPlan) {
              updateDraft(tab.id, { ...(doc as Plan), frequency: val });
            } else {
              updateDraft(tab.id, { ...(doc as Behaviour), frequency: val });
            }
          }}
          className="w-full text-xs bg-transparent border border-border rounded px-2 py-1 text-text focus:outline-none focus:border-accent"
        />
      </div>

      {/* Plan-specific: utilityThreshold */}
      {isPlan && (
        <div>
          <label className="text-xs font-semibold text-text-muted block mb-1">Utility Threshold</label>
          <input
            type="number"
            step="0.01"
            value={(doc as Plan).utilityThreshold}
            onChange={(e) => {
              const plan = doc as Plan;
              updateDraft(tab.id, { ...plan, utilityThreshold: Number(e.target.value) });
            }}
            className="w-full text-xs bg-transparent border border-border rounded px-2 py-1 text-text focus:outline-none focus:border-accent"
          />
        </div>
      )}

      {/* Behaviour-specific: deferring */}
      {!isPlan && (
        <div>
          <label className="text-xs font-semibold text-text-muted block mb-1">Deferring</label>
          <input
            type="number"
            value={(doc as Behaviour).deferring}
            onChange={(e) => {
              const beh = doc as Behaviour;
              updateDraft(tab.id, { ...beh, deferring: Number(e.target.value) });
            }}
            className="w-full text-xs bg-transparent border border-border rounded px-2 py-1 text-text focus:outline-none focus:border-accent"
          />
        </div>
      )}

      {/* Library Name */}
      <div>
        <label className="text-xs font-semibold text-text-muted block mb-1">Library Name</label>
        <input
          type="text"
          value={doc.libraryName}
          onChange={(e) => {
            if (isPlan) {
              updateDraft(tab.id, { ...(doc as Plan), libraryName: e.target.value });
            } else {
              updateDraft(tab.id, { ...(doc as Behaviour), libraryName: e.target.value });
            }
          }}
          className="w-full text-xs bg-transparent border border-border rounded px-2 py-1 text-text focus:outline-none focus:border-accent"
          placeholder="library name"
        />
      </div>

      {/* Implementation Name */}
      <div>
        <label className="text-xs font-semibold text-text-muted block mb-1">Implementation Name</label>
        <input
          type="text"
          value={doc.implementationName}
          onChange={(e) => {
            if (isPlan) {
              updateDraft(tab.id, { ...(doc as Plan), implementationName: e.target.value });
            } else {
              updateDraft(tab.id, { ...(doc as Behaviour), implementationName: e.target.value });
            }
          }}
          className="w-full text-xs bg-transparent border border-border rounded px-2 py-1 text-text focus:outline-none focus:border-accent"
          placeholder="implementation name"
        />
      </div>

      {/* Namespace */}
      <div>
        <label className="text-xs font-semibold text-text-muted block mb-1">Namespace</label>
        <input
          type="text"
          value={doc.namespace}
          onChange={(e) => {
            if (isPlan) {
              updateDraft(tab.id, { ...(doc as Plan), namespace: e.target.value });
            } else {
              updateDraft(tab.id, { ...(doc as Behaviour), namespace: e.target.value });
            }
          }}
          className="w-full text-xs bg-transparent border border-border rounded px-2 py-1 text-text focus:outline-none focus:border-accent"
          placeholder="namespace"
        />
      </div>

      {/* Blackboard */}
      <div>
        <div className="flex items-center justify-between mb-1">
          <h4 className="text-xs font-semibold text-text-muted">
            Blackboard ({doc.blackboard.length})
          </h4>
          <button
            className="flex items-center gap-0.5 text-[10px] text-accent hover:text-accent/80 transition-colors"
            onClick={handleAddEntry}
            title="Add blackboard entry"
          >
            <Plus className="w-3 h-3" /> Add
          </button>
        </div>

        {doc.blackboard.length === 0 ? (
          <div className="text-xs text-text-muted italic">
            No blackboard entries.{' '}
            <button className="text-accent hover:underline" onClick={handleAddEntry}>
              Add one
            </button>
          </div>
        ) : (
          <div className="overflow-x-auto">
            <table className="w-full text-xs">
              <thead>
                <tr className="text-text-muted border-b border-border">
                  <th className="text-left py-1 pr-1 w-[8%]">ID</th>
                  <th className="text-left py-1 pr-1 w-[20%]">Key</th>
                  <th className="text-left py-1 pr-1 w-[18%]">Type</th>
                  <th className="text-left py-1 pr-1 w-[12%]">Access</th>
                  <th className="text-left py-1 pr-1 w-[16%]">Comment</th>
                  <th className="text-left py-1 pr-1 w-[16%]">Default</th>
                  <th className="w-[5%]"></th>
                </tr>
              </thead>
              <tbody>
                {doc.blackboard.map((entry, idx) => (
                  <BlackboardEntryRow
                    key={entry.id}
                    entry={entry}
                    onChange={(updated) => handleEntryChange(idx, updated)}
                    onRemove={() => handleEntryRemove(idx)}
                  />
                ))}
              </tbody>
            </table>
          </div>
        )}
      </div>

    </div>
  );
}
