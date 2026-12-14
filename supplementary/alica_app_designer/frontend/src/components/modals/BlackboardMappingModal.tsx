/**
 * BlackboardMappingModal — always shown when a child plan/behaviour is dropped
 * onto a state. Lets the user map parent blackboard keys ↔ child blackboard keys.
 *
 * Auto‑suggests 1:1 matches by key name & type, but always requires explicit
 * confirmation before applying.
 */
import { useState, useMemo, useEffect } from 'react';
import type {
  BlackboardEntry,
  KeyMapping,
  KeyMappingEntry,
} from '@/models';

export interface MappingModalProps {
  parentBlackboard: BlackboardEntry[];
  childBlackboard: BlackboardEntry[];
  childName: string;
  /** Pre‑existing mapping (edit case) */
  initialMapping?: KeyMapping;
  onConfirm: (mapping: KeyMapping) => void;
  onCancel: () => void;
}

interface MappingRow {
  childKey: string;
  childType: string;
  childAccess: string;
  parentKey: string | null;
  value: string;
}

function autoSuggest(
  parentBB: BlackboardEntry[],
  childBB: BlackboardEntry[],
): MappingRow[] {
  // Only suggest matches against input/output parent entries (not protected)
  const mappableParent = parentBB.filter(
    (pe) => pe.access === 'input' || pe.access === 'output',
  );
  return childBB.map((ce) => {
    // Try exact name+type match
    const match = mappableParent.find(
      (pe) => pe.key === ce.key && pe.type === ce.type,
    );
    return {
      childKey: ce.key,
      childType: ce.type,
      childAccess: ce.access,
      parentKey: match?.key ?? null,
      value: '',
    };
  });
}

export function BlackboardMappingModal({
  parentBlackboard,
  childBlackboard,
  childName,
  initialMapping,
  onConfirm,
  onCancel,
}: MappingModalProps) {
  // Build initial rows
  const suggested = useMemo(
    () => autoSuggest(parentBlackboard, childBlackboard),
    [parentBlackboard, childBlackboard],
  );

  const [inputRows, setInputRows] = useState<MappingRow[]>([]);
  const [outputRows, setOutputRows] = useState<MappingRow[]>([]);

  useEffect(() => {
    // Only mappable access types: input and output (not protected)
    const inputs = suggested.filter((r) => r.childAccess === 'input');
    const outputs = suggested.filter((r) => r.childAccess === 'output');

    // Apply initial mapping overrides
    if (initialMapping) {
      for (const im of initialMapping.input) {
        const row = inputs.find((r) => r.childKey === im.childKey);
        if (row) {
          row.parentKey = im.parentKey;
          row.value = im.value != null ? String(im.value) : '';
        }
      }
      for (const om of initialMapping.output) {
        const row = outputs.find((r) => r.childKey === om.childKey);
        if (row) {
          row.parentKey = om.parentKey;
          row.value = om.value != null ? String(om.value) : '';
        }
      }
    }

    setInputRows([...inputs]);
    setOutputRows([...outputs]);
  }, [suggested, initialMapping]);

  const updateRow = (
    group: 'input' | 'output',
    idx: number,
    field: 'parentKey' | 'value',
    val: string,
  ) => {
    const setter = group === 'input' ? setInputRows : setOutputRows;
    setter((prev) => {
      const next = [...prev];
      next[idx] = { ...next[idx], [field]: val || null };
      if (field === 'parentKey' && val) next[idx].value = '';
      if (field === 'value' && val) next[idx].parentKey = null;
      return next;
    });
  };

  const handleConfirm = () => {
    const toEntry = (r: MappingRow): KeyMappingEntry => ({
      childKey: r.childKey,
      parentKey: r.parentKey || null,
      value: r.value ? tryParseJson(r.value) : null,
    });
    onConfirm({
      input: inputRows.map(toEntry),
      output: outputRows.map(toEntry),
    });
  };

  return (
    <div className="fixed inset-0 z-50 flex items-center justify-center bg-black/50">
      <div className="bg-surface border border-border rounded-lg shadow-xl w-[560px] max-h-[80vh] flex flex-col">
        {/* Header */}
        <div className="px-4 py-3 border-b border-border">
          <h3 className="text-sm font-semibold text-text">Blackboard Mapping</h3>
          <p className="text-xs text-text-muted mt-0.5">
            Map parent blackboard keys to child <span className="font-mono text-accent">{childName}</span> keys.
            Green rows are auto‑suggested.
          </p>
        </div>

        {/* Body */}
        <div className="flex-1 overflow-y-auto p-4 space-y-4">
          {inputRows.length > 0 && (
            <MappingTable
              title="Input Keys"
              rows={inputRows}
              parentBB={parentBlackboard}
              onChange={(idx, field, val) => updateRow('input', idx, field, val)}
            />
          )}
          {outputRows.length > 0 && (
            <MappingTable
              title="Output Keys"
              rows={outputRows}
              parentBB={parentBlackboard}
              onChange={(idx, field, val) => updateRow('output', idx, field, val)}
            />
          )}
          {inputRows.length === 0 && outputRows.length === 0 && (
            <p className="text-xs text-text-muted italic">
              Child has no blackboard entries — no mapping needed.
            </p>
          )}
        </div>

        {/* Footer */}
        <div className="flex items-center justify-end gap-2 px-4 py-3 border-t border-border">
          <button
            className="px-3 py-1 text-xs text-text-muted hover:text-text rounded hover:bg-surface-hover transition-colors"
            onClick={onCancel}
          >
            Cancel
          </button>
          <button
            className="px-3 py-1 text-xs bg-accent/20 text-accent rounded hover:bg-accent/30 transition-colors"
            onClick={handleConfirm}
          >
            Apply Mapping
          </button>
        </div>
      </div>
    </div>
  );
}

// ─── Sub‑components ──────────────────────────────────────────

function MappingTable({
  title,
  rows,
  parentBB,
  onChange,
}: {
  title: string;
  rows: MappingRow[];
  parentBB: BlackboardEntry[];
  onChange: (idx: number, field: 'parentKey' | 'value', val: string) => void;
}) {
  // Only show input/output parent entries in dropdown (not protected)
  const mappableParentBB = parentBB.filter(
    (pe) => pe.access === 'input' || pe.access === 'output',
  );

  return (
    <div>
      <h4 className="text-xs font-semibold text-text-muted mb-1">{title}</h4>
      <table className="w-full text-xs">
        <thead>
          <tr className="text-text-muted border-b border-border">
            <th className="text-left py-1 pr-2">Child Key</th>
            <th className="text-left py-1 pr-2">Type</th>
            <th className="text-left py-1 pr-2">Parent Key</th>
            <th className="text-left py-1">Literal Value</th>
          </tr>
        </thead>
        <tbody>
          {rows.map((row, i) => {
            const hasAutoMatch = mappableParentBB.some((pe) => pe.key === row.childKey && pe.type === row.childType);
            return (
              <tr
                key={row.childKey}
                className={`border-b border-border/50 ${hasAutoMatch && row.parentKey === row.childKey ? 'bg-success/5' : ''}`}
              >
                <td className="py-1 pr-2 font-mono text-accent">{row.childKey}</td>
                <td className="py-1 pr-2 text-text-muted">{row.childType}</td>
                <td className="py-1 pr-2">
                  <select
                    className="bg-bg border border-border rounded px-1 py-0.5 text-xs text-text w-full"
                    value={row.parentKey ?? ''}
                    onChange={(e) => onChange(i, 'parentKey', e.target.value)}
                  >
                    <option value="">— none —</option>
                    {mappableParentBB.map((pe) => (
                      <option key={pe.id} value={pe.key}>
                        {pe.key} ({pe.type})
                      </option>
                    ))}
                  </select>
                </td>
                <td className="py-1">
                  <input
                    className="bg-bg border border-border rounded px-1 py-0.5 text-xs text-text w-full font-mono"
                    placeholder="literal"
                    value={row.value}
                    onChange={(e) => onChange(i, 'value', e.target.value)}
                    disabled={!!row.parentKey}
                  />
                </td>
              </tr>
            );
          })}
        </tbody>
      </table>
    </div>
  );
}

function tryParseJson(val: string): unknown {
  try {
    return JSON.parse(val);
  } catch {
    return val; // treat as string literal
  }
}
