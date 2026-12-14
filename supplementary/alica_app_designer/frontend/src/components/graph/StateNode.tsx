/**
 * Custom React Flow node for ALICA states.
 *
 * v3 — child plan/behaviour refs are clickable for navigation.
 * Hover over a child shows BB mapping tooltip. Edit button opens mapping modal.
 */
import { memo, useCallback, useState, useRef } from 'react';
import { createPortal } from 'react-dom';
import { Handle, Position } from '@xyflow/react';
import type { NodeProps } from '@xyflow/react';
import type { StateNodeData, ChildRef } from '@/utils';
import { useEditorStore } from '@/stores/editor-store';
import { getPlan, getBehaviour } from '@/services';
import { Pencil, Network, Puzzle } from 'lucide-react';

const stateTypeColors: Record<string, string> = {
  State: 'border-text',
  TerminalState: 'border-warning',
  SuccessState: 'border-success',
  FailureState: 'border-error',
};

const stateTypeBg: Record<string, string> = {
  State: 'bg-surface',
  SuccessState: 'bg-success/15',
  FailureState: 'bg-error/15',
};

/** Background colour for the state name header row — visually separates name from children */
const stateNameBg: Record<string, string> = {
  State: 'bg-text/8',
  TerminalState: 'bg-warning/15',
  SuccessState: 'bg-success/15',
  FailureState: 'bg-error/15',
};

const stateTypeBadges: Record<string, string> = {
  State: '',
  TerminalState: '⏹',
  SuccessState: '✓',
  FailureState: '✗',
};

function MappingTooltip({ child }: { child: ChildRef }) {
  const inputMappings = child.keyMapping?.input ?? [];
  const outputMappings = child.keyMapping?.output ?? [];
  const hasMappings = inputMappings.length > 0 || outputMappings.length > 0;

  if (!hasMappings) {
    return (
      <div className="text-xs text-text-muted italic p-2">No mappings</div>
    );
  }

  return (
    <div className="space-y-2 p-2">
      {inputMappings.length > 0 && (
        <div>
          <div className="text-[11px] text-text-muted uppercase tracking-wider font-semibold mb-1">Input</div>
          {inputMappings.map((m, i) => (
            <div key={i} className="text-xs text-text leading-relaxed">
              <span className="font-mono text-accent">{m.childKey}</span>
              <span className="text-text-muted"> ← </span>
              {m.parentKey ? (
                <span className="font-mono">{m.parentKey}</span>
              ) : m.value != null ? (
                <span className="text-warning">{JSON.stringify(m.value)}</span>
              ) : (
                <span className="text-text-muted italic">unmapped</span>
              )}
            </div>
          ))}
        </div>
      )}
      {outputMappings.length > 0 && (
        <div>
          <div className="text-[11px] text-text-muted uppercase tracking-wider font-semibold mb-1">Output</div>
          {outputMappings.map((m, i) => (
            <div key={i} className="text-xs text-text leading-relaxed">
              <span className="font-mono text-accent">{m.childKey}</span>
              <span className="text-text-muted"> → </span>
              {m.parentKey ? (
                <span className="font-mono">{m.parentKey}</span>
              ) : (
                <span className="text-text-muted italic">unmapped</span>
              )}
            </div>
          ))}
        </div>
      )}
    </div>
  );
}

function StateNodeComponent({ data }: NodeProps) {
  const nodeData = data as unknown as StateNodeData;
  const borderColor = stateTypeColors[nodeData.stateType] ?? 'border-text';
  const bgColor = stateTypeBg[nodeData.stateType] ?? 'bg-surface';
  const nameBg = stateNameBg[nodeData.stateType] ?? 'bg-text/8';
  const badge = stateTypeBadges[nodeData.stateType] ?? '';
  const isTerminalType = nodeData.stateType === 'TerminalState' || nodeData.stateType === 'SuccessState' || nodeData.stateType === 'FailureState';

  const openTab = useEditorStore((s) => s.openTab);
  const [hoveredChild, setHoveredChild] = useState<string | null>(null);
  const [tooltipPos, setTooltipPos] = useState<{ x: number; y: number } | null>(null);
  const hoveredRef = useRef<HTMLDivElement | null>(null);

  const handleChildClick = useCallback(
    async (child: ChildRef, e: React.MouseEvent) => {
      e.stopPropagation(); // don't trigger node selection
      try {
        if (child.modelType === 'plan') {
          const plan = await getPlan(child.filename);
          openTab('plan', child.filename, child.displayName, plan);
        } else if (child.modelType === 'behaviour') {
          const beh = await getBehaviour(child.filename);
          openTab('behaviour', child.filename, child.displayName, beh);
        }
      } catch (err) {
        console.error('Failed to navigate to child:', err);
      }
    },
    [openTab],
  );

  const handleEditMapping = useCallback(
    (child: ChildRef, e: React.MouseEvent) => {
      e.stopPropagation();
      // Dispatch a custom event that the graph canvas listens for
      const event = new CustomEvent('alica-edit-mapping', {
        detail: { stateId: nodeData.stateId, wrapperId: child.wrapperId },
        bubbles: true,
      });
      (e.currentTarget as HTMLElement).dispatchEvent(event);
    },
    [nodeData.stateId],
  );

  return (
    <div
      className={`
        relative rounded-lg border-2 ${borderColor} ${bgColor} px-3 py-2 min-w-[140px]
        shadow-md transition-all duration-200
        ${nodeData.isActive ? 'ring-2 ring-active-state ring-offset-1 ring-offset-bg' : ''}
        ${nodeData.isEntryState ? 'border-l-4' : ''}
        hover:bg-surface-hover cursor-pointer
      `}
    >
      {/* Breakpoint dot */}
      {nodeData.hasBreakpoint && (
        <div className="absolute -left-2 -top-2 w-4 h-4 rounded-full bg-breakpoint shadow-lg" />
      )}

      {/* Header — highlighted background to distinguish from children */}
      <div className={`flex items-center gap-1.5 mb-1 -mx-1.5 px-1.5 py-0.5 rounded ${nameBg}`}>
        {badge && <span className="text-xs">{badge}</span>}
        <span className="font-semibold text-sm text-text truncate">
          {nodeData.label}
        </span>
      </div>

      {/* Child plans/behaviours — clickable with hover tooltip */}
      {nodeData.children && nodeData.children.length > 0 && (
        <div className="space-y-0.5">
          {nodeData.children.map((child: ChildRef) => (
            <div
              key={child.wrapperId}
              className="relative"
              onMouseEnter={(e) => {
                setHoveredChild(child.wrapperId);
                const rect = (e.currentTarget as HTMLElement).getBoundingClientRect();
                setTooltipPos({ x: rect.right + 8, y: rect.top });
                hoveredRef.current = e.currentTarget as HTMLDivElement;
              }}
              onMouseLeave={() => {
                setHoveredChild(null);
                setTooltipPos(null);
                hoveredRef.current = null;
              }}
            >
              <div
                className={`text-xs rounded px-1.5 py-0.5 truncate cursor-pointer transition-colors flex items-center gap-1 ${
                  child.modelType === 'plan'
                    ? 'text-accent bg-accent/10 hover:bg-accent/20'
                    : child.modelType === 'behaviour'
                      ? 'text-entrypoint bg-entrypoint/10 hover:bg-entrypoint/20'
                      : 'text-text-muted bg-bg hover:bg-surface-hover'
                }`}
                onClick={(e) => handleChildClick(child, e)}
              >
                {child.modelType === 'plan' ? (
                  <Network className="w-3 h-3 shrink-0 rotate-90" />
                ) : child.modelType === 'behaviour' ? (
                  <Puzzle className="w-3 h-3 shrink-0" />
                ) : null}
                <span className="truncate flex-1">
                  {child.displayName}
                </span>
                {hoveredChild === child.wrapperId && (
                  <button
                    className="p-0.5 rounded hover:bg-black/10 shrink-0"
                    onClick={(e) => handleEditMapping(child, e)}
                    title="Edit blackboard mapping"
                  >
                    <Pencil className="w-2.5 h-2.5" />
                  </button>
                )}
              </div>

              {/* Hover tooltip showing BB mappings — rendered via portal to escape node stacking context */}
              {hoveredChild === child.wrapperId && tooltipPos && createPortal(
                <div
                  className="bg-surface border border-border rounded-lg shadow-2xl min-w-[220px] max-w-[320px] pointer-events-none"
                  style={{ position: 'fixed', left: tooltipPos.x, top: tooltipPos.y, zIndex: 10000 }}
                >
                  <div className="text-xs font-semibold text-text px-2 py-1.5 border-b border-border">
                    {child.displayName} mappings
                  </div>
                  <MappingTooltip child={child} />
                </div>,
                document.body,
              )}
            </div>
          ))}
        </div>
      )}

      <Handle
        type="target"
        position={Position.Left}
        id="target-left"
        className="!bg-accent !w-2.5 !h-2.5 !border-0"
      />
      {/* Source handles — hidden on terminal states (P0-006: no outgoing transitions) */}
      {!isTerminalType && (
        <>
          <Handle
            type="source"
            position={Position.Right}
            id="source-right"
            className="!bg-accent !w-2.5 !h-2.5 !border-0"
          />
          <Handle
            type="source"
            position={Position.Left}
            id="source-left"
            className="!bg-accent !w-2.5 !h-2.5 !border-0"
          />
          <Handle
            type="source"
            position={Position.Top}
            id="source-top"
            className="!bg-accent !w-2.5 !h-2.5 !border-0"
          />
          <Handle
            type="source"
            position={Position.Bottom}
            id="source-bottom"
            className="!bg-accent !w-2.5 !h-2.5 !border-0"
          />
        </>
      )}
      {/* Extra handles to allow reverse / multi-direction connections */}
      <Handle
        type="target"
        position={Position.Right}
        id="target-right"
        className="!bg-accent !w-2.5 !h-2.5 !border-0"
      />
      <Handle
        type="target"
        position={Position.Top}
        id="target-top"
        className="!bg-accent !w-2.5 !h-2.5 !border-0"
      />
      <Handle
        type="target"
        position={Position.Bottom}
        id="target-bottom"
        className="!bg-accent !w-2.5 !h-2.5 !border-0"
      />
    </div>
  );
}

export const StateNode = memo(StateNodeComponent);
