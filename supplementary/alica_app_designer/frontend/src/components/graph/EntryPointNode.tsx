/**
 * Custom React Flow node for ALICA entry points.
 */
import { memo } from 'react';
import { Handle, Position } from '@xyflow/react';
import type { NodeProps } from '@xyflow/react';
import type { EntryPointNodeData } from '@/utils';
import { useEditorStore } from '@/stores/editor-store';

function EntryPointNodeComponent({ data }: NodeProps) {
  const nodeData = data as unknown as EntryPointNodeData;
  const selectedEpId = useEditorStore((s) => s.selectedEntryPointId);
  const isSelected = selectedEpId === nodeData.entryPointId;

  return (
    <div className={`rounded-full bg-entrypoint/15 border-2 px-3 py-1.5 min-w-[80px] text-center ${
      isSelected ? 'border-text ring-2 ring-entrypoint' : 'border-entrypoint'
    }`}>
      <div className="text-xs font-semibold text-entrypoint">
        {nodeData.label || '▶ Entry'}
      </div>
      <Handle
        type="source"
        position={Position.Right}
        className="!bg-entrypoint !w-2 !h-2 !border-0"
      />
    </div>
  );
}

export const EntryPointNode = memo(EntryPointNodeComponent);
