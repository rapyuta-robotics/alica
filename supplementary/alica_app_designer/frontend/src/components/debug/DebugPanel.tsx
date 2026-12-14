/**
 * DebugPanel — debug session controls, breakpoint list, blackboard viewer.
 */
import {
  Play,
  Pause,
  SkipForward,
  Plug,
  Unplug,
  Circle,
  Trash2,
} from 'lucide-react';
import { useDebugStore } from '@/stores';
import { debugClient } from '@/services';
import type { BlackboardValue, RunningPlanSnapshot } from '@/models';

function ControlButtons() {
  const status = useDebugStore((s) => s.status);

  return (
    <div className="flex items-center gap-1">
      {status === 'disconnected' && (
        <button
          className="flex items-center gap-1 px-2 py-1 text-xs bg-accent/20 text-accent rounded hover:bg-accent/30 transition-colors"
          onClick={() => debugClient.attach()}
        >
          <Plug className="w-3 h-3" /> Attach
        </button>
      )}
      {status !== 'disconnected' && (
        <>
          <button
            className="flex items-center gap-1 px-2 py-1 text-xs bg-error/20 text-error rounded hover:bg-error/30 transition-colors"
            onClick={() => debugClient.detach()}
          >
            <Unplug className="w-3 h-3" /> Detach
          </button>
          {status === 'attached' && (
            <button
              className="flex items-center gap-1 px-2 py-1 text-xs bg-warning/20 text-warning rounded hover:bg-warning/30 transition-colors"
              onClick={() => debugClient.pause()}
            >
              <Pause className="w-3 h-3" /> Pause
            </button>
          )}
          {status === 'paused' && (
            <>
              <button
                className="flex items-center gap-1 px-2 py-1 text-xs bg-success/20 text-success rounded hover:bg-success/30 transition-colors"
                onClick={() => debugClient.resume()}
              >
                <Play className="w-3 h-3" /> Resume
              </button>
              <button
                className="flex items-center gap-1 px-2 py-1 text-xs bg-accent/20 text-accent rounded hover:bg-accent/30 transition-colors"
                onClick={() => debugClient.step()}
              >
                <SkipForward className="w-3 h-3" /> Step
              </button>
            </>
          )}
        </>
      )}
    </div>
  );
}

function BreakpointList() {
  const breakpoints = useDebugStore((s) => s.breakpoints);

  if (breakpoints.length === 0) {
    return <div className="text-xs text-text-muted italic">No breakpoints set</div>;
  }

  return (
    <div className="space-y-0.5">
      {breakpoints.map((bp) => (
        <div key={bp.id} className="flex items-center gap-1.5 text-xs">
          <Circle className="w-2.5 h-2.5 text-breakpoint fill-breakpoint" />
          <span className="text-text-muted">{bp.type === 'state_entry' ? 'State' : 'Trans'}</span>
          <span className="text-text font-mono truncate">#{bp.targetId.slice(-8)}</span>
          <button
            className="ml-auto text-text-muted hover:text-error transition-colors"
            onClick={() => debugClient.clearBreakpoint(bp.id)}
          >
            <Trash2 className="w-3 h-3" />
          </button>
        </div>
      ))}
    </div>
  );
}

function BlackboardViewer() {
  const values = useDebugStore((s) => s.blackboardValues);

  if (!values) {
    return (
      <div className="text-xs text-text-muted italic">
        Select a running plan to view its blackboard
      </div>
    );
  }

  return (
    <table className="w-full text-xs">
      <thead>
        <tr className="text-text-muted border-b border-border">
          <th className="text-left py-1 pr-2">Key</th>
          <th className="text-left py-1 pr-2">Type</th>
          <th className="text-left py-1">Value</th>
        </tr>
      </thead>
      <tbody>
        {values.map((v: BlackboardValue) => (
          <tr key={v.key} className="border-b border-border/50">
            <td className="py-1 pr-2 font-mono text-accent">{v.key}</td>
            <td className="py-1 pr-2 text-text-muted">{v.type}</td>
            <td className="py-1 text-text font-mono truncate max-w-[120px]">
              {JSON.stringify(v.value)}
            </td>
          </tr>
        ))}
      </tbody>
    </table>
  );
}

function PlanTreeView() {
  const snapshot = useDebugStore((s) => s.currentSnapshot);
  const selectRunningPlan = useDebugStore((s) => s.selectRunningPlan);
  const selectedId = useDebugStore((s) => s.selectedRunningPlanId);

  if (!snapshot?.root) {
    return <div className="text-xs text-text-muted italic">No plan tree available</div>;
  }

  function renderNode(node: RunningPlanSnapshot, depth: number) {
    const isSelected = node.id === selectedId;
    const statusColor =
      node.status === 'running'
        ? 'text-success'
        : node.status === 'success'
          ? 'text-accent'
          : 'text-error';

    return (
      <div key={node.id}>
        <button
          className={`w-full text-left flex items-center gap-1 px-1 py-0.5 text-xs rounded transition-colors ${
            isSelected ? 'bg-accent/20' : 'hover:bg-surface-hover'
          }`}
          style={{ paddingLeft: `${depth * 12 + 4}px` }}
          onClick={() => {
            selectRunningPlan(node.id);
            debugClient.readBlackboard(node.id);
          }}
        >
          <span className={`${statusColor}`}>●</span>
          <span className="text-text truncate">{node.planName}</span>
          {node.stateName && (
            <span className="text-text-muted">: {node.stateName}</span>
          )}
        </button>
        {node.children.map((child) => renderNode(child, depth + 1))}
      </div>
    );
  }

  return <div>{renderNode(snapshot.root, 0)}</div>;
}

export function DebugPanel() {
  const status = useDebugStore((s) => s.status);
  const engineVersion = useDebugStore((s) => s.engineVersion);
  const snapshot = useDebugStore((s) => s.currentSnapshot);

  return (
    <div className="h-full flex flex-col bg-surface border-l border-border">
      <div className="px-3 py-2 border-b border-border flex items-center justify-between">
        <h2 className="text-xs font-semibold text-text-muted uppercase tracking-wider">
          Debug
        </h2>
        <div className="flex items-center gap-2">
          <span
            className={`w-2 h-2 rounded-full ${
              status === 'attached'
                ? 'bg-success'
                : status === 'paused'
                  ? 'bg-warning animate-pulse'
                  : status === 'connecting'
                    ? 'bg-accent animate-pulse'
                    : 'bg-text-muted'
            }`}
          />
          <span className="text-[10px] text-text-muted capitalize">{status}</span>
        </div>
      </div>

      <div className="flex-1 overflow-y-auto p-3 space-y-4">
        {/* Controls */}
        <div>
          <h3 className="text-xs font-semibold text-text-muted mb-2">Controls</h3>
          <ControlButtons />
          {engineVersion && (
            <div className="text-[10px] text-text-muted mt-1">
              Engine: {engineVersion}
            </div>
          )}
          {snapshot && (
            <div className="text-[10px] text-text-muted">
              Tick: {snapshot.tick}
            </div>
          )}
        </div>

        {/* Breakpoints */}
        <div>
          <h3 className="text-xs font-semibold text-text-muted mb-2">Breakpoints</h3>
          <BreakpointList />
        </div>

        {/* Plan Tree */}
        {status !== 'disconnected' && (
          <div>
            <h3 className="text-xs font-semibold text-text-muted mb-2">Plan Tree</h3>
            <PlanTreeView />
          </div>
        )}

        {/* Blackboard */}
        {status !== 'disconnected' && (
          <div>
            <h3 className="text-xs font-semibold text-text-muted mb-2">Blackboard</h3>
            <BlackboardViewer />
          </div>
        )}
      </div>
    </div>
  );
}
