/**
 * FileBrowser — tree view of the ALICA etc/ directory.
 *
 * v4 — single "+" button with dropdown, condition entries parsed from .cnd.
 * v5 — right-click context menu with delete, usage warnings, and force-delete.
 */
import { useState, useCallback, useRef, useEffect } from 'react';
import { useQuery, useQueryClient } from '@tanstack/react-query';
import { ChevronRight, ChevronDown, Network, Puzzle, Folder, Plus, Zap, ChevronsUpDown, ChevronsDownUp, Trash2 } from 'lucide-react';
import { getFileTree, getPlan, getBehaviour, getConditions, getTasks, createPlan, createBehaviour } from '@/services';
import { usePlanStore } from '@/stores';
import { useEditorStore } from '@/stores/editor-store';
import type { FileTreeNode } from '@/services';
import { getModelFileType } from '@/models';
import type { ModelFileType } from '@/models';
import { CreateItemModal, DeleteConfirmModal } from '@/components/modals';
import type { DeleteTarget } from '@/components/modals';
import { PALETTE_MIME } from '@/components/palette';
import type { PaletteDragData } from '@/components/palette';

function TreeItem({
  node,
  depth,
  onFileClick,
  onDeleteRequest,
  expandSignal,
}: {
  node: FileTreeNode;
  depth: number;
  onFileClick: (node: FileTreeNode) => void;
  onDeleteRequest: (node: FileTreeNode, rect: DOMRect) => void;
  expandSignal?: { expand: boolean; seq: number } | null;
}) {
  const [expanded, setExpanded] = useState(false);

  // Respond to global expand/collapse signals
  useEffect(() => {
    if (!expandSignal) return;
    setExpanded(expandSignal.expand);
  }, [expandSignal?.seq]);

  if (node.type === 'directory') {
    return (
      <div>
        <button
          className="w-full flex items-center gap-1 px-2 py-1 hover:bg-surface-hover text-sm text-text-muted transition-colors"
          style={{ paddingLeft: `${depth * 16 + 8}px` }}
          onClick={() => setExpanded(!expanded)}
        >
          {expanded ? (
            <ChevronDown className="w-3 h-3 shrink-0" />
          ) : (
            <ChevronRight className="w-3 h-3 shrink-0" />
          )}
          <Folder className="w-3.5 h-3.5 shrink-0 text-accent" />
          <span className="truncate">{node.name}</span>
        </button>
        {expanded &&
          node.children?.map((child) => (
            <TreeItem
              key={child.name}
              node={child}
              depth={depth + 1}
              onFileClick={onFileClick}
              onDeleteRequest={onDeleteRequest}
              expandSignal={expandSignal}
            />
          ))}
      </div>
    );
  }

  const modelType = node.modelType ?? getModelFileType(node.name);
  const isCondition = modelType === 'condition';
  const typeColor = modelType === 'plan' ? 'text-accent' : modelType === 'behaviour' ? 'text-entrypoint' : isCondition ? 'text-warning' : 'text-text-muted';
  const isDraggable = modelType === 'plan' || modelType === 'behaviour' || isCondition;
  const isDeletable = modelType === 'plan' || modelType === 'behaviour' || isCondition;

  const [showCtxMenu, setShowCtxMenu] = useState(false);
  const [ctxMenuPos, setCtxMenuPos] = useState({ x: 0, y: 0 });
  const ctxMenuRef = useRef<HTMLDivElement>(null);

  // Close context menu on outside click
  useEffect(() => {
    if (!showCtxMenu) return;
    const handler = (e: MouseEvent) => {
      if (ctxMenuRef.current && !ctxMenuRef.current.contains(e.target as Node)) {
        setShowCtxMenu(false);
      }
    };
    document.addEventListener('mousedown', handler);
    return () => document.removeEventListener('mousedown', handler);
  }, [showCtxMenu]);

  const handleContextMenu = (e: React.MouseEvent) => {
    if (!isDeletable) return;
    e.preventDefault();
    e.stopPropagation();
    setCtxMenuPos({ x: e.clientX, y: e.clientY });
    setShowCtxMenu(true);
  };

  const handleDragStart = (e: React.DragEvent) => {
    if (!isDraggable) return;
    const data: PaletteDragData = {
      source: 'palette',
      kind: isCondition ? 'condition' : (modelType as 'plan' | 'behaviour'),
      filename: isCondition ? (node.cndFile ?? node.name) : node.name,
      label: node.name.replace(/\.(pml|beh|cnd)$/, ''),
      ...(isCondition && node.conditionId ? { conditionId: node.conditionId } : {}),
    };
    e.dataTransfer.setData(PALETTE_MIME, JSON.stringify(data));
    e.dataTransfer.effectAllowed = 'copy';
  };

  return (
    <div className="relative">
      <button
        className={`w-full flex items-center gap-1 px-2 py-1 hover:bg-surface-hover text-sm transition-colors ${
          isDraggable ? 'cursor-grab active:cursor-grabbing' : ''
        }`}
        style={{ paddingLeft: `${depth * 16 + 8}px` }}
        onClick={() => onFileClick(node)}
        onContextMenu={handleContextMenu}
        draggable={isDraggable}
        onDragStart={handleDragStart}
      >
        {modelType === 'plan' ? (
          <Network className={`w-3.5 h-3.5 shrink-0 rotate-90 ${typeColor}`} />
        ) : modelType === 'behaviour' ? (
          <Puzzle className={`w-3.5 h-3.5 shrink-0 ${typeColor}`} />
        ) : isCondition ? (
          <Zap className={`w-3.5 h-3.5 shrink-0 ${typeColor}`} />
        ) : (
          <Network className={`w-3.5 h-3.5 shrink-0 rotate-90 ${typeColor}`} />
        )}
        <span className="truncate text-text">{node.name}</span>
      </button>

      {/* Context menu */}
      {showCtxMenu && (
        <div
          ref={ctxMenuRef}
          className="fixed bg-surface border border-border rounded shadow-lg z-50 min-w-[140px] py-1"
          style={{ left: ctxMenuPos.x, top: ctxMenuPos.y }}
        >
          <button
            className="w-full text-left px-3 py-1.5 text-xs text-error hover:bg-surface-hover flex items-center gap-2 transition-colors"
            onClick={() => {
              setShowCtxMenu(false);
              const btn = ctxMenuRef.current?.parentElement?.querySelector('button') as HTMLElement | null;
              const rect = btn?.getBoundingClientRect() ?? new DOMRect(ctxMenuPos.x, ctxMenuPos.y, 0, 0);
              onDeleteRequest(node, rect);
            }}
          >
            <Trash2 className="w-3 h-3" />
            Delete
          </button>
        </div>
      )}
    </div>
  );
}

export function FileBrowser() {
  const openTab = useEditorStore((s) => s.openTab);
  const closeTab = useEditorStore((s) => s.closeTab);
  const setConditionRepository = usePlanStore((s) => s.setConditionRepository);
  const setTaskRepository = usePlanStore((s) => s.setTaskRepository);
  const queryClient = useQueryClient();

  const [createKind, setCreateKind] = useState<'plan' | 'behaviour' | null>(null);
  const [deleteTarget, setDeleteTarget] = useState<DeleteTarget | null>(null);
  const [showAddMenu, setShowAddMenu] = useState(false);
  const addMenuRef = useRef<HTMLDivElement>(null);

  // Global expand/collapse signal: null=no signal, true=expand, false=collapse
  // Toggled via a counter so repeated clicks re-fire the effect
  const [expandSignal, setExpandSignal] = useState<{ expand: boolean; seq: number } | null>(null);
  const expandAll = useCallback(() => setExpandSignal((prev) => ({ expand: true, seq: (prev?.seq ?? 0) + 1 })), []);
  const collapseAll = useCallback(() => setExpandSignal((prev) => ({ expand: false, seq: (prev?.seq ?? 0) + 1 })), []);

  // Close the add-menu on outside click
  useEffect(() => {
    if (!showAddMenu) return;
    const handler = (e: MouseEvent) => {
      if (addMenuRef.current && !addMenuRef.current.contains(e.target as Node)) {
        setShowAddMenu(false);
      }
    };
    document.addEventListener('mousedown', handler);
    return () => document.removeEventListener('mousedown', handler);
  }, [showAddMenu]);

  const { data: fileTree, isLoading } = useQuery({
    queryKey: ['fileTree'],
    queryFn: getFileTree,
  });

  // Pre-fetch conditions and tasks on mount
  useQuery({
    queryKey: ['conditions'],
    queryFn: async () => {
      const repo = await getConditions();
      setConditionRepository(repo);
      return repo;
    },
  });

  useQuery({
    queryKey: ['tasks'],
    queryFn: async () => {
      const repo = await getTasks();
      setTaskRepository(repo);
      return repo;
    },
  });

  const handleFileClick = useCallback(
    async (node: FileTreeNode) => {
      const modelType = getModelFileType(node.name);
      if (modelType === 'plan') {
        try {
          const plan = await getPlan(node.name);
          openTab('plan', node.name, plan.name, plan);
        } catch (err) {
          console.error('Failed to load plan:', err);
        }
      } else if (modelType === 'behaviour') {
        try {
          const beh = await getBehaviour(node.name);
          openTab('behaviour', node.name, beh.name, beh);
        } catch (err) {
          console.error('Failed to load behaviour:', err);
        }
      }
    },
    [openTab],
  );

  const handleCreate = useCallback(
    async (name: string, masterPlan?: boolean) => {
      try {
        if (createKind === 'plan') {
          const plan = await createPlan(name, masterPlan);
          const filename = `${name}.pml`;
          openTab('plan', filename, plan.name, plan);
        } else if (createKind === 'behaviour') {
          const beh = await createBehaviour(name);
          const filename = `${name}.beh`;
          openTab('behaviour', filename, beh.name, beh);
        }
        setCreateKind(null);
        // Refresh file tree and plan/behaviour lists
        queryClient.invalidateQueries({ queryKey: ['fileTree'] });
        queryClient.invalidateQueries({ queryKey: ['plans'] });
        queryClient.invalidateQueries({ queryKey: ['behaviours'] });
      } catch (err) {
        console.error('Failed to create:', err);
        // Re-throw so the modal can display the error
        throw err;
      }
    },
    [createKind, openTab, queryClient],
  );

  const handleDeleteRequest = useCallback(
    (node: FileTreeNode, _rect: DOMRect) => {
      const modelType = (node.modelType ?? getModelFileType(node.name)) as ModelFileType;
      if (!modelType || (modelType !== 'plan' && modelType !== 'behaviour' && modelType !== 'condition')) return;

      const target: DeleteTarget = {
        name: node.name.replace(/\.(pml|beh|cnd)$/, ''),
        filename: node.modelType === 'condition' ? (node.cndFile ?? node.name) : node.name,
        modelType,
        ...(modelType === 'condition' && node.conditionId ? { conditionId: node.conditionId } : {}),
      };
      setDeleteTarget(target);
    },
    [],
  );

  const handleDeleted = useCallback(() => {
    if (deleteTarget) {
      // Close the tab if it was open (for plans/behaviours — conditions don't open tabs)
      if (deleteTarget.modelType === 'plan' || deleteTarget.modelType === 'behaviour') {
        closeTab(deleteTarget.filename);
      }
    }
    setDeleteTarget(null);
    // Refresh all relevant queries
    queryClient.invalidateQueries({ queryKey: ['fileTree'] });
    queryClient.invalidateQueries({ queryKey: ['plans'] });
    queryClient.invalidateQueries({ queryKey: ['behaviours'] });
    queryClient.invalidateQueries({ queryKey: ['conditions'] });
  }, [deleteTarget, closeTab, queryClient]);

  return (
    <div className="h-full flex flex-col bg-surface border-r border-border">
      <div className="px-3 py-2 border-b border-border flex items-center justify-between">
        <h2 className="text-xs font-semibold text-text-muted uppercase tracking-wider">
          Files
        </h2>
        <div className="flex items-center gap-1">
          <button
            className="p-0.5 rounded hover:bg-surface-hover text-text-muted hover:text-text transition-colors"
            onClick={expandAll}
            title="Expand all"
          >
            <ChevronsUpDown className="w-3.5 h-3.5" />
          </button>
          <button
            className="p-0.5 rounded hover:bg-surface-hover text-text-muted hover:text-text transition-colors"
            onClick={collapseAll}
            title="Collapse all"
          >
            <ChevronsDownUp className="w-3.5 h-3.5" />
          </button>
          <div className="relative" ref={addMenuRef}>
          <button
            className="p-0.5 rounded hover:bg-surface-hover text-text-muted hover:text-text transition-colors"
            onClick={() => setShowAddMenu((v) => !v)}
            title="Create new item"
          >
            <Plus className="w-3.5 h-3.5" />
          </button>
          {showAddMenu && (
            <div className="absolute right-0 top-full mt-1 bg-surface border border-border rounded shadow-lg z-40 min-w-[140px] py-1">
              <button
                className="w-full text-left px-3 py-1.5 text-xs text-text hover:bg-surface-hover flex items-center gap-2 transition-colors"
                onClick={() => { setCreateKind('plan'); setShowAddMenu(false); }}
              >
                <Network className="w-3 h-3 text-accent rotate-90" />
                New Plan
              </button>
              <button
                className="w-full text-left px-3 py-1.5 text-xs text-text hover:bg-surface-hover flex items-center gap-2 transition-colors"
                onClick={() => { setCreateKind('behaviour'); setShowAddMenu(false); }}
              >
                <Puzzle className="w-3 h-3 text-entrypoint" />
                New Behaviour
              </button>
            </div>
          )}
          </div>
        </div>
      </div>
      <div className="flex-1 overflow-y-auto py-1">
        {isLoading && (
          <div className="px-3 py-4 text-sm text-text-muted">Loading...</div>
        )}
        {fileTree && (
          <TreeItem node={fileTree} depth={0} onFileClick={handleFileClick} onDeleteRequest={handleDeleteRequest} expandSignal={expandSignal} />
        )}
      </div>

      {createKind && (
        <CreateItemModal
          kind={createKind}
          onConfirm={handleCreate}
          onCancel={() => setCreateKind(null)}
        />
      )}

      {deleteTarget && (
        <DeleteConfirmModal
          target={deleteTarget}
          onDeleted={handleDeleted}
          onCancel={() => setDeleteTarget(null)}
        />
      )}
    </div>
  );
}
