/**
 * TabBar — horizontal tab strip for open documents.
 *
 * Shows one tab per open plan/behaviour. The active tab is highlighted.
 * Each tab shows dirty indicator and a close button.
 * Toolbar area includes Save, Undo, Redo buttons for the active tab.
 * Save is blocked when P0 validation errors exist on the active document.
 */
import { useState, useCallback } from 'react';
import { X, Save, Undo2, Redo2, AlertCircle, AlertTriangle } from 'lucide-react';
import { useEditorStore } from '@/stores/editor-store';
import { useValidationStore } from '@/stores/validation-store';
import { updatePlan, updateBehaviour } from '@/services';
import type { Plan, Behaviour } from '@/models';

export function TabBar() {
  const tabs = useEditorStore((s) => s.tabs);
  const activeTabId = useEditorStore((s) => s.activeTabId);
  const setActiveTab = useEditorStore((s) => s.setActiveTab);
  const closeTab = useEditorStore((s) => s.closeTab);
  const undo = useEditorStore((s) => s.undo);
  const redo = useEditorStore((s) => s.redo);
  const markSaved = useEditorStore((s) => s.markSaved);
  const getActiveTab = useEditorStore((s) => s.getActiveTab);

  const fileHasErrors = useValidationStore((s) => s.fileHasErrors);
  const getErrorsForFile = useValidationStore((s) => s.getErrorsForFile);

  const active = getActiveTab();
  const canUndo = (active?.undoStack.length ?? 0) > 0;
  const canRedo = (active?.redoStack.length ?? 0) > 0;

  const activeErrors = active ? getErrorsForFile(active.filename) : [];
  const saveBlocked = activeErrors.length > 0;

  const [saveError, setSaveError] = useState<string | null>(null);

  // Dirty-tab close confirmation
  const [pendingCloseId, setPendingCloseId] = useState<string | null>(null);
  const pendingTab = pendingCloseId ? tabs.find((t) => t.id === pendingCloseId) : null;

  const handleCloseTab = useCallback(
    (id: string) => {
      const tab = tabs.find((t) => t.id === id);
      if (tab?.dirty) {
        setPendingCloseId(id);
      } else {
        closeTab(id);
      }
    },
    [tabs, closeTab],
  );

  const confirmClose = useCallback(() => {
    if (pendingCloseId) {
      closeTab(pendingCloseId);
      setPendingCloseId(null);
    }
  }, [pendingCloseId, closeTab]);

  const cancelClose = useCallback(() => {
    setPendingCloseId(null);
  }, []);

  const handleSave = async () => {
    if (!active || !active.dirty) return;

    // Block save if there are P0 validation errors
    if (saveBlocked) {
      setSaveError(
        `Cannot save: ${activeErrors.length} validation error(s). Fix all errors before saving.`,
      );
      // Auto-dismiss after 4 seconds
      setTimeout(() => setSaveError(null), 4000);
      return;
    }

    try {
      setSaveError(null);
      if (active.kind === 'plan') {
        const saved = await updatePlan(active.filename, active.draft as Plan);
        markSaved(active.id, saved);
      } else {
        const saved = await updateBehaviour(active.filename, active.draft as Behaviour);
        markSaved(active.id, saved);
      }
    } catch (err) {
      console.error('Save failed:', err);
      setSaveError(String(err));
      setTimeout(() => setSaveError(null), 4000);
    }
  };

  if (tabs.length === 0) return null;

  return (
    <div className="flex items-center bg-bg border-b border-border min-h-[32px] relative">
      {/* Tab strip */}
      <div className="flex flex-1 overflow-x-auto">
        {tabs.map((tab) => {
          const isActive = tab.id === activeTabId;
          const tabHasErrors = fileHasErrors(tab.filename);
          return (
            <button
              key={tab.id}
              className={`group flex items-center gap-1 px-3 py-1 text-xs border-r border-border whitespace-nowrap transition-colors ${
                isActive
                  ? 'bg-surface text-text border-b-2 border-b-accent'
                  : 'text-text-muted hover:bg-surface-hover hover:text-text'
              }`}
              onClick={() => setActiveTab(tab.id)}
            >
              <span className="w-2 h-2 rounded-full mr-1 shrink-0 bg-accent" />
              <span className="truncate max-w-[120px]">{tab.label}</span>
              {tab.dirty && <span className="text-warning ml-0.5">●</span>}
              {tabHasErrors && (
                <AlertCircle className="w-3 h-3 text-error ml-0.5 shrink-0" />
              )}
              <span
                className="ml-1 p-0.5 rounded hover:bg-error/20 opacity-0 group-hover:opacity-100 transition-opacity"
                onClick={(e) => {
                  e.stopPropagation();
                  handleCloseTab(tab.id);
                }}
              >
                <X className="w-3 h-3" />
              </span>
            </button>
          );
        })}
      </div>

      {/* Toolbar */}
      <div className="flex items-center gap-1 px-2 shrink-0">
        <button
          className="p-1 rounded hover:bg-surface-hover disabled:opacity-30 transition-colors"
          onClick={() => active && undo(active.id)}
          disabled={!canUndo}
          title="Undo (Ctrl+Z)"
        >
          <Undo2 className="w-3.5 h-3.5 text-text-muted" />
        </button>
        <button
          className="p-1 rounded hover:bg-surface-hover disabled:opacity-30 transition-colors"
          onClick={() => active && redo(active.id)}
          disabled={!canRedo}
          title="Redo (Ctrl+Shift+Z)"
        >
          <Redo2 className="w-3.5 h-3.5 text-text-muted" />
        </button>
        <button
          className={`flex items-center gap-1 px-2 py-1 text-xs rounded transition-colors ${
            saveBlocked && active?.dirty
              ? 'bg-error/20 text-error cursor-not-allowed'
              : active?.dirty
                ? 'bg-accent/20 text-accent hover:bg-accent/30'
                : 'text-text-muted opacity-40 cursor-default'
          }`}
          onClick={handleSave}
          disabled={!active?.dirty}
          title={
            saveBlocked
              ? `Save blocked: ${activeErrors.length} validation error(s)`
              : 'Save active tab'
          }
        >
          {saveBlocked && active?.dirty ? (
            <AlertCircle className="w-3.5 h-3.5" />
          ) : (
            <Save className="w-3.5 h-3.5" />
          )}
          {' Save'}
          {saveBlocked && active?.dirty && (
            <span className="ml-0.5 px-1 text-[10px] font-bold rounded-full bg-error text-white leading-tight">
              {activeErrors.length}
            </span>
          )}
        </button>
      </div>

      {/* Save-blocked toast */}
      {saveError && (
        <div className="absolute top-full left-1/2 -translate-x-1/2 mt-1 z-50 max-w-md px-3 py-2 rounded shadow-lg bg-error/90 text-white text-xs animate-fade-in">
          {saveError}
        </div>
      )}

      {/* Unsaved-changes confirmation dialog */}
      {pendingTab && (
        <div className="fixed inset-0 z-50 flex items-center justify-center bg-black/50">
          <div className="bg-surface border border-border rounded-lg shadow-xl w-[360px] flex flex-col">
            <div className="px-4 py-3 border-b border-border flex items-center gap-2">
              <AlertTriangle className="w-4 h-4 text-warning shrink-0" />
              <h3 className="text-sm font-semibold text-text">Unsaved Changes</h3>
            </div>
            <div className="px-4 py-4 text-xs text-text leading-relaxed">
              <span className="font-semibold text-accent">{pendingTab.label}</span>{' '}
              has unsaved changes. Closing will discard all local edits.
            </div>
            <div className="flex items-center justify-end gap-2 px-4 py-3 border-t border-border">
              <button
                className="px-3 py-1.5 text-xs text-text-muted hover:text-text rounded hover:bg-surface-hover transition-colors"
                onClick={cancelClose}
              >
                Cancel
              </button>
              <button
                className="px-3 py-1.5 text-xs rounded bg-error/20 text-error hover:bg-error/30 transition-colors font-medium"
                onClick={confirmClose}
                autoFocus
              >
                Discard &amp; Close
              </button>
            </div>
          </div>
        </div>
      )}
    </div>
  );
}
