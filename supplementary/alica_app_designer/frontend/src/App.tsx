/**
 * App — root layout with sidebar, palette, graph canvas, inspector, debug panel,
 * and warnings panel. Uses the multi-tab editor store for document management.
 */
import { useEffect, useState } from 'react';
import { PlanGraphCanvas } from './components/graph';
import { FileBrowser } from './components/sidebar';
import { InspectorPanel } from './components/inspector';
import { DebugPanel } from './components/debug';
import { WarningsPanel } from './components/warnings';
import { TabBar } from './components/navigation';
import { Palette } from './components/palette';
import { useEditorStore } from './stores/editor-store';
import { useValidationStore } from './stores/validation-store';
import { Bug, PanelLeft, PanelRight, AlertTriangle } from 'lucide-react';

type RightPanel = 'inspector' | 'debug' | 'warnings';

export default function App() {
  const [sidebarOpen, setSidebarOpen] = useState(true);
  const [rightPanel, setRightPanel] = useState<RightPanel>('inspector');
  const [rightPanelOpen, setRightPanelOpen] = useState(true);
  const [transitionMode, setTransitionMode] = useState(false);

  const activeTab = useEditorStore((s) => s.tabs.find((t) => t.id === s.activeTabId));
  const tabs = useEditorStore((s) => s.tabs);
  const restoreDrafts = useEditorStore((s) => s.restoreDrafts);
  const undo = useEditorStore((s) => s.undo);
  const redo = useEditorStore((s) => s.redo);
  const activeTabId = useEditorStore((s) => s.activeTabId);
  const runValidation = useValidationStore((s) => s.runValidation);
  const loadAndValidateProject = useValidationStore((s) => s.loadAndValidateProject);
  const projectLoaded = useValidationStore((s) => s.projectLoaded);
  const warningCount = useValidationStore((s) => s.warnings.length);
  const errorCount = useValidationStore((s) => s.warnings.filter((w) => w.severity === 'error').length);

  // Restore drafts from localStorage on mount
  useEffect(() => {
    restoreDrafts();
  }, [restoreDrafts]);

  // Global keyboard shortcuts: Ctrl+Z = undo, Ctrl+Shift+Z / Ctrl+Y = redo
  useEffect(() => {
    const handler = (e: KeyboardEvent) => {
      const mod = e.ctrlKey || e.metaKey;
      if (!mod || !activeTabId) return;

      if (e.key === 'z' && !e.shiftKey) {
        e.preventDefault();
        undo(activeTabId);
      } else if ((e.key === 'z' && e.shiftKey) || e.key === 'y') {
        e.preventDefault();
        redo(activeTabId);
      }
    };
    window.addEventListener('keydown', handler);
    return () => window.removeEventListener('keydown', handler);
  }, [activeTabId, undo, redo]);

  // Load all project plans/behaviours and validate on mount
  useEffect(() => {
    loadAndValidateProject();
  }, [loadAndValidateProject]);

  // Re-run validation whenever any tab's draft changes (merges with project docs)
  useEffect(() => {
    if (!projectLoaded) return;
    const docs = tabs.map((t) => ({
      filename: t.filename,
      kind: t.kind,
      draft: t.draft,
    }));
    runValidation(docs);
  }, [tabs, runValidation, projectLoaded]);

  return (
    <div className="flex flex-col h-screen w-screen overflow-hidden">
      {/* Top toolbar */}
      <header className="flex items-center justify-between px-3 py-1.5 bg-bg border-b border-border">
        <div className="flex items-center gap-2">
          <button
            className="p-1 rounded hover:bg-surface-hover transition-colors"
            onClick={() => setSidebarOpen(!sidebarOpen)}
            title="Toggle file browser"
          >
            <PanelLeft className="w-4 h-4 text-text-muted" />
          </button>
          <span className="text-sm font-semibold text-text">ALICA Designer</span>
        </div>
        <div className="flex items-center gap-1">
          <button
            className={`px-2 py-1 text-xs rounded transition-colors ${
              rightPanel === 'inspector' && rightPanelOpen
                ? 'bg-accent/20 text-accent'
                : 'text-text-muted hover:bg-surface-hover'
            }`}
            onClick={() => {
              if (rightPanel === 'inspector' && rightPanelOpen) {
                setRightPanelOpen(false);
              } else {
                setRightPanel('inspector');
                setRightPanelOpen(true);
              }
            }}
          >
            Inspector
          </button>
          <button
            className={`flex items-center gap-1 px-2 py-1 text-xs rounded transition-colors ${
              rightPanel === 'debug' && rightPanelOpen
                ? 'bg-accent/20 text-accent'
                : 'text-text-muted hover:bg-surface-hover'
            }`}
            onClick={() => {
              if (rightPanel === 'debug' && rightPanelOpen) {
                setRightPanelOpen(false);
              } else {
                setRightPanel('debug');
                setRightPanelOpen(true);
              }
            }}
          >
            <Bug className="w-3 h-3" /> Debug
          </button>
          <button
            className={`flex items-center gap-1 px-2 py-1 text-xs rounded transition-colors ${
              rightPanel === 'warnings' && rightPanelOpen
                ? 'bg-accent/20 text-accent'
                : 'text-text-muted hover:bg-surface-hover'
            }`}
            onClick={() => {
              if (rightPanel === 'warnings' && rightPanelOpen) {
                setRightPanelOpen(false);
              } else {
                setRightPanel('warnings');
                setRightPanelOpen(true);
              }
            }}
          >
            <AlertTriangle className="w-3 h-3" /> Warnings
            {errorCount > 0 && (
              <span className="ml-0.5 px-1 py-0 text-[10px] font-bold rounded-full bg-error text-white leading-tight">
                {errorCount}
              </span>
            )}
            {errorCount === 0 && warningCount > 0 && (
              <span className="ml-0.5 px-1 py-0 text-[10px] font-bold rounded-full bg-warning text-white leading-tight">
                {warningCount}
              </span>
            )}
          </button>
          <button
            className="p-1 rounded hover:bg-surface-hover transition-colors"
            onClick={() => setRightPanelOpen(!rightPanelOpen)}
            title="Toggle right panel"
          >
            <PanelRight className="w-4 h-4 text-text-muted" />
          </button>
        </div>
      </header>

      {/* Tab bar with save / undo / redo */}
      <TabBar />

      {/* Main content area */}
      <div className="flex flex-1 overflow-hidden relative">
        {/* Left sidebar: file browser */}
        {sidebarOpen && (
          <div className="w-56 shrink-0">
            <FileBrowser />
          </div>
        )}

        {/* Palette (only when a plan tab is active) — floating movable panel */}
        {activeTab?.kind === 'plan' && (
          <Palette />
        )}

        {/* Graph canvas */}
        <div className="flex-1 relative">
          <PlanGraphCanvas
            transitionMode={transitionMode}
            setTransitionMode={setTransitionMode}
          />
        </div>

        {/* Right panel */}
        {rightPanelOpen && (
          <div className="w-72 shrink-0">
            {rightPanel === 'inspector' ? (
              <InspectorPanel />
            ) : rightPanel === 'debug' ? (
              <DebugPanel />
            ) : (
              <WarningsPanel />
            )}
          </div>
        )}
      </div>
    </div>
  );
}
