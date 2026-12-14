/**
 * WarningsPanel — bottom/right panel showing all P0 validation warnings
 * across the project. Clicking a warning navigates to the offending plan
 * or behaviour and selects the relevant element.
 *
 * Warnings are grouped by file (plan/behaviour) and each group is
 * collapsible. The currently active tab's warnings appear first, separated
 * from the rest by a visual divider.
 */
import { useMemo, useState, useCallback } from 'react';
import { AlertTriangle, AlertCircle, FileText, ExternalLink, ChevronRight, ChevronDown, ChevronsUpDown, ChevronsDownUp } from 'lucide-react';
import { useValidationStore } from '@/stores/validation-store';
import { useEditorStore } from '@/stores/editor-store';
import { getPlan, getBehaviour } from '@/services';
import type { ValidationWarning } from '@/utils/validation';

// ---------------------------------------------------------------------------
// Single warning row
// ---------------------------------------------------------------------------
function WarningRow({ warning }: { warning: ValidationWarning }) {
  const openTab = useEditorStore((s) => s.openTab);
  const setActiveTab = useEditorStore((s) => s.setActiveTab);
  const selectState = useEditorStore((s) => s.selectState);
  const selectTransition = useEditorStore((s) => s.selectTransition);
  const tabs = useEditorStore((s) => s.tabs);

  const handleClick = async () => {
    // 1. Open the file (or activate existing tab)
    const existingTab = tabs.find((t) => t.filename === warning.filename);
    if (existingTab) {
      setActiveTab(existingTab.id);
    } else {
      // Load and open
      try {
        if (warning.filename.endsWith('.pml')) {
          const plan = await getPlan(warning.filename);
          openTab('plan', warning.filename, plan.name, plan);
        } else if (warning.filename.endsWith('.beh')) {
          const beh = await getBehaviour(warning.filename);
          openTab('behaviour', warning.filename, beh.name, beh);
        }
      } catch (err) {
        console.error('Failed to open file for warning:', err);
        return;
      }
    }

    // 2. Select the element within the plan
    if (warning.elementId) {
      if (warning.elementKind === 'state' || warning.elementKind === 'entryPoint') {
        selectState(warning.elementId);
      } else if (warning.elementKind === 'transition') {
        selectTransition(warning.elementId);
      }
    }
  };

  const isError = warning.severity === 'error';

  return (
    <button
      className="w-full flex items-start gap-2 px-3 py-2 text-left hover:bg-surface-hover transition-colors border-b border-border/50"
      onClick={handleClick}
      title={`Click to navigate to ${warning.filename}`}
    >
      {isError ? (
        <AlertCircle className="w-3.5 h-3.5 text-error shrink-0 mt-0.5" />
      ) : (
        <AlertTriangle className="w-3.5 h-3.5 text-warning shrink-0 mt-0.5" />
      )}
      <div className="flex-1 min-w-0">
        <div className="flex items-center gap-1.5 mb-0.5">
          <span
            className={`text-[10px] font-mono px-1 rounded ${
              isError ? 'bg-error/20 text-error' : 'bg-warning/20 text-warning'
            }`}
          >
            {warning.ruleId}
          </span>
          <span className="text-xs text-text-muted truncate">{warning.ruleTitle}</span>
        </div>
        <div className="text-xs text-text leading-relaxed">{warning.message}</div>
        <div className="flex items-center gap-1 mt-0.5 text-[10px] text-text-muted">
          <FileText className="w-2.5 h-2.5" />
          <span className="truncate">{warning.filename}</span>
          <ExternalLink className="w-2.5 h-2.5 ml-auto shrink-0" />
        </div>
      </div>
    </button>
  );
}

// ---------------------------------------------------------------------------
// Collapsible file group
// ---------------------------------------------------------------------------
function WarningGroup({
  filename,
  fileWarnings,
  isExpanded,
  onToggle,
  isActiveFile,
}: {
  filename: string;
  fileWarnings: ValidationWarning[];
  isExpanded: boolean;
  onToggle: () => void;
  isActiveFile: boolean;
}) {
  const errorCount = fileWarnings.filter((w) => w.severity === 'error').length;
  const warnCount = fileWarnings.length - errorCount;

  return (
    <div>
      <button
        className={`w-full px-3 py-1.5 border-b border-border text-[10px] font-semibold uppercase tracking-wider flex items-center gap-1 hover:bg-surface-hover transition-colors cursor-pointer select-none ${
          isActiveFile ? 'bg-accent/10' : 'bg-surface-hover/60'
        }`}
        onClick={onToggle}
        title={isExpanded ? 'Collapse' : 'Expand'}
      >
        {isExpanded ? (
          <ChevronDown className="w-3 h-3 shrink-0 text-text-muted" />
        ) : (
          <ChevronRight className="w-3 h-3 shrink-0 text-text-muted" />
        )}
        <FileText className="w-3 h-3 shrink-0 text-accent" />
        <span className="truncate text-left text-accent">{filename}</span>
        <span className="ml-auto flex items-center gap-1.5 shrink-0">
          {errorCount > 0 && (
            <span className="flex items-center gap-0.5 text-error">
              <AlertCircle className="w-2.5 h-2.5" /> {errorCount}
            </span>
          )}
          {warnCount > 0 && (
            <span className="flex items-center gap-0.5 text-warning">
              <AlertTriangle className="w-2.5 h-2.5" /> {warnCount}
            </span>
          )}
        </span>
      </button>
      {isExpanded &&
        fileWarnings.map((w, i) => (
          <WarningRow key={`${w.ruleId}-${w.elementId ?? ''}-${i}`} warning={w} />
        ))}
    </div>
  );
}

// ---------------------------------------------------------------------------
// Main panel
// ---------------------------------------------------------------------------
export function WarningsPanel() {
  const warnings = useValidationStore((s) => s.warnings);
  const activeTab = useEditorStore((s) => s.tabs.find((t) => t.id === s.activeTabId));
  const activeFilename = activeTab?.filename ?? null;

  // Track expanded state per filename — default is collapsed (folded)
  const [expanded, setExpanded] = useState<Record<string, boolean>>({});
  const toggleGroup = useCallback((filename: string) => {
    setExpanded((prev) => ({ ...prev, [filename]: !prev[filename] }));
  }, []);

  const allFilenames = useMemo(() => {
    const names = new Set<string>();
    for (const w of warnings) names.add(w.filename);
    return names;
  }, [warnings]);

  const expandAll = useCallback(() => {
    const next: Record<string, boolean> = {};
    for (const fn of allFilenames) next[fn] = true;
    setExpanded(next);
  }, [allFilenames]);

  const collapseAll = useCallback(() => {
    setExpanded({});
  }, []);

  const { errors, warningsList } = useMemo(() => {
    const errors = warnings.filter((w) => w.severity === 'error');
    const warningsList = warnings.filter((w) => w.severity === 'warning');
    return { errors, warningsList };
  }, [warnings]);

  const total = warnings.length;

  // Group by file, split into active‐tab group and others
  const { activeGroups, otherGroups } = useMemo(() => {
    const map = new Map<string, ValidationWarning[]>();
    for (const w of warnings) {
      const list = map.get(w.filename) ?? [];
      list.push(w);
      map.set(w.filename, list);
    }

    const activeGroups: [string, ValidationWarning[]][] = [];
    const otherGroups: [string, ValidationWarning[]][] = [];

    for (const entry of map.entries()) {
      if (entry[0] === activeFilename) {
        activeGroups.push(entry);
      } else {
        otherGroups.push(entry);
      }
    }

    return { activeGroups, otherGroups };
  }, [warnings, activeFilename]);

  return (
    <div className="h-full flex flex-col bg-surface border-l border-border">
      {/* Header */}
      <div className="px-3 py-2 border-b border-border flex items-center justify-between">
        <h2 className="text-xs font-semibold text-text-muted uppercase tracking-wider">
          Warnings
        </h2>
        <div className="flex items-center gap-2">
          {total > 0 && (
            <div className="flex items-center gap-0.5">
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
            </div>
          )}
          {errors.length > 0 && (
            <span className="flex items-center gap-0.5 text-[10px] text-error">
              <AlertCircle className="w-3 h-3" /> {errors.length}
            </span>
          )}
          {warningsList.length > 0 && (
            <span className="flex items-center gap-0.5 text-[10px] text-warning">
              <AlertTriangle className="w-3 h-3" /> {warningsList.length}
            </span>
          )}
          {total === 0 && (
            <span className="text-[10px] text-success">All checks pass</span>
          )}
        </div>
      </div>

      {/* List */}
      <div className="flex-1 overflow-y-auto">
        {total === 0 ? (
          <div className="flex flex-col items-center justify-center h-full text-text-muted gap-2">
            <div className="text-2xl">✓</div>
            <div className="text-xs">No validation issues found</div>
          </div>
        ) : (
          <>
            {/* Active tab warnings first */}
            {activeGroups.map(([filename, fileWarnings]) => (
              <WarningGroup
                key={filename}
                filename={filename}
                fileWarnings={fileWarnings}
                isExpanded={expanded[filename] !== undefined ? expanded[filename] : true}
                onToggle={() => toggleGroup(filename)}
                isActiveFile
              />
            ))}

            {/* Separator between active file and other files */}
            {activeGroups.length > 0 && otherGroups.length > 0 && (
              <div className="flex items-center gap-2 px-3 py-2 border-y border-border bg-bg">
                <div className="flex-1 border-t border-text-muted/30" />
                <span className="text-[9px] text-text-muted font-semibold uppercase tracking-widest shrink-0">
                  Other files
                </span>
                <div className="flex-1 border-t border-text-muted/30" />
              </div>
            )}

            {/* Other file warnings */}
            {otherGroups.map(([filename, fileWarnings]) => (
              <WarningGroup
                key={filename}
                filename={filename}
                fileWarnings={fileWarnings}
                isExpanded={!!expanded[filename]}
                onToggle={() => toggleGroup(filename)}
                isActiveFile={false}
              />
            ))}
          </>
        )}
      </div>
    </div>
  );
}
