/**
 * Palette — small movable panel with draggable ellipse icons for creating
 * graph elements.  Drag data is communicated via dataTransfer with MIME
 * "application/alica-palette".
 */
import { useRef, useState, useCallback, useEffect } from 'react';
import { GripVertical } from 'lucide-react';

export type PaletteItemKind =
  | 'State'
  | 'SuccessState'
  | 'FailureState'
  | 'EntryPoint';

export interface PaletteDragData {
  source: 'palette';
  kind: PaletteItemKind | 'plan' | 'behaviour' | 'condition';
  /** For plan/behaviour drops, this is the filename */
  filename?: string;
  label?: string;
  /** For condition drops, this is the condition ID */
  conditionId?: string;
}

export const PALETTE_MIME = 'application/alica-palette';

/* ── Ellipse icon (SVG) ────────────────────────────────── */

function EllipseIcon({ fill }: { fill: string }) {
  return (
    <svg width="28" height="20" viewBox="0 0 28 20" className="shrink-0">
      {/* outer ring — uses border colour for visibility on white bg */}
      <ellipse cx="14" cy="10" rx="13" ry="9" fill="var(--color-border)" />
      {/* coloured inner ellipse */}
      <ellipse cx="14" cy="10" rx="10" ry="7" fill={fill} />
    </svg>
  );
}

/* ── A single draggable palette button ─────────────────── */

function DraggableIcon({
  kind,
  label,
  fill,
}: {
  kind: PaletteDragData['kind'];
  label: string;
  fill: string;
}) {
  const onDragStart = (e: React.DragEvent) => {
    const data: PaletteDragData = { source: 'palette', kind, label };
    e.dataTransfer.setData(PALETTE_MIME, JSON.stringify(data));
    e.dataTransfer.effectAllowed = 'copy';
  };

  return (
    <div
      draggable
      onDragStart={onDragStart}
      title={label}
      className="p-1 rounded cursor-grab active:cursor-grabbing hover:bg-surface-hover transition-colors flex items-center justify-center"
    >
      <EllipseIcon fill={fill} />
    </div>
  );
}

/* ── Movable palette panel ─────────────────────────────── */

export function Palette() {
  const panelRef = useRef<HTMLDivElement>(null);
  const [pos, setPos] = useState({ x: 16, y: 16 });
  const dragging = useRef(false);
  const offset = useRef({ x: 0, y: 0 });

  const onPointerDown = useCallback((e: React.PointerEvent) => {
    // Only start drag from the grip handle
    if (!(e.target as HTMLElement).closest('[data-palette-grip]')) return;
    dragging.current = true;
    offset.current = {
      x: e.clientX - pos.x,
      y: e.clientY - pos.y,
    };
    (e.target as HTMLElement).setPointerCapture(e.pointerId);
    e.preventDefault();
  }, [pos]);

  const onPointerMove = useCallback((e: React.PointerEvent) => {
    if (!dragging.current) return;
    setPos({
      x: e.clientX - offset.current.x,
      y: e.clientY - offset.current.y,
    });
  }, []);

  const onPointerUp = useCallback(() => {
    dragging.current = false;
  }, []);

  /* Clamp position so the panel stays within the viewport */
  useEffect(() => {
    const el = panelRef.current;
    if (!el) return;
    const rect = el.getBoundingClientRect();
    const maxX = window.innerWidth - rect.width;
    const maxY = window.innerHeight - rect.height;
    setPos((p) => ({
      x: Math.max(0, Math.min(p.x, maxX)),
      y: Math.max(0, Math.min(p.y, maxY)),
    }));
  }, [pos.x, pos.y]);

  return (
    <div
      ref={panelRef}
      onPointerDown={onPointerDown}
      onPointerMove={onPointerMove}
      onPointerUp={onPointerUp}
      style={{ left: pos.x, top: pos.y }}
      className="absolute z-50 flex items-center gap-0.5 rounded-lg bg-surface border border-border shadow-lg select-none px-1 py-0.5"
    >
      {/* Drag grip */}
      <div data-palette-grip="" className="cursor-move p-0.5 text-text-muted hover:text-text">
        <GripVertical className="w-3.5 h-3.5" />
      </div>

      <DraggableIcon kind="State"        label="State"         fill="#111111" /* black */ />
      <DraggableIcon kind="SuccessState" label="Success State"  fill="#16a34a" /* green-600 */ />
      <DraggableIcon kind="FailureState" label="Failure State"  fill="#dc2626" /* red-600 */   />
    </div>
  );
}
