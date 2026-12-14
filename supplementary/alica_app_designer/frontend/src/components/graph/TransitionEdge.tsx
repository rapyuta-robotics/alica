/**
 * Custom React Flow edge for ALICA transitions.
 *
 * When `pointsWeb` waypoints are present (populated by auto-layout), the edge
 * is rendered as a smooth Catmull-Rom spline routed through those points so
 * transitions don't clip through intermediate nodes.  Without waypoints the
 * component falls back to the standard bezier path.
 */
import { memo } from 'react';
import {
  BaseEdge,
  EdgeLabelRenderer,
  getBezierPath,
} from '@xyflow/react';
import type { EdgeProps } from '@xyflow/react';
import type { TransitionEdgeData } from '@/utils';

// ---------------------------------------------------------------------------
// Catmull-Rom spline → SVG cubic-bezier path
// ---------------------------------------------------------------------------

interface Pt {
  x: number;
  y: number;
}

/**
 * Build an SVG `d` attribute string that draws a smooth curve through every
 * point in `pts` using uniform Catmull-Rom → cubic Bézier conversion.
 *
 * The tension factor `t = 1/6` produces a visually smooth curve that is
 * guaranteed to pass through each given point.
 */
function buildSmoothPath(pts: Pt[]): string {
  if (pts.length < 2) return '';
  if (pts.length === 2) {
    return `M ${pts[0].x} ${pts[0].y} L ${pts[1].x} ${pts[1].y}`;
  }

  const T = 1 / 6; // Catmull-Rom tension
  let d = `M ${pts[0].x} ${pts[0].y}`;

  for (let i = 0; i < pts.length - 1; i++) {
    const p0 = pts[Math.max(0, i - 1)];
    const p1 = pts[i];
    const p2 = pts[i + 1];
    const p3 = pts[Math.min(pts.length - 1, i + 2)];

    const cp1x = p1.x + (p2.x - p0.x) * T;
    const cp1y = p1.y + (p2.y - p0.y) * T;
    const cp2x = p2.x - (p3.x - p1.x) * T;
    const cp2y = p2.y - (p3.y - p1.y) * T;

    d += ` C ${cp1x} ${cp1y}, ${cp2x} ${cp2y}, ${p2.x} ${p2.y}`;
  }

  return d;
}

/**
 * Compute the midpoint along a polyline defined by `pts`.
 * Walks the total arc-length and interpolates at 50 %.
 */
function polylineMidpoint(pts: Pt[]): Pt {
  if (pts.length === 0) return { x: 0, y: 0 };
  if (pts.length === 1) return pts[0];

  // Compute cumulative segment lengths
  const lengths: number[] = [0];
  for (let i = 1; i < pts.length; i++) {
    const dx = pts[i].x - pts[i - 1].x;
    const dy = pts[i].y - pts[i - 1].y;
    lengths.push(lengths[i - 1] + Math.sqrt(dx * dx + dy * dy));
  }

  const half = lengths[lengths.length - 1] / 2;
  for (let i = 1; i < lengths.length; i++) {
    if (lengths[i] >= half) {
      const segLen = lengths[i] - lengths[i - 1];
      const t = segLen > 0 ? (half - lengths[i - 1]) / segLen : 0;
      return {
        x: pts[i - 1].x + (pts[i].x - pts[i - 1].x) * t,
        y: pts[i - 1].y + (pts[i].y - pts[i - 1].y) * t,
      };
    }
  }
  return pts[pts.length - 1];
}

// ---------------------------------------------------------------------------
// Component
// ---------------------------------------------------------------------------

function TransitionEdgeComponent(props: EdgeProps) {
  const {
    id,
    sourceX,
    sourceY,
    targetX,
    targetY,
    sourcePosition,
    targetPosition,
    data,
    selected,
  } = props;

  const edgeData = data as unknown as TransitionEdgeData;

  // ── Build edge path ────────────────────────────────────────
  const waypoints: Pt[] = edgeData?.pointsWeb ?? [];

  let edgePath: string;
  let labelX: number;
  let labelY: number;

  if (waypoints.length > 0) {
    // Routed path: source handle → waypoints → target handle
    const allPts: Pt[] = [
      { x: sourceX, y: sourceY },
      ...waypoints,
      { x: targetX, y: targetY },
    ];
    edgePath = buildSmoothPath(allPts);
    const mid = polylineMidpoint(allPts);
    labelX = mid.x;
    labelY = mid.y;
  } else {
    // Fallback: standard bezier
    [edgePath, labelX, labelY] = getBezierPath({
      sourceX,
      sourceY,
      sourcePosition,
      targetX,
      targetY,
      targetPosition,
    });
  }

  // ── Styling ────────────────────────────────────────────────
  const strokeColor = edgeData?.hasBreakpoint
    ? 'var(--color-breakpoint)'
    : selected
      ? 'var(--color-accent)'
      : 'var(--color-text-muted)';

  // Offset overlapping labels so they don't stack on top of each other
  const siblingCount = edgeData?.siblingCount ?? 1;
  const siblingIndex = edgeData?.siblingIndex ?? 0;
  const LABEL_OFFSET_PX = 22;
  const labelOffsetY =
    siblingCount > 1
      ? (siblingIndex - (siblingCount - 1) / 2) * LABEL_OFFSET_PX
      : 0;

  return (
    <>
      <BaseEdge
        id={id}
        path={edgePath}
        style={{
          stroke: strokeColor,
          strokeWidth: selected ? 2.5 : 1.5,
        }}
        markerEnd="url(#arrow)"
      />
      {edgeData?.conditionName && (
        <EdgeLabelRenderer>
          <div
            className={`absolute text-xs font-medium px-2 py-1 rounded border pointer-events-auto cursor-pointer transition-all duration-150 shadow-sm ${
              selected
                ? 'bg-accent text-white border-accent z-50 ring-2 ring-accent/30 scale-105'
                : 'bg-surface/95 text-text-muted border-border hover:text-text hover:border-accent z-10'
            }`}
            style={{
              transform: `translate(-50%, -50%) translate(${labelX}px, ${labelY + labelOffsetY}px)`,
            }}
          >
            {edgeData.hasBreakpoint && (
              <span className="inline-block w-2 h-2 rounded-full bg-breakpoint mr-1" />
            )}
            {edgeData.conditionName}
          </div>
        </EdgeLabelRenderer>
      )}
    </>
  );
}

export const TransitionEdge = memo(TransitionEdgeComponent);
