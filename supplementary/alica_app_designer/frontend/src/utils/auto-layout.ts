/**
 * Auto-layout utility for ALICA plans using dagre.
 *
 * Design principles:
 *   1. Let dagre handle ALL state positioning via its Sugiyama algorithm.
 *   2. A virtual "super-source" node with zero size is connected to every
 *      initial state.  This guarantees initial states land in the first real
 *      rank (leftmost column) because dagre places them one rank after the
 *      virtual source.  The virtual node is removed after layout.
 *   3. Entry points are NOT in the transition graph.  They are pinned as
 *      small decorations to the left of their initial state.
 *   4. After layout, dagre's per-edge routing points are extracted and stored
 *      in `pointsWeb`.  TransitionEdge renders a smooth spline through those
 *      waypoints so transitions route between nodes instead of clipping
 *      through them.
 *   5. Generous spacing keeps edges clear of node bounding boxes.
 */
import dagre from '@dagrejs/dagre';
import type { Plan, Position } from '@/models';

// ─── Layout constants ────────────────────────────────────────
const STATE_WIDTH = 220;
const STATE_HEIGHT = 100;
const ENTRY_POINT_WIDTH = 100;
const ENTRY_POINT_HEIGHT = 40;

/** Extra padding added to node dimensions dagre sees, so it routes edges
 *  further from node boundaries. */
const NODE_PADDING = 40;

/** Horizontal gap between EP right edge and its initial state left edge. */
const EP_OFFSET = 50;

/** Sentinel node id — must never collide with a real ALICA id. */
const VIRTUAL_SOURCE = '__virtual_source__';

export function autoLayoutPlan(plan: Plan): Plan {
  const g = new dagre.graphlib.Graph();
  g.setGraph({
    rankdir: 'LR',
    nodesep: 60,        // vertical gap between same-rank nodes
    ranksep: 70,        // horizontal gap between ranks
    marginx: 20,
    marginy: 20,
    edgesep: 30,        // minimum gap between edges in same rank
  });
  g.setDefaultEdgeLabel(() => ({}));

  // ── Identify initial states (pointed-to by entry points) ───
  const initialStateIds = new Set(plan.entryPoints.map((ep) => ep.state));

  // ── Virtual super-source to force initial states leftmost ──
  // Give it nearly-zero size so it occupies no visual space.  Dagre will
  // assign it rank 0, initial states rank 1 (leftmost real column), and
  // everything else rank 2+.
  g.setNode(VIRTUAL_SOURCE, { width: 1, height: 1 });

  // ── Add state nodes ────────────────────────────────────────
  for (const state of plan.states) {
    g.setNode(state.id, {
      width: STATE_WIDTH + NODE_PADDING,
      height: STATE_HEIGHT + NODE_PADDING,
    });
  }

  // ── Edges from virtual source → initial states ─────────────
  for (const stateId of initialStateIds) {
    g.setEdge(VIRTUAL_SOURCE, stateId);
  }

  // ── Add transition edges ───────────────────────────────────
  for (const trans of plan.transitions) {
    g.setEdge(trans.inState, trans.outState);
  }

  // ── Run dagre ──────────────────────────────────────────────
  dagre.layout(g);

  // ── Read the virtual source position so we can shift it out ─
  const virtualNode = g.node(VIRTUAL_SOURCE);
  // The leftmost x occupied by the virtual source — we'll subtract it from
  // every node so that the graph starts at the margin.
  const shiftX = virtualNode ? virtualNode.x + 1 + EP_OFFSET + ENTRY_POINT_WIDTH : 0;

  // ── Read dagre state positions (centre coords) ─────────────
  const stateCentre = new Map<string, { x: number; y: number }>();
  for (const state of plan.states) {
    const n = g.node(state.id);
    if (n) stateCentre.set(state.id, { x: n.x - shiftX, y: n.y });
  }

  // ── Extract edge routing points from dagre ─────────────────
  const edgeBendPoints = new Map<string, Position[]>();
  for (const trans of plan.transitions) {
    try {
      const edge = g.edge(trans.inState, trans.outState);
      if (edge?.points && edge.points.length > 2) {
        edgeBendPoints.set(
          trans.id,
          edge.points.slice(1, -1).map((p) => ({
            x: Math.round(p.x - shiftX),
            y: Math.round(p.y),
          })),
        );
      }
    } catch {
      // edge not found — skip (e.g. orphan transition)
    }
  }

  // ── Place entry points as decorations left of initial state ──
  const epPositions = new Map<string, { x: number; y: number }>();
  for (const ep of plan.entryPoints) {
    const statePos = stateCentre.get(ep.state);
    if (statePos) {
      epPositions.set(ep.id, {
        x: statePos.x - STATE_WIDTH / 2 - EP_OFFSET - ENTRY_POINT_WIDTH / 2,
        y: statePos.y,
      });
    }
  }

  // ── Deep-clone and apply positions ─────────────────────────
  const newPlan: Plan = JSON.parse(JSON.stringify(plan));

  for (const state of newPlan.states) {
    const pos = stateCentre.get(state.id);
    if (pos) {
      state.positionWeb = {
        x: Math.round(pos.x - STATE_WIDTH / 2),
        y: Math.round(pos.y - STATE_HEIGHT / 2),
      };
    }
  }

  for (const ep of newPlan.entryPoints) {
    const pos = epPositions.get(ep.id);
    if (pos) {
      ep.positionWeb = {
        x: Math.round(pos.x - ENTRY_POINT_WIDTH / 2),
        y: Math.round(pos.y - ENTRY_POINT_HEIGHT / 2),
      };
    }
  }

  // ── Store edge routing waypoints ───────────────────────────
  for (const trans of newPlan.transitions) {
    trans.pointsWeb = edgeBendPoints.get(trans.id) ?? [];
  }

  return newPlan;
}
