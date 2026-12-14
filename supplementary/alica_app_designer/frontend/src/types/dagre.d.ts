/**
 * Minimal type declarations for @dagrejs/dagre.
 *
 * @dagrejs/dagre is a maintained fork of the original dagre package and
 * exposes the same API surface.  These types cover only the subset we use
 * for auto-layout.  After running `npm install`, @types/dagre (listed in
 * devDependencies) provides full types — this file acts as a fallback so
 * TypeScript is happy even before packages are installed.
 */
declare module '@dagrejs/dagre' {
  import graphlib from '@dagrejs/graphre';

  interface NodeLabel {
    width: number;
    height: number;
    /** Optional rank constraint: 'min' | 'max' | 'source' | 'sink' */
    rank?: string;
  }

  interface EdgeLabel {
    [key: string]: unknown;
  }

  interface LayoutNode {
    x: number;
    y: number;
    width: number;
    height: number;
  }

  interface LayoutEdge {
    points: Array<{ x: number; y: number }>;
    x: number;
    y: number;
    width: number;
    height: number;
  }

  namespace dagre {
    namespace graphlib {
      class Graph {
        constructor(opts?: { directed?: boolean; compound?: boolean; multigraph?: boolean });
        setGraph(label: Record<string, unknown>): this;
        setDefaultEdgeLabel(fn: () => Record<string, unknown>): this;
        setNode(name: string, label: NodeLabel): this;
        setEdge(v: string, w: string, label?: EdgeLabel): this;
        node(name: string): LayoutNode;
        edge(v: string, w: string): LayoutEdge;
      }
    }

    function layout(graph: graphlib.Graph): void;
  }

  export default dagre;
}
