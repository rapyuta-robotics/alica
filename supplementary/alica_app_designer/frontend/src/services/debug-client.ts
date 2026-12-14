/**
 * Debug WebSocket client.
 *
 * Manages the WebSocket connection to /ws/debug and dispatches
 * incoming messages to the debug store.
 */
import { useDebugStore } from '@/stores';
import type { DebugClientMessage, DebugServerMessage } from '@/models';

class DebugClient {
  private ws: WebSocket | null = null;
  private reconnectTimer: ReturnType<typeof setTimeout> | null = null;

  get isConnected(): boolean {
    return this.ws?.readyState === WebSocket.OPEN;
  }

  connect(): void {
    if (this.ws) return;

    const protocol = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
    const url = `${protocol}//${window.location.host}/ws/debug`;

    useDebugStore.getState().setStatus('connecting');
    this.ws = new WebSocket(url);

    this.ws.onopen = () => {
      console.log('[DebugClient] WebSocket connected');
    };

    this.ws.onmessage = (event) => {
      try {
        const msg: DebugServerMessage = JSON.parse(event.data);
        this.handleMessage(msg);
      } catch (e) {
        console.error('[DebugClient] Failed to parse message:', e);
      }
    };

    this.ws.onclose = () => {
      console.log('[DebugClient] WebSocket closed');
      this.ws = null;
      useDebugStore.getState().reset();
    };

    this.ws.onerror = (err) => {
      console.error('[DebugClient] WebSocket error:', err);
    };
  }

  disconnect(): void {
    if (this.reconnectTimer) {
      clearTimeout(this.reconnectTimer);
      this.reconnectTimer = null;
    }
    if (this.ws) {
      this.ws.close();
      this.ws = null;
    }
    useDebugStore.getState().reset();
  }

  send(msg: DebugClientMessage): void {
    if (!this.ws || this.ws.readyState !== WebSocket.OPEN) {
      console.warn('[DebugClient] Cannot send, not connected');
      return;
    }
    this.ws.send(JSON.stringify(msg));
  }

  // ─── Convenience methods ────────────────────────────────

  attach(): void {
    this.connect();
    // Wait for connection, then send attach
    const waitAndAttach = () => {
      if (this.ws?.readyState === WebSocket.OPEN) {
        this.send({ type: 'attach' });
      } else if (this.ws?.readyState === WebSocket.CONNECTING) {
        setTimeout(waitAndAttach, 100);
      }
    };
    waitAndAttach();
  }

  detach(): void {
    this.send({ type: 'detach' });
  }

  pause(): void {
    this.send({ type: 'pause' });
  }

  resume(): void {
    this.send({ type: 'resume' });
  }

  step(): void {
    this.send({ type: 'step' });
  }

  setBreakpoint(type: 'state_entry' | 'transition_condition', targetId: string): void {
    this.send({ type: 'set_breakpoint', payload: { type, targetId } });
  }

  clearBreakpoint(breakpointId: string): void {
    this.send({ type: 'clear_breakpoint', payload: { breakpointId } });
  }

  readBlackboard(runningPlanId: string): void {
    this.send({ type: 'read_blackboard', payload: { runningPlanId } });
  }

  writeBlackboard(runningPlanId: string, key: string, value: unknown): void {
    this.send({ type: 'write_blackboard', payload: { runningPlanId, key, value } });
  }

  forceTransition(transitionId: string): void {
    this.send({ type: 'force_transition', payload: { transitionId } });
  }

  // ─── Message handlers ───────────────────────────────────

  private handleMessage(msg: DebugServerMessage): void {
    const store = useDebugStore.getState();

    switch (msg.type) {
      case 'attached':
        store.setStatus('attached');
        store.setEngineVersion(msg.payload.engineVersion);
        break;
      case 'detached':
        store.reset();
        break;
      case 'snapshot':
        store.setSnapshot(msg.payload);
        break;
      case 'breakpoint_hit':
        store.setBreakpointHit(msg.payload);
        break;
      case 'blackboard_values':
        if (msg.payload.runningPlanId === store.selectedRunningPlanId) {
          store.setBlackboardValues(msg.payload.entries);
        }
        break;
      case 'paused':
        store.setStatus('paused');
        break;
      case 'resumed':
        store.setStatus('attached');
        break;
      case 'stepped':
        // Snapshot will follow
        break;
      case 'error':
        console.error('[DebugClient] Server error:', msg.payload.message);
        break;
    }
  }
}

// Singleton instance
export const debugClient = new DebugClient();
