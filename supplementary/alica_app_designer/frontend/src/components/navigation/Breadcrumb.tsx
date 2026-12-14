/**
 * Breadcrumb — plan navigation breadcrumb bar.
 */
import { ChevronRight } from 'lucide-react';
import { usePlanStore } from '@/stores';
import { getPlan } from '@/services';

export function Breadcrumb() {
  const navigationStack = usePlanStore((s) => s.navigationStack);
  const openPlan = usePlanStore((s) => s.openPlan);
  const currentPlan = usePlanStore((s) => s.currentPlan);
  const isDirty = usePlanStore((s) => s.isDirty);

  const handleClick = async (index: number) => {
    if (index === navigationStack.length - 1) return; // Already here
    const entry = navigationStack[index];
    try {
      const plan = await getPlan(entry.filename);
      // Reset navigation to clicked level
      openPlan(entry.filename, plan);
    } catch (err) {
      console.error('Failed to navigate:', err);
    }
  };

  return (
    <div className="flex items-center gap-1 px-3 py-1.5 bg-surface border-b border-border text-sm min-h-[36px]">
      {navigationStack.map((entry, i) => (
        <div key={i} className="flex items-center gap-1">
          {i > 0 && <ChevronRight className="w-3 h-3 text-text-muted" />}
          <button
            className={`px-1.5 py-0.5 rounded transition-colors ${
              i === navigationStack.length - 1
                ? 'text-text font-medium'
                : 'text-text-muted hover:text-text hover:bg-surface-hover'
            }`}
            onClick={() => handleClick(i)}
          >
            {entry.planName}
          </button>
        </div>
      ))}
      {isDirty && (
        <span className="text-xs text-warning ml-2">● unsaved</span>
      )}
      {currentPlan?.masterPlan && (
        <span className="text-[10px] text-accent bg-accent/10 px-1.5 py-0.5 rounded ml-2">
          master
        </span>
      )}
    </div>
  );
}
