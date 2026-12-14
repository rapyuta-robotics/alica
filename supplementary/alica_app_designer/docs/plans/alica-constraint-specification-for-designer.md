## Plan: ALICA Constraint Specification for Designer (DRAFT)

I recursively reviewed the published ALICA docs at https://rapyuta-robotics.github.io/alica/ and extracted a de-duplicated constraint set intended for validation in ALICA App Designer. This draft treats explicit language constraints as MUST, and qualitative guidance as SHOULD warnings. A few linked pages are missing (404), so this plan includes conservative interpretations for ambiguous areas instead of speculative rules.

**Steps**
1. Define and enforce **P0 Graph/FSM constraints** in the designer validator:
- FSM must be weakly connected.
- No self-loop transitions.
- Max one transition per direction between a state pair.
- Every transition must have a precondition.
- Terminal states must be empty.
- Terminal states must have no outgoing transitions.
- Exactly one initial state, identified via an entrypoint.

2. Define and enforce **P0 Condition/runtime constraints**:
- Conditions must be boolean-evaluable.
- Behavior precondition required to start behavior.
- Plan precondition required to start plan.
- Transition precondition required to pass transition.
- Runtime conditions continuously gate execution (false => stop behavior / abort plan).
- Postconditions are non-runtime (do not affect runtime progression).
- Plan preconditions/runtime checks happen after complete task assignment is computed.

3. Define and enforce **P0 Entrypoint/task/plan outcome constraints**:
- Entrypoints define min/max cardinality.
- If FSM at max cardinality, no more agents may start it.
- Tasks must attach to entrypoints.
- Plan success: all success-required FSMs successful.
- FSM success in plan semantics follows cardinality-based rule.
- Plan failure: any agent reaches failure state => plan failed.

4. Define and enforce **P0 Utility/config/variables/constraints constraints**:
- Utility weights in [0,1], sum to 1.
- Priorities in [0,1], negative means forbidden assignment.
- Custom utility component returns negative or [0,1].
- Configurations are string key/value pairs.
- Variables belong to plan/plantype/behavior contexts.
- Variable values assigned only through solver.
- Quantifier owned by condition; defines type/scope/variable set.
- Supported quantifier type: universal quantifier for agents.
- Quantifier scope limited to: whole plan, FSM (by task), or state.
- Quantifier variable set encoded as comma-separated variable names.
- Variable binding allowed in states/plantypes with required tuple shape.
- Bindings only for free variables; quantified variables cannot be bound.
- Constraints allowed only in preconditions/runtime conditions (not postconditions).
- Each pre/runtime condition may own optional constraints.
- Each pre/runtime condition defines variable-reference scope for constraints.
- Solver compatibility requires ALICA solver interface.

5. Add **P1 strong warnings** (model-quality / high-risk semantics):
- Success-required FSM with no success state (never-successful branch).
- Plan with no success-required FSM (always-successful branch).
- Utility function locality (must not reference outside owning plan context).
- Quantified variables are global-by-name; detect name-collision risk.
- Synchronization sanity: references valid transitions (same plan) and preferably >1 transition.
- Runtime plan-tree instance isolation warning (DAG-at-design vs tree-at-runtime semantics).

6. Add **P2 lint-level guidance**:
- Reused task labels should map to semantically similar FSMs.
- Role-capability mismatch as advisory warning.
- Reusing same behavior/plan/plantype in a state is acceptable only when configured differently.
- Variable-binding transitivity explanation in UX.
- Similarity utility term only relevant when comparing against existing assignment.

**Verification**
- Build a validator test matrix by scope: FSM, Transition, Condition, Entrypoint, Plan, Utility, Variables, Constraints, Sync.
- For each rule above, add one positive and one negative model fixture.
- Run model import/export checks for backward compatibility (especially min-cardinality edge cases).
- Confirm warnings vs errors match P0/P1/P2 severity.

**Decisions**
- Ambiguity on min cardinality: default policy should be **disallow min=0 for new models**, but allow legacy import with warning.
- Missing algorithm pages (404) are treated as unknown; no speculative hard constraints added.
- Synchronization structure is documented weakly; enforce only conservative structural sanity unless stronger spec is available.

If you want, I can produce the next draft as a ready-to-implement validation checklist mapped to specific App Designer validator modules and error message text.

---
_Source: VS Code Copilot chat session `82f5cbc8`._
