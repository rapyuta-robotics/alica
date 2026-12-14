# ALICA Model Contract

This document specifies the JSON schema for each ALICA model file type as used by the
OKS application. The App Designer must parse, render, edit, and serialize these formats
faithfully — preserving all fields, key order, and ID precision.

---

## Common Conventions

- **IDs**: 64-bit signed integers. In JSON they appear as bare numbers (e.g. `2076785707241145935`).
  TypeScript must handle these as strings to avoid precision loss; use a BigInt-aware JSON
  parser (e.g. `json-bigint`) on read and write.
- **Cross-file references**: Encoded as `"filename.ext#id"` strings
  (e.g. `"conditions.cnd#424757251442572858"`, `"Idle.beh#1881746365141999006"`).
- **Null vs absent**: Fields may be `null` or absent. Serializer must preserve whichever
  form the original file used.

---

## 1. Plan (`.pml`)

Top-level object representing a state machine.

```jsonc
{
  "blackboard": [BlackboardEntry],
  "comment": "string",
  "entryPoints": [EntryPoint],
  "frequency": 0,           // tick frequency (Hz), 0 = default
  "id": int64,
  "implementationName": "",  // optional C++ plan class
  "libraryName": "string",
  "masterPlan": true|false,
  "name": "string",
  "namespace": "string",
  "preCondition": PreCondition | null,
  "runtimeCondition": RuntimeCondition | null,
  "states": [State],
  "synchronisations": [Synchronisation],
  "transitions": [Transition],
  "utilityThreshold": 0.0,
  "variables": [Variable]
}
```

### BlackboardEntry
```jsonc
{
  "access": "input" | "output" | "protected",
  "comment": "string",
  "defaultValue": any | null,   // string, number, bool, or null
  "id": int64,
  "key": "string",             // variable name
  "type": "string"             // C++ type: "std::string", "int64", "bool", "std::any", etc.
}
```

### EntryPoint
```jsonc
{
  "comment": "string",
  "id": int64,
  "maxCardinality": 2147483647,
  "minCardinality": 0,
  "name": "string",
  "plan": int64,              // parent plan ID
  "positionWeb": { "x": number, "y": number },
  "state": int64,             // initial state ID
  "successRequired": false,
  "task": "TaskRepository.tsk#<id>"  // cross-file ref
}
```

### State
```jsonc
{
  "comment": "string",
  "confAbstractPlanWrappers": [ConfAbstractPlanWrapper],
  "entryPoint": int64 | null,
  "id": int64,
  "inTransitions": [int64],     // transition IDs entering this state
  "name": "string",
  "outTransitions": [int64],    // transition IDs leaving this state
  "parentPlan": int64,
  "positionWeb": { "x": number, "y": number },
  "type": "State" | "TerminalState" | "SuccessState" | "FailureState",
  "variableBindings": [VariableBinding]
}
```

### ConfAbstractPlanWrapper
References a child plan or behaviour to execute when a state is active.

```jsonc
{
  "abstractPlan": "ChildPlan.pml#<id>" | "Behaviour.beh#<id>",
  "comment": "string",
  "configuration": Configuration | null,
  "id": int64,
  "keyMapping": KeyMapping,
  "name": "string"
}
```

### KeyMapping
Maps blackboard keys between parent and child plan scopes.

```jsonc
{
  "input": [KeyMappingEntry],
  "output": [KeyMappingEntry]
}
```

### KeyMappingEntry
```jsonc
{
  "childKey": "string",      // key name in child blackboard
  "parentKey": "string" | null,  // key name in parent blackboard (null = use value)
  "value": any | null         // literal value when parentKey is null
}
```

### Transition
```jsonc
{
  "comment": "string",
  "condition": "conditions.cnd#<id>",  // cross-file ref to condition
  "id": int64,
  "inState": int64,           // source state ID
  "keyMapping": KeyMapping,
  "name": "string",
  "outState": int64,          // target state ID
  "pointsWeb": [{ "x": number, "y": number }],  // bezier control points
  "preCondition": PreCondition,
  "synchronisation": int64 | null
}
```

### PreCondition / RuntimeCondition
```jsonc
{
  "comment": "string",
  "conditionString": "string",  // optional inline expression
  "enabled": true|false,
  "id": int64,
  "name": "string",
  "quantifiers": [Quantifier],
  "variables": [int64]          // variable IDs
}
```

---

## 2. Behaviour (`.beh`)

A leaf node (no child states). Represents executable code.

```jsonc
{
  "blackboard": [BlackboardEntry],
  "comment": "string",
  "deferring": int64,
  "eventDriven": false,
  "frequency": 30,            // Hz
  "id": int64,
  "implementationName": "",
  "libraryName": "string",
  "name": "string",
  "namespace": "string",
  "postCondition": PostCondition | null,
  "preCondition": PreCondition | null,
  "runtimeCondition": RuntimeCondition | null,
  "variables": [Variable]
}
```

---

## 3. Condition Repository (`.cnd`)

Single file per ALICA application containing all named conditions.

```jsonc
{
  "blackboard": [BlackboardEntry],   // repository-level BB (usually empty)
  "comment": "string",
  "conditions": [Condition],
  "id": int64,
  "name": "string",
  "namespace": "string"
}
```

### Condition
```jsonc
{
  "blackboard": [BlackboardEntry],
  "comment": "string",
  "conditionRepository": int64,  // 0 = default repo
  "id": int64,
  "libraryName": "string",
  "name": "string"              // e.g. "CurrentTaskAvailable"
}
```

---

## 4. Task Repository (`.tsk`)

Single file defining available tasks.

```jsonc
{
  "blackboard": [BlackboardEntry],
  "comment": "string",
  "id": int64,
  "name": "string",
  "namespace": "string",
  "tasks": [Task]
}
```

### Task
```jsonc
{
  "comment": "string",
  "id": int64,
  "name": "string",            // e.g. "DefaultTask"
  "taskRepository": int64      // parent repo ID
}
```

---

## 5. Role Set (`.rst`)

Defines roles and their task priorities.

```jsonc
{
  "blackboard": [BlackboardEntry],
  "comment": "string",
  "defaultPriority": 0.0,
  "id": int64,
  "name": "string",
  "namespace": "string",
  "roles": [Role],
  "usableWithPlanId": int64    // master plan ID
}
```

### Role
```jsonc
{
  "comment": "string",
  "id": int64,
  "name": "string",
  "roleSet": int64,
  "taskPriorities": [{ "id": int64, "key": int64, "value": number }]
}
```

---

## 6. Validation Rules

The backend validator must check:

1. **State refs**: Every `inTransitions`/`outTransitions` ID in a state must match a transition in the same plan.
2. **Transition refs**: `inState` and `outState` must reference valid state IDs in the same plan.
3. **Entry point**: Each entry point's `state` must reference a valid state. `task` must resolve to a task in the task repository.
4. **Condition refs**: Each transition's `condition` (cross-file ref) must resolve to a condition in the `.cnd` file.
5. **Abstract plan refs**: Each `confAbstractPlanWrapper.abstractPlan` must resolve to an existing `.pml` or `.beh` file.
6. **Key mapping**: For each `keyMappingEntry`, `childKey` must exist in the child plan/behaviour blackboard. `parentKey` (if non-null) must exist in the parent plan blackboard.
7. **ID uniqueness**: All IDs within a file must be unique.
8. **Orphan states**: Warn if a non-entry-point state has no `inTransitions`.
