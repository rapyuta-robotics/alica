# Backend API Contract

Base URL: `http://localhost:8090`

All model endpoints operate on the ALICA `etc/` directory configured at server start.

---

## 1. Configuration

```
GET /api/config
```

Returns the active workspace configuration.

```json
{
  "alicaRoot": "/path/to/oks_alica/oks_alica/etc",
  "planDir": "plans",
  "behaviourDir": "behaviours",
  "conditionFile": "conditions/conditions.cnd",
  "taskFile": "tasks/TaskRepository.tsk",
  "roleFile": "roles/RoleSet.rst"
}
```

---

## 2. Plans

### List plans

```
GET /api/plans
```

Returns array of plan summaries (id, name, file path, masterPlan flag).

### Get plan

```
GET /api/plans/{filename}
```

Returns the full plan JSON. IDs are serialized as strings.

### Update plan

```
PUT /api/plans/{filename}
```

Body: full plan JSON. Server validates, writes file, returns updated model.

### Create plan

```
POST /api/plans
```

Body: `{ "name": "NewPlan", "masterPlan": false }`. Server generates IDs, creates `.pml` file.

### Delete plan

```
DELETE /api/plans/{filename}
```

Returns 204. Fails with 409 if other files reference this plan.

---

## 3. Behaviours

```
GET    /api/behaviours
GET    /api/behaviours/{filename}
PUT    /api/behaviours/{filename}
POST   /api/behaviours
DELETE /api/behaviours/{filename}
```

Same pattern as plans, operating on `.beh` files.

---

## 4. Conditions

```
GET /api/conditions
```

Returns the full conditions repository JSON.

```
PUT /api/conditions
```

Body: full conditions repository JSON. Validates and writes.

```
POST /api/conditions/entries
```

Body: `{ "name": "NewCondition", "libraryName": "oks_alica" }`. Appends to repository.

```
DELETE /api/conditions/entries/{id}
```

Removes condition entry. Fails with 409 if referenced by transitions.

---

## 5. Tasks

```
GET    /api/tasks
PUT    /api/tasks
POST   /api/tasks/entries
DELETE /api/tasks/entries/{id}
```

Same pattern as conditions.

---

## 6. Roles

```
GET    /api/roles
PUT    /api/roles
```

---

## 7. Validation

```
POST /api/validate
```

Body: `{ "scope": "all" | "plan" | "behaviour", "target": "filename" (optional) }`

Returns:
```json
{
  "valid": false,
  "errors": [
    {
      "severity": "error" | "warning",
      "file": "plans/Master.pml",
      "path": "$.states[2].confAbstractPlanWrappers[0].abstractPlan",
      "message": "Referenced plan 'Missing.pml' does not exist",
      "rule": "abstract-plan-ref"
    }
  ]
}
```

---

## 8. File Tree

```
GET /api/files
```

Returns the directory tree of the ALICA `etc/` folder:

```json
{
  "name": "etc",
  "type": "directory",
  "children": [
    {
      "name": "plans",
      "type": "directory",
      "children": [
        { "name": "Master.pml", "type": "file", "modelType": "plan" }
      ]
    }
  ]
}
```

---

## 9. Debug WebSocket

```
WS /ws/debug
```

Bidirectional JSON messages:

### Client → Server messages

| type | payload | description |
|------|---------|-------------|
| `attach` | `{}` | Start debug session, connect to ALICA engine |
| `detach` | `{}` | End debug session |
| `pause` | `{}` | Pause engine |
| `resume` | `{}` | Resume engine |
| `step` | `{}` | Execute single tick |
| `set_breakpoint` | `{ "type": "state_entry" \| "transition_condition", "targetId": "string" }` | Set breakpoint |
| `clear_breakpoint` | `{ "breakpointId": "string" }` | Remove breakpoint |
| `read_blackboard` | `{ "runningPlanId": "string" }` | Request BB snapshot |
| `write_blackboard` | `{ "runningPlanId": "string", "key": "string", "value": any }` | Mutate BB entry |
| `force_transition` | `{ "transitionId": "string" }` | Force transition to fire |

### Server → Client messages

| type | payload | description |
|------|---------|-------------|
| `attached` | `{ "engineVersion": "string" }` | Session established |
| `detached` | `{}` | Session ended |
| `snapshot` | RunningPlanSnapshot (see below) | Published each tick |
| `breakpoint_hit` | `{ "breakpointId": "string", "type": "string", "targetId": "string", "planId": "string", "stateId": "string" }` | Engine paused on BP |
| `blackboard_values` | `{ "runningPlanId": "string", "entries": [{ "key": "string", "type": "string", "value": any }] }` | BB snapshot response |
| `error` | `{ "message": "string" }` | Error message |
| `paused` | `{}` | Engine paused (manual or breakpoint) |
| `resumed` | `{}` | Engine resumed |
| `stepped` | `{}` | Single step completed |

### RunningPlanSnapshot

```json
{
  "root": {
    "id": "string",              // runtime ID
    "planId": "string",          // model plan ID
    "planName": "string",
    "stateId": "string" | null,
    "stateName": "string" | null,
    "status": "running" | "success" | "failure",
    "isBehaviour": false,
    "children": [RunningPlanSnapshot]
  },
  "tick": 12345,
  "timestamp": "ISO8601"
}
```

---

## 10. Error Responses

All errors follow:

```json
{
  "detail": "Human-readable error message",
  "code": "VALIDATION_ERROR" | "NOT_FOUND" | "CONFLICT" | "INTERNAL_ERROR"
}
```

HTTP status codes: 400 (validation), 404 (not found), 409 (conflict/referenced), 500 (internal).
