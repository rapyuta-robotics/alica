{
  "blackboard": [],
  "comment": "",
  "entryPoints": [
    {
      "comment": "",
      "id": 4218650935710422002,
      "isDynamic": false,
      "maxCardinality": 2147483647,
      "minCardinality": 0,
      "name": "MISSING_NAME",
      "plan": 4218650935710422001,
      "positionWeb": {
        "x": 200,
        "y": 212
      },
      "state": 4218650935710422003,
      "successRequired": false,
      "task": "taskrepository.tsk#1225112227903"
    }
  ],
  "frequency": 0,
  "id": 4218650935710422001,
  "implementationName": "",
  "inheritBlackboard": false,
  "isInterface": false,
  "libraryName": "alica-tests-unlinked-plans",
  "masterPlan": true,
  "name": "UnlinkedPlan",
  "preCondition": null,
  "runtimeCondition": {
    "comment": "",
    "conditionString": "",
    "enabled": true,
    "id": 4218650935710422004,
    "name": "UnlinkedRuntimeCondition",
    "quantifiers": [
      {
        "comment": "",
        "id": 4218650935710422005,
        "name": "",
        "quantifierType": "all",
        "scope": 4218650935710422001,
        "sorts": [
          "x"
        ]
      }
    ],
    "variables": []
  },
  "states": [
    {
      "comment": "",
      "confAbstractPlanWrappers": [],
      "entryPoint": 4218650935710422002,
      "id": 4218650935710422003,
      "inTransitions": [],
      "name": "UnlinkedState",
      "outTransitions": [],
      "parentPlan": 4218650935710422001,
      "positionWeb": {
        "x": 428,
        "y": 200
      },
      "type": "State",
      "variableBindings": []
    }
  ],
  "synchronisations": [],
  "transitions": [],
  "utilityThreshold": 0.1,
  "variables": []
}
