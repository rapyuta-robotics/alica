# [REQ-TBD] Single-Threaded ALICA Engine Mode

| Field                  | Value                                                                                                                                                   |
| ---------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------- |
| **Rev**                | 0.1                                                                                                                                                     |
| **Target OKS Version** | Not assigned (backlog)                                                                                                                                  |
| **Author**             | Nisal Dilshan                                                                                                                                           |
| **Status**             | Draft RFC, for review. The ALICA maintainers choose Option 1 or Option 2 before either implementation PR opens ([Section 4.2](#42-decision-requested)). |
| **Date**               | 2026-12-21                                                                                                                                              |
| **Requirement**        | Not assigned yet. ADO work item: AB#143537.                                                                                                             |

**Sections**

- [1. Problem and scope](#1-problem-and-scope)
- [2. Architecture](#2-architecture)
  - [2.1 Today on `devel` and the three gaps](#21-today-on-devel-and-the-three-gaps)
  - [2.2 Design overview](#22-design-overview)
  - [2.3 ALICA package changes](#23-alica-package-changes)
- [3. Implementation](#3-implementation)
  - [3.1 Shared foundation and execution contracts](#31-shared-foundation-and-execution-contracts)
  - [3.2 Option 1: application-driven tick](#32-option-1-application-driven-tick)
  - [3.3 Option 2: engine-owned loop](#33-option-2-engine-owned-loop)
- [4. Option comparison](#4-option-comparison)
  - [4.1 Ordering guarantees](#41-ordering-guarantees)
  - [4.2 Decision requested](#42-decision-requested)
- [5. Risks](#5-risks)
- [6. Implementation notes](#6-implementation-notes)
  - [6.1 Engine and ROS 1 `roscpp` internals](#61-engine-and-ros-1-roscpp-internals)
  - [6.2 ALICA `devel` code references](#62-alica-devel-code-references)

---

## 1. Problem and scope

An ALICA application such as `rr_oks` runs ROS callbacks on middleware threads.
Meanwhile, ALICA runs ticks, `run()` hooks (1 to 1000 Hz), and message handlers on separate threads.
Shared state requires mutexes (`rr_oks` maintains about 20 per stack), and `alica_engine` carries similar internal locks only because ticks, runnable timers, and proxy deliveries overlap.

This RFC proposes two opt-in **ROS 1** designs (`alica_ros_proxy`, used by `rr_oks`), enabled with one call before `AlicaContext::init()`.
Both run all logic sequentially on **one thread** to eliminate shared-state application locks, while ROS 2 stays in default multi-threaded mode.

- **Option 1 (application-driven tick):** the application writes its own event loop and calls `AlicaContext::tick()` and `processFastPathEvents()` from it.
- **Option 2 (engine-owned loop):** ALICA's `EngineLoop` runs ticks, timers, and all callbacks on one ALICA main thread.
  The application registers its ROS queues as event sources.

| ID  | Requirement                                                                                                                                | Option 1 | Option 2                                                              |
| --- | ------------------------------------------------------------------------------------------------------------------------------------------ | -------- | --------------------------------------------------------------------- |
| R1  | **One logic thread**: ticks, behaviors, plans, message handlers, and application callbacks never run at the same time.                     | Met      | Met                                                                   |
| R2  | **Custom execution**: ALICA supports custom execution, for example running its callbacks on `ros::spin` or in the application's main loop. | Met      | Met through ROS 1 queue adapters ([Section 4](#4-option-comparison)). |
| R3  | **No blocking when idle**: an idle engine does not hold the thread.                                                                        | Met      | Met                                                                   |
| R4  | **Minimal background threads**: library I/O threads can remain if their results arrive as queued callbacks on the logic thread.            | Met      | Met                                                                   |
| R5  | **Off by default**: multi-threaded mode stays the default and has no changes.                                                              | Met      | Met                                                                   |

---

## 2. Architecture

### 2.1 Today on `devel` and the three gaps

Today, `PlanBase::_engineTimer` calls `PlanBase::run` once per **engine period** (`1 / EngineFrequency`, 33.3 ms at 30 Hz) to run `PlanBase::tick()` and fast-path draining.
Active behaviors, active plans, and `VariableSyncModule` each use a timer from `setTimerFactory()`, while `IAlicaCommunication` delivers incoming messages.
By default, `AlicaSystemTimerFactory` starts one `std::thread` per timer.
On ROS 1, `AlicaRosTimerFactory` and `AlicaRosCommunication` can already share one `ros::CallbackQueue` without blocking it, but three gaps prevent single-threaded operation:

1. **Gap 1: Lost fast path between callbacks.**
   `setSuccess()` and `setFailure()` push the enclosing `RunningPlan*` onto `PlanBase::_fpEvents` to re-evaluate parent transitions (62 to 64% of `rr_oks` transitions).
   With a dedicated engine thread (`dedicatedThread() == true`), `PlanBase::run` waits on `_fpEventWait` until 1 ms before the next period (about 1 ms delay; `stop()` wakes early).
   On a shared queue (`dedicatedThread() == false`), `PlanBase::run` drains `_fpEvents` once (capped at `Alica.SharedThreadFastPathBudget`, 1000 µs) right after `tick()` and returns.
   `tick()` has just cleared `_fpEvents`, and single-threaded `run()` callbacks run only _between_ engine timer fires.
   Child results therefore wait up to **one engine period plus one callback**.
2. **Gap 2: Two-thread step mode.**
   `PlanBase::start()` aborts step mode (`stepEngine = true`, one tick per `stepEngine()`) when `dedicatedThread()` is `false`, because its wait would freeze a shared thread.
3. **Gap 3: Threaded communication proxies.**
   Proxies with internal threads (`alica_dummy_proxy`'s seven threads, `alica_ros2_proxy`'s executor thread) or a separately spun ROS 1 proxy invoke handlers concurrently with `tick()`.

**Why both options skip PR 534's engine timer**: PR 534's engine timer factory already moves transitions, `init`, and `terminate` onto a shared thread ([Section 4.2](#42-decision-requested)).
That setup needs no new ALICA code, but cannot close Gap 1 because the periodic timer clears `_fpEvents` on each `tick()`.
Firing the engine timer early after each child result would run a full `tick()` per result, whereas between-callback draining visits only affected plans.
Both options therefore stop running `PlanBase::run` on the engine timer and call `tick()` and the fast-path drain directly.

### 2.2 Design overview

**Today: default multi-threaded mode**

```mermaid
flowchart TD
    td_1["Engine Timer Thread: PlanBase::run"]
    td_2["Timer and Spinner Threads: Behavior run()"]
    td_3["Proxy and Spinner Threads: Handlers + App Callbacks"]
    td_s["Shared State (Engine Locks + about 20 App Mutexes)"]
    td_1 --> td_s
    td_2 --> td_s
    td_3 --> td_s
```

**Option 1: application-driven tick**

```mermaid
flowchart TD
    o1_1["Application Thread (Caller-Owned Loop)"]
    o1_2["ctx.tick() + processFastPathEvents()"]
    o1_3["ROS Timer run() + Proxy + App Callbacks"]
    o1_s["Shared State (Single Thread, No App Mutexes)"]
    o1_1 --> o1_2 --> o1_3 --> o1_s
```

**Option 2: engine-owned loop**

```mermaid
flowchart TD
    o2_1["ALICA Main Thread (EngineLoop)"]
    o2_2["PlanBase::tick() + Fast-Path + LoopTimers"]
    o2_3["ALICA Handlers + App Event Sources + post()"]
    o2_s["Shared State (Single Thread, No App Mutexes)"]
    o2_1 --> o2_2 --> o2_3 --> o2_s
```

Both options skip `_engineTimer` and unbundle `PlanBase::tick()` from fast-path draining ([Section 3.1](#31-shared-foundation-and-execution-contracts)).
An event loop ticks on the engine period, drains fast-path events **between callbacks**, and runs one callback.
The application owns that loop in Option 1, and ALICA's `EngineLoop` runs it on one main thread in Option 2.

### 2.3 ALICA package changes

Both options change `alica_engine`, and only Option 2 changes a proxy package.

| Package                   | Option 1                                                      | Option 2                                                                                    |
| ------------------------- | ------------------------------------------------------------- | ------------------------------------------------------------------------------------------- |
| `alica_engine`            | New: manual tick API, fast-path budget drain, runtime guards. | New: `EngineLoop`, `LoopTimerFactory`, `IAlicaEventSource`, posted deliveries, `LoopStats`. |
| `alica_ros_proxy` (ROS 1) | No changes.                                                   | New: `LoopCallbackQueue` and global-queue `Normal` source adapter.                          |
| `alica_dummy_proxy`       | No changes (application **must** replace it).                 | No changes (posted deliveries serialize its seven threads).                                 |
| `alica_ros2_proxy`        | Out of scope.                                                 | Out of scope.                                                                               |

---

## 3. Implementation

### 3.1 Shared foundation and execution contracts

Both options call `PlanBase::tick()` directly from an event loop, in place of `PlanBase::_engineTimer` and `PlanBase::run`.
They wrap the snapshot fast-path visitor in a new `PlanBase::processFastPathEventsFor(budget)` that drains fast-path events between callbacks (closing Gap 1).
They also bypass `PlanBase::start()`'s `dedicatedThread()` step-mode abort so `stepEngine()` runs synchronously on one thread (closing Gap 2).

- `processFastPathEventsFor(budget)` measures `budget` on `std::chrono::steady_clock`, visits **at least one** queued event per call, and returns `true` if events remain.
  Reason: scaled or paused simulation clocks cannot stretch or disable the CPU-time cap, and visiting one event guarantees forward progress.
- Option 1 passes `budget` per `ctx.processFastPathEvents(budget)` call; Option 2 sets `SingleThreadOptions::fastPathBudgetPerPeriod` (default 5 ms per engine period).
  Neither mode uses `Alica.SharedThreadFastPathBudget` (still required in `Alica.yaml` for `PlanBase::reload()`), and config load aborts if `EngineFrequency <= 0`.
- Calling `terminate()` inside `run()` self-joins `AlicaSystemTimer` or deadlocks `SyncStopTimerRos`, and calling it in `onTermination()` frees the engine mid-teardown.
  Default mode shares both bugs, so a separate `devel` fix adds a `thread_local` RAII depth counter across `runJob()`, `tick()`, fast-path visits, message handlers, and `terminate()`.
  A re-entrant `terminate()` logs an error and returns `-1`.

Because all work shares one logic thread, callers in both options **must** follow two execution contracts:

- Every `run()`, condition, `init`, `terminate`, and application callback on the logic thread **must** be short and non-blocking.
  Run blocking I/O or heavy compute asynchronously (for example, polled with `std::future` in `run()`) or split it across engine periods.
  Reason: while a callback runs, no rule check, runtime condition, fast-path visit, or other behavior can run.
- `Query::getSolution()` runs the CSP solver synchronously on the calling thread.
  Documentation **must** tell callers to set `Alica.CSPSolving.MaxSolveTime` (10 ms in sample configs) well below the engine period, or offload solving to a worker thread.
  `GSolver` (used by `CGSolver`) checks `MaxSolveTime` on `AlicaClock`: if simulation pauses, only `MaxFunctionEvaluations` (`1e8` in sample configs) bounds the solve.

### 3.2 Option 1: application-driven tick

Option 1 keeps ALICA strictly a library, so the application writes and maintains the event loop.
ALICA starts no engine thread and adds seven public methods on `AlicaContext`, including `tick()`.

#### Public API

New members on `AlicaContext`:

```cpp
// Call before init(). Overrides any caller-set engine timer factory with a warning.
void setManualEngineTick();
bool isManualEngineTick() const;
bool tick(); // one non-waiting engine iteration; false if refused
bool processFastPathEvents(AlicaTime budget); // steady_clock (>= 1 event); true if more remain
bool hasFastPathEvents() const;
AlicaTime getLoopTime() const; // current engine period; tracks setOption(..., reload = true)
void setFastPathNotifier(std::function<void()> notifier); // optional, before init()
```

#### Loop scheduling, timers, and proxies

The recommended application loop runs three steps per iteration:

1. Call `tick()` when due on the `getLoopTime()` engine-period grid (at most one catch-up tick after an overrun, without a burst).
2. Call `processFastPathEvents(budget)` within a per-period `steady_clock` budget.
3. Run one application or ROS callback.

Only when the three steps run nothing does the loop wait for the next callback until the next tick is due.
Tick lateness never exceeds `one callback + fast-path budget` for any queue depth, and child results fire transitions before the next callback (about one-callback delay).
`setFastPathNotifier` runs on the `setSuccess()`/`setFailure()` thread after queueing to wake an idle loop.
It can run under a plan lock, so it **must not** block or call into ALICA.

- Fast-path visits never run inline in `setSuccess()` or `setFailure()`, because deactivating a running behavior and stopping its own `SyncStopTimerRos` deadlocks on `_userCbInProgress`.
- Queued `RunningPlan*` pointers stay valid between ticks because ALICA deletes deactivated plans only inside `tick()` and clears `_fpEvents` right after.
- Runnables and `VariableSyncModule` keep `setTimerFactory()` unchanged (`AlicaRosTimerFactory(*ros::getGlobalCallbackQueue(), false)` on ROS 1 keeps ROS/simulation time and inline first fire).
  The application paces `tick()` on any clock, instruments its own loop (no ALICA loop stats), and shares its `ros::CallbackQueue` with `AlicaRosCommunication` (global queue by default).
  Single-threaded callers **must** replace `alica_dummy_proxy` with an application-pumped bus; ROS 2 needs a caller-executor proxy (as in PR 542 on `ros2_lyrical`, out of scope).

#### Step mode, runtime guards, and shutdown

In step mode, `stepEngine()` runs one synchronous `tick()` on the calling thread with no post-tick fast-path pass, wait, or second thread.
Inline first `run()` during timer construction (ALICA ROS timers) triggers `RunningPlan::tick` parent re-evaluation in the same `stepEngine()` call.
With a deferred first `run()`, the transition moves to the next step unless the caller drains callbacks and calls `processFastPathEvents()`.

`tick()` and `processFastPathEvents()` never wait internally (user conditions, `init`, and `terminate` can still block).
ALICA refuses them (logging up to a fixed cap per context and returning `false`) when:

- The context has not started, has stopped through `terminate()`, or is not in manual mode (use `hasFastPathEvents()` to test queue emptiness).
- The `thread_local` depth counter ([Section 3.1](#31-shared-foundation-and-execution-contracts)) is non-zero, blocking re-entrant `tick()`, `stepEngine()`, `processFastPathEvents()`, and cross-agent `tick()` calls on the same thread.
- The caller is not the owner thread claimed on the first `tick()` in `std::atomic<std::thread::id>` (compare-and-swap); `terminate()` resets ownership for re-initialization.

`tick()` logs one warning per thread if a second active non-step context ticks on it (couples reaction times; cleared on `terminate()`/destruction; step-mode contexts excluded).

> [!WARNING]
> Stop the application tick loop before calling `terminate()`.
> After it stops, any thread can call `terminate()`, and ALICA refuses later `tick()` calls.
> Cross-thread `terminate()` while ticking races `tick()`, and the ownership guard cannot distinguish it from a valid post-loop caller.

Callbacks signal shutdown through an application flag, exit the loop, and then call `terminate()`.
Rejected: `releaseTickOwnership()` (keeps API minimal) and an internal tick/`terminate()` mutex (not adopted in review).

#### End-to-end flow (Option 1)

```mermaid
sequenceDiagram
    participant App as Application thread (runs the loop)
    participant Ctx as AlicaContext
    participant PB as PlanBase
    participant Q as ROS 1 callback queue (global queue by default)
    participant Run as Behavior run(), handlers, and application callbacks
    Note over App,Run: setManualEngineTick() before init(). No engine thread or _engineTimer.
    App->>Ctx: init()
    loop Each loop iteration
        opt Engine period due (getLoopTime() grid)
            App->>Ctx: tick()
            Ctx->>PB: tick()
        end
        opt Fast-path budget remains
            App->>Ctx: processFastPathEvents(budget)
            Ctx->>PB: processFastPathEventsFor(budget)
            Ctx-->>App: true if events remain
        end
        App->>Q: run one callback
        alt Behavior timer fire (ROS timer)
            Q->>Run: run()
            Run->>PB: setSuccess() queues RunningPlan in _fpEvents
        else ALICA message or application callback
            Q->>Run: message handler or application callback
        end
        opt Nothing ran in the three steps
            App->>Q: wait for one callback until the next tick is due
            Note over App,Q: A new callback, or setFastPathNotifier() after setSuccess() on another thread, ends the wait
        end
    end
    App->>Ctx: terminate() after the loop stops
```

### 3.3 Option 2: engine-owned loop

Option 2 builds the unbundled event loop into ALICA so applications do not write or maintain one.
`init()` starts one dedicated **ALICA main thread** running `EngineLoop` (or no thread in step mode), keeping `tick()` private.

#### Public API and `init()` rules

New members on `AlicaContext`:

```cpp
struct SingleThreadOptions
{
    AlicaTime fastPathBudgetPerPeriod = AlicaTime::milliseconds(5);
    std::shared_ptr<AlicaClock> loopClock; // step mode only; null uses steady_clock
};

// Call configuration setters before init().
void setSingleThreaded(SingleThreadOptions options = {});
bool isSingleThreaded() const;

enum class SourcePriority { Normal, High };
void addEventSource(std::shared_ptr<IAlicaEventSource> source,
                    SourcePriority priority = SourcePriority::Normal);
void post(std::function<void()> fn); // thread-safe; runs on main thread in Lane 3
bool isMainThread() const;
bool spinSome(AlicaTime maxWork);    // step mode only: runs ready work + fast path, never ticks
void requestStop();                  // thread-safe and callback-safe; stops loop after callback
LoopStats getLoopStats() const;      // thread-safe snapshot
```

New interface in `alica_engine/include/engine/IAlicaEventSource.h`:

```cpp
class IAlicaEventSource
{
public:
    virtual ~IAlicaEventSource() = default;
    virtual bool runOne() = 0; // runs at most one ready callback without waiting
    virtual void setWakeHandler(std::function<void()> wake) = 0;

    // Normal source only: queues a Lane 3 item in FIFO order (empty item only wakes).
    virtual bool enqueue(std::function<void()> item) { return false; }

    enum class WaitResult { Ran, TimedOut, NotSupported, Closed };
    virtual WaitResult waitAndRunOne(AlicaTime timeout) { return WaitResult::NotSupported; }
    virtual bool isClosed() const { return false; }
    virtual void detach() {} // called once by terminate() after the loop stops
};
```

`init()` validates configuration up front so misconfigurations fail immediately rather than dropping work or hanging later:

- `init()` requires no caller timer factory and overrides any caller-set general or engine factory with a warning.
  An internal `LoopTimerFactory` serves `getTimerFactory()`, running runnables, `VariableSyncModule`, and user timers on the main thread.
- Callers can register any number of `High` sources (never passed to `enqueue()`) and at most **one** `Normal` source.
  `init()` fails if a caller registers more than one `Normal` source; with none, ALICA's internal queue backs Lane 3.
  `init()` probes a `Normal` source with `enqueue({})` and fails immediately if it returns `false`.
- `init()` fails if `loopClock` is non-null while `stepEngine == false`.
  Option 2 adds no `Alica.yaml` key, and the application **must not** spin any registered queue on another thread.

#### Lane scheduling and `LoopTimerFactory`

`EngineLoop::spinOnce()` evaluates four prioritized lanes per iteration so ticks and fast-path transitions stay timely without starving or reordering normal callbacks:

| Lane  | Work                                           | Rule                                                                                                                                              |
| ----- | ---------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------- |
| **0** | Engine tick (`PlanBase::tick()`)               | Runs when due on the engine-period grid (at most one catch-up tick after an overrun, without a burst) and resets the per-period fast-path budget. |
| **1** | Fast-path drain (`processFastPathEventsFor()`) | Drains `_fpEvents` while the per-period `steady_clock` budget (default 5 ms) remains.                                                             |
| **2** | `High` event sources                           | Runs at most one ready callback (`runOne()`) per registered `High` source.                                                                        |
| **3** | Shared FIFO queue                              | Runs at most one item in arrival order: due `LoopTimer` fires, posted deliveries, `post()` tasks, or `Normal` source callbacks.                   |

Only when Lanes 0 to 3 run nothing does the loop wait until the next tick or timer deadline.
Every cross-thread insertion (`post()`, message delivery, fast-path event, cross-thread timer creation, or source wake) wakes an idle loop immediately without polling sleeps.
Tick lateness never exceeds `one Lane 3 item + one callback per High source + fast-path budget`, and at least one Lane 3 item runs per iteration even under tick overrun.
`EngineLoop` does not catch callback exceptions, so an uncaught exception ends the main thread and process, matching `AlicaSystemTimer` today.

`EngineLoop` passes each due Lane 3 item to the `Normal` source's `enqueue()` (limiting Option 2 to one `Normal` source today, extensible later).
Reason: this preserves the FIFO arrival order that a ROS 1 spinner gives timers and subscribers on the global queue in `rr_oks` today.
Rejected: a timestamp-merged internal queue (`ros::CallbackQueue` in Noetic `roscpp` 1.17.4 stores no timestamps and exposes only `isEmpty()`) and 1:1 alternation (changes observed FIFO order).

`LoopTimerFactory` implements `IAlicaTimerFactory` (`dedicatedThread() == false`) on the main thread without spawning threads:

- Runs the initial `run()` inline inside `createTimer` (within `tick()`, matching ROS 1 `SyncStopTimerRos`) and re-arms after completion at `max(due + period, now)`.
- Main-thread destruction drops any queued fire without blocking (preserving `terminate` after the last `run()`); foreign-thread destruction waits for any in-flight callback.
- Thread-safe creation inserts under the loop mutex and wakes the loop; periods below 1 ms throw `std::invalid_argument`.

#### Communication, ROS 1 adapters, and `post()`

To close Gap 3 without proxy changes, `AlicaContext` intercepts incoming messages in the seven handler functors it builds for every proxy:

- **At-once path** (zero-copy, ROS 1 default): on the main thread outside `tick()` and fast-path visits, the handler runs inline under `if (_engine)`.
  Because `AlicaRosCommunication` uses `roscpp`'s global queue by default, ROS 1 messages keep arrival order with application ROS callbacks and never overlap `tick()`.
- **Posted path** (copied): from another thread, or on the main thread during `tick()` or fast-path visits, the handler copies its payload into Lane 3.
  Of the seven handlers, four take `const&` and three take `std::shared_ptr`.
  This makes `alica_dummy_proxy`'s seven threads pure I/O threads, queues pre-loop messages until after `init()`, and accumulates without limit during stalls (reported in `getLoopStats()`).

Option 2 adds two ROS 1 adapters to `alica_ros_proxy` (tested in ROS Noetic CI; Option 2 includes no ROS 2 adapter):

- `alicaRosProxy::LoopCallbackQueue` subclasses `ros::CallbackQueue` for private queues (such as `High`) and overrides `virtual addCallback` to wake `EngineLoop`.
- The global-queue `Normal` source hosts `EngineLoop`'s idle wait in `waitAndRunOne(timeout)` (`callOne(timeout)`) and wakes it with an empty `addCallback` item (returning `WaitResult::TimedOut`).
  A concurrent ROS arrival can run first within the one-item lateness bound.
  Reason: `roscpp` owns the singleton global `CallbackQueue`, so ALICA cannot subclass it to hook `addCallback`.
- Under ROS 1's `SIGINT` handler, `ros::shutdown()` clears and disables the global queue on `roscpp`'s poll thread before `terminate()`.
  `EngineLoop` keeps a shadow list of `enqueue()` items and permanently migrates unexecuted entries in arrival order to its internal queue once `Normal` closes ([Section 6.1](#61-engine-and-ros-1-roscpp-internals)).
  Reason: prevents lost `LoopTimer` fires and hung `addSolver()`/`setOption()` callers without running items twice; tasks drain cleanly until `terminate()` calls `detach()`.
- `post()` queues small completion handlers from non-ROS worker threads into Lane 3.
  Heavy work **must** stay on worker threads because `post()` floods slow behaviors (Lane 0 ticks stay on time).

#### Lifecycle, clocks, and step mode

- `init()` starts the main thread regardless of `delayStart`; ticks start when the engine starts (immediately, or on `TestContext::startEngine()` when `delayStart = true`).
  Until `startEngine()`, the loop runs timers, deliveries, and sources without ticking, matching default mode; step mode is the only threadless mode.
- Cross-thread `terminate()` signals stop, waits for the active callback and main-thread teardown (stopping communication before `PlanBase::stop` for `onTermination`), and joins (blocked if a callback hangs).
  Main-thread `terminate()` logs an error and returns `-1`; callbacks call `requestStop()` instead so an external thread can call `terminate()`.
- The depth counter also refuses `stepEngine()` and `spinSome()` inside callbacks; `setSuccess()`/`setFailure()` stay thread-safe, Blackboards keep locks, and contexts own isolated loops.
  Post-`init()` `setOption(..., reload = true)` and `addSolver()` block on the main thread until done so `getSolver()` works immediately.
- Outside step mode, `std::chrono::steady_clock` paces ticks, `LoopTimerFactory`, and idle waits, putting runnables on wall time even when `/clock` scales or pauses.
  Rejected: default `AlicaClock` (`system_clock` backward NTP jumps stretch waits) and ROS-time clocks (`/clock` pauses hang waits or force polling, and pull ticks onto sim time).
  Conditions, `AlicaClock` queries, and `tick()` broadcast/status intervals keep `AlicaClock`; step-mode-only `loopClock` injects virtual test time (at most one catch-up tick, no idle sleep).
- Step mode (`stepEngine = true`) starts no thread or `_engineTimer`, removing today's condition-variable handshake and 33 ms polling loop.
  `stepEngine()` runs one synchronous `tick()` plus a fast-path pass for cross-thread trailing-broadcast results.
  `spinSome(maxWork)` runs ready timers, deliveries, `post()`, and sources without ticking, draining Lane 1 within one period's `steady_clock` budget so child transitions fire before return.

#### Diagnostics and excluded variants

`getLoopStats()` returns a thread-safe watchdog snapshot under short internal locks never held across user callbacks (neither lock-free nor async-signal-safe; forbidden in signal handlers):

- Latest iteration heartbeat, plus active callback start time and kind: `tick`, `fast path`, `run()` (runnable name), `delivery`, `posted function`, or `source callback` (source name).
  At-once handlers count as `source callback` and posted ones as `delivery` (per-message tagging costs one store per message).
- Tick lateness (`p50`, `p99`, `max`), max runtime per callback kind, and pending ALICA Lane 3 depth (`roscpp`'s global queue exposes only `isEmpty()`).
  Stall-warning logging is off by default, and stall recovery stays with the application.

Excluded variants: an ALICA-only main thread (leaves `rr_oks`'s about 20 mutexes) and caller-donated `ownThread = false` (blurs Options 1 and 2).
Also excluded: a general `IAlicaExecutor` (breaks R5) and a shared `EngineLoop` across contexts (couples agent latencies).

#### End-to-end flow (Option 2)

```mermaid
sequenceDiagram
    participant App as Application thread
    participant Ctx as AlicaContext
    participant EL as EngineLoop (ALICA main thread)
    participant PB as PlanBase
    participant High as High event sources (private queues)
    participant Normal as Normal event source (ROS 1 global queue)
    participant Run as Behavior run(), handlers, and application callbacks
    Note over App,Run: setSingleThreaded() and addEventSource() before init(). No _engineTimer.
    App->>Ctx: init()
    Ctx->>Normal: enqueue(empty item) capability probe
    Normal-->>Ctx: true
    Ctx->>EL: start ALICA main thread
    loop Each loop iteration (spinOnce())
        opt Lane 0: engine period due
            EL->>PB: tick()
        end
        opt Lane 1: fast-path budget remains
            EL->>PB: processFastPathEventsFor(budget)
            PB-->>EL: true if events remain
        end
        EL->>High: Lane 2: runOne() per High source
        EL->>Normal: Lane 3: runOne() in FIFO order
        alt Behavior timer fire (LoopTimer)
            Normal->>Run: run()
            Run->>PB: setSuccess() queues RunningPlan in _fpEvents
        else ALICA message, post() task, or application callback
            Normal->>Run: message handler, post() task, or application callback
        end
        opt Nothing ran in Lanes 0 to 3
            EL->>Normal: waitAndRunOne(time to next deadline)
            Note over EL,Normal: A new callback or any cross-thread insertion ends the wait
        end
    end
    App->>Ctx: terminate() from external thread
    Ctx->>EL: signal stop, finish callback, run teardown on main thread
    EL-->>Ctx: main thread exits
    Ctx-->>App: join returns
```

---

## 4. Option comparison

| Criterion                   | Option 1 (application-driven tick)                                                                           | Option 2 (engine-owned loop)                                                                                                     | Advantage |
| --------------------------- | ------------------------------------------------------------------------------------------------------------ | -------------------------------------------------------------------------------------------------------------------------------- | --------- |
| Upstream footprint          | Seven `AlicaContext` methods.                                                                                | `EngineLoop`, `LoopTimerFactory`, posted deliveries, `IAlicaEventSource`, step-mode `spinSome`, `LoopStats`, two ROS 1 adapters. | Option 1  |
| Upstream precedent          | Keeps PR 534's general timer factory for behaviors and plans, replacing only the engine timer with `tick()`. | Replaces both timer factories with its own loop and partly reopens the 2025 executor debate.                                     | Option 1  |
| Library layering            | ALICA stays strictly a library; application owns scheduling.                                                 | ALICA owns the loop.                                                                                                             | Option 1  |
| Application's own loop (R2) | Runs directly on the application's `ros::spin` or main loop.                                                 | Meets R2 through ROS 1 queue adapters; ALICA's main thread spins the queue instead of `ros::spin` outside step mode.             | Option 1  |
| Behavior time base          | Keeps `setTimerFactory()`'s ROS or simulation time.                                                          | `steady_clock` wall time outside step mode ([Section 3.3](#lifecycle-clocks-and-step-mode)).                                     | Option 1  |
| Adoption effort             | Each application writes and maintains its own loop.                                                          | On ROS 1: one mode call and built-in queue adapters.                                                                             | Option 2  |
| Cross-thread shutdown       | Unchecked "stop loop before `terminate()`" contract.                                                         | Race-free cross-thread `terminate()` by construction.                                                                            | Option 2  |
| API encapsulation           | `tick()` and fast-path draining are public.                                                                  | `tick()` and fast-path draining stay private.                                                                                    | Option 2  |
| Upstream CI testing         | Downstream applications test their own loop scheduling.                                                      | ALICA CI tests loop scheduling with step-mode `loopClock`.                                                                       | Option 2  |
| Multiple contexts           | One-context-per-thread rule and runtime warning.                                                             | Isolated thread per context by construction.                                                                                     | Option 2  |
| Threaded proxies            | Application **must** replace `alica_dummy_proxy`.                                                            | Posted deliveries serialize `alica_dummy_proxy`.                                                                                 | Option 2  |

Both options meet R1 through R5 and share the same single-thread liveness risks ([Section 5](#5-risks)).
Both also serialize ROS 1 handlers on one thread (ROS 2 out of scope) and give single-step synchronous `stepEngine()`.

### 4.1 Ordering guarantees

| Ordering property              | Default mode today                          | Option 1                                                                                           | Option 2                                                                                                   |
| ------------------------------ | ------------------------------------------- | -------------------------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------- |
| `terminate` after last `run()` | Yes, through blocking timer destructor.     | Yes, without cross-thread waiting: `SyncStopTimerRos` skips already-queued callbacks once stopped. | Yes, unconditionally: main-thread `LoopTimerFactory` destruction drops any queued fire.                    |
| Message handlers vs. `tick()`  | Concurrent across proxy and engine threads. | Strictly between callbacks (never during `tick()`) when the loop serves the proxy's queue.         | Strictly between callbacks (never during `tick()`); on ROS 1, in arrival order with application callbacks. |

### 4.2 Decision requested

This RFC asks the ALICA maintainers to choose **Option 1** or **Option 2** before either implementation PR opens.

**Fallback if maintainers decline both**: `devel` already shares one thread through `setEngineTimerFactory()` with `dedicatedThread() == false`.
Child transitions then wait up to one engine period plus one callback, and step mode is unavailable on that thread.
A small upstream `IAlicaTimer::requestEarlyCall()` hook would restore one-callback transition latency.

---

## 5. Risks

These shared risks apply to both options and only to applications that opt in (R5); option-specific trade-offs appear in [Section 3](#3-implementation).

| Risk                                                | Impact and mitigation                                                                                                                                                                                                                                                                                                                                                                               |
| --------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| **Loss of engine liveness** while a callback blocks | Inherent on one logic thread: ticks and transitions stop until the callback returns. Callers **must** follow the cooperative callback and CSP contracts ([Section 3.1](#31-shared-foundation-and-execution-contracts)) and handle recovery; Option 2's `getLoopStats()` aids stuck-callback detection.                                                                                              |
| **Behavior rate drop** under callback bursts        | Queued callbacks share FIFO execution with behavior timers, lowering effective `run()` rates under load. Both options accept this to preserve today's FIFO arrival order.                                                                                                                                                                                                                           |
| **Multi-agent team stalls** while a callback blocks | Blocking stops outgoing status heartbeats, so teammates drop the agent after `TeamTimeOut`. On resume, `tick()` runs _before_ ALICA reads queued incoming messages, causing a one-tick false timeout against all teammates. Mitigation: keep callbacks short, set `TeamTimeOut` above worst-case blocking time, and optionally skip ALICA's teammate-timeout check for one tick after a long block. |

---

## 6. Implementation notes

This section is for the implementer; reviewers can skip it.

### 6.1 Engine and ROS 1 `roscpp` internals

- **Unbundled engine internals**: an internal no-op `NullTimerFactory` (with unread `dedicatedThread() == false`) satisfies `PlanBase`'s engine-factory reference in both modes.
  The snapshot fast-path visitor swaps `PlanBase::_fpEvents` into a local queue under `PlanBase::_lomutex`, visits active plans unlocked, and prepends unvisited events back.
  In Option 1, `PlanBase::_lomutex` becomes `mutable` for `const` `hasFastPathEvents()`, and `getLoopTime()` exposes `PlanBase::_loopTime`.
- **Noetic `roscpp` (1.17.4) global-queue injection**: `CallbackQueue::addCallback` is `public` and `virtual` even on the global queue.
  `roscpp`'s `TimerManager` queues timer fires this way with a removal ID, and `removeByID` drops only items matching that ID.
  `CallbackQueue::callOne` runs ready items in FIFO order and pushes `TryAgain` items to the back.
  ALICA's wrappers report `ready() == true`, never return `TryAgain`, and carry a per-context removal ID so `detach()` calls `removeByID` during `terminate()`.
- **Global-queue adapter return codes and disable detection**: `runOne()` calls `callOne(0)`; `enqueue()` checks `isEnabled()` first (returning `false` once disabled, because disabled `addCallback` silently drops items).
  In `waitAndRunOne(timeout)`, `Empty` and `TryAgain` map to `WaitResult::TimedOut`, and an empty ALICA wakeup wrapper flags the call so it also returns `TimedOut` rather than `Ran`.
  Once `roscpp` disables the queue, new `callOne` calls return `Disabled`, _except_ an already-blocked `callOne(timeout)` on an empty queue wakes with `Empty`.
  The adapter therefore checks `isEnabled()` after every non-`Called` return and reports `Closed` (from `waitAndRunOne()`, or through `isClosed()` after `runOne()` when busy).
  `EngineLoop` then switches to its own condition variable and moves unexecuted shadow-list entries to its internal queue (each ID runs at most once).

### 6.2 ALICA `devel` code references

Line numbers refer to ALICA PR 553 at commit `02929ff7`:

- `PlanBase` engine period, `run`, `tick()`, plan deletion/`_fpEvents` clear, fast-path visitor, and `setSuccess`/`setFailure` push: `PlanBase.cpp:137-143, 152-344, 386-393` and `AlicaContext.cpp:93-96`.
- Parent re-evaluation on inline child state change: `RunningPlan.cpp:151-153`; runnable dispatch: `RunnableObject.cpp:53-77`; CSP publish timer: `constraintmodul/VariableSyncModule.cpp:68-74`.
- Synchronous `Query::getSolution()` and `GSolver` `AlicaClock` timeout check: `constraintmodul/Query.h:132-155` and `supplementary/constraintsolver/src/GSolver.cpp:54, 160, 199`.
- Timers and clocks: `AlicaTimer.cpp:25-52` (`AlicaSystemTimer`), `AlicaClock.cpp:9-12` (`system_clock`), `alica_ros_proxy/.../AlicaRosTimer.h:39-82, 140-144` (ROS 1 `SyncStopTimerRos` inline first fire, `_userCbInProgress` wait, stop skip), `alica_ros2_proxy/.../AlicaRosTimer.h:28-48, 168-187`.
- Communication and startup: `AlicaContext.h:553-563` and `AlicaContext.cpp:100, 108-112, 224-254` (seven handler functors, pre-engine comm start, `delayStart`), `alica_test_utility/src/TestContext.cpp:40-43`, `AlicaRosCommunication.h:16`, `alica_ros2_proxy/.../AlicaRosCommunication.h:80-81`.
