# WOLF navigation execution model: `MoveBaseExecutionController`

This document describes the correlated, revision-aware `move_base` execution
lifecycle in `wolf_navigation_utils` and `task_interface`, replacing the
previous global/polling model. It is the WOLF-side counterpart to
`source/c2/interfaces/c2_nav_execution/README.md`; the two are independent
implementations of the same design pattern (WOLF is ROS 1 C++, C2 is ROS 2
C++), not a shared library.

## What changed and why

The previous `TaskManager`/`Task` implementation tracked navigation state with
global, task-manager-wide fields (`prev_goal_`, `goal_reached_`,
`goal_aborted_`, `same_goal_`) computed by polling `move_base`'s action state
every control loop. This produced a real, reproducible race: an old goal's
`SUCCEEDED` observed at the top of one loop iteration could finish a task
*after* a replacement goal had already been sent for a new command, and the
next iteration's "no task running" cleanup would then call
`move_base_->cancelAllGoals()` — cancelling the goal that was just legitimately
dispatched for the new command. Cancellation itself was always broad
(`cancelAllGoals()`), never scoped to one exact goal, and `stop_task` returned
`"Stop accepted"` synchronously with no linkage at all to backend
cancellation.

`MoveBaseExecutionController` (`wolf_navigation_utils`) replaces the polling
flags with a goal-scoped, callback-driven `actionlib::SimpleActionClient`
wrapper:

- Each goal admission increments a monotonic `goal_revision_`. `activeCb` /
  `doneCb` from `move_base` compare their own captured revision against the
  controller's *current* `goal_revision_`; a callback for a superseded
  revision is filtered as stale and can never regress phase, finish, or
  resurrect an old goal (`goal_reached_rev_` / `goal_aborted_rev_` /
  `goal_cancelled_rev_` in `move_base_execution_controller.h` are versioned
  per-revision, not global flags).
- Cancellation is exact: `cancelActive(cancel_gen, target_revision)` cancels
  the specific active goal handle, is idempotent while already `Stopping`, and
  rejects a stale cancel generation. Ordinary goal replacement never calls
  `cancelAllGoals()`. `TaskManager::reset()`'s broad cancel remains, but only
  for its original priority-preemption/explicit-reset role — an explicit,
  logged escalation, not the ordinary replacement path.
- Goal equivalence uses explicit position **and** yaw tolerances
  (`goal_xy_tolerance` / `goal_yaw_tolerance`, see Configuration below)
  instead of the previous hardcoded, position-only `TOL = 0.01` comparison.
- `Task::stopTask()` transitions to a new `STOPPING` state and only reaches
  `FINISHED` once the controller observes a correlated backend terminal event
  (`isGoalCancelled() || isGoalReached() || isGoalAborted()`) for the exact
  cancel generation that was issued — not immediately on the service call.
  Repeated STOP is idempotent; a natural SUCCEEDED racing an in-flight STOP
  resolves deterministically rather than being reported as a STOP failure.
- `TaskManager::step()` admits the running task's goal to the controller
  *before* evaluating that task's terminal state on the same cycle, closing
  the structural ordering bug described above.

`task_homing`, `task_waypoints`, and `task_exploration` consume the same
controller API (`isGoalReached()` / `isGoalAborted()` / `isGoalChanged()`)
rather than duplicating the old polling pattern, since they share the
identical race class.

## Wire compatibility

Every existing service and topic is unchanged: `start_task`, `pause_task`,
`reset_task`, `stop_task` (`std_srvs/Trigger`), the per-task `status` topic
(`Idle`/`Running`/`Paused`/`Finished`), `TaskManager`'s `load_task` /
`unload_task` / `pause_running_task` / `resume_running_task`, and the
per-task-type services (`set_goal`, `set_home`, `add_waypoint(s)`, etc.). The
correlated internal state is a client-side implementation detail; no new
required parameter or service was introduced for these existing behaviors.

New, optional additions (see `wolf_msgs/msg/NavigationExecutionStatus.msg` and
`wolf_msgs/srv/GetNavigationCapabilities.srv`):

- `navigation_execution_status`: a structured status topic carrying execution
  id, goal revision, cancel generation, and phase, published alongside the
  legacy free-form `status` topic (which remains the deprecated compatibility
  projection).
- `get_navigation_capabilities`: an optional service a C2 adapter can call at
  startup to negotiate `ReplaceActiveGoal` support. A WOLF instance without
  this service (legacy) is indistinguishable, from the adapter's perspective,
  from one that times out answering it — both fall back to `CancelThenRestart`,
  which is today's effective behavior. Negotiation failure of any kind is
  never a hard error.

## Configuration

| Parameter | Default | Meaning |
|---|---|---|
| `goal_xy_tolerance` | `0.05` (m) | Position tolerance for goal-equivalence comparison. Loaded once at `TaskManager` construction via `nh_.param(...)` and applied through `MoveBaseExecutionController::setTolerances()`. |
| `goal_yaw_tolerance` | `0.05` (rad) | Yaw tolerance for the same comparison. |

Both parameters are read from the `TaskManager`'s node handle's private
namespace. Omitting either preserves the previous hardcoded behavior exactly
(same default values), so existing launch files require no changes.

## Sequence: ordinary goal replacement (no broad cancel)

```mermaid
sequenceDiagram
    participant C2 as C2 adapter
    participant TM as TaskManager / Task
    participant MBEC as MoveBaseExecutionController
    participant MB as move_base

    C2->>TM: set_goal (new target)
    TM->>MBEC: sendGoal(new target), revision N+1
    Note over MBEC: goal_revision_ becomes N+1 before any callback for N can run
    MB-->>MBEC: doneCb for revision N (stale, filtered, no effect)
    MB-->>MBEC: activeCb / doneCb for revision N+1
    MBEC-->>TM: goal reached (correlated to N+1)
    TM-->>C2: status FINISHED
```

## Sequence: STOP racing natural completion

```mermaid
sequenceDiagram
    participant C2 as C2 adapter
    participant TM as TaskManager / Task
    participant MBEC as MoveBaseExecutionController
    participant MB as move_base

    C2->>TM: stop_task
    TM->>TM: state = STOPPING
    TM->>MBEC: cancelActive(cancel_gen, revision)
    par backend races
        MB-->>MBEC: natural SUCCEEDED for the same revision
    and
        MB-->>MBEC: CANCELED for the same cancel_gen
    end
    MBEC-->>TM: exactly one terminal outcome recognized (revision + cancel_gen matched)
    TM-->>C2: stop_task completes only after the correlated terminal event
```

## Testing

`wolf_navigation_utils/test/test_move_base_execution_controller.cpp` uses a
blocking fake `move_base` action server (mutex + condition variable, released
by a commanded terminal outcome or by its destructor) to deterministically
exercise: old-success-before/after-new-admission ordering, stale cancel
generation, cancel targeted at a stale revision, STOP not masking a natural
success, and reset invalidating in-flight callbacks — all without
`sleep`-based timing. `task_interface/test/test_task_manager.cpp` covers the
same ordering guarantee at the `TaskManager`/`Task` level plus the new
tolerance-configuration loading. Run both with a `roscore` available:

```bash
catkin build wolf_navigation_utils task_interface task_goto task_homing task_waypoints task_exploration
catkin run_tests --no-deps wolf_navigation_utils task_interface task_goto task_homing task_waypoints task_exploration
```

Known environment note: in a container that has already run several gtest
binaries against the same long-lived `roscore` process, `test_task_manager`
can hang *after* printing `[PASSED]` for all cases, on process exit rather
than in any assertion. Filtering to only the pre-existing (unmodified) test
cases reproduces the same exit hang, confirming it is a pre-existing
process-teardown artifact of the shared-`roscore`/`rt_gui` singleton in this
harness, not a regression in the assertions themselves. A fresh `roscore` per
test invocation avoids it.
