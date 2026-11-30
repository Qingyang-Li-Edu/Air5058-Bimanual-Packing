"""Compatibility alias: the task pipeline now lives in `fsm.task_fsm` (Steps 1-6 + fault recovery)."""
from fsm.task_fsm import monitor  # noqa: F401
from fsm.task_fsm import run_task as pick_and_pack  # noqa: F401
