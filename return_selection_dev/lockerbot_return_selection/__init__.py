"""Return planning and temporary-DB simulation; importing does not require ROS."""

from .selection import (
    AuthenticatedSession, Code, Issue, ItemSnapshot, OperationStatus, ReturnPlan,
    ReturnRequest, SelectionError, select_return_targets,
)
from .storage_adapter import select_from_storage
from .perception import (
    DetectionBatch, DetectionCheck, DetectionQuery, Observation, Pose,
    assess_detection, detection_queries, mock_detection,
)
from .assessment import OverallAssessment, combine_results
from .simulation import (
    OutcomeOverride, SimulationOptions, SimulatedItemResult, RecordedSimulationResult,
    SimulationReport, RetryReport, RecordFailure, RecordRetryReport, SimulatedReturnExecutor,
)

__all__ = [
    "AuthenticatedSession", "Code", "Issue", "ItemSnapshot", "OperationStatus",
    "ReturnPlan", "ReturnRequest", "SelectionError", "select_return_targets",
    "select_from_storage", "DetectionBatch", "DetectionCheck", "DetectionQuery",
    "Observation", "Pose", "assess_detection", "detection_queries", "mock_detection",
    "OverallAssessment", "combine_results",
    "OutcomeOverride", "SimulationOptions", "SimulatedItemResult", "RecordedSimulationResult",
    "SimulationReport", "RetryReport", "RecordFailure", "RecordRetryReport", "SimulatedReturnExecutor",
]
