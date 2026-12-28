"""Manager reports every failure. Only optional A1M helpers can be absent while driving."""
from openpilot.a1m.jetlink_adapter import OWNER

EVIDENCE_PROCESS = "a1m_radar_evidenced"

# The evidence stream has only optional alert and display readers. JetLink still needs
# modeld and the stock service health checks regardless of the USB owner.
_OPTIONAL = frozenset({OWNER, EVIDENCE_PROCESS})


def missing_processes(manager_state) -> list[str]:
  return [p.name for p in manager_state.processes if p.shouldBeRunning and not p.running and p.name not in _OPTIONAL]
