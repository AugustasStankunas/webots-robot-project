"""Registry of decision algorithms (name used in --strategy -> class)."""

from .fsm import FSMStrategy
from .manual import ManualStrategy
from .my_strategy import MyStrategy
from .subsumption import SubsumptionStrategy
from .utility import UtilityStrategy

STRATEGIES = {
    "fsm": FSMStrategy,                  # finite state machine
    "subsumption": SubsumptionStrategy,  # behaviour layers by priority
    "utility": UtilityStrategy,          # weighted scoring of options
    "manual": ManualStrategy,            # keyboard
    "my_strategy": MyStrategy,           # template for your own
}
