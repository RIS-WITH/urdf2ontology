from abc import abstractmethod
from typing import Dict, List

from urdf2ontology_V2.tasks.VotingTask import VotingTask


class ClassificationTask(VotingTask):
    """Voting task that refines target IDs through an ontology hierarchy."""

    @property
    @abstractmethod
    def initial_concept(self) -> str:
        """Return the starting ontology class for every target."""
        pass

    @abstractmethod
    def refine_task(self, parent_type: str, allowed_types: List[str]):
        """Configure the current parent class and its allowed refinements."""
        pass

    @abstractmethod
    def get_results(self) -> Dict[str, str]:
        """Return a classification for every target processed at this level."""
        pass
