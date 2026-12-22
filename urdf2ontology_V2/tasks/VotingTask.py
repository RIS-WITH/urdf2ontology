from abc import ABC, abstractmethod
from typing import Any, List

class VotingTask(ABC):
    def __init__(self, nb_runs: int, keyword: str):
        self.nb_runs = nb_runs
        self.keyword = keyword

    @abstractmethod
    def system_prompt(self) -> str:
        """
        Build the system prompt for this task.
        """
        pass
    
    @abstractmethod
    def user_prompt(self) -> str:
        """
        Build the user prompt for this task.
        """
        pass

    @abstractmethod
    def init_votes(self, data: Any):
        """
        Initialize the votes list for this task.
        """
        pass

    @abstractmethod
    def add_votes(self, votes: Any):
        """
        Add votes to the votes list for this task.
        """
        pass

    @abstractmethod
    def update_votes(self, candites: List[Any]):
        """Finalize votes after all batches in a run have been processed."""
        pass

    @abstractmethod
    def update_candidates(self, candidates: List[Any]):
        """
        Update the candidates list for this task.
        """
        pass

    @abstractmethod
    def get_results(self) -> Any:
        """
        Get the results of the voting task.
        """
        pass

    @abstractmethod
    def create_batches(self, candidates: List[Any], batch_size: int) -> List[List[Any]]:
        """Partition all candidates exactly once into nonempty batches for one run."""
        pass

    @staticmethod
    def _balanced_batches(candidates: List[Any], batch_size: int) -> List[List[Any]]:
        if batch_size <= 0:
            raise ValueError("batch_size must be positive")
        if not candidates:
            return []
        nb_batches = (len(candidates) + batch_size - 1) // batch_size
        batch_length = (len(candidates) + nb_batches - 1) // nb_batches
        return [
            candidates[i:i + batch_length]
            for i in range(0, len(candidates), batch_length)
        ]
