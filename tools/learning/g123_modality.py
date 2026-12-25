"""GR00T N1.6 custom embodiment for absolute G1_23 arm and normalized DFX targets."""
from gr00t.configs.data.embodiment_configs import register_modality_config
from gr00t.data.embodiment_tags import EmbodimentTag
from gr00t.data.types import ActionConfig, ActionFormat, ActionRepresentation, ActionType, ModalityConfig

GROUPS = {"left_arm": (0,5), "right_arm": (5,10), "left_hand": (10,16), "right_hand": (16,22)}
LANGUAGE = "annotation.human.task_description"
CONFIG = {
    "video": ModalityConfig(delta_indices=[0], modality_keys=["head"]),
    "state": ModalityConfig(delta_indices=[0], modality_keys=list(GROUPS)),
    "action": ModalityConfig(delta_indices=list(range(16)), modality_keys=list(GROUPS),
        action_configs=[ActionConfig(rep=ActionRepresentation.ABSOLUTE, type=ActionType.NON_EEF,
                                    format=ActionFormat.DEFAULT) for _ in GROUPS]),
    "language": ModalityConfig(delta_indices=[0], modality_keys=[LANGUAGE]),
}
register_modality_config(CONFIG, embodiment_tag=EmbodimentTag.NEW_EMBODIMENT)
