"""Versioned feature and experiment contracts shared by training and inference."""
from dataclasses import asdict, dataclass

CAPTURE_SCHEMA = "a3_network_capture_v1"
ARTIFACT_SCHEMA = "a3_no_load_model_v1"
FEATURE_VERSION = "fixed_condition_causal_v1"
ROUTES = ("tcn", "gru_window", "gru_stream")
ROUTE_NAMES = {"tcn": "TCN", "gru_window": "固定窗口 GRU", "gru_stream": "流式 GRU"}
GROUPS = {
    "index": {"name": "食指", "linear": ["S11", "S12", "S13"], "rotary": ["S15"]},
    "middle": {"name": "中指", "linear": ["S08", "S09", "S10"], "rotary": ["S14"]},
    "ring": {"name": "无名指", "linear": ["S03", "S04", "S05"], "rotary": ["S07"]},
    "pinky": {"name": "小指", "linear": ["S00", "S01", "S02"], "rotary": ["S06"]},
    "thumb": {"name": "拇指", "linear": ["S16", "S17"], "rotary": ["MIT0", "MIT1"]},
}


@dataclass(frozen=True)
class PreprocessConfig:
    version: str = FEATURE_VERSION
    nominal_hz: float = 50.0
    ema_tau_s: float = 0.060
    window: int = 125
    max_gap_s: float = 0.060
    derivative_points: int = 5
    direction_speed_mm_s: float = 0.10
    reversal_distance_mm: float = 0.03
    direction_confirm_s: float = 0.04
    board_max_age_s: float = 5.0
    elapsed_cap_s: float = 120.0


@dataclass(frozen=True)
class TrainingConfig:
    epochs: int = 300
    batch_size: int = 64
    tbptt: int = 256
    learning_rate: float = 0.001
    min_learning_rate: float = 0.00001
    weight_decay: float = 0.001
    dropout: float = 0.08
    gradient_clip: float = 1.0
    hold_weight: float = 2.0
    bias_loss_weight: float = 0.05
    huber_beta: float = 1.0
    seed: int = 20261014
    device: str = "auto"
    trace_limit: int = 5000

    def validate(self):
        if self.epochs < 1 or self.batch_size < 1 or self.tbptt < 1:
            raise ValueError("轮次、批大小与 TBPTT 长度必须为正整数")
        if not 0 <= self.dropout < 1 or not 0 < self.min_learning_rate <= self.learning_rate:
            raise ValueError("Dropout / 学习率配置无效")
        if min(self.weight_decay, self.bias_loss_weight) < 0 or min(self.gradient_clip, self.huber_beta, self.hold_weight) <= 0:
            raise ValueError("损失函数或优化器配置无效")
        if self.trace_limit < 100:
            raise ValueError("每段曲线保留点数至少为 100")
        return asdict(self)


def feature_names(group):
    """Triplets [value, validity, observation-age] in a stable documented order."""
    names = []
    for mid in GROUPS[group]["linear"]:
        names.extend(f"{mid}.{key}" for key in (
            "q_mm", "v_mm_s", "a_mm_s2", "mcu_temperature_c", "last_direction",
            "last_reversal_q_mm", "log1p_hold_s", "log1p_since_reversal_s"))
    for mid in GROUPS[group]["rotary"]:
        names.extend((f"{mid}.q_deg", f"{mid}.v_deg_s"))
    names.extend(("board.vin24_v", "board.ntc_c_c", "source.dt_s"))
    return [f"{name}.{part}" for name in names for part in ("value", "valid", "age_s")]
