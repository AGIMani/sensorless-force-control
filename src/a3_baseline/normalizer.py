"""Exact normalization contract from the user training project."""
import numpy as np

class Normalizer:
    def __init__(self, state):
        self.state = state
        for key in ("x_mean", "x_scale", "y_mean", "y_scale", "x_min", "x_max"):
            setattr(self, key, np.asarray(state[key], dtype=np.float32))
            if not np.isfinite(getattr(self, key)).all():
                raise ValueError(f"归一化参数 {key} 含非有限值；请检查采集单位和数值")
        if (self.x_scale <= 0).any() or (self.y_scale <= 0).any():
            raise ValueError("归一化尺度必须大于零")

    @classmethod
    def fit(cls, segments, cfg):
        if any(s.split != "train" for s in segments):
            raise ValueError("归一化只能拟合训练集")
        x = np.concatenate([s.x for s in segments])
        y = np.concatenate([s.y[cfg.window - 1:] for s in segments])
        values, valid = x[:, 0::3], x[:, 1::3] > 0
        count = valid.sum(axis=0)
        mean = np.where(valid, values, 0).sum(axis=0, dtype=np.float64) / np.maximum(count, 1)
        variance = np.where(valid, (values - mean) ** 2, 0).sum(axis=0) / np.maximum(count, 1)
        scale = np.sqrt(variance)
        scale[scale < 1e-4] = 1.0
        low = np.min(np.where(valid, values, np.inf), axis=0)
        high = np.max(np.where(valid, values, -np.inf), axis=0)
        low[count == 0] = high[count == 0] = 0.0
        y_scale = np.std(y, axis=0, dtype=np.float64)
        y_scale[y_scale < 1e-4] = 1.0
        state = {"fit_split": "train", "x_mean": mean.tolist(), "x_scale": scale.tolist(),
                 "x_min": low.tolist(), "x_max": high.tolist(), "x_valid_count": count.tolist(),
                 "y_mean": np.mean(y, axis=0, dtype=np.float64).tolist(), "y_scale": y_scale.tolist(),
                 "age_transform": "log1p(age_s) when known, -1 when unknown; masks unchanged"}
        return cls(state)

    def inputs(self, x):
        y = np.array(x, dtype=np.float32, copy=True)
        valid = y[..., 1::3] > 0
        y[..., 0::3] = np.where(valid, (y[..., 0::3] - self.x_mean) / self.x_scale, 0.0)
        age = y[..., 2::3]
        y[..., 2::3] = np.where(age >= 0, np.log1p(np.maximum(age, 0)), -1.0)
        return y

    def targets(self, y):
        return ((y - self.y_mean) / self.y_scale).astype(np.float32)

    def inverse(self, y):
        return y * self.y_scale + self.y_mean

    def out_of_range(self, x, names):
        values, valid = np.asarray(x)[0::3], np.asarray(x)[1::3] > 0
        margin = np.maximum(0.1 * (self.x_max - self.x_min), self.x_scale * 0.05)
        bad = valid & ((values < self.x_min - margin) | (values > self.x_max + margin))
        return [names[3 * i].removesuffix(".value") for i in np.flatnonzero(bad)]
