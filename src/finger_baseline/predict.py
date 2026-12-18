"""Position + temperature -> signed raw no-load Iq. Inference needs NumPy only."""
import argparse
import json
from pathlib import Path

import numpy as np

from .config import FINGERS, TEMPERATURE_MIN_C, TEMPERATURE_MAX_C


class FingerModel:
    def __init__(self, bundle):
        self.bundle = bundle
        self.finger = bundle.get('finger')
        if bundle.get('schema') != 'finger_no_load_mlp_v1' or self.finger not in FINGERS:
            raise ValueError('Unsupported model schema/finger')
        if bundle.get('motor_ids') != FINGERS[self.finger]['ids']:
            raise ValueError('Model motor slot order does not match the finger contract')
        self.n = len(bundle['motor_ids'])
        limits = bundle.get('closing_position_max_mm', {})
        if (not isinstance(limits, dict) or any(mid not in bundle['motor_ids'] or
                isinstance(v, bool) or not isinstance(v, (float,int)) or not np.isfinite(v) or v <= 0
                for mid,v in limits.items())):
            raise ValueError('Invalid model-specific closing travel limit')
        self.closing_position_max_mm = dict(limits)
        expected = [f'{s}.pos_actual_mm' for s in bundle['motor_ids']] + [f'{s}.temperature_c' for s in bundle['motor_ids']]
        if bundle.get('input_order') != expected or bundle.get('output_unit') != 'raw_iq_counts':
            raise ValueError('Unexpected input order/output units')
        spec = FINGERS[self.finger]
        expected_joints = spec.get('source_joints', spec['joints']) if bundle.get('joint_label_convention') == 'capture_motor_mapping' else spec['joints']
        if bundle.get('joints') != expected_joints:
            raise ValueError('Unexpected joint order')
        self.x_mean = self._vector(bundle['x_mean'], 2*self.n, 'x_mean')
        self.x_scale = self._vector(bundle['x_scale'], 2*self.n, 'x_scale')
        self.y_mean = self._vector(bundle['y_mean'], self.n, 'y_mean')
        self.y_scale = self._vector(bundle['y_scale'], self.n, 'y_scale')
        if np.any(self.x_scale <= 0) or np.any(self.y_scale <= 0):
            raise ValueError('Model scales must be positive')
        self.layers = []
        dim = 2*self.n
        for layer in bundle['layers']:
            w, b = np.asarray(layer['weight'], dtype=float), np.asarray(layer['bias'], dtype=float)
            activation = layer['activation']
            if (w.ndim != 2 or w.shape[1] != dim or b.shape != (w.shape[0],)
                    or not np.all(np.isfinite(w)) or not np.all(np.isfinite(b))
                    or activation not in ('relu', 'linear')):
                raise ValueError('Invalid model layer')
            dim = w.shape[0]
            self.layers.append((w,b,activation))
        if not self.layers or dim != self.n or self.layers[-1][2] != 'linear':
            raise ValueError('Invalid output layer')
        support = bundle['support']
        self.p_min = self._vector(support['p_min'], self.n, 'p_min')
        self.p_max = self._vector(support['p_max'], self.n, 'p_max')
        self.p_scale = self._vector(support['p_scale'], self.n, 'p_scale')
        self.t_min = self._vector(support['t_min'], self.n, 't_min')
        self.t_max = self._vector(support['t_max'], self.n, 't_max')
        self.support_positions = np.asarray(support['positions'], dtype=float)
        self.distance_threshold = float(support['distance_threshold'])
        if (self.support_positions.ndim != 2 or self.support_positions.shape[1] != self.n
                or len(self.support_positions) == 0 or not np.all(np.isfinite(self.support_positions))
                or np.any(self.p_scale <= 0) or np.any(self.p_min > self.p_max)
                or np.any(self.t_min > self.t_max) or not np.isfinite(self.distance_threshold)
                or self.distance_threshold <= 0):
            raise ValueError('Invalid support metadata')

    @staticmethod
    def _vector(values, size, name):
        a = np.asarray(values, dtype=float)
        if a.shape != (size,) or not np.all(np.isfinite(a)):
            raise ValueError(f'{name} must contain exactly {size} finite numbers')
        return a

    def predict_arrays(self, positions_mm, temperatures_c):
        """N x motors arrays; raw numerical predictions without support diagnostics."""
        p, t = np.asarray(positions_mm, dtype=float), np.asarray(temperatures_c, dtype=float)
        if (p.ndim != 2 or p.shape[1] != self.n or t.shape != p.shape
                or not np.all(np.isfinite(p)) or not np.all(np.isfinite(t))):
            raise ValueError(f'Both batch inputs must be finite N x {self.n} arrays')
        if len(p) == 0:
            raise ValueError('Input batch must not be empty')
        for mid,limit in self.closing_position_max_mm.items():
            if np.any(np.abs(p[:, self.bundle['motor_ids'].index(mid)]) > limit + 1e-9):
                raise ValueError(f'{mid} 超过该模型的 {limit:g} mm 行程上限')
        if np.any(t < TEMPERATURE_MIN_C) or np.any(t > TEMPERATURE_MAX_C):
            raise ValueError(f'temperatures must be within [{TEMPERATURE_MIN_C}, {TEMPERATURE_MAX_C}] C; check for sensor sentinels')
        a = (np.concatenate([p,t], axis=1) - self.x_mean) / self.x_scale
        for w, b, activation in self.layers:
            a = a @ w.T + b
            if activation == 'relu':
                a = np.maximum(a, 0.)
        result = a * self.y_scale + self.y_mean
        if not np.all(np.isfinite(result)):
            raise ValueError('Prediction overflow; check input units and range')
        return result

    def predict(self, positions_mm, temperatures_c):
        p = self._vector(positions_mm, self.n, 'positions_mm')
        t = self._vector(temperatures_c, self.n, 'temperatures_c')
        output = self.predict_arrays(p[None,:],t[None,:])[0]
        distance = float(np.min(np.linalg.norm((self.support_positions-p)/self.p_scale, axis=1)))
        in_position = bool(np.all(p >= self.p_min) and np.all(p <= self.p_max)
                           and distance <= self.distance_threshold)
        in_temperature = bool(np.all(t >= self.t_min) and np.all(t <= self.t_max))
        warnings = list(self.bundle.get('warnings', []))
        if not in_position:
            warnings.append('position_combination_outside_training_support')
        if not in_temperature:
            warnings.append('temperature_outside_training_range')
        result = dict(finger=self.finger, motor_ids=self.bundle['motor_ids'], joints=self.bundle['joints'],
                    iq_raw=output.tolist(), output_unit='raw_iq_counts',
                    within_position_support=in_position, within_temperature_range=in_temperature,
                    position_support_distance=distance, warnings=warnings)
        if 'previous_joint_aliases' in self.bundle:
            result['previous_joint_aliases'] = self.bundle['previous_joint_aliases']
        return result


class Predictor:
    def __init__(self, model_dir=None):
        self.model_dir = Path(model_dir) if model_dir is not None else Path(__file__).resolve().parents[1] / 'artifacts' / 'models'
        self.models = {}

    def predict(self, finger, positions_mm, temperatures_c):
        if finger not in FINGERS:
            raise ValueError(f'finger must be one of {list(FINGERS)}')
        if finger not in self.models:
            path = self.model_dir / f'{finger}.json'
            bundle = json.loads(path.read_text(encoding='utf-8'))
            if bundle.get('finger') != finger:
                raise ValueError('Requested finger does not match model file')
            self.models[finger] = FingerModel(bundle)
        return self.models[finger].predict(positions_mm, temperatures_c)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--finger', required=True, choices=list(FINGERS))
    parser.add_argument('--positions', required=True, nargs='+', type=float, help='Actual signed motor positions in mm')
    parser.add_argument('--temperatures', required=True, nargs='+', type=float, help='Driver MCU temperatures in degrees C')
    parser.add_argument('--model-dir', type=Path)
    args = parser.parse_args()
    try:
        result = Predictor(args.model_dir).predict(args.finger, args.positions, args.temperatures)
    except (ValueError, OSError, KeyError) as exc:
        parser.error(str(exc))
    print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
