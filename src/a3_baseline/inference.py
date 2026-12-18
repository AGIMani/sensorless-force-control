"""NumPy evaluation of the exported PyTorch GRU equations, reset per window.

Input affine transforms are cached; recurrent state is never carried between
windows. Current is used only for the measured EMA, never as a network input.
"""
from collections import deque, defaultdict
import hashlib
import json
from pathlib import Path

import numpy as np
from threadpoolctl import threadpool_limits

from .config import ARTIFACT_SCHEMA, FEATURE_VERSION, GROUPS, PreprocessConfig
from .features import FeatureBuilder, CausalEMA, reading
from .normalizer import Normalizer


def sigmoid(value):
    return 1 / (1 + np.exp(-np.clip(value, -70, 70)))


class FingerPredictor:
    def __init__(self, name, info, cfg):
        self.name, self.info, self.cfg = name, info, cfg
        self.axes = GROUPS[name]['linear']
        self.builder = FeatureBuilder(name, cfg)
        if info['axes'] != self.axes or info['features'] != self.builder.names:
            raise ValueError(f'{name}：模型电机或特征顺序与训练合同不一致')
        self.norm = Normalizer(info['normalization'])
        self.weights = {}
        arch = info['architecture']
        h, d, j, k = arch['gru_hidden'], arch['inputs'], arch['outputs'], arch['gru_calibration_width']
        shapes = {'gru.weight_ih_l0': (3*h,d), 'gru.weight_hh_l0': (3*h,h),
            'gru.bias_ih_l0': (3*h,), 'gru.bias_hh_l0': (3*h,),
            'head.weight': (j,h), 'head.bias': (j,), 'correction.0.weight': (k,j),
            'correction.0.bias': (k,), 'correction.2.weight': (j,k), 'correction.2.bias': (j,),
            'output_scale': (j,), 'output_bias': (j,)}
        if set(info['weights']) != set(shapes) or d != len(self.builder.names) or j != len(self.axes):
            raise ValueError(f'{name}：GRU 架构不匹配')
        for key, shape in shapes.items():
            item = info['weights'][key]
            a = np.asarray(item['values'], dtype=np.float32)
            if tuple(item['shape']) != shape or a.size != int(np.prod(shape)) or not np.isfinite(a).all():
                raise ValueError(f'{name}：权重无效 {key}')
            self.weights[key] = a.reshape(shape)
        self.hidden_size = h
        self.gates = deque(maxlen=cfg.window)
        self.ema = CausalEMA(cfg.ema_tau_s)

    def reset(self):
        self.builder.reset()
        self.gates.clear()
        self.ema.reset()

    def prepare(self, source_s, host_s, motors, board, segment, faults):
        currents = [reading(motors.get(mid, {}), 'iq_meas') for mid in self.axes]
        if any(mid in faults for mid in self.axes):
            self.reset()
            return {'ready': False, 'reason': 'reported_protection_active', 'frames': 0}
        if any(not r[1] for r in currents):
            self.reset()
            return {'ready': False, 'reason': 'invalid_iq_telemetry', 'frames': 0}
        modes = tuple((motors.get(mid, {}).get('state') or {}).get('control_mode') for mid in self.axes)
        row = self.builder.step(source_s, host_s, motors, board, (segment, modes))
        if row is None:
            self.reset()
            return {'ready': False, 'reason': 'invalid_kinematics_or_state', 'frames': 0}
        if row['reset']:
            self.gates.clear()
        x = self.norm.inputs(row['x'])
        measured = self.ema.step([r[0] for r in currents], row['dt'], row['reset'])
        self.gates.append(x @ self.weights['gru.weight_ih_l0'].T + self.weights['gru.bias_ih_l0'])
        return {'ready': bool(row['ready']), 'reason': 'ready' if row['ready'] else 'warming_up',
            'frames': self.builder.count, 'measured_ema_iq': measured.tolist(),
            'out_of_training_range': self.norm.out_of_range(row['x'], self.info['features'])}

    def finish(self, hidden, result):
        w = self.weights
        z = hidden @ w['head.weight'].T + w['head.bias']
        correction = np.tanh(z @ w['correction.0.weight'].T + w['correction.0.bias'])
        correction = correction @ w['correction.2.weight'].T + w['correction.2.bias']
        normalized = (z + correction) * w['output_scale'] + w['output_bias']
        predicted = self.norm.inverse(normalized)
        if not np.isfinite(predicted).all():
            self.reset()
            return {'ready': False, 'reason': 'non_finite_prediction', 'frames': 0}
        measured = np.asarray(result['measured_ema_iq'], dtype=np.float32)
        return {**result, 'axes': self.axes, 'predicted_ema_iq': predicted.tolist(),
            'residual_iq': (measured-predicted).tolist(), 'unit': 'original_iq_unit', 'apply_second_ema': False}


class BaselineModel:
    def __init__(self, path):
        self.path = str(Path(path))
        raw = Path(path).read_bytes()
        self.sha256 = hashlib.sha256(raw).hexdigest()
        doc = json.loads(raw.decode('utf-8-sig'))
        if doc.get('schema') != ARTIFACT_SCHEMA or not doc.get('trained') or doc.get('route') != 'gru_window':
            raise ValueError('请选择已训练的 a3_no_load_model_v1 / gru_window 模型 JSON')
        if doc.get('preprocessing', {}).get('version') != FEATURE_VERSION:
            raise ValueError('模型预处理版本不匹配')
        self.cfg = PreprocessConfig(**doc['preprocessing'])
        if self.cfg.nominal_hz != 50 or self.cfg.window != 125:
            raise ValueError('当前在线检测支持 50 Hz、125 帧固定窗口模型')
        self.condition_id = doc['dataset']['condition_id']
        # Exported training traces dominate the 80 MB artifact; live evaluation
        # needs only the weights and preprocessing contract.
        self.groups = {name: FingerPredictor(name, {k:v for k,v in info.items() if k not in ('traces','history')}, self.cfg)
                       for name, info in doc['groups'].items() if name in GROUPS}
        if not self.groups:
            raise ValueError('模型没有可用手指')
        self.identity = doc['dataset'].get('identity', {})
        self.metadata = {k: doc.get(k) for k in ('schema','software_version','route','run_id','created_at','preprocessing','protocol','limitations')}
        self.metadata.update(path=self.path, sha256=self.sha256, condition_id=self.condition_id,
            groups={name: {'name': GROUPS[name]['name'], 'axes': p.axes,
                          'architecture': p.info['architecture'],
                          'test_mae': {mid: p.info.get('metrics', {}).get('test', {}).get('per_axis', {}).get(mid, {}).get('all', {}).get('mae') for mid in p.axes}}
                    for name, p in self.groups.items()})
        # One BLAS thread avoids oversubscription on many tiny recurrent matrices.
        self._blas_limit = threadpool_limits(limits=1, user_api='blas')

    def reset(self):
        for predictor in self.groups.values():
            predictor.reset()

    def step(self, source_s, host_s, motors, board=None, segment=None, faults=(), selected_groups=None):
        results, families = {}, defaultdict(list)
        for name, predictor in self.groups.items():
            if selected_groups is not None and name not in selected_groups:
                continue
            result = predictor.prepare(source_s, host_s, motors, board, segment, faults)
            results[name] = result
            if result['ready']:
                families[predictor.hidden_size].append(predictor)
        for hidden_size, predictors in families.items():
            gates = np.stack([np.asarray(p.gates) for p in predictors])
            wh = np.stack([p.weights['gru.weight_hh_l0'].T for p in predictors])
            bh = np.stack([p.weights['gru.bias_hh_l0'] for p in predictors])
            hidden = np.zeros((len(predictors), hidden_size), dtype=np.float32)
            for t in range(self.cfg.window):
                gh = (hidden[:, None, :] @ wh)[:, 0, :] + bh
                gi = gates[:, t, :]
                r = sigmoid(gi[:, :hidden_size] + gh[:, :hidden_size])
                z = sigmoid(gi[:, hidden_size:2*hidden_size] + gh[:, hidden_size:2*hidden_size])
                n = np.tanh(gi[:, 2*hidden_size:] + r*gh[:, 2*hidden_size:])
                hidden = n + z*(hidden-n)
            for i, predictor in enumerate(predictors):
                results[predictor.name] = predictor.finish(hidden[i], results[predictor.name])
        return results
