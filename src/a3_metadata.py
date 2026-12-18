"""Explicit A3.2 18+2 identity and source declarations (never infer device state)."""
from __future__ import annotations

import copy
import hashlib
import json
import xml.etree.ElementTree as ET
from pathlib import Path
from a3_motion import IDS, ROTARY, WIRING, LABELS

REVISION = "2026-09-30-r2"
APP_VERSION = "A3.2-tools-2026.11.13-gravity-multi-short-hold-v7"
PROTOCOL = "AA55-H7-self18-MIT2-fun02-444-or-484-fun20-100"
PARSER = "a3_capture_r2/1.1"


def digest(obj):
    return hashlib.sha256(json.dumps(obj, ensure_ascii=False, sort_keys=True, allow_nan=False).encode()).hexdigest()


def urdf_info(root):
    path = Path(root) / "assets" / "A3.2_0908-2011.urdf"
    if not path.is_file():
        return {"file": "assets/A3.2_0908-2011.urdf", "sha256": None, "joints": {}}
    raw = path.read_bytes()
    robot = ET.fromstring(raw)
    joints = {}
    for j in robot.findall("joint"):
        if j.get("type") == "fixed":
            continue
        joints[j.get("name")] = {"type": j.get("type"), "axis": j.find("axis").get("xyz"),
                                 "limits": dict(j.find("limit").attrib)}
    return {"file": "assets/A3.2_0908-2011.urdf", "sha256": hashlib.sha256(raw).hexdigest(),
            "robot_name": robot.get("name"), "version": "0908-2011", "joint_angle_unit": "rad",
            "length_unit": "m", "joints": joints, "mesh_resources_included": False}


def default_mapping(urdf, hand=None):
    out = {}
    for i, (mid, (finger, zh, joint, stroke)) in enumerate(zip(IDS, WIRING)):
        bus = "CAN1" if i < 8 else "CAN2" if i < 16 else "CAN3"
        node = i + 1 if i < 8 else i - 7 if i < 16 else i - 15 if i < 18 else i - 17
        mit = i >= 18
        jf = "mid" if finger == "middle" else finger
        candidate = f"left_hand_{jf}_{joint}_joint" if joint != "rotaback_joint2" else "left_hand_thumb_rotaback_joint2"
        # This is a model candidate, not an assertion of handedness or a physical check.
        jname = candidate if candidate in urdf.get("joints", {}) else None
        action = {"rota_block": "横摆", "rotaback_joint2": "向掌心屈伸", "swing": "侧摆", "SWING": "侧摆"}.get(joint, joint + "屈伸")
        display_hand = {"left": "左手", "right": "右手"}.get(hand, "手型待确认")
        out[mid] = {
            "motor_id": mid, "actuator_id": None, "hand": hand, "finger": finger,
            "joint": jname, "joint_id": jname, "urdf_joint": jname, "joint_code": joint,
            "finger_name_zh": zh, "joint_name_zh": action, "display_name": f"{display_hand}·{zh}·{action}·{mid}",
            "physical_joint_label": LABELS[mid], "motion_role": action,
            "kind": "rotary" if mid in ROTARY else "linear", "unit": "deg" if mid in ROTARY else "mm",
            "source_slot": mid, "logical_id": None, "installed": True, "bus": bus, "local_id": node,
            "can_id": (0x706 if i == 18 else 0x70A) if mit else None,
            "transport_path": f"H7/{bus}/{'MIT' if mit else 'self'}/M{node}",
            "command_can_id": (0x505 if i == 18 else 0x509) if mit else 0x211,
            "mapping_status": "configured", "mapping_source": "user_wiring_2026-10-08",
            "mapping_version": "A3.2-user-18+2-r1", "mapping_source_sha256": digest(WIRING),
            "urdf_binding_status": "unverified", "urdf_binding_reason": "依据用户接线与动作配置；左右手、实物绑定和装配编号需核验",
            "verified_by": None, "verified_at": None, "verification_method": None, "evidence_ref": None,
            "source_aliases": [f"#{i:02d}" if not mit else f"MIT{i-18}"],
            "stroke_mm_from_user": stroke,
            "position_definition": {
                "command_frame": "motor" if mit else "actuator", "feedback_frame": "motor" if mit else "actuator",
                "position_frame": "motor" if mit else "actuator", "positive_direction": None, "zero_definition": None,
                "encoder_unit": "count_2097152_per_motor_turn" if mit else None,
                "command_to_feedback": {"method": None, "scale": None, "offset": None, "source": None, "version": None, "verified": False},
                "gear_ratio": 50.0 if mit else None, "gear_ratio_definition": "motor_angle/output_angle" if mit else None,
                "gear_ratio_source": "existing_host_MIT_GEAR_RATIO" if mit else None,
                "gear_ratio_verified": False, "joint_conversion_ref": None, "wrap_rule": None,
                "host_ui_to_wire": {"scale": 50 if mit else 1, "offset": 0, "source": "existing_serializer"},
            },
        }
    return out


def validate_mapping(mapping, urdf):
    if not isinstance(mapping, dict) or set(mapping) != set(IDS):
        raise ValueError("映射文件必须包含 S00～S17、MIT0、MIT1 共 20 台电机")
    result = copy.deepcopy(mapping)
    seen = set()
    for mid, m in result.items():
        if m.get("motor_id") != mid or m.get("kind") != ("rotary" if mid in ROTARY else "linear"):
            raise ValueError(f"{mid} 槽位身份或类型不匹配")
        if m.get("hand") not in ("left", "right", None):
            raise ValueError("hand 只能为 left/right/null")
        joint = m.get("urdf_joint")
        if joint and joint not in urdf.get("joints", {}):
            raise ValueError(f"{joint} 不在当前 URDF 中")
        if joint and joint in seen:
            raise ValueError(f"URDF 关节重复绑定：{joint}")
        seen.add(joint)
        m["joint"] = m["joint_id"] = joint
        if m.get("mapping_status") == "verified":
            if not all(m.get(k) for k in ("actuator_id", "hand", "finger", "joint", "verified_by", "verified_at", "verification_method", "evidence_ref")):
                raise ValueError(f"{mid} 核验信息不完整，不能标为 verified")
            if not joint.startswith(m["hand"] + "_"):
                raise ValueError(f"{mid} 手型与 URDF 不一致")
            m["urdf_binding_status"] = "matched"
    return result


def units(mapping):
    currents, temperatures, positions = {}, {}, {}
    for mid, m in mapping.items():
        mit = mid.startswith("MIT")
        currents[mid] = {}
        for signal in ("iq_meas", "iq_ref", "gravity_iq", "id_meas", "id_ref"):
            known = (mit and signal == "iq_meas") or (not mit and signal == "gravity_iq")
            currents[mid][signal] = {
                "raw_unit": ("A" if mit else "mA") if known else "unknown_raw",
                "a_per_raw_unit": (1.0 if mit else 0.001) if known else None,
                "raw_zero_offset": 0 if known else None, "polarity": 1 if known else None,
                "physical_quantity": "FOC_q_axis" if signal in ("iq_meas", "iq_ref") else None,
                "reference_side": "motor" if mit else None,
                "source": "MIT_status_iq_code_11_over_4096" if mit else "h7_fun02",
                "scale_version": PROTOCOL if known else None, "calibration_id": None, "verified": False,
            }
        temperatures[mid] = {"sensor_id": f"{mid}.mcu" if not mit else None, "sensor_type": None,
                             "sensor_location": "mcu" if not mit else None, "raw_unit": "centi_degC" if not mit else None,
                             "scale": .01 if not mit else None, "offset": 0 if not mit else None,
                             "calibration_id": None, "filter": None, "update_period_s": None, "valid_range_c": None}
        positions[mid] = {"unit": m["unit"], "frame": m["position_definition"]["position_frame"],
                          "velocity_unit": m["unit"] + "/s", "source": PROTOCOL}
    return {"linear_position": "mm", "rotary_position": "deg", "linear_velocity": "mm/s", "rotary_velocity": "deg/s",
            "temperature": "degC", "current_by_motor": currents, "temperature_by_motor": temperatures, "position_by_motor": positions}


STREAMS = {"board": ("h7_fun03", 2.0), "protect": ("h7_fun06", None), "tactile": ("h7_fun04", None),
           "link": ("host_link", None), "runtime": ("host_motion", None), "gravity": (None, None),
           "driver": (None, None), "driver_rotary": (None, None), "current_debug": (None, None),
           "imu": (None, None), "franka": (None, None), "force": (None, None), "video": (None, None)}


def source_catalog(mapping, observed):
    sources = {}
    for sid, (source, period) in STREAMS.items():
        sources["stream:" + sid] = {"supported": source is not None, "available": observed.get(sid, 0) > 0,
            "source": source, "reason": None if observed.get(sid) else "not_received" if source else "not_supported_by_current_app_protocol",
            "expected_period_s": period, "clock": "host_receive", "source_clock": None}
    for mid in mapping:
        mit = mid.startswith("MIT")
        for field in ("pos_actual", "pos_ref", "iq_meas", "iq_ref", "temperature_c", "gravity_iq", "source_time", "command_execution", "fault_status"):
            supported = field not in ("source_time", "command_execution") and (field not in ("pos_ref", "iq_ref", "temperature_c", "gravity_iq") if mit else field != "fault_status")
            sources[f"{mid}.{field}"] = {"supported": supported, "available": bool(observed.get(f"{mid}.{field}")),
                "source": "MIT_status_in_h7_fun02" if mit else "h7_fun02", "reason": None if observed.get(f"{mid}.{field}") else "not_received_or_invalid" if supported else "protocol_gap",
                "expected_period_s": None, "aggregate_expected_period_s": .01, "clock": None,
                "freshness": "unknown_no_per_axis_source_timestamp"}
    return sources


def data_gaps(mapping):
    gaps = []
    def add(code, ids, fields, reason, status, analyses, required):
        gaps.append(dict(code=code, motor_ids=list(ids), field_paths=fields, reason=reason,
                         source_status=status, affected_analyses=analyses, required_source=required))
    unresolved = [mid for mid, m in mapping.items() if m.get("mapping_status") != "verified" or m.get("urdf_binding_status") != "matched" or not m.get("actuator_id") or not m.get("hand")]
    if unresolved:
        add("identity_unverified", unresolved, ["motor_mapping"], "unverified_mapping", "assembly_mapping",
            ["position_following", "joint_animation"], "左右手、装配执行器编号及逐轴 URDF 核验证据")
    add("position_calibration", IDS, ["position_definition", "kinematic_calibration"], "uncalibrated", "physical_calibration",
        ["position_following", "joint_animation"], "零位、正向、行程到关节角及减速比核验")
    add("axis_freshness", IDS, ["source_time", "field_sources", "command_execution"], "unsupported", "firmware_protocol",
        ["position_following", "delay_estimation", "current_loop_diagnosis"], "逐轴更新时间、目标接收/执行确认与跨时钟同步")
    add("current_calibration", IDS, ["units.current_by_motor"], "uncalibrated", "physical_calibration",
        ["current_physical", "current_loop_diagnosis"], "逐信号电流比例、零偏、极性及标定")
    add("thermal_protection", IDS, ["protection.thresholds", "temperature.protection_used_c", "state.output_stage_enabled"], "unsupported", "firmware_protocol",
        ["thermal_protection_diagnosis"], "设备使能、保护门限/恢复原因和同步源时间；MIT 温度未上传")
    add("current_loop", IDS, ["id_meas", "id_ref", "integrator", "saturation", "sample_cycle_id"], "unsupported", "firmware_protocol",
        ["current_loop_diagnosis"], "同步高速电流环诊断、控制参数与限幅状态")
    add("load_pose", IDS, ["attitude", "force", "contact", "gravity"], "unsupported", "current_app_sources",
        ["load_gravity_diagnosis"], "有效姿态、接触/载荷、力常数、实际补偿链")
    return gaps
