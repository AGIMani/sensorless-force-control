"""Short-hold public helpers and frozen offline validation."""
import json
import struct
import types
from a3_hold_controller import HOLD_LABELS, STATES, REASONS, decode_hold, settled, hold_options
from a3_hold_ui import HoldExperimentMixin


def offline_self_test(base, output):
    """Frozen-package validation only: no connection, no command transmission."""
    from a3_extensions import extended_app
    app=extended_app(base.A3UsbApp,base)()
    app.withdraw();app.update_idletasks()
    labels=[]
    def visit(w):
        for child in w.winfo_children():
            try: labels.append(str(child.cget('text')))
            except Exception: pass
            visit(child)
    visit(app.tab_motion)
    removed = ('正常闭环并记录', '开启短接持位并记录', '恢复正常并结束记录', '导出 S13 CSV')
    single_switch = labels.count('短接持位') == 1 and not any(t in labels for t in removed)
    multi_checks = len(app._hold_vars)==12 and all(f'{label} · {mid}' in labels for mid,label in HOLD_LABELS.items())
    app._hold_set_selection(tuple(HOLD_LABELS))
    multi_round_trip = app._hold_options()['motors']==list(HOLD_LABELS) and all(var.get() for var in app._hold_vars.values())
    app._apply_hold_options({'motor':'S13','exit_mm':.3})
    legacy_recipe = app._hold_options()=={'motors':['S13'],'exit_mm':.3}
    ota = base._ota_mod
    ota_checked = hasattr(ota, 'OtaStartupUnconfirmedError')
    # Exercise the bundled read-only health decoder; never instantiate/open a port.
    sent = []
    health_rsp = bytes((0x98, 0, 1, 1, 2, 1)) + struct.pack('<III', 0x01000003, 0, 10000)
    client = types.SimpleNamespace(
        _send_and_wait=lambda payload, **kw: (sent.append(payload), health_rsp)[1],
        _check_rsp=lambda rsp, cmd: ota.UsbOtaClient._check_rsp(None, rsp, cmd))
    health_checked = (getattr(ota, 'APP_CMD_GET_HEALTH', None) == 0x18 and
                      callable(getattr(ota, 'confirm_persistent_app', None)) and
                      hasattr(ota.UsbOtaClient, 'get_app_health'))
    if health_checked:
        health = ota.UsbOtaClient.get_app_health(client)
        health_checked = (sent == [b'\x18'] and health['running_slot'] == 1 and
                          health['app_version'] == 0x01000003 and health['confirm_state'] == 2 and
                          health['init_complete'] == 1 and health['persisted_boot_confirm'] == 0)
    manifest_checked = callable(getattr(ota, 'load_image_expectation', None))
    vector_checked = False
    try:
        ota.validate_image_for_slot(struct.pack('<II', 0x20001000, 0x08012809) + b'\x00\xbf'*4, 1)
    except ValueError:
        vector_checked = True
    ok = single_switch and multi_checks and multi_round_trip and legacy_recipe and ota_checked and health_checked and manifest_checked and vector_checked
    assert app._client is None
    app.destroy()
    with open(output,'w',encoding='utf-8') as fp:json.dump({'ok':ok,'hardware_connected':False,'location':'往复运动','single_switch_verified':single_switch,'multi_axis_checkboxes':multi_checks,'multi_axis_round_trip':multi_round_trip,'legacy_recipe_import':legacy_recipe,'ota_startup_confirmation_verified':ota_checked,'ota_health_protocol_verified':health_checked,'ota_manifest_validation_included':manifest_checked,'ota_wrong_device_rejected':vector_checked},fp,ensure_ascii=False,indent=2)
    return 0 if ok else 1
