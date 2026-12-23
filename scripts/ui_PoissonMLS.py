# -*- coding: utf-8 -*-
from __future__ import print_function, division, unicode_literals

"""
PyMEL-free bilingual (EN / JP) UI for PoissonMLS deformer plugin (Maya 2014 - 2027).

Legacy usage:
    import ui_PoissonMLS as ui
    ui.UI_PoissonMLS()
"""

import os
import maya.cmds as cmds
import maya.mel as mel

DEFORMER_TYPES = ["PoissonMLS"]
OPT_LANG = "kaji_maya_ui_lang"

_TEXT = {
    "en": {
        "title": "Poisson MLS Deformer",
        "how_title": "How to Use",
        "how_body": (
            "1. Select one or more control point transforms (1, 2, 3, or coplanar supported).\n"
            "2. Shift-select the target mesh last, then click 'Create PoissonMLS'.\n"
            "3. Click 'Move Control Points' (or select them in Object Mode [F8]) and\n"
            "   move (W) the transforms to deform. scaleX controls each point's weight."
        ),
        "create": "Create PoissonMLS",
        "create_ctl_loc": "+ Control Locator",
        "paint": "Paint Weights",
        "open_sample_btn": "Open Sample Scene",
        "refresh": "Refresh",
        "lang_btn": "日本語",
        "move_ctls": "Move Control Points",
        "new_ctl": "+ New Control",
        "sel_target": "Target",
        "sel_one": "Sel",
        "select": "Select",
        "add_ctl": "Add Selection",
        "reset_ctl": "Record Rest",
        "restore_handles": "Handles to Rest",
        "paint_card": "Paint",
        "delete": "Delete",
        "remove": "Remove",
        "sec_basic": "MLS Settings",
        "sec_weights": "Weights",
        "sec_poisson": "Poisson / ARAP",
        "sec_ctls": "Control Points",
        "presets": "Presets:",
        "p_rigid": "Rigid",
        "p_sim": "Similarity",
        "p_aff": "Affine",
        "p_poisson": "Poisson Rigid",
        "empty": "No PoissonMLS deformer nodes in the current scene.",
        "sel_none": "Selection: none (select control point(s) -> Shift-select target mesh)",
        "sel_target_only": "Selection: Target = {0} (0 controls selected — select controls first or add later)",
        "sel_ready": "Ready: Controls ({0})  ->  Target = {1}",
        "card_conn": "Controls: {0}  ->  Target: {1}",
        "warn_sel": "Select control point transforms first, then Shift-select the target mesh last.",
        "warn_ctl": "Select one or more transforms to add as control points.",
        "warn_no_ctls": "No control point transforms are connected to {0}.",
        "warn_no_target": "No target mesh is connected to {0}.",
        "warn_missing": "Plugin 'PoissonMLS' could not be loaded for Maya {0}. Build it with 'python build.py'.",
        "msg_created": "Created PoissonMLS: {0}",
        "msg_reset": "Updated rest control point positions for {0}",
        "msg_restored": "Restored {0} control(s) to rest positions (skipped {1} locked/connected).",
        "msg_sel_ctls": "Selected {0} control point(s) for '{1}'.",
        "msg_sel_target": "Selected target mesh '{0}'.",
        "msg_new_ctl": "Created and attached control locator '{0}' to '{1}'.",
        "msg_sample_opened": "Opened sample '{0}'. Scrub timeline to view animation, or use Samples -> Unkey Sample Handles to pose freely.",
        "msg_keys_released": "Cleared animation keys on {0} sample handle(s) at frame {1}.",
        "warn_node_missing": "Node '{0}' no longer exists. Refreshing list.",
        "warn_preset_skipped": "Preset skipped locked or connected attributes: {0}",
        "warn_matrix_nodes": "Failed to load matrixNodes plugin: {0}",
        "menu_create": "Create",
        "menu_samples": "Samples",
        "menu_unkey_sample": "Unkey Sample Handles (Free Pose)",
        "menu_help": "Help",
        "menu_help_guide": "Usage Guide...",
        "help_win_title": "Poisson MLS Deformer - Usage Guide",
        "close": "Close",
        "help_detail": (
            "Poisson MLS Deformer - Usage Guide\n"
            "==================================\n\n"
            "1. Creating a Deformer\n"
            "  - Create or select one or more control transforms (locators, joints, etc.).\n"
            "    1, 2, 3, and coplanar control point configurations are supported.\n"
            "  - Shift-select the target mesh to deform last.\n"
            "  - Click 'Create PoissonMLS'.\n\n"
            "2. Manipulating Control Points\n"
            "  - Click 'Move Control Points' on the deformer card to select all connected\n"
            "    control transforms in Object Mode (F8) with the Move tool active.\n"
            "  - Translate (W) the control transforms to deform the mesh.\n"
            "  - A control transform's scaleX is connected to its weight (ctlw).\n"
            "  - To reposition control points without deforming the mesh, move them and\n"
            "    click 'Record Rest'.\n"
            "  - Click 'Handles to Rest' to move unlocked controls back to their recorded rest positions.\n"
            "  - Use 'Add Selection' to attach additional transforms later.\n\n"
            "3. Parameters\n"
            "  - Envelope: Overall blend factor (0 = rest pose, 1 = full deformation).\n"
            "  - MLS Mode: Local deformation model (OFF, AFF, RIGID, SIM,\n"
            "    RIGID(positive), SIM(positive)).\n"
            "  - Poisson: Enable Poisson/ARAP gradient-domain reconstruction.\n"
            "  - Weight Mode: inverse distance, cut-off radius, gaussian, or harmonic-cotan.\n"
            "  - Effect Radius / Norm Exponent / Weight Smoothness: Controls falloff radius,\n"
            "    sharpness, and smoothing (set Weight Smoothness to 0.0 for legacy behavior).\n"
            "  - Iteration / Tet Mode / Constraint Mode / Weight / Radius:\n"
            "    Controls Poisson/ARAP solver iterations and positional constraints.\n"
            "  - Paint Weights: Paint per-vertex deformer influence."
        ),
        "confirm_sample": "Open sample scene '{0}'?\nUnsaved changes in the current scene will be lost.",
        "warn_no_sample": "Sample scene not found: {0}",
    },
    "ja": {
        "title": "Poisson MLS Deformer",
        "how_title": "使い方",
        "how_body": (
            "1. 制御点となるトランスフォームを選択します（1〜3個や同一平面上にも対応）。\n"
            "2. 最後に変形対象メッシュを Shift+選択し、「PoissonMLS を作成」を押します。\n"
            "3. 「制御点を選択・移動」を押すか（オブジェクトモード [F8]）、\n"
            "   制御点を移動 (W) すると変形します。scaleX は各制御点のウェイトに連動します。"
        ),
        "create": "PoissonMLS を作成",
        "create_ctl_loc": "+ 制御点ロケーター",
        "paint": "ウェイトペイント",
        "open_sample_btn": "サンプルシーンを開く",
        "refresh": "更新",
        "lang_btn": "EN",
        "move_ctls": "制御点を選択・移動",
        "new_ctl": "+ 新規制御点追加",
        "sel_target": "対象選択",
        "sel_one": "選択",
        "select": "選択",
        "add_ctl": "選択を追加",
        "reset_ctl": "初期位置登録",
        "restore_handles": "初期位置へ戻す",
        "paint_card": "ペイント",
        "delete": "削除",
        "remove": "解除",
        "sec_basic": "MLS 設定",
        "sec_weights": "ウェイト設定",
        "sec_poisson": "Poisson / ARAP",
        "sec_ctls": "制御点一覧",
        "presets": "プリセット:",
        "p_rigid": "剛体",
        "p_sim": "相似",
        "p_aff": "アフィン",
        "p_poisson": "Poisson 剛体",
        "empty": "シーン内に PoissonMLS ノードがありません。",
        "sel_none": "選択中: なし（制御点 → 対象メッシュの順に選択）",
        "sel_target_only": "選択中: 対象 = {0}（制御点未選択 — 先に選択するか作成後に追加）",
        "sel_ready": "準備完了: 制御点 ({0}個)  →  対象 = {1}",
        "card_conn": "制御点: {0}個  →  対象: {1}",
        "warn_sel": "制御点を選択し、最後に変形対象メッシュを Shift+選択してください。",
        "warn_ctl": "追加する制御点のトランスフォームを選択してください。",
        "warn_no_ctls": "{0} に接続された制御点がありません。",
        "warn_no_target": "{0} に対象メッシュが接続されていません。",
        "warn_missing": "プラグイン 'PoissonMLS' を Maya {0} で読み込めませんでした。'python build.py' でビルドしてください。",
        "msg_created": "PoissonMLS を作成しました: {0}",
        "msg_reset": "{0} の初期制御点位置を更新しました",
        "msg_restored": "制御点 {0} 個を初期位置に戻しました（ロック・接続済みのためスキップ: {1} 個）。",
        "msg_sel_ctls": "'{1}' の制御点 {0} 個を選択しました。",
        "msg_sel_target": "対象メッシュ '{0}' を選択しました。",
        "msg_new_ctl": "新規制御点 '{0}' を作成し '{1}' に追加しました。",
        "msg_sample_opened": "サンプル '{0}' を開きました。タイムラインでアニメーションを確認できます。自由に編集する場合は「サンプル → サンプルのキー解除」を使用してください。",
        "msg_keys_released": "フレーム {1} でサンプルハンドル {0} 個のキーを解除しました。",
        "warn_node_missing": "ノード '{0}' は存在しません。一覧を更新します。",
        "warn_preset_skipped": "ロックまたは接続済みのためスキップした属性: {0}",
        "warn_matrix_nodes": "matrixNodes プラグインの読み込みに失敗しました: {0}",
        "menu_create": "Create",
        "menu_samples": "サンプル",
        "menu_unkey_sample": "サンプルのキー解除（自由変形）",
        "menu_help": "ヘルプ",
        "menu_help_guide": "使い方ガイド...",
        "help_win_title": "Poisson MLS Deformer - 使い方ガイド",
        "close": "閉じる",
        "help_detail": (
            "Poisson MLS Deformer - 使い方ガイド\n"
            "===================================\n\n"
            "1. デフォーマの作成\n"
            "  - 制御点となるトランスフォーム（ロケーター、ジョイント等）を配置して選択します。\n"
            "    1個・2個・3個や同一平面上の制御点配置にも対応しています。\n"
            "  - 最後に Shift キーを押しながら変形対象メッシュを選択します。\n"
            "  - 「PoissonMLS を作成」をクリックします。\n\n"
            "2. 制御点の操作\n"
            "  - カード内の「制御点を選択・移動」を押すと、接続中の全制御点を\n"
            "    オブジェクトモード (F8) で選択して移動ツールに切り替えます。\n"
            "  - 制御点を移動 (W) するとメッシュが変形します。\n"
            "  - 各制御点の scaleX はウェイト (ctlw) に接続されています。\n"
            "  - 初期位置だけを変更したい場合は移動後に「初期位置登録」を押してください。\n"
            "  - 「初期位置へ戻す」を押すとロック・接続されていない制御点を登録済み位置に戻します。\n"
            "  - 「選択を追加」で後から制御点を追加できます。\n\n"
            "3. 主なパラメータ\n"
            "  - Envelope: 全体の適用率（0 = 元形状、1 = 最大変形）。\n"
            "  - MLS Mode: 局所変形モデル（OFF / AFF / RIGID / SIM / RIGID(positive) / SIM(positive)）。\n"
            "  - Poisson: Poisson / ARAP 勾配領域の再構成を有効にします。\n"
            "  - Weight Mode: inverse（逆距離）、cut-off（半径減衰）、gaussian（ガウシアン）、harmonic-cotan。\n"
            "  - Effect Radius / Norm Exponent / Weight Smoothness: 影響半径・減衰指数・平滑化係数（0.0 で従来挙動）。\n"
            "  - Iteration / Tet Mode / Constraint Mode / Weight / Radius:\n"
            "    Poisson / ARAP ソルバーの反復回数や拘束の強さを調整します。\n"
            "  - ウェイトペイント: 頂点ごとの影響度を塗ることができます。"
        ),
        "confirm_sample": "サンプルシーン '{0}' を開きますか？\n現在のシーンの未保存の変更は失われます。",
        "warn_no_sample": "サンプルシーンが見つかりません: {0}",
    },
}

_ANN = {
    "en": {
        "refresh": "Reload the list of PoissonMLS nodes in the current scene.",
        "lang_btn": "Switch UI language between English and Japanese.",
        "help_btn": "Open the detailed usage and parameter guide.",
        "create": "Create a PoissonMLS node (select control transforms first, then Shift-select target mesh).",
        "create_ctl_loc": "Create a control locator at the center of the current selection (or origin).",
        "open_sample_btn": "Open the bundled sample scene to try this deformer.",
        "paint": "Open the Paint Attributes tool for the deformer's per-vertex weights.",
        "move_ctls": "Select all connected control point transforms in Object Mode (F8) with the Move tool active.",
        "new_ctl": "Create a new control locator at the selection center (or target center) and attach it.",
        "sel_target": "Select the deformed target mesh in Object Mode (F8).",
        "sel_one": "Select this specific control transform with the Move tool active.",
        "select": "Select this deformer node in Maya.",
        "add_ctl": "Add currently selected transform(s) as control points to this deformer.",
        "reset_ctl": "Store the current positions of all control points as the new rest positions.",
        "restore_handles": "Move unlocked/unconnected controls back to their stored rest positions (icp).",
        "paint_card": "Open the Paint Attributes tool specifically for this deformer node.",
        "delete": "Delete this deformer node from the scene.",
        "remove": "Disconnect and remove this control point (and its decomposeMatrix node).",
        "p_rigid": "Preset: MLS-RIGID(positive) with Poisson OFF.",
        "p_sim": "Preset: MLS-SIM(positive) with Poisson OFF.",
        "p_aff": "Preset: MLS-AFF with Poisson OFF.",
        "p_poisson": "Preset: MLS-RIGID(positive) with Poisson/ARAP ON.",
        "envelope": "Global blend weight of the deformer (0 = rest pose, 1 = full deformation).",
        "MLSMode": "Local transformation model: OFF, AFF, RIGID, SIM, RIGID(positive), or SIM(positive).",
        "poisson": "Enable Poisson/ARAP gradient-domain mesh reconstruction.",
        "weightMode": "Weight falloff: inverse distance, cut-off radius, gaussian, or harmonic-cotan.",
        "effectRadius": "Maximum influence radius used in cut-off and gaussian weight modes.",
        "normExponent": "Exponent controlling how sharply weights decay with distance.",
        "weightSmoothness": "Softening factor relative to control spacing/mesh scale (0 = legacy unsoftened weights).",
        "normaliseWeight": "Normalisation method for control weights (NONE, Linear, or Softmax).",
        "areaWeighted": "Weight vertices proportionally to surrounding face area.",
        "positiveWeight": "Clamp negative weights to zero.",
        "neighbourWeighting": "Smooth/couple weights across neighbouring mesh vertices.",
        "iteration": "Number of local-global Poisson/ARAP solver iterations per evaluation.",
        "tetMode": "Tetrahedral element type used for Poisson/ARAP regularization.",
        "constraintMode": "How target vertices are constrained during solve (neighbour or closestPt).",
        "constraintWeight": "Stiffness of positional constraints relative to rigidity.",
        "constraintRadius": "Influence radius for positional constraints.",
        "ctl_weight": "Relative influence weight for this control point (driven by its scaleX).",
    },
    "ja": {
        "refresh": "シーン内の PoissonMLS ノード一覧を更新します。",
        "lang_btn": "UI 表示言語を英語 / 日本語で切り替えます。",
        "help_btn": "詳しい使い方とパラメータ解説ウィンドウを開きます。",
        "create": "PoissonMLS ノードを作成します（制御点 → 対象メッシュの順に選択）。",
        "create_ctl_loc": "現在の選択範囲の中心（未選択時は原点）に制御点ロケーターを作成します。",
        "open_sample_btn": "同梱のサンプルシーンを開きます。",
        "paint": "対象メッシュのデフォーマウェイトをペイントするツールを開きます。",
        "move_ctls": "接続中の全制御点をオブジェクトモード (F8) で選択し、移動ツールに切り替えます。",
        "new_ctl": "選択位置（未選択時は対象メッシュ中心）に新規制御点ロケーターを作成して追加します。",
        "sel_target": "変形対象メッシュをオブジェクトモード (F8) で選択します。",
        "sel_one": "この制御点単体を選択して移動ツールに切り替えます。",
        "select": "このデフォーマノードを選択します。",
        "add_ctl": "現在選択中のトランスフォームを制御点として追加します。",
        "reset_ctl": "全制御点の現在位置を新しい初期位置 (rest position) として登録します。",
        "restore_handles": "ロック・接続されていない制御点を保存済みの初期位置 (icp) へ戻します。",
        "paint_card": "このデフォーマノードのウェイトペイントツールを開きます。",
        "delete": "このデフォーマノードをシーンから削除します。",
        "remove": "この制御点（および decomposeMatrix ノード）を解除します。",
        "p_rigid": "プリセット: MLS-RIGID(positive)、Poisson OFF。",
        "p_sim": "プリセット: MLS-SIM(positive)、Poisson OFF。",
        "p_aff": "プリセット: MLS-AFF、Poisson OFF。",
        "p_poisson": "プリセット: MLS-RIGID(positive)、Poisson/ARAP ON。",
        "envelope": "デフォーマ全体の適用率（0 = 変形なし、1 = 最大変形）。",
        "MLSMode": "局所変形モデル（OFF / AFF / RIGID / SIM / RIGID(positive) / SIM(positive)）。",
        "poisson": "Poisson / ARAP 勾配領域の再構成を有効にします。",
        "weightMode": "ウェイト方式: inverse（逆距離）、cut-off（半径減衰）、gaussian、harmonic-cotan。",
        "effectRadius": "cut-off / gaussian モードでの影響半径。",
        "normExponent": "距離に対するウェイト減衰の鋭さを決める指数。",
        "weightSmoothness": "制御点間隔・メッシュサイズに対する平滑化係数（0 で従来の尖った逆距離挙動）。",
        "normaliseWeight": "制御点ウェイトの正規化方式（NONE / Linear / Softmax）。",
        "areaWeighted": "周囲の面の面積に比例して重み付けします。",
        "positiveWeight": "負のウェイトを 0 にクランプします。",
        "neighbourWeighting": "隣接頂点を用いてウェイトを平滑化します。",
        "iteration": "Poisson / ARAP ソルバーの反復回数。",
        "tetMode": "Poisson / ARAP 正則化に使用する四面体要素の種類。",
        "constraintMode": "計算時の拘束方式（neighbour / closestPt）。",
        "constraintWeight": "剛性に対する位置拘束の重み。",
        "constraintRadius": "位置拘束の影響半径。",
        "ctl_weight": "この制御点の相対ウェイト（トランスフォームの scaleX に接続）。",
    },
}

_LBL = {
    "en": {
        "envelope": "Envelope",
        "MLSMode": "MLS Mode",
        "poisson": "Poisson",
        "weightMode": "Weight Mode",
        "effectRadius": "Effect Radius",
        "normExponent": "Norm Exponent",
        "weightSmoothness": "Weight Smoothness",
        "normaliseWeight": "Normalise Weight",
        "areaWeighted": "Area Weight",
        "positiveWeight": "Positive Weight",
        "neighbourWeighting": "Neighbour Weighting",
        "iteration": "Iteration",
        "tetMode": "Tet Mode",
        "constraintMode": "Constraint Mode",
        "constraintWeight": "Constraint Weight",
        "constraintRadius": "Constraint Radius",
    },
    "ja": {
        "envelope": "エンベロープ",
        "MLSMode": "MLS モード",
        "poisson": "Poisson 復元",
        "weightMode": "ウェイト方式",
        "effectRadius": "影響半径",
        "normExponent": "減衰指数",
        "weightSmoothness": "平滑化",
        "normaliseWeight": "ウェイト正規化",
        "areaWeighted": "面積重み",
        "positiveWeight": "非負クランプ",
        "neighbourWeighting": "隣接平滑化",
        "iteration": "反復回数",
        "tetMode": "四面体要素",
        "constraintMode": "拘束方式",
        "constraintWeight": "拘束の重み",
        "constraintRadius": "拘束半径",
    },
}


def _script_dir():
    try:
        return os.path.dirname(os.path.abspath(__file__))
    except Exception:
        return ""


def _maya_version():
    try:
        return str(cmds.about(version=True)).split()[0]
    except Exception:
        return ""


def _add_local_plugin_paths():
    base = _script_dir()
    if not base:
        return []
    root = os.path.dirname(base) if os.path.basename(base).lower() == str("scripts") else base
    ver = _maya_version()
    candidates = [os.path.join(root, str("plug-ins"), str(ver))] if ver else []
    candidates += [os.path.join(root, str("plug-ins")), root]
    existing = [p for p in candidates if os.path.isdir(p)]
    env_key = str("MAYA_PLUG_IN_PATH")
    parts = [p for p in os.environ.get(env_key, str("")).split(os.pathsep) if p]
    changed = False
    for p in existing:
        if p not in parts:
            parts.insert(0, p)
            changed = True
    if changed:
        os.environ[env_key] = os.pathsep.join(parts)
    return existing


def _get_lang():
    if cmds.optionVar(exists=OPT_LANG):
        val = cmds.optionVar(query=OPT_LANG)
        if val in _TEXT:
            return val
    try:
        if str(cmds.about(uiLanguage=True)).lower().startswith("ja"):
            return "ja"
    except Exception:
        pass
    return "en"


def _ensure_plugin_loaded(plugin_name="PoissonMLS", quiet=False):
    try:
        if cmds.pluginInfo(plugin_name, query=True, loaded=True):
            return True
    except Exception:
        pass
    paths = _add_local_plugin_paths()
    try:
        cmds.loadPlugin(plugin_name, quiet=True)
        return True
    except Exception:
        pass
    for d in paths:
        for ext in (".mll", ".bundle", ".so"):
            fp = os.path.join(d, str(plugin_name + ext))
            if os.path.isfile(fp):
                try:
                    cmds.loadPlugin(fp, quiet=True)
                    return True
                except Exception:
                    pass
    if not quiet:
        cmds.warning(_TEXT[_get_lang()]["warn_missing"].format(_maya_version()))
    return False


def _notify(msg):
    try:
        if not cmds.about(batch=True):
            cmds.inViewMessage(amg=msg, pos="topCenter", fade=True, fadeStayTime=1800)
    except Exception:
        pass
    print(msg)


def _get_mesh_shape(node):
    if not node or not cmds.objExists(node):
        return None
    if cmds.nodeType(node) == "mesh":
        return node
    shapes = cmds.listRelatives(node, shapes=True, noIntermediate=True, type="mesh", fullPath=True) or []
    return shapes[0] if shapes else None


def _safe_attr_ctrl(node, attr, label, ann=""):
    plug = "{0}.{1}".format(node, attr)
    if cmds.objExists(plug):
        if ann:
            cmds.attrControlGrp(label=label, attribute=plug, annotation=ann)
        else:
            cmds.attrControlGrp(label=label, attribute=plug)


def _safe_slider(node, attr, label, mn, mx, ann="", field_min=None, field_max=None):
    plug = "{0}.{1}".format(node, attr)
    if cmds.objExists(plug):
        cur = None
        try:
            cur = float(cmds.getAttr(plug))
        except Exception:
            cur = None
        fmn = mn if field_min is None else field_min
        fmx = max(mx * 10.0, 100.0) if field_max is None else field_max
        slider_max = max(float(mx), float(cur) * 1.5) if (cur is not None and cur > mx) else mx
        kw = {
            "label": label,
            "attribute": plug,
            "minValue": mn,
            "maxValue": slider_max,
            "fieldMinValue": fmn,
            "fieldMaxValue": fmx,
            "columnWidth3": (165, 65, 155),
        }
        if ann:
            kw["annotation"] = ann
        cmds.attrFieldSliderGrp(**kw)


def _world_translation(transform):
    try:
        m = cmds.getAttr(transform + ".worldMatrix[0]")
        return (m[12], m[13], m[14])
    except Exception:
        try:
            pos = cmds.xform(transform, query=True, worldSpace=True, rotatePivot=True)
            return (pos[0], pos[1], pos[2])
        except Exception:
            return (0.0, 0.0, 0.0)


class UI_PoissonMLS(object):
    uiID = "PoissonMLS"
    title = "PoissonMLS"

    def __init__(self):
        self.lang = _get_lang()
        self._childLayout = None
        self._how_collapsed = False
        self._sel_status_ctrl = None
        self._refresh_pending = False
        self._lang_pending = False
        self._collapsed_cards = {}
        self._cards = {}
        _ensure_plugin_loaded("PoissonMLS", quiet=True)
        if not cmds.about(batch=True):
            self._build_window()

    def _require_node(self, node):
        if not node or not cmds.objExists(node):
            cmds.warning(self._tr("warn_node_missing").format(node))
            self.updateUI()
            return False
        return True

    def _bbox_diag(self, node, default=20.0):
        if not node or not cmds.objExists(node):
            return default
        try:
            b = cmds.exactWorldBoundingBox(node)
            d = sum((b[i + 3] - b[i]) ** 2 for i in range(3)) ** 0.5
            return max(1e-3, d)
        except Exception:
            return default

    def _set_if_free(self, plug, value):
        if not cmds.objExists(plug):
            return False
        try:
            if not cmds.getAttr(plug, settable=True):
                return False
            cmds.setAttr(plug, value)
            return True
        except Exception:
            return False

    def _resolve_create_selection(self):
        transforms = cmds.ls(selection=True, type="transform", long=True) or []
        if not transforms:
            return [], None, "none"
        for idx in range(len(transforms) - 1, -1, -1):
            if _get_mesh_shape(transforms[idx]):
                ctls = [t for i, t in enumerate(transforms) if i != idx]
                if not ctls:
                    return [], transforms[idx], "target_only"
                return ctls, transforms[idx], "ready"
        return [], transforms[-1], "no_mesh"

    def _tr(self, key):
        return _TEXT[self.lang][key]

    def _ann(self, key):
        return _ANN[self.lang][key]

    def _lbl(self, key):
        return _LBL[self.lang][key]

    def getHelpText(self):
        return self._tr("help_detail")

    def showHelp(self):
        text = self.getHelpText()
        if cmds.about(batch=True):
            return text
        help_id = self.uiID + "HelpWin"
        if cmds.window(help_id, exists=True):
            cmds.deleteUI(help_id)
        win = cmds.window(help_id, title=self._tr("help_win_title"), widthHeight=(560, 500), sizeable=True)
        form = cmds.formLayout(numberOfDivisions=100)
        sf = cmds.scrollField(editable=False, wordWrap=True, text=text)
        btn = cmds.button(
            label=self._tr("close"),
            height=26,
            command=lambda _x, wid=help_id: cmds.deleteUI(wid) if cmds.window(wid, exists=True) else None,
        )
        cmds.formLayout(
            form,
            edit=True,
            attachForm=[
                (sf, "top", 6), (sf, "left", 6), (sf, "right", 6),
                (btn, "left", 6), (btn, "right", 6), (btn, "bottom", 6),
            ],
            attachControl=[(sf, "bottom", 6, btn)],
        )
        cmds.showWindow(win)
        return text

    def _build_window(self):
        if cmds.window(self.uiID, exists=True):
            cmds.deleteUI(self.uiID)
        win = cmds.window(
            self.uiID,
            title=self._tr("title"),
            menuBar=True,
            widthHeight=(480, 640),
            sizeable=True,
        )
        cmds.menu(label=self._tr("menu_create"), tearOff=True)
        cmds.menuItem(label="PoissonMLS", annotation=self._ann("create"), command=lambda _x: self.initPlugin("PoissonMLS"))
        self._build_samples_menu()
        cmds.menu(label=self._tr("menu_help"), helpMenu=True, tearOff=True)
        cmds.menuItem(label=self._tr("menu_help_guide"), annotation=self._ann("help_btn"), command=lambda _x: self.showHelp())

        self._root = cmds.formLayout(numberOfDivisions=100)
        self._header = cmds.columnLayout(adjustableColumn=True, rowSpacing=4)

        cmds.rowLayout(numberOfColumns=4, adjustableColumn=1, columnAttach=[(1, "both", 2), (2, "both", 2), (3, "both", 2), (4, "both", 2)])
        cmds.text(label="<b>Poisson MLS Deformer</b>  (Maya 2014–2027)", align="left")
        cmds.button(label=self._tr("refresh"), width=72, annotation=self._ann("refresh"), command=lambda _x: self.updateUI())
        cmds.button(label=self._tr("lang_btn"), width=64, annotation=self._ann("lang_btn"), command=lambda _x: self._toggle_lang())
        cmds.button(label="?", width=28, annotation=self._ann("help_btn"), command=lambda _x: self.showHelp())
        cmds.setParent("..")

        cmds.frameLayout(
            label=self._tr("how_title"),
            collapsable=True,
            collapse=self._how_collapsed,
            collapseCommand=lambda: setattr(self, "_how_collapsed", True),
            expandCommand=lambda: setattr(self, "_how_collapsed", False),
            marginWidth=6,
            marginHeight=4,
        )
        cmds.text(label=self._tr("how_body"), align="left")
        cmds.setParent("..")

        self._sel_status_ctrl = cmds.text(label="", align="left")
        self.updateSelectionStatus()

        cmds.rowLayout(numberOfColumns=3, adjustableColumn=1, columnWidth3=(175, 145, 130))
        cmds.button(
            label=self._tr("create"),
            height=28,
            backgroundColor=(0.24, 0.42, 0.56),
            annotation=self._ann("create"),
            command=lambda _x: self.initPlugin("PoissonMLS"),
        )
        cmds.button(label=self._tr("create_ctl_loc"), height=28, annotation=self._ann("create_ctl_loc"), command=lambda _x: self.createControlLocator())
        cmds.button(label=self._tr("paint"), height=28, annotation=self._ann("paint"), command=lambda _x: self._paint_weights())
        cmds.setParent("..")

        cmds.separator(style="in", height=8)
        cmds.setParent(self._root)

        self._scroll = cmds.scrollLayout(childResizable=True, horizontalScrollBarThickness=0)
        self._parentLayout = cmds.columnLayout(adjustableColumn=True, rowSpacing=6)
        self.createUISet()

        cmds.formLayout(
            self._root,
            edit=True,
            attachForm=[
                (self._header, "top", 6), (self._header, "left", 6), (self._header, "right", 6),
                (self._scroll, "left", 4), (self._scroll, "right", 4), (self._scroll, "bottom", 6),
            ],
            attachControl=[(self._scroll, "top", 4, self._header)],
        )
        if not cmds.about(batch=True):
            for ev, cb in (
                ("SelectionChanged", lambda: self._on_selection_changed()),
                ("SceneOpened", lambda: self._on_scene_changed()),
                ("NewSceneOpened", lambda: self._on_scene_changed()),
                ("Undo", lambda: self.updateUI()),
                ("Redo", lambda: self.updateUI()),
                ("NameChanged", lambda: self.updateUI()),
            ):
                try:
                    cmds.scriptJob(event=[ev, cb], parent=win, protected=True)
                except Exception:
                    pass
        cmds.showWindow(win)

    def _on_selection_changed(self):
        self.updateSelectionStatus()
        self._sync_cards()

    def _sync_cards(self):
        if cmds.about(batch=True) or not self._cards:
            return
        active = set()
        for s in cmds.ls(selection=True, long=True, objectsOnly=True) or []:
            try:
                near = (cmds.listHistory(s, pruneDagObjects=True) or []) + (cmds.listHistory(s, future=True, pruneDagObjects=True) or [])
            except Exception:
                near = []
            for h in near:
                if cmds.objExists(h) and cmds.nodeType(h) == "PoissonMLS":
                    active.add(h)
        if active:
            for node, frame in self._cards.items():
                if cmds.frameLayout(frame, exists=True):
                    col = node not in active
                    cmds.frameLayout(frame, edit=True, collapse=col)
                    self._collapsed_cards[node] = col

    def _on_scene_changed(self):
        self.updateSelectionStatus()
        self.updateUI()

    def updateSelectionStatus(self):
        ctls, target, state = self._resolve_create_selection()
        if state == "none":
            msg = self._tr("sel_none")
        elif state in ("target_only", "no_mesh"):
            msg = self._tr("sel_target_only").format(target.rsplit("|", 1)[-1]) if target else self._tr("sel_none")
        else:
            msg = self._tr("sel_ready").format(len(ctls), target.rsplit("|", 1)[-1])
        if not cmds.about(batch=True) and self._sel_status_ctrl:
            try:
                if cmds.text(self._sel_status_ctrl, exists=True):
                    cmds.text(self._sel_status_ctrl, edit=True, label=msg)
            except Exception:
                pass
        return msg

    def _has_samples(self):
        ex_dir = self._examples_dir()
        if not ex_dir or not os.path.isdir(ex_dir):
            return False
        return any(f.lower().endswith(".ma") for f in os.listdir(ex_dir))

    def _toggle_lang(self):
        self.lang = "ja" if self.lang == "en" else "en"
        cmds.optionVar(stringValue=(OPT_LANG, self.lang))
        if cmds.about(batch=True) or getattr(self, "_lang_pending", False):
            return
        self._lang_pending = True
        cmds.evalDeferred(self._rebuild_lang_now, lowestPriority=True)

    def _rebuild_lang_now(self):
        self._lang_pending = False
        self._build_window()
        if cmds.window(self.uiID + "HelpWin", exists=True):
            self.showHelp()

    def _examples_dir(self):
        try:
            return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), str("examples"))
        except Exception:
            return ""

    def _build_samples_menu(self):
        ex_dir = self._examples_dir()
        if not ex_dir or not os.path.isdir(ex_dir):
            return
        files = sorted(f for f in os.listdir(ex_dir) if f.lower().endswith(".ma"))
        if not files:
            return
        cmds.menu(label=self._tr("menu_samples"), tearOff=True)
        for fname in files:
            cmds.menuItem(label=fname, command=lambda _x, fn=fname: self.loadSampleScene(fn))
        cmds.menuItem(divider=True)
        cmds.menuItem(label=self._tr("menu_unkey_sample"), command=lambda _x: self.releaseSampleKeys())

    def releaseSampleKeys(self):
        handles = []
        seen = set()
        for n in (cmds.ls(type="PoissonMLS") or []):
            for idx in cmds.getAttr(n + ".cp", multiIndices=True) or []:
                c = self._get_control_transform(n, idx)
                if c and c not in seen:
                    seen.add(c)
                    handles.append(c)
        if not handles:
            return 0
        t0 = cmds.playbackOptions(query=True, minTime=True)
        cmds.undoInfo(openChunk=True)
        try:
            cmds.currentTime(t0)
            cmds.cutKey(handles, clear=True)
            cmds.select(handles[0], replace=True)
        finally:
            cmds.undoInfo(closeChunk=True)
        _notify(self._tr("msg_keys_released").format(len(handles), t0))
        return len(handles)

    def loadSampleScene(self, filename=None, force=False):
        ex_dir = self._examples_dir()
        if not ex_dir or not os.path.isdir(ex_dir):
            cmds.warning(self._tr("warn_no_sample").format(filename or "examples/"))
            return None
        if filename is None:
            files = sorted(f for f in os.listdir(ex_dir) if f.lower().endswith(".ma"))
            if not files:
                cmds.warning(self._tr("warn_no_sample").format("*.ma"))
                return None
            filename = files[0]
        sample_path = os.path.join(ex_dir, str(filename))
        if not os.path.isfile(sample_path):
            cmds.warning(self._tr("warn_no_sample").format(sample_path))
            return None
        _ensure_plugin_loaded("PoissonMLS", quiet=True)
        if not force and not cmds.about(batch=True) and cmds.file(query=True, modified=True):
            res = cmds.confirmDialog(
                title=self._tr("title"),
                message=self._tr("confirm_sample").format(filename),
                button=["OK", "Cancel"],
                defaultButton="OK",
                cancelButton="Cancel",
                dismissString="Cancel",
            )
            if res != "OK":
                return None
        cmds.file(sample_path, open=True, force=True)
        if not cmds.about(batch=True):
            ns = cmds.ls(type="PoissonMLS") or []
            if ns:
                self.selectControls(ns[0])
            _notify(self._tr("msg_sample_opened").format(filename))
        if cmds.window(self.uiID, exists=True):
            self.updateUI()
        return sample_path

    def _paint_weights(self, target_node=None):
        deformer_types = ["PoissonMLS"]
        loaded_types = []
        for dt in deformer_types:
            try:
                if cmds.pluginInfo(dt, query=True, loaded=True):
                    loaded_types.append(dt)
                    cmds.makePaintable(dt, "weights", attrType="multiFloat", shapeMode="deformer")
            except Exception:
                pass
        chosen_dtype, chosen_node = None, None
        if target_node and cmds.objExists(target_node) and cmds.nodeType(target_node) in deformer_types:
            geoms = cmds.deformer(target_node, query=True, geometry=True) or []
            if geoms:
                parents = cmds.listRelatives(geoms[0], parent=True, fullPath=True) or []
                cmds.select(parents[0] if parents else geoms[0], replace=True)
            chosen_dtype, chosen_node = cmds.nodeType(target_node), target_node
        if not chosen_node:
            sel = cmds.ls(selection=True, long=True, objectsOnly=True) or []
            for s in sel:
                try:
                    hist = cmds.listHistory(s, pruneDagObjects=True) or []
                except Exception:
                    hist = []
                for h in hist:
                    nt = cmds.nodeType(h)
                    if nt in deformer_types:
                        chosen_dtype, chosen_node = nt, h
                        break
                if chosen_node:
                    break
        if not chosen_node:
            candidates = []
            for dt in loaded_types:
                for n in (cmds.ls(type=dt) or []):
                    candidates.append((dt, n))
            for dt, n in candidates:
                geoms = cmds.deformer(n, query=True, geometry=True) or []
                if geoms:
                    parents = cmds.listRelatives(geoms[0], parent=True, fullPath=True) or []
                    sel_target = parents[0] if parents else geoms[0]
                    cmds.select(sel_target, replace=True)
                    chosen_dtype, chosen_node = dt, n
                    break
        if cmds.about(batch=True):
            return chosen_node
        try:
            if mel.eval('exists "ArtPaintAttrToolOptions"'):
                mel.eval("ArtPaintAttrToolOptions;")
            else:
                mel.eval('artAttrToolScript 3 "";')
            if chosen_dtype and chosen_node:
                try:
                    mel.eval(
                        'if (!`exists "artSetToolAndSelectAttr"`) source "artAttrCreateMenuItems.mel"; '
                        'artSetToolAndSelectAttr("artAttrCtx", "{0}.{1}.weights");'.format(chosen_dtype, chosen_node)
                    )
                except Exception:
                    pass
        except Exception as exc:
            cmds.warning(str(exc))
        return chosen_node

    def _get_target_transform(self, node):
        if not node or not cmds.objExists(node):
            return None
        geoms = cmds.deformer(node, query=True, geometry=True) or []
        if not geoms:
            return None
        if cmds.nodeType(geoms[0]) == "transform":
            return (cmds.ls(geoms[0], long=True) or [geoms[0]])[0]
        parents = cmds.listRelatives(geoms[0], parent=True, fullPath=True) or []
        return parents[0] if parents else geoms[0]

    def _get_control_transform(self, node, idx):
        conns = cmds.listConnections("{0}.cp[{1}]".format(node, idx), source=True, destination=False) or []
        found = []
        for c in conns:
            if cmds.nodeType(c) == "decomposeMatrix":
                found.extend(cmds.listConnections(c + ".inputMatrix", source=True, destination=False) or [])
            else:
                found.append(c)
        if not found:
            found = cmds.listConnections("{0}.ctlw[{1}]".format(node, idx), source=True, destination=False) or []
        if not found:
            return None
        return (cmds.ls(found[0], long=True) or [found[0]])[0]

    def createUISet(self):
        cmds.setParent(self._parentLayout)
        self._cards = {}
        self._childLayout = cmds.columnLayout(adjustableColumn=True, rowSpacing=6)
        if not cmds.pluginInfo("PoissonMLS", query=True, loaded=True):
            cmds.text(label=self._tr("empty"), align="center", height=40)
            if self._has_samples():
                cmds.button(label=self._tr("open_sample_btn"), height=26, annotation=self._ann("open_sample_btn"), command=lambda _x: self.loadSampleScene())
            return
        nodes = cmds.ls(type="PoissonMLS") or []
        if not nodes:
            cmds.text(label=self._tr("empty"), align="center", height=40)
            if self._has_samples():
                cmds.button(label=self._tr("open_sample_btn"), height=26, annotation=self._ann("open_sample_btn"), command=lambda _x: self.loadSampleScene())
            return
        for node in nodes:
            self._build_node_card(node)

    def _build_node_card(self, node):
        cmds.setParent(self._childLayout)
        is_col = self._collapsed_cards.get(node, False)
        card = cmds.frameLayout(
            label="{0}  [PoissonMLS]".format(node),
            collapsable=True,
            collapse=is_col,
            collapseCommand=lambda n=node: self._collapsed_cards.__setitem__(n, True),
            expandCommand=lambda n=node: self._collapsed_cards.__setitem__(n, False),
            marginWidth=6,
            marginHeight=6,
        )
        self._cards[node] = card
        cmds.columnLayout(adjustableColumn=True, rowSpacing=4)

        indices = cmds.getAttr(node + ".cp", multiIndices=True) or []
        tgt_tr = self._get_target_transform(node)
        tgt_diag = self._bbox_diag(tgt_tr, default=20.0)
        tgt_lbl = tgt_tr.rsplit("|", 1)[-1] if tgt_tr else "-"
        cmds.text(label=self._tr("card_conn").format(len(indices), tgt_lbl), align="left")

        cmds.rowLayout(numberOfColumns=2, adjustableColumn=1, columnWidth2=(265, 155))
        cmds.button(
            label=self._tr("move_ctls"),
            height=26,
            backgroundColor=(0.22, 0.48, 0.42),
            annotation=self._ann("move_ctls"),
            command=lambda _x, n=node: self.selectControls(n),
        )
        cmds.button(
            label=self._tr("new_ctl"),
            height=26,
            annotation=self._ann("new_ctl"),
            command=lambda _x, n=node: self.createAndAddControl(n),
        )
        cmds.setParent("..")

        cmds.rowLayout(numberOfColumns=6, columnWidth6=(56, 48, 80, 90, 90, 52))
        cmds.button(label=self._tr("sel_target"), annotation=self._ann("sel_target"), command=lambda _x, n=node: self.selectTargetMesh(n))
        cmds.button(label=self._tr("select"), annotation=self._ann("select"), command=lambda _x, n=node: cmds.select(n, replace=True) if self._require_node(n) else None)
        cmds.button(label=self._tr("add_ctl"), annotation=self._ann("add_ctl"), command=lambda _x, n=node: self.addSelectedProbe(n, "PoissonMLS"))
        cmds.button(label=self._tr("reset_ctl"), annotation=self._ann("reset_ctl"), command=lambda _x, n=node: self.resetControlPoints(n))
        cmds.button(label=self._tr("restore_handles"), annotation=self._ann("restore_handles"), command=lambda _x, n=node: self.restoreHandles(n))
        cmds.button(label=self._tr("delete"), backgroundColor=(0.52, 0.24, 0.24), annotation=self._ann("delete"), command=lambda _x, n=node: self.deleteNode(n))
        cmds.setParent("..")

        cmds.button(label=self._tr("paint_card"), height=22, annotation=self._ann("paint_card"), command=lambda _x, n=node: self._paint_weights(target_node=n) if self._require_node(n) else None)

        cmds.rowLayout(numberOfColumns=5, columnWidth5=(74, 72, 82, 72, 110))
        cmds.text(label=self._tr("presets"), align="left")
        cmds.button(label=self._tr("p_rigid"), annotation=self._ann("p_rigid"), command=lambda _x, n=node: self._apply_preset(n, "rigid"))
        cmds.button(label=self._tr("p_sim"), annotation=self._ann("p_sim"), command=lambda _x, n=node: self._apply_preset(n, "sim"))
        cmds.button(label=self._tr("p_aff"), annotation=self._ann("p_aff"), command=lambda _x, n=node: self._apply_preset(n, "aff"))
        cmds.button(label=self._tr("p_poisson"), annotation=self._ann("p_poisson"), command=lambda _x, n=node: self._apply_preset(n, "poisson"))
        cmds.setParent("..")

        cmds.frameLayout(label=self._tr("sec_basic"), collapsable=True, collapse=False, marginWidth=4, marginHeight=4)
        cmds.columnLayout(adjustableColumn=True, rowSpacing=2)
        _safe_attr_ctrl(node, "envelope", self._lbl("envelope"), self._ann("envelope"))
        _safe_attr_ctrl(node, "MLSMode", self._lbl("MLSMode"), self._ann("MLSMode"))
        _safe_attr_ctrl(node, "poisson", self._lbl("poisson"), self._ann("poisson"))
        cmds.setParent("..")
        cmds.setParent("..")

        scale_max = max(tgt_diag, 1.0)
        cmds.frameLayout(label=self._tr("sec_weights"), collapsable=True, collapse=True, marginWidth=4, marginHeight=4)
        cmds.columnLayout(adjustableColumn=True, rowSpacing=2)
        _safe_attr_ctrl(node, "weightMode", self._lbl("weightMode"), self._ann("weightMode"))
        _safe_slider(node, "effectRadius", self._lbl("effectRadius"), 0.001, scale_max, self._ann("effectRadius"), field_min=0.0, field_max=1e6)
        _safe_slider(node, "normExponent", self._lbl("normExponent"), 0.1, 8.0, self._ann("normExponent"), field_min=0.01, field_max=100.0)
        _safe_slider(node, "weightSmoothness", self._lbl("weightSmoothness"), 0.0, 2.0, self._ann("weightSmoothness"), field_min=0.0, field_max=10.0)
        _safe_attr_ctrl(node, "normaliseWeight", self._lbl("normaliseWeight"), self._ann("normaliseWeight"))
        _safe_attr_ctrl(node, "areaWeighted", self._lbl("areaWeighted"), self._ann("areaWeighted"))
        _safe_attr_ctrl(node, "positiveWeight", self._lbl("positiveWeight"), self._ann("positiveWeight"))
        _safe_attr_ctrl(node, "neighbourWeighting", self._lbl("neighbourWeighting"), self._ann("neighbourWeighting"))
        cmds.setParent("..")
        cmds.setParent("..")

        cmds.frameLayout(label=self._tr("sec_poisson"), collapsable=True, collapse=True, marginWidth=4, marginHeight=4)
        cmds.columnLayout(adjustableColumn=True, rowSpacing=2)
        _safe_slider(node, "iteration", self._lbl("iteration"), 1, 20, self._ann("iteration"))
        _safe_attr_ctrl(node, "tetMode", self._lbl("tetMode"), self._ann("tetMode"))
        _safe_attr_ctrl(node, "constraintMode", self._lbl("constraintMode"), self._ann("constraintMode"))
        _safe_slider(node, "constraintWeight", self._lbl("constraintWeight"), 1e-10, 100.0, self._ann("constraintWeight"), field_min=0.0, field_max=1000.0)
        _safe_slider(node, "constraintRadius", self._lbl("constraintRadius"), 0.001, scale_max, self._ann("constraintRadius"), field_min=0.0, field_max=1e6)
        cmds.setParent("..")
        cmds.setParent("..")

        cmds.frameLayout(label="{0} ({1})".format(self._tr("sec_ctls"), len(indices)), collapsable=True, collapse=False, marginWidth=4, marginHeight=4)
        cmds.columnLayout(adjustableColumn=True, rowSpacing=2)
        for idx in indices:
            w_plug = "{0}.ctlw[{1}]".format(node, idx)
            alias = cmds.aliasAttr(w_plug, query=True)
            if not alias:
                alias = "ctl_{0}".format(idx)
            # Bind slider to driving scaleX plug if connected so dragging works
            try:
                src_plug = cmds.connectionInfo(w_plug, sourceFromDestination=True) or ""
            except Exception:
                src_plug = ""
            slider_plug = src_plug if (src_plug and cmds.objExists(src_plug)) else w_plug
            ctl_tr = self._get_control_transform(node, idx)
            cmds.rowLayout(numberOfColumns=3, adjustableColumn=1, columnWidth3=(295, 52, 64))
            cmds.attrFieldSliderGrp(label=alias, minValue=0.0, maxValue=10.0, attribute=slider_plug, columnWidth3=(135, 52, 100), annotation=self._ann("ctl_weight"))
            cmds.button(label=self._tr("sel_one"), enable=bool(ctl_tr), annotation=self._ann("sel_one"), command=lambda _x, ct=ctl_tr: self.selectSingleControl(ct))
            cmds.button(label=self._tr("remove"), annotation=self._ann("remove"), command=lambda _x, n=node, j=idx: self.deleteControl(n, j))
            cmds.setParent("..")
        cmds.setParent("..")
        cmds.setParent("..")

        cmds.setParent(self._childLayout)

    def _selection_center(self, items=None):
        if items is None:
            items = cmds.ls(selection=True, flatten=True) or []
        if not items:
            return None
        try:
            bb = cmds.exactWorldBoundingBox(items)
            return (0.5 * (bb[0] + bb[3]), 0.5 * (bb[1] + bb[4]), 0.5 * (bb[2] + bb[5]))
        except Exception:
            return None

    def createControlLocator(self):
        center = self._selection_center()
        cmds.undoInfo(openChunk=True)
        try:
            loc = cmds.spaceLocator(name="mlsControl_loc")[0]
            if center is not None:
                try:
                    cmds.xform(loc, worldSpace=True, translation=center)
                except Exception:
                    pass
            cmds.select(loc, replace=True)
            if not cmds.about(batch=True):
                try:
                    cmds.setToolTo("Move")
                except Exception:
                    pass
            return (cmds.ls(loc, long=True) or [loc])[0]
        finally:
            cmds.undoInfo(closeChunk=True)

    def createAndAddControl(self, node):
        if not self._require_node(node):
            return None
        tgt = self._get_target_transform(node)
        tgt_diag = self._bbox_diag(tgt, default=10.0)
        center = self._selection_center()
        if center is None and tgt:
            center = self._selection_center([tgt])
        if center is not None:
            existing_pos = []
            for idx in cmds.getAttr(node + ".cp", multiIndices=True) or []:
                c = self._get_control_transform(node, idx)
                if c:
                    try:
                        existing_pos.append(_world_translation(c))
                    except Exception:
                        pass
            cx, cy, cz = center
            step = max(0.25, 0.08 * tgt_diag)
            while any(((cx - p[0]) ** 2 + (cy - p[1]) ** 2 + (cz - p[2]) ** 2) < (1e-3 * step) ** 2 for p in existing_pos):
                cx += step
            center = (cx, cy, cz)
        cmds.undoInfo(openChunk=True)
        try:
            loc = cmds.spaceLocator(name="mlsControl_loc")[0]
            if center is not None:
                try:
                    cmds.xform(loc, worldSpace=True, translation=center)
                except Exception:
                    pass
            try:
                ls = max(0.1, 0.05 * tgt_diag)
                shs = cmds.listRelatives(loc, shapes=True, fullPath=True) or []
                if shs:
                    cmds.setAttr(shs[0] + ".localScale", ls, ls, ls, type="double3")
            except Exception:
                pass
            loc_l = (cmds.ls(loc, long=True) or [loc])[0]
            self.addProbe(node, "PoissonMLS", [loc_l])
            cmds.selectMode(object=True)
            cmds.select(loc_l, replace=True)
            if not cmds.about(batch=True):
                try:
                    cmds.setToolTo("Move")
                except Exception:
                    pass
            _notify(self._tr("msg_new_ctl").format(loc, node))
            self.updateUI()
            return loc_l
        finally:
            cmds.undoInfo(closeChunk=True)

    def selectTargetMesh(self, node):
        tgt_tr = self._get_target_transform(node)
        if not tgt_tr:
            cmds.warning(self._tr("warn_no_target").format(node))
            return None
        cmds.selectMode(object=True)
        cmds.select(tgt_tr, replace=True)
        _notify(self._tr("msg_sel_target").format(tgt_tr.rsplit("|", 1)[-1]))
        return tgt_tr

    def selectSingleControl(self, ctl_name):
        if not ctl_name or not cmds.objExists(ctl_name):
            return None
        long_c = (cmds.ls(ctl_name, long=True) or [ctl_name])[0]
        cmds.selectMode(object=True)
        cmds.select(long_c, replace=True)
        if not cmds.about(batch=True):
            try:
                cmds.setToolTo("Move")
            except Exception:
                pass
        return long_c

    def selectControls(self, node):
        if not node or not cmds.objExists(node):
            return []
        indices = cmds.getAttr(node + ".cp", multiIndices=True) or []
        ctls = []
        seen = set()
        for idx in indices:
            conns = cmds.listConnections("{0}.cp[{1}]".format(node, idx), source=True, destination=False) or []
            found = []
            for c in conns:
                if cmds.nodeType(c) == "decomposeMatrix":
                    found.extend(cmds.listConnections(c + ".inputMatrix", source=True, destination=False) or [])
                else:
                    found.append(c)
            if not found:
                found = cmds.listConnections("{0}.ctlw[{1}]".format(node, idx), source=True, destination=False) or []
            for f in found:
                long_f = (cmds.ls(f, long=True) or [f])[0]
                if long_f not in seen:
                    seen.add(long_f)
                    ctls.append(long_f)
        if not ctls:
            cmds.warning(self._tr("warn_no_ctls").format(node))
            return []
        cmds.selectMode(object=True)
        cmds.select(ctls, replace=True)
        if not cmds.about(batch=True):
            try:
                cmds.setToolTo("Move")
            except Exception:
                pass
        _notify(self._tr("msg_sel_ctls").format(len(ctls), node))
        return ctls

    def _apply_preset(self, node, preset):
        if not self._require_node(node):
            return
        presets = {
            "rigid": (("MLSMode", 5), ("poisson", False)),
            "sim": (("MLSMode", 6), ("poisson", False)),
            "aff": (("MLSMode", 0), ("poisson", False)),
            "poisson": (("MLSMode", 5), ("poisson", True)),
        }
        skipped = []
        cmds.undoInfo(openChunk=True)
        try:
            for attr, val in presets.get(preset, ()):
                if not self._set_if_free("{0}.{1}".format(node, attr), val):
                    skipped.append(attr)
        finally:
            cmds.undoInfo(closeChunk=True)
        if skipped:
            cmds.warning(self._tr("warn_preset_skipped").format(", ".join(skipped)))

    def initPlugin(self, deformerType="PoissonMLS"):
        if not _ensure_plugin_loaded(deformerType):
            return None
        ctls, target, state = self._resolve_create_selection()
        if state == "none":
            cmds.warning(self._tr("warn_sel"))
            return None
        cmds.undoInfo(openChunk=True)
        try:
            cmds.select(target, replace=True)
            node = cmds.deformer(type=deformerType)[0]
            cmds.makePaintable(deformerType, "weights", attrType="multiFloat", shapeMode="deformer")
            if ctls:
                self.addProbe(node, deformerType, ctls)
            _notify(self._tr("msg_created").format(node))
            self.updateUI()
            return node
        finally:
            cmds.undoInfo(closeChunk=True)

    def addProbe(self, node, _deformerType, newProbes):
        try:
            if not cmds.pluginInfo("matrixNodes", query=True, loaded=True):
                cmds.loadPlugin("matrixNodes", quiet=True)
        except Exception as exc:
            cmds.warning(self._tr("warn_matrix_nodes").format(exc))
            return
        existing = cmds.getAttr(node + ".cp", multiIndices=True) or []
        next_idx = (max(existing) + 1) if existing else 0
        for offset, tr in enumerate(newProbes):
            idx = next_idx + offset
            pos = _world_translation(tr)
            # Use decomposeMatrix for accurate world-space position even for parented transforms
            dm = cmds.createNode("decomposeMatrix", name="{0}_cp{1}_dm".format(node, idx))
            cmds.connectAttr(tr + ".worldMatrix[0]", dm + ".inputMatrix", force=True)
            cmds.setAttr("{0}.icp[{1}]".format(node, idx), pos[0], pos[1], pos[2], type="double3")
            cmds.connectAttr(tr + ".scaleX", "{0}.ctlw[{1}]".format(node, idx), force=True)
            safe_name = tr.replace("|", "_").replace(":", "_")
            try:
                cmds.aliasAttr("{0}_weight{1}".format(safe_name, idx), "{0}.ctlw[{1}]".format(node, idx))
            except Exception:
                pass
            cmds.connectAttr(dm + ".outputTranslate", "{0}.cp[{1}]".format(node, idx), force=True)

    def addSelectedProbe(self, node, deformerType="PoissonMLS"):
        newProbes = cmds.ls(selection=True, type="transform") or []
        if not newProbes:
            cmds.warning(self._tr("warn_ctl"))
            return
        cmds.undoInfo(openChunk=True)
        try:
            self.addProbe(node, deformerType, newProbes)
            self.updateUI()
        finally:
            cmds.undoInfo(closeChunk=True)

    def resetControlPoints(self, node):
        if not self._require_node(node):
            return
        indices = cmds.getAttr(node + ".cp", multiIndices=True) or []
        cmds.undoInfo(openChunk=True)
        try:
            for idx in indices:
                val = cmds.getAttr("{0}.cp[{1}]".format(node, idx))[0]
                cmds.setAttr("{0}.icp[{1}]".format(node, idx), val[0], val[1], val[2], type="double3")
            cmds.dgdirty(node)
            _notify(self._tr("msg_reset").format(node))
        finally:
            cmds.undoInfo(closeChunk=True)

    def restoreHandles(self, node):
        if not self._require_node(node):
            return (0, 0)
        restored = 0
        skipped = 0
        cmds.undoInfo(openChunk=True)
        try:
            for idx in cmds.getAttr(node + ".cp", multiIndices=True) or []:
                ctl = self._get_control_transform(node, idx)
                if not ctl:
                    continue
                if not all(cmds.getAttr(ctl + a, settable=True) for a in (".tx", ".ty", ".tz") if cmds.objExists(ctl + a)):
                    skipped += 1
                    continue
                icp = cmds.getAttr("{0}.icp[{1}]".format(node, idx))[0]
                cmds.xform(ctl, worldSpace=True, translation=(icp[0], icp[1], icp[2]))
                restored += 1
        finally:
            cmds.undoInfo(closeChunk=True)
        _notify(self._tr("msg_restored").format(restored, skipped))
        return (restored, skipped)

    def deleteControl(self, node, logical_idx):
        cp_plug = "{0}.cp[{1}]".format(node, logical_idx)
        cmds.undoInfo(openChunk=True)
        try:
            src_nodes = cmds.listConnections(cp_plug, source=True, destination=False) or []
            srcs = cmds.listConnections(cp_plug, plugs=True, source=True, destination=False) or []
            for s in srcs:
                cmds.disconnectAttr(s, cp_plug)
            for sn in src_nodes:
                if cmds.objExists(sn) and cmds.nodeType(sn) == "decomposeMatrix":
                    cmds.delete(sn)
            ctlw_plug = "{0}.ctlw[{1}]".format(node, logical_idx)
            w_srcs = cmds.listConnections(ctlw_plug, plugs=True, source=True, destination=False) or []
            for s in w_srcs:
                cmds.disconnectAttr(s, ctlw_plug)
            for attr in ("cp", "icp", "ctlw"):
                ap = "{0}.{1}[{2}]".format(node, attr, logical_idx)
                if cmds.objExists(ap):
                    try:
                        cmds.removeMultiInstance(ap, b=True)
                    except Exception:
                        pass
            self.updateUI()
        finally:
            cmds.undoInfo(closeChunk=True)

    def deleteNode(self, node):
        if cmds.objExists(node):
            cmds.undoInfo(openChunk=True)
            try:
                dms = []
                for idx in cmds.getAttr(node + ".cp", multiIndices=True) or []:
                    for sn in cmds.listConnections("{0}.cp[{1}]".format(node, idx), source=True, destination=False) or []:
                        if cmds.objExists(sn) and cmds.nodeType(sn) == "decomposeMatrix":
                            dms.append(sn)
                cmds.delete(node)
                for dm in dms:
                    if cmds.objExists(dm):
                        outs = cmds.listConnections(dm, source=False, destination=True) or []
                        if not outs:
                            cmds.delete(dm)
            finally:
                cmds.undoInfo(closeChunk=True)
        self.updateUI()

    def updateUI(self):
        if cmds.about(batch=True) or not self._childLayout:
            return
        if getattr(self, "_refresh_pending", False):
            return
        self._refresh_pending = True
        cmds.evalDeferred(self._refresh_now, lowestPriority=True)

    def _refresh_now(self):
        self._refresh_pending = False
        if cmds.about(batch=True) or not cmds.window(self.uiID, exists=True) or not self._childLayout:
            return
        if cmds.columnLayout(self._childLayout, exists=True):
            cmds.deleteUI(self._childLayout)
        self.createUISet()


def show():
    return UI_PoissonMLS()
